#!/usr/bin/env python3
"""
gs450h_log.py - host tool for the GS450h sync-serial logger (Pico 2).

What it does
------------
  * talks to the logger over USB serial:   ports | cmd | status | list | dump | delete
  * reads a LOGnnnn.BIN file that was copied off the SD card or dumped over USB
  * converts it to CSV, VCD (for PulseView / GTKWave) or a sigrok .sr session
  * (optional) tries to cut the bits into the 80-byte / 100-byte frames and
    checks the checksums, to help find the right bit order and framing.

Quick examples (one command per line, as usual):

    python3 gs450h_log.py ports
    python3 gs450h_log.py dump LOG0001.BIN -o LOG0001.BIN
    python3 gs450h_log.py info LOG0001.BIN
    python3 gs450h_log.py convert LOG0001.BIN --csv --vcd
    python3 gs450h_log.py frames LOG0001.BIN --search

Needs Python 3.8+. USB access needs "pyserial" (pip install pyserial).
numpy is optional; it only makes raw-mode conversion faster.
"""
import argparse
import binascii
import csv
import os
import struct
import sys
import time
import zipfile

try:
    import numpy as np
except ImportError:  # numpy is optional
    np = None

BLOCK_SIZE = 4096
BLOCK_HDR = struct.Struct("<HBBIQIHHII")          # 32 bytes
FILE_HDR = struct.Struct("<8sHHBBBBIIHHBBBBBBBBIIIII16sIIII")
SUMMARY = struct.Struct("<QQIIIIIIIIII")
MAGIC_FILE = b"GS450SYL"
MAGIC_BLOCK = 0xB10C

BLK_CLOCKED, BLK_RAW, BLK_SUMMARY = 1, 2, 3
BF_LOST_BEFORE, BF_REQ_AT_START = 1, 2
EV_REQ_RISE, EV_REQ_FALL, EV_RESYNC, EV_BURST_END = 0, 1, 2, 3
BIT_CLK, BIT_REQ, BIT_HTM, BIT_MTH = 1, 2, 4, 8
STOP_REASONS = {1: "button", 2: "USB command", 3: "burst finished", 4: "SD error",
                5: "card full"}


# --------------------------------------------------------------------------
# File parsing
# --------------------------------------------------------------------------
class LogFile:
    """A parsed log file: header, data blocks, summary and a list of problems."""

    def __init__(self):
        self.hdr = {}
        self.blocks = []        # list of dicts: hdr fields + payload bytes
        self.summary = None
        self.problems = []      # human-readable problems (CRC, missing blocks...)
        self.lost_ticks = 0

    @property
    def rate(self):
        return float(self.hdr["sample_rate_hz"])


def parse_file(path):
    with open(path, "rb") as f:
        data = f.read()
    return parse_bytes(data)


def parse_bytes(data):
    lf = LogFile()
    if len(data) < BLOCK_SIZE or data[:8] != MAGIC_FILE:
        raise ValueError("not a GS450h logger file (bad magic)")
    t = FILE_HDR.unpack_from(data, 0)
    names = ["magic", "version", "hdr_bytes", "mode", "clk_edge", "lag", "flags",
             "sample_rate_hz", "gap_ticks", "resync_samples", "block_bytes",
             "pin_clk", "pin_req", "pin_htm", "pin_mth", "invert_mask",
             "r8a", "r8b", "r8c", "sysclk_hz", "session_no", "file_no",
             "prev_file_no", "uptime_ms", "fw_version", "max_block_ticks",
             "r32a", "r32b", "r32c"]
    lf.hdr = dict(zip(names, t))
    lf.hdr["fw_version"] = lf.hdr["fw_version"].split(b"\0")[0].decode("ascii", "replace")
    n_blocks = (len(data) - BLOCK_SIZE) // BLOCK_SIZE
    if (len(data) - BLOCK_SIZE) % BLOCK_SIZE:
        lf.problems.append("file size is not a whole number of blocks (%d extra bytes): "
                           "the capture was probably cut short by power loss"
                           % ((len(data) - BLOCK_SIZE) % BLOCK_SIZE))
    expect_seq = None
    for i in range(n_blocks):
        off = BLOCK_SIZE + i * BLOCK_SIZE
        raw = data[off:off + BLOCK_SIZE]
        (magic, typ, flags, seq, tick0, lost_before, nwords, _r, crc, _r2) = \
            BLOCK_HDR.unpack_from(raw, 0)
        if magic != MAGIC_BLOCK:
            lf.problems.append("block %d: bad magic, skipped" % i)
            continue
        nwords = min(nwords, 1016)
        payload = raw[32:32 + nwords * 4]
        ok = (binascii.crc32(payload) & 0xFFFFFFFF) == crc
        if not ok:
            lf.problems.append("block %d (seq %d): CRC mismatch, data may be damaged"
                               % (i, seq))
        if expect_seq is not None and seq != expect_seq and typ != BLK_SUMMARY:
            lf.problems.append("block sequence jump: expected %d, got %d (blocks missing)"
                               % (expect_seq, seq))
        if typ != BLK_SUMMARY:
            expect_seq = seq + 1
        b = dict(type=typ, flags=flags, seq=seq, tick0=tick0, lost_before=lost_before,
                 nwords=nwords, payload=payload, crc_ok=ok, index=i)
        if typ == BLK_SUMMARY:
            s = SUMMARY.unpack_from(payload.ljust(SUMMARY.size, b"\0"), 0)
            sn = ["total_ticks", "lost_ticks", "lost_chunks", "pio_stalls",
                  "encoder_starved", "blocks_written", "sd_max_write_ms",
                  "sd_slow_writes", "stop_reason", "duration_ms", "req_events",
                  "clk_samples"]
            lf.summary = dict(zip(sn, s))
        else:
            lf.blocks.append(b)
            lf.lost_ticks += lost_before
    if lf.summary is None:
        lf.problems.append("no summary block: the capture did not stop cleanly "
                           "(power was removed while recording?)")
    return lf


def describe(lf):
    h = lf.hdr
    mode = {1: "clocked (mode A)", 2: "raw oversampling (mode B)"}.get(h["mode"], "?")
    out = []
    out.append("mode            : %s" % mode)
    out.append("firmware        : %s" % h["fw_version"])
    out.append("sample rate     : %.0f Hz (1 tick = %.1f ns)" % (lf.rate, 1e9 / lf.rate))
    out.append("pins            : CLK=GP%d REQ=GP%d HTM=GP%d MTH=GP%d"
               % (h["pin_clk"], h["pin_req"], h["pin_htm"], h["pin_mth"]))
    inv = [n for n, b in (("CLK", 1), ("REQ", 2), ("HTM", 4), ("MTH", 8))
           if h["invert_mask"] & b]
    out.append("inverted lines : %s" % (", ".join(inv) if inv else "none"))
    if h["mode"] == 1:
        out.append("clock edge      : %s, data taken %d tick(s) before the edge"
                   % ("falling" if h["clk_edge"] else "rising", h["lag"]))
    out.append("file            : LOG%04d.BIN (session starts at LOG%04d)%s"
               % (h["file_no"], h["session_no"],
                  ", continues LOG%04d" % h["prev_file_no"] if h["prev_file_no"] else ""))
    out.append("data blocks     : %d" % len(lf.blocks))
    s = lf.summary
    if s:
        out.append("duration        : %.3f s, stopped by %s"
                   % (s["duration_ms"] / 1000.0, STOP_REASONS.get(s["stop_reason"], "?")))
        out.append("DROPPED SAMPLES : %d ticks (%d DMA chunks lost, %d PIO stalls, "
                   "encoder starved %d times)"
                   % (s["lost_ticks"], s["lost_chunks"], s["pio_stalls"],
                      s["encoder_starved"]))
        out.append("SD card         : slowest write %d ms, %d writes over 100 ms"
                   % (s["sd_max_write_ms"], s["sd_slow_writes"]))
        if h["mode"] == 1:
            out.append("recorded        : %d clock samples, %d REQ edges"
                       % (s["clk_samples"], s["req_events"]))
    else:
        out.append("DROPPED SAMPLES : %d ticks counted from block headers "
                   "(no summary block)" % lf.lost_ticks)
    for p in lf.problems:
        out.append("PROBLEM         : " + p)
    if lf.lost_ticks:
        out.append("WARNING         : data was lost during this capture; "
                   "see 'lost' markers in VCD output")
    return "\n".join(out)


# --------------------------------------------------------------------------
# Mode A (clocked) decoding
# --------------------------------------------------------------------------
class Clocked:
    def __init__(self):
        self.samples = []   # (tick (float), htm, mth, req)  raw electrical levels
        self.req_events = []  # (tick, level)
        self.lost = []      # (tick_start, tick_end) approximate
        self.warnings = []


def _assign_times(seg, t0, t1, inclusive, out):
    n = len(seg)
    if n == 0:
        return
    if inclusive:
        if n == 1:
            times = [t0]
        else:
            times = [t0 + i * (t1 - t0) / (n - 1) for i in range(n)]
    else:
        times = [t0 + i * (t1 - t0) / n for i in range(n)]
    for tm, s in zip(times, seg):
        out.append((tm, s))


def decode_clocked(lf):
    res = Clocked()
    prev_end = None
    for b in lf.blocks:
        if b["type"] != BLK_CLOCKED:
            continue
        tick0 = b["tick0"]
        words = struct.unpack("<%dI" % b["nwords"], b["payload"])
        if b["lost_before"]:
            start = max(tick0 - b["lost_before"], prev_end if prev_end else 0)
            res.lost.append((start, tick0))
        seg = []
        seg_t0 = None
        pending = []     # list of (time, sample3) finished
        last_t = tick0
        for w in words:
            if w & 0x80000000:
                typ = (w >> 28) & 7
                tick = tick0 + (w & 0x0FFFFFFF)
                last_t = max(last_t, tick)
                if typ in (EV_REQ_RISE, EV_REQ_FALL):
                    res.req_events.append((tick, 1 if typ == EV_REQ_RISE else 0))
                elif typ == EV_RESYNC:
                    if seg and seg_t0 is not None:
                        _assign_times(seg, seg_t0, tick, False, pending)
                    seg = []
                    seg_t0 = tick
                elif typ == EV_BURST_END:
                    if seg and seg_t0 is not None:
                        _assign_times(seg, seg_t0, tick, True, pending)
                    seg = []
                    seg_t0 = None
                else:
                    res.warnings.append("block %d: unknown event type %d" % (b["index"], typ))
            else:
                n = (w >> 27) & 0xF
                if n < 1 or n > 9:
                    res.warnings.append("block %d: bad DATA count %d" % (b["index"], n))
                    continue
                for k in range(n):
                    seg.append((w >> (3 * k)) & 7)
        if seg:
            res.warnings.append("block %d: unterminated segment of %d samples "
                                "(timing estimated)" % (b["index"], len(seg)))
            if seg_t0 is not None:
                _assign_times(seg, seg_t0, seg_t0 + 2.0 * len(seg) * lf.rate / 500e3 / 2.0,
                              False, pending)
        for tm, s in pending:
            res.samples.append((tm, s & 1, (s >> 1) & 1, (s >> 2) & 1))
        prev_end = last_t
    return res


def inv_masks(lf, apply_invert):
    m = lf.hdr["invert_mask"] if apply_invert else 0
    return (1 if m & BIT_HTM else 0, 1 if m & BIT_MTH else 0, 1 if m & BIT_REQ else 0,
            1 if m & BIT_CLK else 0)


# --------------------------------------------------------------------------
# Mode B (raw) decoding
# --------------------------------------------------------------------------
def raw_samples(lf):
    """Returns (list of (tick0, numpy-or-list nibble array, lost_before))."""
    out = []
    for b in lf.blocks:
        if b["type"] != BLK_RAW:
            continue
        pl = b["payload"]
        if np is not None:
            a = np.frombuffer(pl, dtype=np.uint8)
            nib = np.empty(a.size * 2, dtype=np.uint8)
            nib[0::2] = a & 0xF
            nib[1::2] = a >> 4
        else:
            nib = []
            for byte in pl:
                nib.append(byte & 0xF)
                nib.append(byte >> 4)
        out.append((b["tick0"], nib, b["lost_before"]))
    return out


# --------------------------------------------------------------------------
# Writers: CSV, VCD, sigrok
# --------------------------------------------------------------------------
def write_csv_clocked(lf, cl, path, apply_invert):
    ih, im, ir, ic = inv_masks(lf, apply_invert)
    us = 1e6 / lf.rate
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_us", "htm", "mth", "req"])
        for t, h, m, r in cl.samples:
            w.writerow(["%.3f" % (t * us), h ^ ih, m ^ im, r ^ ir])
    rpath = os.path.splitext(path)[0] + "_req_events.csv"
    with open(rpath, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_us", "req_level"])
        for t, lv in cl.req_events:
            w.writerow(["%.3f" % (t * us), lv ^ ir])
    lpath = os.path.splitext(path)[0] + "_lost.csv"
    if cl.lost:
        with open(lpath, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["lost_from_us", "lost_to_us"])
            for a, b in cl.lost:
                w.writerow(["%.3f" % (a * us), "%.3f" % (b * us)])
    return [path, rpath] + ([lpath] if cl.lost else [])


def write_csv_raw(lf, path, apply_invert, all_samples):
    inv = lf.hdr["invert_mask"] if apply_invert else 0
    us = 1e6 / lf.rate
    prev = None
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_us", "clk", "req", "htm", "mth", "note"])
        for tick0, nib, lost in raw_samples(lf):
            if lost:
                w.writerow(["%.3f" % (tick0 * us), "", "", "", "",
                            "LOST %d samples before this point" % lost])
                prev = None
            for i in range(len(nib)):
                v = int(nib[i]) ^ inv
                if all_samples or v != prev:
                    w.writerow(["%.3f" % ((tick0 + i) * us), v & 1, (v >> 1) & 1,
                                (v >> 2) & 1, (v >> 3) & 1, ""])
                prev = v
    return [path]


class VCD:
    def __init__(self, path, names, timescale="1 ns"):
        self.f = open(path, "w")
        self.ids = {}
        f = self.f
        f.write("$version GS450h sync logger $end\n$timescale %s $end\n" % timescale)
        f.write("$scope module gs450h $end\n")
        for i, n in enumerate(names):
            ident = chr(33 + i)
            self.ids[n] = ident
            f.write("$var wire 1 %s %s $end\n" % (ident, n))
        f.write("$upscope $end\n$enddefinitions $end\n")
        self.last = {}
        self.t = -1

    def at(self, t_ns, vals):
        t_ns = int(round(t_ns))
        changed = [(n, v) for n, v in vals.items() if self.last.get(n) != v]
        if not changed:
            return
        if t_ns != self.t:
            self.f.write("#%d\n" % t_ns)
            self.t = t_ns
        for n, v in changed:
            self.f.write("%d%s\n" % (v, self.ids[n]))
            self.last[n] = v

    def close(self):
        self.f.close()


def write_vcd_clocked(lf, cl, path, apply_invert):
    ih, im, ir, ic = inv_masks(lf, apply_invert)
    ns = 1e9 / lf.rate
    ev = []   # (tick, order, dict)
    clk = 0
    for t, h, m, r in cl.samples:
        clk ^= 1
        ev.append((t, 1, {"clk_edges": clk, "htm": h ^ ih, "mth": m ^ im, "req": r ^ ir}))
    for t, lv in cl.req_events:
        ev.append((t, 0, {"req": lv ^ ir}))
    for a, b in cl.lost:
        ev.append((a, 2, {"lost": 1}))
        ev.append((b, 3, {"lost": 0}))
    ev.sort(key=lambda x: (x[0], x[1]))
    v = VCD(path, ["clk_edges", "htm", "mth", "req", "lost"])
    v.at(0, {"clk_edges": 0, "htm": 0, "mth": 0, "req": 0, "lost": 0})
    for t, _o, vals in ev:
        v.at(t * ns, vals)
    v.close()
    return [path]


def write_vcd_raw(lf, path, apply_invert):
    inv = lf.hdr["invert_mask"] if apply_invert else 0
    ns = 1e9 / lf.rate
    v = VCD(path, ["clk", "req", "htm", "mth", "lost"])
    prev = None
    for tick0, nib, lost in raw_samples(lf):
        if lost:
            v.at(tick0 * ns, {"lost": 1})
            prev = None
        else:
            v.at(tick0 * ns, {"lost": 0})
        for i in range(len(nib)):
            val = int(nib[i]) ^ inv
            if val != prev:
                v.at((tick0 + i) * ns, {"clk": val & 1, "req": (val >> 1) & 1,
                                        "htm": (val >> 2) & 1, "mth": (val >> 3) & 1})
                prev = val
    v.close()
    return [path]


def write_sr_raw(lf, path, apply_invert):
    """sigrok session file (.sr) for raw captures. One byte per sample."""
    inv = lf.hdr["invert_mask"] if apply_invert else 0
    chunks = []
    for tick0, nib, lost in raw_samples(lf):
        if lost:
            lf.problems.append("sigrok export: %d lost samples are NOT marked in the .sr file" % lost)
        if np is not None:
            chunks.append((nib ^ inv).astype(np.uint8).tobytes())
        else:
            chunks.append(bytes(int(x) ^ inv for x in nib))
    logic = b"".join(chunks)
    meta = ("[global]\nsigrok version=0.5.2\n\n[device 1]\ncapturefile=logic-1\n"
            "total probes=4\nsamplerate=%d Hz\ntotal analog=0\n"
            "probe1=CLK\nprobe2=REQ\nprobe3=HTM\nprobe4=MTH\nunitsize=1\n" % int(lf.rate))
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("version", "2")
        z.writestr("metadata", meta)
        z.writestr("logic-1-1", logic)
    return [path]


# --------------------------------------------------------------------------
# Frame analysis (mode A)
# --------------------------------------------------------------------------
def csum16_ok(buf, n):
    if len(buf) < n:
        return False
    s = sum(buf[:n - 2]) & 0xFFFF
    return s == (buf[n - 2] | (buf[n - 1] << 8))


def bits_to_bytes(bits, offset, lsb_first, async_8n1):
    """Cut a list of bits into bytes. async_8n1 = start bit + 8 data + stop bit."""
    out = []
    i = offset
    if async_8n1:
        while i + 10 <= len(bits):
            if bits[i] == 0 and bits[i + 9] == 1:
                d = bits[i + 1:i + 9]
                v = sum(b << k for k, b in enumerate(d)) if lsb_first else \
                    sum(b << (7 - k) for k, b in enumerate(d))
                out.append(v)
                i += 10
            else:
                i += 1   # hunt for the next start bit
    else:
        while i + 8 <= len(bits):
            d = bits[i:i + 8]
            v = sum(b << k for k, b in enumerate(d)) if lsb_first else \
                sum(b << (7 - k) for k, b in enumerate(d))
            out.append(v)
            i += 8
    return out


def split_frames(cl, window, apply_invert, lf):
    """Cut the sample list into frames using REQ. Returns list of dicts."""
    ih, im, ir, ic = inv_masks(lf, apply_invert)
    evs = [(t, lv ^ ir) for t, lv in cl.req_events]
    frames = []
    # window 'high': from each REQ rise to the following fall
    # window 'low' : from each REQ fall to the following rise
    # window 'cycle': from each REQ rise to the next REQ rise
    start_level = 1 if window in ("high", "cycle") else 0
    for i, (t, lv) in enumerate(evs):
        if lv != start_level:
            continue
        if window == "cycle":
            j = next((k for k in range(i + 1, len(evs)) if evs[k][1] == start_level), None)
        else:
            j = i + 1 if i + 1 < len(evs) and evs[i + 1][1] != start_level else None
        if j is None:
            # The capture ended inside this frame (no closing REQ edge yet):
            # keep it, ending at the last sample. A cut-off frame simply
            # fails its checksum.
            if i == len(evs) - 1 and cl.samples and cl.samples[-1][0] > t:
                frames.append((t, cl.samples[-1][0] + 1))
            continue
        frames.append((t, evs[j][0]))
    out = []
    si = 0
    S = cl.samples
    for (a, b) in frames:
        while si < len(S) and S[si][0] < a:
            si += 1
        k = si
        htm, mth = [], []
        while k < len(S) and S[k][0] < b:
            htm.append(S[k][1] ^ ih)
            mth.append(S[k][2] ^ im)
            k += 1
        out.append(dict(start=a, end=b, htm=htm, mth=mth))
    return out


def analyse_frames(frames, offsets=range(0, 64)):
    """Try all bit offsets / bit orders / framings. Returns sorted result list."""
    results = []
    for line, need in (("htm", 80), ("mth", 100)):
        for lsb in (True, False):
            for asy in (False, True):
                for off in offsets:
                    ok = 0
                    total = 0
                    for fr in frames:
                        bts = bits_to_bytes(fr[line], off, lsb, asy)
                        if len(bts) < need:
                            continue
                        total += 1
                        if csum16_ok(bts, need):
                            ok += 1
                    if total:
                        results.append((ok, total, line, "LSB" if lsb else "MSB",
                                        "async-8N1" if asy else "sync-8", off))
    results.sort(key=lambda r: (-r[0], -r[1]))
    return results


# --------------------------------------------------------------------------
# Serial link
# --------------------------------------------------------------------------
def find_port():
    try:
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial is not installed: pip install pyserial")
    cands = [p for p in list_ports.comports() if p.vid == 0x2E8A]
    return cands


def open_port(name):
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is not installed: pip install pyserial")
    if not name:
        c = find_port()
        if not c:
            sys.exit("No Pico serial port found. Use --port /dev/ttyACM0")
        name = c[0].device
    return serial.serial_for_url(name, 115200, timeout=2)


def read_line(ser, timeout=5.0):
    end = time.time() + timeout
    buf = bytearray()
    while time.time() < end:
        c = ser.read(1)
        if not c:
            continue
        if c == b"\n":
            return buf.decode("ascii", "replace").rstrip("\r")
        buf += c
    raise TimeoutError("no answer from the logger")


def run_cmd(ser, text, echo=True, timeout=10.0):
    """Send one command, print its answer lines, return them (stops at OK / ERR)."""
    ser.reset_input_buffer()
    ser.write((text + "\n").encode())
    lines = []
    while True:
        ln = read_line(ser, timeout)
        if ln == "OK" or ln.startswith("ERR"):
            if echo and ln != "OK":
                print(ln)
            lines.append(ln)
            return lines
        if echo:
            print(ln)
        lines.append(ln)


def do_dump(ser, name, out_path):
    ser.reset_input_buffer()
    ser.write(("dump %s\n" % name).encode())
    size = None
    while size is None:
        ln = read_line(ser, 10)
        if ln.startswith("DUMP "):
            parts = ln.split()
            size = int(parts[2])
        elif ln.startswith("ERR"):
            sys.exit(ln)
    got = bytearray()
    t0 = time.time()
    while len(got) < size:
        chunk = ser.read(min(65536, size - len(got)))
        if not chunk:
            if time.time() - t0 > 30 and not got:
                sys.exit("timeout waiting for data")
            continue
        got += chunk
        t0 = time.time()
        sys.stderr.write("\r%d / %d bytes" % (len(got), size))
    sys.stderr.write("\n")
    tail = read_line(ser, 10)
    while not tail.startswith("DUMP-END"):
        tail = read_line(ser, 10)
    want = int(tail.split("crc32=")[1], 16)
    have = binascii.crc32(bytes(got)) & 0xFFFFFFFF
    if want != have:
        sys.exit("CRC MISMATCH: device says %08x, received data is %08x" % (want, have))
    with open(out_path, "wb") as f:
        f.write(got)
    print("saved %s (%d bytes, CRC %08x OK)" % (out_path, size, have))


# --------------------------------------------------------------------------
# Command line
# --------------------------------------------------------------------------
def cmd_convert(args):
    lf = parse_file(args.file)
    print(describe(lf))
    base = args.out or os.path.splitext(args.file)[0]
    inv = not args.no_invert
    made = []
    want_any = args.csv or args.vcd or args.sr
    if not want_any:
        args.csv = True
    if lf.hdr["mode"] == 1:
        cl = decode_clocked(lf)
        for w in cl.warnings[:10]:
            print("note:", w)
        if args.csv:
            made += write_csv_clocked(lf, cl, base + ".csv", inv)
        if args.vcd:
            made += write_vcd_clocked(lf, cl, base + ".vcd", inv)
        if args.sr:
            print("note: .sr export is only for raw captures; use --vcd for clocked ones")
    else:
        if args.csv:
            made += write_csv_raw(lf, base + ".csv", inv, args.all_samples)
        if args.vcd:
            made += write_vcd_raw(lf, base + ".vcd", inv)
        if args.sr:
            made += write_sr_raw(lf, base + ".sr", inv)
    for m in made:
        print("wrote", m)


def cmd_frames(args):
    lf = parse_file(args.file)
    if lf.hdr["mode"] != 1:
        sys.exit("frame analysis needs a clocked (mode A) capture")
    cl = decode_clocked(lf)
    frames = split_frames(cl, args.window, not args.no_invert, lf)
    print("%d REQ-delimited frames (window=%s)" % (len(frames), args.window))
    if not frames:
        return
    lens = sorted(len(f["htm"]) for f in frames)
    print("clock edges per frame: min %d, median %d, max %d (80 bytes would be 640 bits, "
          "100 bytes 800 bits)" % (lens[0], lens[len(lens) // 2], lens[-1]))
    if args.search:
        res = analyse_frames(frames)
        print("\nbest bit-cutting guesses (frames passing the 16-bit checksum):")
        for ok, tot, line, order, framing, off in res[:12]:
            print("  %-3s %s %-9s offset %2d : %d of %d frames valid"
                  % (line.upper(), order, framing, off, ok, tot))
        if not res or res[0][0] == 0:
            print("\nNo combination validated. The timing assumptions may be wrong "
                  "(try --window cycle/low, or a different clock edge in the logger).")
        return
    # fixed decode, write CSV
    out = args.out or os.path.splitext(args.file)[0] + "_frames.csv"
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "start_us", "htm_ok", "mth_ok", "htm_hex", "mth_hex"])
        okh = okm = 0
        for i, fr in enumerate(frames):
            hb = bits_to_bytes(fr["htm"], args.offset, not args.msb, args.async_8n1)
            mb = bits_to_bytes(fr["mth"], args.offset, not args.msb, args.async_8n1)
            h_ok = csum16_ok(hb, 80)
            m_ok = csum16_ok(mb, 100)
            okh += h_ok
            okm += m_ok
            w.writerow([i, "%.3f" % (fr["start"] * 1e6 / lf.rate), int(h_ok), int(m_ok),
                        bytes(hb[:80]).hex(), bytes(mb[:100]).hex()])
    print("HTM checksum OK in %d, MTH in %d of %d frames. Wrote %s"
          % (okh, okm, len(frames), out))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. /dev/ttyACM0 (default: auto-detect)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports", help="list Pico serial ports")
    p = sub.add_parser("cmd", help="send any logger command, e.g. cmd 'start raw 500'")
    p.add_argument("text")
    sub.add_parser("status")
    sub.add_parser("stop", help="stop a recording")
    sub.add_parser("list")
    p = sub.add_parser("dump", help="copy a file off the logger over USB")
    p.add_argument("name")
    p.add_argument("-o", "--out")
    p = sub.add_parser("delete")
    p.add_argument("name")
    p = sub.add_parser("info", help="show what is in a log file")
    p.add_argument("file")
    p = sub.add_parser("convert", help="convert a log file to CSV / VCD / sigrok")
    p.add_argument("file")
    p.add_argument("-o", "--out", help="output base name (no extension)")
    p.add_argument("--csv", action="store_true")
    p.add_argument("--vcd", action="store_true")
    p.add_argument("--sr", action="store_true", help="sigrok session (raw captures only)")
    p.add_argument("--all-samples", action="store_true",
                   help="raw CSV: write every sample, not only changes")
    p.add_argument("--no-invert", action="store_true",
                   help="do not apply the invert mask stored in the file")
    p = sub.add_parser("frames", help="cut a clocked capture into REQ frames, check checksums")
    p.add_argument("file")
    p.add_argument("-o", "--out")
    p.add_argument("--window", choices=["high", "low", "cycle"], default="high",
                   help="which part of REQ marks a frame (default: while REQ is high)")
    p.add_argument("--search", action="store_true",
                   help="try all bit offsets, bit orders and framings")
    p.add_argument("--offset", type=int, default=0, help="bits to skip at frame start")
    p.add_argument("--msb", action="store_true", help="MSB-first bytes (default LSB-first)")
    p.add_argument("--async-8n1", action="store_true", help="start bit + 8 data + stop bit")
    p.add_argument("--no-invert", action="store_true")
    args = ap.parse_args(argv)

    if args.cmd == "ports":
        for q in find_port():
            print(q.device, q.description)
        return
    if args.cmd == "info":
        lf = parse_file(args.file)
        print(describe(lf))
        return
    if args.cmd == "convert":
        return cmd_convert(args)
    if args.cmd == "frames":
        return cmd_frames(args)

    ser = open_port(args.port)
    if args.cmd == "cmd":
        run_cmd(ser, args.text)
    elif args.cmd == "status":
        run_cmd(ser, "status")
    elif args.cmd == "stop":
        run_cmd(ser, "stop", timeout=30)
    elif args.cmd == "list":
        run_cmd(ser, "list")
    elif args.cmd == "delete":
        run_cmd(ser, "delete " + args.name)
    elif args.cmd == "dump":
        do_dump(ser, args.name, args.out or args.name)


if __name__ == "__main__":
    main()
