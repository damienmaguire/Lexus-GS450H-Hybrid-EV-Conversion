# GS450h HV-ECU ↔ inverter link: what we know

Ian, 2 Dec 2026 (Europe/Dublin). Read-only work: no files of Fred's or Sam's were changed, and nothing was published.

- **Firmware:** the descrambled HV-ECU images 899833020000 (89983-30200) and L-0041-10 (30201). The two differ in only 33 bytes, and none of those bytes fall in the code or tables used here, so every address below holds for both.
- **Log:** LOG0004 (yard drive). HTM frames come from Sam's decode, MTH frames from Fred's.
- **Scripts:** `ian_review/link/`.
- **Tags:** [C] means confirmed: read from the firmware, or firmware and log agree exactly. [I] means inferred: a strong fit, but resting on one assumption. [H] means hypothesis.
- **Firmware variables:** names such as `gp-7660` are RAM variables (gp = 0x3FF4000, tp = 0xF490). HTM is built at `gp-5494` + byte; MTH is read from `gp-5665` + byte.

## Physical layer and timing

- **Wires:** four lines over a differential pair (CAN-type physical layer): CLK, REQ, HTM (HV-ECU to inverter) and MTH (inverter to HV-ECU). The clock runs continuously at 500 kHz. [C]
- **Framing:** both data lines are UART-style 8N1, LSB first, sampled on the rising clock edge. [C]
- **Frame lengths and checksum:**
  - HTM is 80 bytes and MTH is 100 bytes. [C]
  - Both end in a uint16 little-endian checksum: the sum of every byte except the last two. The firmware uses `0x02FEDA` (HTM) and `0x02FD0E` (MTH). [C]
  - The firmware drives the link from the FA20/FA22 port block with DMA channels 0 and 4. [C]
- **Exchange cycle:** one exchange every 4.097 ms (244 Hz). The firmware runs it every 4th tick of a scheduler at about 1.02 ms (`0x02FC2E`). [C]
  - In the first tick, the firmware arms the 100-byte MTH receive and drops REQ.
  - In the next tick, it raises REQ and sends the 80-byte HTM.
- **Line timing:** [C, log]
  - HTM starts about 18 µs after REQ rises and lasts 1.6 ms.
  - MTH starts about 83 µs after REQ falls and lasts 2.0 ms, so it runs across the next REQ rise.
  - Slicing by REQ window was what broke the first MTH decode.
- **Refresh rates:** [C, log]
  - The HTM payload changes only every second exchange (about 8.2 ms), so each payload goes out twice.
  - MTH is new almost every frame: only 1,814 back-to-back repeats.
- **Inverter accept gate:** MTH byte 81 bit 0. It was 1 throughout this log. [C]
- **Checksum results:** every MTH frame passes, and all HTM frames pass except one, which had a single flipped bit. [C]

## How the units were pinned

1. **Torque from current.** The firmware has its own torque monitor:
   - It Park-transforms the inverter's two phase currents with the rotor angle (`0x6CB2E`, `0x6CB6C` for MG2; `0x6B10E`, `0x6B14C` for MG1).
   - It looks the result up in 12×12 current-to-torque maps (MG2 at `0xC2A4`, MG1 at `0xC0C0`).
   - It compares that against the torque it sent four calls earlier (`0x3C7CC`).

   I rebuilt this in Python from the firmware's own sine table and maps and ran it on the log. The estimated torque matched the HTM torque words with r = 0.99 for MG2 (slope 0.96) and r = 0.99 for MG1 (slope 0.95). This confirms the current, angle and torque fields, and that they share one torque unit. [C]
2. **Torque in Nm.** HTM torque is the internal value shifted right by 2 (`sar 2` in the latch at `0x34DE6`).
   - The MG2 limiter is called with 8800 as its torque rating (`0x830B6`). 8800 = 275 Nm × 32, and 275 Nm is Lexus's published MG2 peak. The MG2 torque limit in HTM tops out at exactly 2200 = 8800/4.
   - So the internal unit is 1/32 Nm and HTM carries **1/8 Nm per count**. [I]
   - As a cross-check, MG1+MG2 mechanical power at 1/8 Nm stays inside the battery limits in HTM 63–66, if those are in 10 W units, except for about 0.4 s of charging transients. [H]
   - A vehicle-dynamics fit came out at 0.25–0.33 Nm per count, but most of the drive was reversing, probably with the brakes on, so I don't trust it.
3. **Speed in rpm.** At low speed, the change in MTH rotor angle per frame matches the reported speed for 4 pole pairs with speed in rpm (MG2: residual about 7°). That fits the 8-pole MG2 of Toyota/Lexus hybrids of the period. MG2's angle counts down for positive speed, MG1's counts up. [I]
4. **Voltage.** The latch scales both voltages as raw × 500/1023 (`mulhi 500` then a saturating divide by 1023, `0x34D02`). [C] On the log this gives:
   - Battery-side voltage 291–302 V, against a 288 V nominal NiMH pack.
   - Boost-side voltage peaking at 654 V, against the 650 V boost maximum. [I]
5. **Engine speed.** HTM byte 0 follows MG1 + 0.59 × MG2 (r = 0.99), which is the power-split equation for engine speed in Low gear (3.9:1), with ring/sun ≈ 2.3. That makes byte 0 the engine speed in 32 rpm steps (cold idle 1,450 rpm = 45). [I]

## HTM (HV-ECU → inverter), 80 bytes. Packer `0x02FF24`, latch `0x034DE6`

| Bytes | Field | Scaling / units | Firmware evidence | Tag |
|---|---|---|---|---|
| 0 | Engine speed | u8, ×32 rpm | `gp-7682` ← `0x256E4`, a byte relayed from another link. Log: = (MG1 + 0.59·MG2)/107 | [I] |
| 1 | Status flag | 0/1 | `gp-5268` bit 4 | [C] structure |
| 2–4, 13–14, 34–35, 39–59, 61, 67–68 | Unused | 0 | not written by the packer | [C] log |
| 5–6 | MG1 torque command (final, after offset and slew) | s16, 1/8 Nm | `gp-7660` = `gp-2468 >> 2`. Matches the MG1 current-derived torque (r 0.99) | [C] field, [I] Nm |
| 7–8 | MG1 temperature (HV-ECU thermistor) | s16, °C | `gp-7980` ← ADC `gp-6130` via table `0x155F0` (ADC to 300…0) − 50. Log 6→9 °C | [C] scaling, [I] which motor |
| 9–10 | Unknown constant | s16; −3467 (0xF275) while running | `gp-3168` ← `gp-2856`, not shifted | [H] |
| 11–12 | MG1 torque target (before the final limiter) | s16, 1/8 Nm | `gp-7656` = `gp-978 >> 2`. Equal to 5–6 except in 12 frames | [C] |
| 15 | MG1 mode | 3 bits (1, or 2 at link-up) | `gp-1578 & 7` | [C] structure, [H] meaning |
| 16 | MG1 flags | bit 7 ← `gp-1612`.2 (run/enable?), bit 5 ← `gp-2463`.0, bit 2 ← `gp-2464`.1 (start-up/shutdown only), bit 1 ← `gp-2400`.3 | packer `0x2FF84` | [C] bits, [H] meanings |
| 17 | MG1 sub-mode + flags | (`gp-2719` & 3) \| 0x40/0x20 flags | packer `0x2FFC0` | [C] structure |
| 18–19 / 20–21 | MG2 torque limit, lower / upper | s16, 1/8 Nm (typical ±1840 = ±230 Nm, max 2200 = 275 Nm) | `gp-1572 >> 2`, `gp-1570 >> 2` ← limit clamps `0x79F46` | [C] field, [I] Nm |
| 22–23 / 24–25 | Second MG2 torque pair (limit or feed-forward) | s16, 1/8 Nm?; non-zero only while driving; 22–23 follows MG2 torque (r 0.96) | `gp-522 >> 2`, `gp-524 >> 2` ← `0x83F10/14` | [H] |
| 26–27 | **MG2 torque command (final, after slew)** | s16, 1/8 Nm, + = forward | `gp-7644` = `gp-2470 >> 2`. Matches the MG2 current-derived torque (r 0.99) | [C] field, [I] Nm |
| 28–29 | MG2 temperature (HV-ECU thermistor) | s16, °C | `gp-7978` ← ADC `gp-6128`, same table. Log 5→9 °C | [C] scaling, [I] which motor |
| 30–31 | Computed balance term | s16, 0–6098; follows MG1 (r −0.89) | `gp-1592` = 500 + `gp-2096` − `gp-1890` − `gp-1888` − `gp-2632` − map `tp-9180` (`0x799D4`) | [H] |
| 32–33 | MG2 torque target (before the final limiter) | s16, 1/8 Nm | `gp-7640` = `gp-656 >> 2`. Leads 26–27 during fast ramps (30 frames) | [C] |
| 36 | MG2 mode | (`gp-1577` & 7) \| 0x08 | packer `0x30068` | [C] structure |
| 37 | MG2 flags | bit 7 ← `gp-1612`.3 (set 171.9–252.4 s, before torque: run/enable?), bit 5 ← `gp-2463`.1, bit 2 ← `gp-2464`.2 (start-up/shutdown), bit 1 ← `gp-2394`.7, bits 3–4 ← `gp-1640` & 3 | packer `0x30076` | [C] bits, [H] meanings |
| 38 | MG2 sub-mode + flags | (`gp-2720` & 3) \| flags | `0x300BE` | [C] structure |
| 60 | System flags | 8 single bits (bit 2 ← `gp-2464`.3 seen only at start-up/shutdown) | `0x300E6`–`0x30150` | [C] bits, [H] meanings |
| 62 | Unknown | u8 = `10164[gp]` / 100 (5; 25 at start/end) | `0x3297C` | [C] scaling |
| 63–64 | Battery charge limit (Win) | s16; −1783 typical, never above −500 | `gp-1590` = min(`gp-2086`, −500) | [C] field, [H] 10 W units |
| 65–66 | Battery discharge limit (Wout) | s16; +1723 typical, never below 500 | `gp-1588` = max(`gp-2080` + `gp-2088`, 500) | [C] field, [H] 10 W units |
| 69 | Unknown | 0 in this log | written via a damaged instruction (§0 of `sync_serial_oem_vs_zv.md`) | [H] |
| 70 | Mode byte | 0x80 \| (`gp-1580` & 3)<<3 \| (`gp-1579` & 7); 0x92 while running | `0x30186`–`0x3019E` | [C] |
| 71 | Handshake | 5 if `gp+14926` = 165, else 0 | `0x301A2` | [C] |
| 72–73 | Battery voltage (as the HV-ECU sees it) | u16, V (297–312 V) | `gp-7938` ← `gp-5244` | [I] |
| 74 | Flags | 6 bits ← `gp-5843`, `gp-5317`, `gp-8061`, `gp-8060` | `0x301CA` | [C] bits |
| 75–76 | Engine-side torque term | s16, no shift; ≈ −2.0 × (5–6) + 35 | `gp-1586` = ((`gp-1024` − `gp-654`) << 12) / `gp-1878` (Q12 ratio) | [C] formula, [H] meaning |
| 77 | Handshake/mode | 0 / 150 / 90 / 165; always 0 here | `0x30224` | [C] |
| 78–79 | Checksum | uint16 LE, sum of 0–77 | `0x02FEDA` | [C] |

## MTH (inverter → HV-ECU), 100 bytes. Parser `0x030282`, latches `0x034316`, `0x034876`, `0x034D02`

| Bytes | Field | Scaling / units | Firmware evidence | Tag |
|---|---|---|---|---|
| 1 | Inverter state | 2-bit value in bits 2–3 (12 = state 3 once ready) | `gp-5505` states 1/2/3 | [C] structure |
| 6–7 | **MG1 speed** | s16, rpm | → `gp-5676` → `gp-7816`, many signed readers | [C] field, [I] rpm |
| 8–9 / 10–11 | **MG1 phase currents** (two phases, instantaneous) | s16, × 875/1023 A | → `gp-7814` / `gp-7812`; Park transform `0x6B10E`/`0x6B14C`; current scaling `0x74850` | [C] |
| 12–13 | **MG1 rotor angle** (electrical) | u16, 4096 = 360°, 4 pole pairs | → `gp-7810`; sine-table input with 30/60/120/150° offsets | [C] |
| 14–15 | Unknown | u16; 0 in this log | → `gp-5558` → `gp-7808` | [C] field |
| 16 | MG1 load-related value | u8; 15 → 34 under load | → `gp-5556` → `gp-7806` (many readers) | [H] |
| 18 | MG1 status pairs | four 2-bit fields (3 = set, 0 = clear) | → `gp-5506`, `gp-5554`, `gp-5553` | [C] structure |
| 19 | MG1 torque correction | s8; × 8 counts added to the expected torque if within ±50 | → `gp-7802`; used at `0x6B1AA` | [C] mechanism; 0 here |
| 20 / 52 | Rolling 13-step pattern | – | byte 20 read only once; 52 once | [I] mostly unused by the HV-ECU |
| 21 bit 6 / 53 bit 6 | Inverter asks for a slow torque ramp (MG1 / MG2) | 1 bit | ±128-per-step clamp at `0x80AF4` / `0x830C0` | [C]; never set here |
| 24, 27 | Status pairs | 2-bit fields | → `gp-5503`, `gp-5501` | [C] structure |
| 31–32 | **MG2 speed** | s16, rpm | → `gp-5674` → `gp-7800` | [C] field, [I] rpm |
| 33–34 / 35–36 | **MG2 phase currents** | s16, × 1250/1023 A | → `gp-7798` / `gp-7796`; Park transform `0x6CB2E`/`0x6CB6C`; scaling `0x745E6` | [C] |
| 37–38 | **MG2 rotor angle** | u16, 4096 = 360°, 4 pole pairs | → `gp-7794` | [C] |
| 39–40, 43–44, 45–46 | Unknown 16-bit fields | – | → `gp-5544`, `gp-5538`, `gp-5670` | [C] field, [H] meaning |
| 41 | MG2 load-related value | u8; 15 → 43 | → `gp-5542` | [H] |
| 42 | **Inverter coolant temperature** | s8, °C (7 → 12) | → `gp-5540`, read signed → `gp-7788` | [C] signed, [I] °C |
| 49 | Mode pairs (bits 4–5, 6–7) | 2-bit fields | → `gp-7781`, `gp-7780`; choose current-limit tables at `0x74628` | [C] structure, [H] gear/mode |
| 50 | MG2 torque correction | s8 (±7 here); × 8 counts added if within ±40 | → `gp-7779`; `0x6CBCA` | [C] mechanism, [H] 1 Nm/count |
| 80 | Status pairs | 2-bit fields | → `gp-5495`/`gp-5496` → `gp-8143`/`gp-8144` | [C] structure |
| 81 | Accept gate + flags | bit 0 must be 1 | `gp-5584` → `gp-7835` | [C] |
| 82–83 | **Battery-side voltage (VL)** | u16, × 500/1023 V | → `gp-5518`, `mulhi 500` / 1023 → `gp-7762` | [C] scaling, [I] V |
| 84–85 | **Boost-side voltage (VH)** | u16, × 500/1023 V | → `gp-5516` → `gp-7760` | [C] scaling, [I] V |
| 86–87 | **Second temperature** | s16, °C (6 → 11); 87 = 0 here | → `gp-5514` → `gp-7758` (read as 16-bit) | [C] width, [I] °C |
| 88 | Unknown | u8 (15–16) | → `gp-7756` | [H] |
| 89 / 90 | Two separate bytes (boost-related) | 89 u8, 90 s8 | → `gp-7754` (`ld.bu`), `gp-7753` (`ld.b`) | [C] widths, [H] meaning |
| 91–92 | Second VH reading | u16, same scale as 84–85 (ratio 1.01) | → `gp-5510` → `gp-7752` | [I] |
| 93 | Redundant flags | two 4-bit "both halves agree" codes | → `gp-5498` bits 0–1 | [C] structure |
| 94 | Boost/status flags | bits 0–5 → `gp-7822`; bits 6–7 → `gp-7750` | `0x308B4` | [C] structure |
| 98–99 | Checksum | uint16 LE, sum of 0–97 | `0x02FD0E` | [C] |

Bytes not listed held a constant 0 (or 0xCE in byte 97) in this log.

## ZombieVerter differences (proposals only; need Damien's own-words OK and a bench test each)

1. **DC bus scale.** ZV uses MTH 84–85 / 2; the firmware uses × 500/1023, so ZV reads 2.3 % high (670 V instead of 654 V at the peak).
2. **MTH checksum.** ZV's 16-bit check still sums the previous frame (`mth_data`), and it also accepts an 8-bit sum. The firmware checks only the uint16 sum of the new frame.
3. **MTH 86 width.** ZV reads byte 86 as int8; the firmware reads 86–87 as int16. They agree unless the temperature goes negative.
4. **HTM 7–8 and 28–29 (MG temperatures).** ZV sends 0. The inverter may use these for derating, so send the real or an ambient value.
5. **HTM 0.** ZV sends 0; the OEM sends engine rpm/32. Unused for EV, so 0 may be fine.
6. **HTM 18–21 (MG2 torque limits).** ZV sends 0. Suggest ±1840 (±230 Nm).
7. **HTM 63–66 (battery limits).** ZV sends −5000 / 27500. OEM values are about −1783 / +1723 here, and the units are still open.
8. **HTM 70.** ZV sends 0xFF; the OEM sends 0x92 while running.
9. **HTM 16/37 bit 7** looks like a run/enable bit, and ZV never sets it.
10. **HTM 75–76.** ZV sends 4 × MG1 torque; the OEM sends about −2 × the MG1 word.
11. **ZV torque units.** ZV's ±3500 full scale = ±437 Nm at 1/8 Nm, far above MG2's 275 Nm. The OEM never exceeds 2200. A clamp at 2200 is worth considering.
12. **Torque handling.** The OEM slews torque, honours the slow-ramp request bits (MTH 21/53 bit 6), and refreshes HTM every 8.2 ms. ZV takes at least 7 ms per exchange and steps torque.

## Open questions

1. Torque in Nm rests on 8800 = 275 Nm × 32. An independent check would settle it: a hill-free roll-on with no brakes, or a bench run at a known load.
2. Units of HTM 63–66 (10 W fits, but isn't proven).
3. MG1 rating: the firmware's 3648 would be 114 Nm at the same unit. Is that right?
4. Meanings of HTM 9–10, 22–25, 30–31 and 75–76, and of the flag bits (enable, start-up/shutdown, possible discharge request).
5. MTH 14–16, 39–41, 43–46, 88–90 and 94.
6. The MG1 speed-unit check only works below about 800 rpm, because the angle aliases above that.
7. Which thermistor is MG1 and which is MG2: the firmware wiring is assumed from the byte grouping.
