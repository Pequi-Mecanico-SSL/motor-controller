# CAN protocol — motor bus

Classic CAN 2.0A (11-bit IDs) @ 500 kbit/s. All multi-byte values little-endian.
Motor ids 0–3 (63 = unassigned board, see "Board identity"). Nodes: host = robot
computer (Orange Pi 4 Pro or Raspberry Pi 4, MCP2515)
+ 4× B-G431B-ESC1 (`firmware/`, fw 12: AS5047 encoder on SPI, no halls).

| ID | dir | payload |
|---|---|---|
| `0x000` | host → all | **ESTOP**: dlc 0. Every motor disables. |
| `0x080` | host → all | **Setpoints**: 4× int16, 0.01 rad/s; motor *i* reads bytes 2i..2i+1. |
| `0x081` | host → all | **Feedforward**: 4× int16, mA added to the velocity loop's output; same layout. |
| `0x100+id` | host → motor | **Command**: byte0 = opcode, args below. |
| `0x200+id` | motor → host | **Telemetry**: see below. Default every 100 ms. |
| `0x280+id` | motor → host | **Diag**: control-loop internals, off by default (OP_DIAG). |
| `0x300+id` | motor → host | **Hello**: at boot and on PING. |
| `0x380+id` | motor → host | **Parameter value**: reply to OP_PARAM (get or set). |
| `0x400+id` | motor → host | **Calibration report**: progress and result of OP_CALIBRATE. |
| `0x480+id` | motor → host | **Status**: encoder error counters, interrupt time; sent with diag. |
| `0x600+id` | motor → host | **Capture readout** (OP_SCOPE_READ). |
| `0x700+id` | host → bootloader | **Bootloader command** (see Bootloader below). |
| `0x740+id` | host → bootloader | **Bootloader data**: 1–8 raw image bytes. |
| `0x780+id` | node → host | **Bootloader reply / announce**, DISCOVER replies (app too). |
| `0x7C0` | host → all | **Node management broadcast**: DISCOVER / SETCFG, apps and bootloaders. |

Positive rotation is the stator field going U → V → W; the encoder's own
direction is found by the calibration, so the sign depends only on the motor
wiring.

## Command opcodes (`0x100+id`)

| op | name | args |
|---|---|---|
| `0x00` | STOP | — (velocity target 0, stays enabled → brakes to zero) |
| `0x01` | VEL | f32 rad/s at bytes 1–4; selects velocity mode |
| `0x02` | ENABLE | — velocity mode, target 0; clears a fault and a watchdog trip. Refused (fault set) without calibration, encoder or current sense |
| `0x03` | DISABLE | — gates off (freewheel); aborts a calibration |
| `0x04` | CURLIM | f32 A — peak Iq limit (parameter 4) |
| `0x05` | TELEM | u16 ms telemetry period, 0 = off |
| `0x06` | TERM | u8 0/1 — onboard 120 Ω termination |
| `0x07` | PING | — → motor replies with hello frame |
| `0x08` | WATCHDOG | u16 ms; disable if no command/setpoint received for that long. 0 = off |
| `0x09` | PARAM | u8 index (+ f32 to set); always replies the current value on `0x380+id` |
| `0x0A` | DIAG | u16 ms period of the diag + status frames, 0 = off |
| `0x0B` | BOOT | `"BOOT"` (4 ASCII bytes) — disable motor, reset into the CAN bootloader |
| `0x0C` | CALIBRATE | `"CAL"`: run the calibration (motor must be disabled, wheel free). `"CLR"`: erase it |
| `0x0D` | TORQUE | f32 A — Iq target; selects torque mode (only while enabled) |
| `0x0E` | OPENLOOP | i16 mV (≤ 3000), i16 electrical rad/s — voltage vector at a commanded angle, no feedback. Bench diagnostics; DISABLE ends it |
| `0x10` | SCOPE | u8 channels 1–4 (bit 7: start at the next target/parameter change instead of now), u16 skipped cycles between samples, u8 probe per channel |
| `0x11` | SCOPE_READ | u16 first word, u16 word count — status frame, then the data |

### Parameters (OP_PARAM)

| idx | name | default | |
|---|---|---|---|
| 0 | `vel_kp` | 0.25 | velocity P, A per rad/s |
| 1 | `vel_ki` | 4 | velocity I, A per rad |
| 2 | `accel_max` | 2000 | acceleration limit of the velocity reference, rad/s² |
| 3 | `ref_hz` | 30 | bandwidth of the reference filter, Hz; 0 = setpoints applied as steps |
| 4 | `iq_limit` | 3 | peak Iq limit, A (0–10); above `i_cont` it lasts while the windings are cool (below) |
| 5 | `obs_hz` | 200 | velocity observer bandwidth, Hz |
| 6 | `cur_hz` | 1000 | current loop bandwidth, Hz (gains follow from `res`, `ind`) |
| 7 | `res` | 0.305 | phase resistance, Ω |
| 8 | `ind` | 0.00011 | phase inductance, H |
| 9 | `flux` | 0.00289 | flux linkage, Wb (back-EMF feedforward) |
| 10 | `t_adv` | 39e-6 | angle advance from the encoder read to the applied voltage, s |
| 11 | `dtc` | 0.82 | dead-time compensation, V |
| 12 | `inertia_ff` | 0.0007 | acceleration feedforward, A per rad/s² (inertia / Kt) |
| 13 | `id_ref` | 0 | d-axis current reference, A |
| 14 | `dtc_ith` | 0.47 | current at which `dtc` is fully applied, A |
| 15 | `cog_gain` | 1 | cogging compensation, 0 = off |
| 16 | `flat` | 1 | 1 = flat-bottom PWM (the lowest leg does not switch: cool board), 0 = centred |
| 17 | `drain` | 1 | velocity integrator drain at standstill (target 0, wheel below 0.5 rad/s), time constant in s; 0 = off |
| 18 | `angle_trip` | 0.2 | reversed torque for this long raises the angle fault, s (0–10); 0 = no check |
| 19 | `zero_ofs` | 0 | added to the electrical zero, ° el: bench test of the angle check |
| 20 | `i_cont` | 3 | continuous current, A (0–10): where the Iq limit ends up under a lasting load |
| 21 | `heat_tau` | 10 | time constant of the winding heating estimate, s |
| 22 | `vbus_min` | 20.4 | battery limit, V (0–30), 6S at 3.4 V per cell: undervoltage fault when the mean bus voltage of the last 5 s is below it, or the bus at any instant below 3.0 / 3.4 of it |

Volatile — back to the firmware defaults on reboot; put tuned values in the firmware.

Velocity mode: setpoint → reference filter (second order, `ref_hz`, acceleration
limited) → PI on the observer velocity + `inertia_ff` × reference acceleration
+ the `0x081` feedforward → Iq limit → + cogging map → current loop. With
target 0 and the wheel still, the integrator decays to zero (`drain`): wheels
on the ground do not keep pushing against each other after a stop. Torque
mode feeds the target straight to the Iq limit.

**Winding heating.** The firmware keeps the mean square of the phase current
(d and q) over `heat_tau`, the windings' own thermal time constant. While that
stays low the Iq limit is `iq_limit`; as it nears `i_cont`² the limit falls,
and it settles at `i_cont` under a load that lasts (stalled or jammed wheel).
With the defaults: 5 A is available for about 2 s from cold, then the limit
slides to 3 A over the next seconds; a mean of 2.2 A or less over 10 s leaves
the full 5 A. `iq_limit` ≤ `i_cont` switches it off. Telemetry flag bit 6
tells when the limit is lowered.

## Telemetry (`0x200+id`, dlc 8)

| bytes | field | scale |
|---|---|---|
| 0–1 | int16 velocity (40 Hz low-pass) | 0.01 rad/s (clamps at ±327.67) |
| 2–3 | uint16 wheel angle, wraps every 16 turns | 1/4096 turn |
| 4–5 | int16 Iq (measured, 80 Hz low-pass) | 1 mA |
| 6 | u8 flags | bit0 enabled, bit1 ready (current sense + encoder + calibration), bit2 watchdog tripped, bit3 fault, bit4 torque mode, bit5 calibrating, bit6 Iq limit lowered (windings warm) |
| 7 | u8 fault | 0 none, 1 encoder, 2 overcurrent, 3 undervoltage, 4 overvoltage, 5 not calibrated, 6 current sense, 7 angle |

A fault switches the gates off and stays until ENABLE. Encoder: no valid
frame for 1 ms (parity, all-ones/all-zeros, or implausible jumps).
Overcurrent: a phase above 15 A. Undervoltage (the battery is empty): the
mean bus voltage of the last 5 s below `vbus_min`, so that the dip of an
acceleration does not count, or the bus at any instant below 3.0 / 3.4 of
`vbus_min` (18.0 V: 3.0 V per cell). Overvoltage: bus above 30 V. Angle: see below. Differences of the
wheel angle are the low-noise way to get distance (odometry) and mean
velocity between frames.

## Diag (`0x280+id`, dlc 8) and status (`0x480+id`, dlc 8)

| bytes | diag field | scale |
|---|---|---|
| 0–1 | int16 Iq reference (with the cogging map) | 1 mA |
| 2–3 | int16 Id measured | 1 mA |
| 4–5 | int16 Uq | 10 mV |
| 6 | u8 bus voltage | 0.2 V |
| 7 | u8 NTC | raw ADC / 16 (°C: `ntc_celsius` in `tools/esc.py`) |

| bytes | status field | scale |
|---|---|---|
| 0–1 | u16 encoder frames with bad parity (since boot) | |
| 2–3 | u16 encoder frames rejected as jumps | |
| 4 | u8 longest control interrupt since the last status frame | 0.25 µs |
| 5 | int8 error of the electrical zero, −128 = not measured yet | 2° el |
| 6–7 | int16 Ud | 10 mV |

**Angle check.** While the motor is driven, the firmware works out the
back-EMF in its own dq frame (voltage − R·i − ωL·i, 10 ms low-pass). With
the right electrical zero it lies on q with the sign of the speed; a zero
that is off by x turns it by x towards d. Used only above 0.7 V of back-EMF
(30 rad/s at the wheel), where the voltage errors of the power stage are
small against it.
- Status byte 5 is that angle, averaged over the last 0.5 s spent above
  30 rad/s since boot or the last calibration. It should stay within about
  ±10°; a stale calibration (motor opened, magnet moved) shows here.
- Fault 7: the back-EMF's q part is reversed by more than half its size
  (zero more than 120° off: torque works against its command and the wheel
  runs away) for `angle_trip` without a break. Recalibrate.

## Parameter value (`0x380+id`, dlc 5)

byte0 = index, bytes 1–4 = f32 current value. Sent for every OP_PARAM
(a set is acked with the post-write value).

## Hello (`0x300+id`, dlc 8)

| bytes | field |
|---|---|
| 0–3 | u32 MCU UID word0 |
| 4 | u8 firmware version |
| 5 | u8 init flags: bit0 current sense ok, bit1 calibrated, bit2 encoder answering |
| 6 | u8 motor id |
| 7 | u8 bootloader version (0 = no bootloader) |

An unexpected hello = that board rebooted (brownout, watchdog reset, reflash).

## Calibration (`0x0C`, reports on `0x400+id`)

Belongs to the motor + encoder assembly and is stored on the ESC (flash page
below the config page, untouched by firmware updates): redo it when an ESC
moves to another motor or a magnet is re-glued. About 22 s, wheel off the
ground and free: the rotor turns several revolutions each way at 25 rad/s
open loop (at the voltage that gives 0.5 A at standstill, found in the first
0.6 s), then 1.2 revolutions each way at 2 rad/s, twice. It finds the encoder's count
direction, the electrical zero, the encoder's 1–7× per revolution error
(off-centre magnet) and the motor's cogging torque map.

| byte0 | frame |
|---|---|
| 1–11 | progress: stage (1 spin up, 2–3 forward sweep, 4 reverse, 5–6 reverse sweep, 7 spin down, 8–11 cogging forward/reverse), byte1 = cogging pass |
| `0x40` | cogging result: byte1 map rms, mA; byte2 friction, mA; byte3 harmonics kept; byte4 sweep voltage at standstill, 20 mV |
| `0x80 \| err` | end. byte1 encoder direction (1 = reversed), bytes 2–3 u16 electrical zero (2π/65536), byte4 int8 sweep lag (° el), byte5/6 encoder error at 1×/2× per rev (0.02° mech), byte7 forward/reverse disagreement rms (0.005° mech) |

Errors: 1 no encoder, 2 rotor did not move, 3 encoder travel does not match
8 pole pairs, 4 positions not covered, 5 forward and reverse sweeps disagree,
6 flash write failed, 7 aborted (DISABLE/ESTOP, or motor not disabled at the
start), 8 fault during the run, 9 cogging run did not cover a revolution,
10 sweep current not reached at standstill (motor not connected?).
After an error in the cogging part the encoder calibration is already stored
(the motor runs, without cogging compensation).

## Capture (`0x10`, `0x11`, data on `0x600+id`)

The ESC records up to 4 probes per control cycle (25 kHz) into an 8192-word
buffer and sends it afterwards: `tools/esc.py` wraps it. Status frame: `FF FF`,
state (0 idle, 1 capturing, 2 done, 3 waiting for a target change), channels,
u16 words captured, u16 words total. Data frames: u16 index of the first
word, 3× int16.

Probes: 0 `enc` raw encoder frame, 1 `mech` corrected wheel angle (2π/65536),
2–4 `au av aw` phase current ADC, 5 `vbus` ADC, 6 `ntc` ADC, 7–9 `e1 e2 e3`
phase voltage ADC (line to lowest phase while the gates are off), 10 `el`
electrical angle of the applied voltage, 11 `isr` interrupt time (CPU
cycles), 12–13 `id iq` mA, 14–15 `vd vq` mV, 16 `w` observer velocity
(0.01 rad/s), 17 `wref` reference velocity, 18–19 `iqref idref` mA, 20 `oerr`
observer error (1/16 count), 21 `wfine` velocity (0.001 rad/s, wraps), 22 `th`
observer angle, 23 `ccr1` phase U compare value, 24–25 `ialpha ibeta` mA, 26–28 `ed eq eref`
back-EMF of the angle check on d and q and its expected size, mV.

## Bootloader (`bootloader/`, flashed with `tools/canflash.py`)

Flash layout (128 KB, 2 KB pages):

| range | content |
|---|---|
| 0x08000000–0x08001FFF | bootloader, write-protected (WRP pages 0–3); last 16 B = info block `"CBLD"`, version, app base |
| 0x08002000–0x0801EFFF | application (116 KB; `make firmware` builds it for this offset and size) |
| 0x0801F000–0x0801F7FF | calibration page, written by the application (OP_CALIBRATE) |
| 0x0801F800–0x0801FFFF | config page: board identity (below) |

Same bus timing as the app; hardware filters accept only `0x700+id`,
`0x740+id` and `0x7C0`, so the rest of the bus keeps running while one ESC is
flashed.

Entry: app OP_BOOT (RAM magic → reset), or a PING inside the **200 ms window**
after any reset/power-on (the recovery path when the app is broken), or no
valid app present. Leaves on RUN, or after 60 s without traffic if the app is
valid. While staying it announces itself (PING reply) every 1 s and blinks the
LED at 4 Hz. App validity = sane vector table (SP in RAM, reset vector in the
app region); erase kills it and the host writes the vector block last, so an
interrupted update always lands back in the bootloader.

| op | name | request (`0x700+id`) | reply (`0x780+id`) |
|---|---|---|---|
| `0x01` | PING | — (also clears the block buffer) | `01 ver id flags uid0[4]` |
| `0x02` | ERASE | u32 size: erases app pages covering `[0, size)` | `02 st npages` |
| `0x03` | COMMIT | u24 offset, u32 crc32 of the buffered data | `03 st len[2] offset[3]` |
| `0x04` | CRC | u24 offset, u24 length | `04 st crc32[4]` |
| `0x05` | RUN | — | `05 st`, then reset into the app |

Flags (PING and DISCOVER): bit0 app valid, bit1 staying in the bootloader,
bit2 config valid, bit3 termination on, bit4 encoder calibrated (app only),
bit7 app running (DISCOVER from the app).

Offsets are relative to 0x08002000. Data frames on `0x740+id` append to a
256-byte RAM buffer; COMMIT checks it (crc32 = zlib/IEEE, length and offset
multiple of 8, in range, no FDCAN FIFO overrun) and programs it. Double-words
that already hold the data are skipped, so a block can be re-sent after a lost
reply; anything else over non-erased flash is refused. The buffer is cleared
after every COMMIT. ERASE/COMMIT never reach the config page; the
calibration page is spared because the application image ends below it
(`canflash.py` refuses a larger one).

Status: 0 ok, 1 bad opcode, 2 bad range/alignment, 3 crc mismatch, 4 frames
lost (buffer overflow / FIFO overrun), 5 flash not erased, 6 flash error,
7 no valid app.

## Board identity (bootloader v2, fw ≥ 6)

Motor id and termination live in the config page, not in the firmware; boards
are addressed by their 96-bit MCU UID (factory-programmed at 0x1FFF7590) via
`hash` = crc32 of its 12 bytes. Record (first 16 B of the page): u32 magic
`"ECFG"`, u32 `1 | id << 8 | flags << 16` (flags bit0 = termination; the
bootloader stores the byte as given), u32
reserved 0xFFFFFFFF, u32 crc32 of the first 12 bytes. Only the bootloader
writes it; both read it at boot. Missing/invalid → id **63** (unassigned),
termination off; a non-blank invalid record is erased by the bootloader at
boot.

Broadcast `0x7C0`, handled by apps and bootloaders:

| op | name | request | effect / reply on `0x780+id` |
|---|---|---|---|
| `0x06` | DISCOVER | u8 nonce | after a slot of `(crc32(uid ‖ nonce) & 63) × 4 ms`: `06 00 uid[0..5]`, `06 01 uid[6..11]`, `06 02 id flags bl_ver fw_ver` (fw_ver 0 from the bootloader) |
| `0x07` | SETCFG | u32 hash, u8 id (63 = unassign), u8 flags | only the matching board: an app reboots into the bootloader (host repeats the frame); the bootloader writes the page, replies `07 st id flags` on the **new** id, then boots the app (or stays if there is none) |

The slot spreads replies from boards that share an id (CAN can't arbitrate
two frames with the same ID and different data); the host merges a few
DISCOVER rounds with different nonces.

## Notes

- ESC hardware filters accept only `0x000`, `0x080`, `0x081`, `0x100+id`, `0x7C0` —
  motors never see each other's telemetry.
- ID space: lower = higher CAN priority (ESTOP wins arbitration, then
  setpoints, then commands, then telemetry).
- ESC firmware: FDCAN1 in classic mode, 170 MHz kernel clock, prescaler 20,
  seg1 14 / seg2 2 (sample point 88%). MCP2515 side must stay classic CAN —
  never send FD frames on this bus.
