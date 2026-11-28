# motor-controller

Firmware and tools for the wheel motor ESCs of our RoboCup SSL robot: one
[B-G431B-ESC1](https://www.st.com/en/evaluation-tools/b-g431b-esc1.html) per
wheel, an AS5047P magnetic encoder as the only rotor sensor (no hall wires),
field-oriented control at 25 kHz, commanded over classic CAN by the robot
computer. The robot side lives in `pequi_ssl_el`
(`robot_control/can_bridge.py`).

- `firmware/` — the ESC application, fw 12 (Arduino sketch on the STM32duino
  core, used only for startup and HAL)
- `bootloader/` — CAN bootloader: firmware updates and board identity over the bus
- `tools/` — host tools, Python standard library only, run on the robot computer
  - `cantui.py` — live console: status line per motor, commands, parameters
  - `esc.py` — scripted bench tool: calibration, parameters, captures
  - `canflash.py` — flash over CAN, list the boards on the bus, assign motor ids
  - `install-escs.sh` — install new boards over SWD, one after the other
  - `robotstat.sh` — battery and ESC state of a robot over ssh, safe while its stack runs
  - `boottrace.py` — decodes the start-up trace of a board that does not come up (below)
- `PROTOCOL.md` — CAN IDs, opcodes, telemetry, parameters, bootloader protocol
- `docs/` — encoder wiring drawing and its generator

## Hardware

- B-G431B-ESC1 (STM32G431CB), 3S–6S battery on the V+/V− pads. The firmware
  switches off below 7 V and above 30 V. Battery before USB whenever a motor is
  connected.
- Nanotec DF45L024048-A, 8 pole pairs. Phases GY = U, BN = V, YE = W, the same
  on every board, so a positive velocity means the same direction on all wheels.
- AS5047P breakout reading a magnet on the rotor axis, 5 wires to the ESC:

  | Encoder pin | ESC pad | MCU pin |
  |---|---|---|
  | CSn | J3 PWM | PA15 |
  | CLK | J3 TX | PB3 |
  | MISO | J3 RX | PB4 |
  | MOSI | J4 3V3 | — |
  | GND | J3 GND | — |

  MOSI held at 3.3 V powers the encoder and makes every frame an angle read.
  The breakout also needs three links (JP1 to 3.3 V mode, MOSI to JP1, TEST to
  GND): follow [the drawing](docs/as5047p_spi_wiring.jpg), which has the
  multimeter checks too. Never feed 5 V into an encoder wired this way.
- CAN bus on J1 (GND, CANL, CANH, 5V), 500 kbit/s, classic CAN. J1 5V stays
  unconnected. Two 120 Ω terminations: the robot computer's MCP2515 board and
  the onboard one of exactly one ESC (set with the motor id).

On the robot computer:

```sh
sudo ip link set can0 up type can bitrate 500000
```

## Build

Dependencies: `make`, `arduino-cli` with the STM32duino core 2.12.0,
`arm-none-eabi-gcc` (bootloader), `st-flash` (stlink) for SWD. No Arduino
libraries.

```sh
arduino-cli core install STMicroelectronics:stm32@2.12.0 --additional-urls \
    https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json
make        # firmware/build/firmware.ino.hex, bootloader/build/canboot.bin
```

One binary fits every board: motor id, termination and calibration are stored
on the ESC in flash pages that a firmware update leaves alone.

## New board (once, over SWD)

With the ESC's ST-LINK half on USB:

```sh
make install-esc ID=0 TERM=1     # ID 0-3; TERM=1 on exactly one ESC of the bus
```

It writes the bootloader, the firmware and the config page, makes the board
boot from flash whatever the BOOT0 pin says, and write-protects the bootloader.
`tools/install-escs.sh` does the same for a batch: plug a board, answer robot
and motor id, unplug, next; it keeps a log in `esc_boards.csv`.

The firmware has no serial console; the ST-LINK is only needed for this step.

## Update over CAN

Copy `tools/` and `firmware.ino.hex` to the robot computer. The other ESCs keep
running while one is flashed (a few seconds).

```sh
tools/canflash.py scan                               # every board: UID, id, termination, firmware, calibrated
tools/canflash.py -m 2 flash firmware.ino.hex        # update motor 2
tools/canflash.py -m 2 --wait flash firmware.ino.hex # firmware dead: run, then power-cycle the ESC
tools/canflash.py set-id <UID from scan> 1 [--term]  # give a board another id / termination
```

An interrupted update leaves the ESC in the bootloader, ready for another try.
A board without an id shows up in `scan` as `--` and stays off ids 0–3 until
`set-id` assigns one, so swapping or replacing an ESC needs no SWD and no
rebuild.

A board that keeps restarting, or never says hello, can tell where it stops:
`make firmware-trace` builds the firmware with a report of every start-up
stage and of what reset it. Flash `firmware/build-trace/firmware.ino.hex` over
CAN (a restarting board is caught with `--wait`) and listen:

```sh
tools/boottrace.py -m 2
```

The last stage printed before the next `BOOT` line is the one that ends the
run. The gates stay off, as in the normal firmware.

## Encoder calibration

Each motor + encoder pair is calibrated once; the ESC refuses to enable
without it. Wheel off the ground and free to turn, about 22 s:

```sh
tools/esc.py -m 2 cal
```

It finds the encoder's direction and electrical zero, the encoder's error over
a revolution (off-centre magnet) and the motor's cogging torque, and stores
them on the ESC. Redo it when an ESC moves to another motor, an encoder is
remounted, a magnet is re-glued or the phase wires change.

A calibration that no longer matches its motor is not harmless: with the
electrical zero more than 90° off, the torque works backwards and the wheel
runs away from its command. The firmware checks this while the wheel turns
faster than 30 rad/s (PROTOCOL.md "Angle check"): it reports the error of the
zero in the status frame (`cantui.py` shows it, `can_bridge` publishes it on
`/diagnostics`) and switches the motor off with the fault `angle` when the
torque is reversed. A reading that stays beyond about ±10° means: calibrate.

## Running and tuning

```sh
tools/cantui.py                                   # then: all e | 0 v 10 | stop | x (estop) | h (help)
tools/esc.py -m 2 en v 20 wait 2 v 0 wait 1 dis   # scripted: spin 2 s at 20 rad/s
tools/esc.py -m 2 p vel_kp=0.3                    # set a parameter (list in PROTOCOL.md)
tools/esc.py -m 2 en arm w,wref,iq,iqref:4 v 20 wait 0.5 fetch step.csv v 0 wait 0.5 dis
```

The last line records a velocity step inside the ESC (up to 4 signals at
25 kHz) and saves it as text columns. Parameters set over CAN are lost on
reboot: tuned values go into `params` in `firmware/foc.h`.

`cantui.py` shows speed, wheel angle, current, bus voltage, board temperature
and faults per motor. A fault (encoder, overcurrent, bus voltage, angle)
switches the motor off until the next enable.

## Firmware map

| File | |
|---|---|
| `firmware.ino` | CAN protocol, modes, watchdogs |
| `foc.h` | control interrupt: encoder → velocity observer → velocity PI → cogging map → current PI → PWM |
| `calib.h` | calibration run and its flash page |
| `hw.h` | gate timer, ADCs, op-amps (register level) |
| `as5047.h` | encoder SPI frames |
| `scope.h` | capture buffer |
| `fdcan_simple.h` | FDCAN1 in classic CAN mode |
