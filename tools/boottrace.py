#!/usr/bin/env python3
"""Decode the start-up trace of a firmware built with `make firmware-trace`.

  boottrace.py [-i can0] [-m id] [-t seconds]

Only listens. Each boot prints what reset the previous run and the stage it had
reached, then every stage as it begins; a board that restarts in a loop shows
the stage that kills it as the last line before the next BOOT.
"""
import argparse
import socket
import struct
import time

FMT = "=IB3x8s"
CAUSES = [(0x80, "low power"), (0x40, "window watchdog"), (0x20, "watchdog"), (0x10, "software"),
          (0x08, "brown-out or power-on"), (0x04, "reset pin"), (0x02, "option bytes")]
STAGES = {1: "flash wait states", 2: "config and calibration pages", 3: "CAN", 4: "control setup",
          5: "encoder SPI", 6: "back-EMF dividers", 7: "current amplifiers", 8: "PWM timer",
          9: "ADC and control interrupt", 10: "watchdog", 11: "amplifier offsets settling",
          12: "running", 0x5F: "pin released", 0xFE: "unknown (RAM lost)"}
PINS = ["PA15 (CSn)", "PB3 (CLK)", "PB4 (MISO)"]


def stage(s):
    if 0x50 <= s < 0x56:
        return f"{PINS[(s - 0x50) // 2]} driven {'high' if s & 1 else 'low'}"
    return STAGES.get(s, f"0x{s:02x}")


def decode(d):
    """one trace frame -> text, None if it is not one"""
    if d[0] == 0x01:
        causes = ", ".join(name for bit, name in CAUSES if d[2] & bit) or "none"
        return f"BOOT {d[3]}: previous run reached '{stage(d[1])}', reset by: {causes}"
    if d[0] == 0x02:
        return f"  {d[2] | d[3] << 8:5d} ms  {stage(d[1])}"
    if d[0] == 0x03:
        def levels(bits):
            return " ".join(f"{p.split()[0]}={bits >> i & 1}" for i, p in enumerate(PINS))
        return f"  J3 pins with pull-up: {levels(d[1])}; with pull-down: {levels(d[2])}"
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("-m", "--motor", type=int, help="motor id (default: all)")
    ap.add_argument("-t", "--time", type=float, help="stop after this many seconds")
    a = ap.parse_args()
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    flt = (0x600, 0x7C0) if a.motor is None else (0x600 + a.motor, 0x7FF)
    s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, struct.pack("=II", *flt))
    s.bind((a.iface,))
    end = time.monotonic() + a.time if a.time else None
    while end is None or time.monotonic() < end:
        s.settimeout(0.2)
        try:
            can_id, n, d = struct.unpack(FMT, s.recv(16))
        except socket.timeout:
            continue
        text = decode(d) if n == 8 else None
        if text:
            print(f"m{can_id & 0x3F} {text}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
