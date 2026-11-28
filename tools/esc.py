#!/usr/bin/env python3
"""Bench tool for the ESC firmware (fw >= 9): parameters, modes, calibration, captures.
Stdlib only, runs on the robot computer.

Actions run in order:
  esc.py -m 2 cal                                  encoder calibration (wheel free!)
  esc.py -m 2 en v 20 wait 2 v 0 wait 1 dis        velocity
  esc.py -m 2 p vel_kp=0.3 p vel_kp                set / read a parameter
  esc.py -m 2 en arm w,wref,iq,iqref:4 v 20 wait 0.5 fetch step.csv v 0 wait 0.5 dis

    p name[=value]      parameter (name or index)
    en / dis            enable (velocity mode, target 0) / disable
    v <rad/s>           velocity target          iq <A>   torque mode target
    ol <V> <rad/s el>   open-loop voltage vector (no feedback)
    cal / clr           run / erase the encoder calibration
    wait <s>            sleep, printing telemetry
    diag <ms>           diag + status frames period (0 = off), printed by wait
    cap probes:n:file   capture now, every n-th control cycle (25 kHz), save as CSV
    arm probes:n        capture starting at the next target change ...
    fetch file          ... and read it out
    hello               ping
    wd <ms>             bus-silence watchdog (0 = off)
    sp a b c d          setpoint frame, rad/s per motor id      ff a b c d   feedforward frame, A
    estop               broadcast ESTOP
"""
import math
import socket
import struct
import sys
import time

FMT = "=IB3x8s"
PARAMS = ["vel_kp", "vel_ki", "accel_max", "ref_hz", "iq_limit", "obs_hz", "cur_hz", "res", "ind",
          "flux", "t_adv", "dtc", "inertia_ff", "id_ref", "dtc_ith", "cog_gain", "flat", "drain",
          "angle_trip", "zero_ofs", "i_cont", "heat_tau", "vbus_min"]
PROBES = ["enc", "mech", "au", "av", "aw", "vbus", "ntc", "e1", "e2", "e3", "el", "isr", "id", "iq",
          "vd", "vq", "w", "wref", "iqref", "idref", "oerr", "wfine", "th", "ccr1", "ialpha", "ibeta",
          "ed", "eq", "eref"]
FAULTS = ["none", "encoder", "overcurrent", "undervoltage", "overvoltage", "not calibrated",
          "current sense", "angle (reversed torque: calibrate)"]
CAL_STAGES = ["off", "spin up", "settle fwd", "measure fwd", "reverse", "settle rev", "measure rev",
              "spin down", "cogging settle fwd", "cogging fwd", "cogging settle rev", "cogging rev", "done"]
CAL_ERRORS = ["ok", "no encoder", "rotor did not move", "encoder/field ratio is not the pole pairs",
              "positions not covered", "directions disagree", "flash write failed", "aborted", "fault",
              "cogging run did not cover a revolution", "sweep current not reached (motor connected?)"]
(OP_STOP, OP_VEL, OP_ENABLE, OP_DISABLE, OP_CURLIM, OP_TELEM, OP_TERM, OP_PING, OP_WATCHDOG,
 OP_PARAM, OP_DIAG, OP_BOOT, OP_CALIBRATE, OP_TORQUE, OP_OPENLOOP) = range(15)
OP_SCOPE, OP_SCOPE_READ = 0x10, 0x11


def ntc_celsius(raw):
    """diag frame NTC byte -> board temperature (10k B3425 NTC to 3.3 V over 4.7k, next to the FETs)"""
    r = 4700.0 * (255.5 / (min(max(raw, 1), 254) + 0.5) - 1.0)
    return 1.0 / (math.log(r / 10000.0) / 3425.0 + 1.0 / 298.15) - 273.15


class Esc:
    def __init__(self, motor, iface="can0"):
        self.m = motor
        self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        ids = [0x200, 0x280, 0x300, 0x380, 0x400, 0x480, 0x600]
        self.s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                          b"".join(struct.pack("=II", i + motor, 0x7FF) for i in ids))
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self.s.bind((iface,))
        self.nch = 0

    def cmd(self, op, payload=b""):
        data = bytes([op]) + bytes(payload)
        self.s.send(struct.pack(FMT, 0x100 + self.m, len(data), data.ljust(8, b"\0")))

    def raw(self, can_id, data=b""):
        self.s.send(struct.pack(FMT, can_id, len(data), bytes(data).ljust(8, b"\0")))

    def recv(self, timeout):
        self.s.settimeout(max(timeout, 0.0001))
        try:
            fr = self.s.recv(16)
        except socket.timeout:
            return None
        can_id, n, d = struct.unpack(FMT, fr)
        return (can_id & 0x7FF) - self.m, d[:n]

    def wait_for(self, base, timeout, pred=lambda d: True):
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            r = self.recv(left)
            if r and r[0] == base and pred(r[1]):
                return r[1]
        return None

    def param(self, name, value=None):
        idx = PARAMS.index(name) if name in PARAMS else int(name)
        for _ in range(3):
            self.cmd(OP_PARAM, struct.pack("<B", idx) + (b"" if value is None else struct.pack("<f", value)))
            d = self.wait_for(0x380, 0.3, lambda d: d[0] == idx)
            if d:
                return struct.unpack_from("<f", d, 1)[0]
        raise RuntimeError(f"no reply to param {name}")

    @staticmethod
    def decode(base, d):
        """telemetry / diag / status / hello frame -> text"""
        if base == 0x200 and len(d) == 8:
            vel, pos, iq, flags, fault = struct.unpack("<hHhBB", d)
            names = ["enabled", "ready", "WATCHDOG", "FAULT", "torque", "calibrating", "limit lowered"]
            fl = ",".join(n for i, n in enumerate(names) if flags >> i & 1)
            f = f" fault={FAULTS[fault] if fault < len(FAULTS) else fault}" if fault else ""
            return f"vel={vel / 100:8.2f} pos={pos / 4096:7.3f} iq={iq / 1000:7.3f} [{fl}]{f}"
        if base == 0x280 and len(d) == 8:
            iqsp, idm, uq, vbus, ntc = struct.unpack("<hhhBB", d)
            return f"  diag iq_ref={iqsp / 1000:.3f} id={idm / 1000:.3f} uq={uq / 100:.2f} vbus={vbus / 5:.1f} temp={ntc_celsius(ntc):.0f}C"
        if base == 0x480 and len(d) == 8:
            par, jump, isr, zerr, ud = struct.unpack("<HHBbh", d)
            angle = "--" if zerr == -128 else f"{zerr * 2:+d}deg"
            return (f"  stat parity_errors={par} jumps={jump} isr_max={isr / 4:.2f}us angle_err={angle} "
                    f"ud={ud / 100:.2f}")
        if base == 0x300 and len(d) == 8:
            uid0, fw, fl, mid, bl = struct.unpack("<IBBBB", d)
            return (f"hello: motor {mid} fw {fw} bl v{bl} uid0 0x{uid0:08x} current-sense "
                    f"{'ok' if fl & 1 else 'BAD'}, {'calibrated' if fl & 2 else 'NOT CALIBRATED'}, "
                    f"encoder {'ok' if fl & 4 else 'MISSING'}")
        if base == 0x400 and len(d) == 8:
            if d[0] == 0x40:
                return (f"cogging map: {d[1]} mA rms in {d[3]} harmonics, friction {d[2]} mA" +
                        (f", sweep voltage {d[4] * 0.02:.2f} V" if d[4] else ""))
            if not d[0] & 0x80:
                return f"calibration: {CAL_STAGES[d[0]] if d[0] < len(CAL_STAGES) else d[0]}" + (
                    f" (pass {d[1] + 1})" if d[0] >= 8 else "")
            err = d[0] & 0x7F
            if err:
                return f"calibration FAILED: {CAL_ERRORS[err] if err < len(CAL_ERRORS) else err}"
            sign, zero, lag, h1, h2, res = struct.unpack_from("<BHbBBB", d, 1)
            return (f"calibration ok: encoder direction {'-' if sign else '+'}, zero {zero * 360 / 65536:.2f} deg el, "
                    f"sweep lag {lag} deg el, error 1x {h1 * 0.02:.2f} 2x {h2 * 0.02:.2f} deg mech, "
                    f"fwd/rev residual {res * 0.005:.3f} deg mech")
        return None

    def calibrate(self, timeout=40.0):
        self.cmd(OP_CALIBRATE, b"CAL")
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            r = self.recv(left)
            if r and r[0] == 0x400:
                print(self.decode(*r))
                if r[1][0] & 0x80:
                    return (r[1][0] & 0x7F) == 0
        print("calibration: no result")
        return False

    def arm(self, chans, decim=1, wait=False):
        self.nch = len(chans)
        self.cmd(OP_SCOPE, struct.pack("<BH", self.nch | (0x80 if wait else 0), decim - 1) + bytes(chans))

    def fetch(self, timeout=30.0):
        """-> list of rows (one int16 tuple per sample)"""
        end = time.monotonic() + timeout
        total = None
        while time.monotonic() < end:
            self.cmd(OP_SCOPE_READ, struct.pack("<HH", 0, 0))
            d = self.wait_for(0x600, 0.3, lambda d: d[:2] == b"\xff\xff")
            if d and d[2] == 2:
                total = struct.unpack_from("<H", d, 6)[0]
                nch = d[3]
                break
            time.sleep(0.05)
        if total is None:
            raise RuntimeError("capture did not finish")
        words = [None] * total
        for _ in range(8):
            missing = [i for i in range(0, total, 3) if words[i] is None]
            if not missing:
                break
            runs, start, prev = [], missing[0], missing[0]
            for i in missing[1:]:
                if i != prev + 3:
                    runs.append((start, prev + 3))
                    start = i
                prev = i
            runs.append((start, prev + 3))
            for a, b in runs:
                b = min(b, total)
                self.cmd(OP_SCOPE_READ, struct.pack("<HH", a, b - a))
                last = time.monotonic()
                got, need = 0, (b - a + 2) // 3
                while got < need and time.monotonic() - last < 0.2:
                    r = self.recv(0.2)
                    if not r or r[0] != 0x600:
                        continue
                    idx = struct.unpack_from("<H", r[1])[0]
                    if idx == 0xFFFF:
                        continue
                    vals = struct.unpack_from("<3h", r[1], 2)
                    for k in range(3):
                        if idx + k < total:
                            words[idx + k] = vals[k]
                    got += 1
                    last = time.monotonic()
        if any(w is None for w in words):
            raise RuntimeError("capture readout incomplete")
        return [tuple(words[i:i + nch]) for i in range(0, total, nch)]


def parse_probes(text):
    return [PROBES.index(c) if c in PROBES else int(c) for c in text.split(",")]


def save(path, header, rows):
    with open(path, "w") as f:
        f.write("# " + header + "\n")
        for r in rows:
            f.write(" ".join(map(str, r)) + "\n")
    print(f"{path}: {len(rows)} samples")


def main():
    argv = sys.argv[1:]
    if not argv or argv[0] in ("-h", "--help"):
        sys.exit(__doc__)
    motor = 0
    if argv[:1] == ["-m"]:
        motor = int(argv[1])
        argv = argv[2:]
    e = Esc(motor)
    it = iter(argv)
    header = ""
    try:
        for a in it:
            if a == "p":
                arg = next(it)
                name, _, val = arg.partition("=")
                print(f"{name} = {e.param(name, float(val) if val else None):g}")
            elif a == "en":
                e.cmd(OP_ENABLE)
            elif a == "dis":
                e.cmd(OP_DISABLE)
            elif a == "v":
                e.cmd(OP_VEL, struct.pack("<f", float(next(it))))
            elif a == "iq":
                e.cmd(OP_TORQUE, struct.pack("<f", float(next(it))))
            elif a == "ol":
                volt, w = float(next(it)), float(next(it))
                e.cmd(OP_OPENLOOP, struct.pack("<hh", round(volt * 1000), round(w)))
            elif a == "cal":
                e.cmd(OP_DISABLE)
                time.sleep(0.3)
                if not e.calibrate():
                    sys.exit(1)
            elif a == "wd":
                e.cmd(OP_WATCHDOG, struct.pack("<H", int(next(it))))
            elif a == "sp":
                e.raw(0x080, struct.pack("<4h", *(round(float(next(it)) * 100) for _ in range(4))))
            elif a == "ff":
                e.raw(0x081, struct.pack("<4h", *(round(float(next(it)) * 1000) for _ in range(4))))
            elif a == "estop":
                e.raw(0x000)
            elif a == "clr":
                e.cmd(OP_CALIBRATE, b"CLR")
            elif a == "diag":
                e.cmd(OP_DIAG, struct.pack("<H", int(next(it))))
            elif a == "hello":
                e.cmd(OP_PING)
                d = e.wait_for(0x300, 0.5)
                print(e.decode(0x300, d) if d else "no answer")
            elif a == "wait":
                end = time.monotonic() + float(next(it))
                while (left := end - time.monotonic()) > 0:
                    r = e.recv(left)
                    text = r and e.decode(*r)
                    if text:
                        print(text)
            elif a == "cap":
                ch, decim, path = next(it).split(":")
                e.arm(parse_probes(ch), int(decim))
                save(path, f"probes {ch} decim {decim}", e.fetch())
            elif a == "arm":
                ch, decim = next(it).split(":")
                header = f"probes {ch} decim {decim}"
                e.arm(parse_probes(ch), int(decim), wait=True)
            elif a == "fetch":
                save(next(it), header, e.fetch())
            else:
                sys.exit(f"unknown action {a}")
    except BaseException:
        e.cmd(OP_DISABLE)
        raise


if __name__ == "__main__":
    main()
