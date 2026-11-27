#!/usr/bin/env python3
"""Interactive CAN console for the motor bus (see PROTOCOL.md). Stdlib only.

Events scroll above; one pinned status line per motor + prompt at the bottom.
Diag frames (voltage, board temperature, ...) are turned on while it runs.

Usage: cantui.py [-i can0]

Commands (id = 0-3 or "all"; "motor"/"m" prefix optional):
  <id> v <rad/s>     velocity target        <id> e / d      enable / disable
  <id> tq <amps>     torque mode target     <id> c <amps>   Iq limit
  <id> t <ms>        telemetry period       <id> wd <ms>    rx watchdog
  <id> term 0|1      onboard 120R           <id> ping       ask for hello
  <id> stop          target = 0             <id> cal        encoder calibration (wheel free!)
  <id> g <p> [val]   get/set parameter: vel_kp vel_ki accel_max ref_hz iq_limit obs_hz cur_hz
                     res ind flux t_adv dtc inertia_ff id_ref dtc_ith cog_gain flat drain
  <id> diag <ms>     diag frames period (Iq reference, Id, Uq, Vbus, temperature, encoder errors); 0 off
  <id> boot          reset into the CAN bootloader (back to the app after 60 s idle)
  <id> run           bootloader: boot the app now
  sp <v0 v1 v2 v3>   broadcast setpoints    stop | s        all targets = 0
  estop | x          broadcast disable      q | quit        exit
"""
import argparse
import select
import socket
import struct
import sys
import termios
import time
import tty

from esc import FAULTS, PARAMS, Esc, ntc_celsius

N_MOTORS = 4
ID_ESTOP, ID_SETPOINT, ID_CMD, ID_TLM, ID_HELLO = 0x000, 0x080, 0x100, 0x200, 0x300
ID_DIAG, ID_PARAM, ID_CAL, ID_STAT, ID_SCOPE = 0x280, 0x380, 0x400, 0x480, 0x600
ID_BL_CMD, ID_BL_RSP = 0x700, 0x780       # bootloader, see PROTOCOL.md
BL_STATUS = {0: "ok", 7: "no valid app"}
OPS = {"stop": 0x00, "v": 0x01, "e": 0x02, "d": 0x03, "c": 0x04,
       "t": 0x05, "term": 0x06, "ping": 0x07, "wd": 0x08, "diag": 0x0A, "tq": 0x0D}
ALIASES = {"vel": "v", "velocity": "v", "enable": "e", "en": "e",
           "disable": "d", "dis": "d", "cur": "c", "telem": "t",
           "watchdog": "wd", "s": "stop", "gain": "g", "p": "g", "torque": "tq", "iq": "tq"}
PROMPT = "> "
AUTO_DIAG_MS = 500   # diag period requested from motors the user has not set one for
TEMP_WARN_C = 80

ap = argparse.ArgumentParser()
ap.add_argument("-i", "--iface", default="can0")
args = ap.parse_args()

try:
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((args.iface,))
except OSError as e:
    sys.exit(f"cannot open {args.iface}: {e}\n"
             f"try: sudo ip link set {args.iface} up type can bitrate 500000")

telem = {}   # id -> (vel, pos, iq_mA, flags, fault, t_rx)
diag = {}    # id -> (iqsp_mA, id_mA, uq_10mV, vbus_0.2V, ntc, t_rx)
diag_user = set()  # motors whose diag period the user set
diag_asked = {}    # id -> time of our last diag request
stat = {}    # id -> (parity errors, rejected frames, isr max, angle error / 2 deg)
bl_seen = {}  # id -> t_rx of the last bootloader frame
buf = ""


def send(can_id, data=b""):
    try:
        sock.send(struct.pack("<IB3x8s", can_id, len(data), data.ljust(8, b"\0")))
        return True
    except OSError as e:
        scroll(f"!! send failed: {e}")
        return False


def motor_line(i):
    if time.monotonic() - bl_seen.get(i, -9) < 2.5:
        return f"m{i}   --- in bootloader ---"
    if i not in telem:
        return f"m{i}   --- no telemetry ---"
    vel, pos, iq, flags, fault, t_rx = telem[i]
    age = time.monotonic() - t_rx
    state = ("EN " if flags & 1 else "dis") + ("" if flags & 2 else "|NOT READY") \
        + ("|WD!" if flags & 4 else "") + ("|torque" if flags & 0x10 else "") \
        + ("|calibrating" if flags & 0x20 else "")
    if fault:
        state += f"|FAULT {FAULTS[fault] if fault < len(FAULTS) else fault}"
    line = (f"m{i}  vel {vel/100:+8.2f} rad/s  pos {pos/4096:7.3f} rev"
            f"  Iq {iq/1000:+6.3f}A  {state}")
    d = diag.get(i)
    if d and time.monotonic() - d[5] < 1.5:
        temp = ntc_celsius(d[4])
        line += (f"  ref{d[0]/1000:+.2f} Id{d[1]/1000:+.2f} Uq{d[2]/100:+.2f} {d[3]/5:.1f}V"
                 f" {temp:.0f}C{' HOT' if temp >= TEMP_WARN_C else ''}")
        st = stat.get(i)
        if st and st[3] != -128:
            line += f" zero{st[3] * 2:+d}deg"
        if st and (st[0] or st[1]):
            line += f" enc errors {st[0]}/{st[1]}"
    if age > 1.0:
        line += f"  STALE {age:.1f}s"
    return line


def auto_diag():
    """keep diag frames coming from every motor that sends telemetry"""
    now = time.monotonic()
    for i, t in telem.items():
        if (i in diag_user or now - t[5] > 1.0 or now - bl_seen.get(i, -9) < 2.5
                or now - diag.get(i, (0,) * 6)[5] < 2.0 or now - diag_asked.get(i, -9) < 2.0):
            continue
        diag_asked[i] = now
        send(ID_CMD + i, bytes([OPS["diag"]]) + struct.pack("<H", AUTO_DIAG_MS))


def write_block():
    for i in range(N_MOTORS):
        sys.stdout.write("\x1b[K" + motor_line(i) + "\n")
    sys.stdout.write("\x1b[K" + PROMPT + buf)
    sys.stdout.flush()


def redraw():
    sys.stdout.write(f"\r\x1b[{N_MOTORS}A")
    write_block()


def scroll(text):
    sys.stdout.write(f"\r\x1b[{N_MOTORS}A\x1b[J")
    for line in text.split("\n"):
        sys.stdout.write(line + "\n")
    write_block()


def parse_ids(tok):
    if tok == "all":
        return list(range(N_MOTORS))
    if tok.isdigit() and int(tok) < N_MOTORS:
        return [int(tok)]
    return None


def run_command(line):
    toks = line.lower().split()
    if not toks:
        return
    if toks[0] in ("m", "motor"):
        toks = toks[1:]
    toks = [ALIASES.get(t, t) for t in toks]

    if toks[0] in ("q", "quit", "exit"):
        raise EOFError
    if toks[0] in ("h", "help", "?"):
        scroll(__doc__.split("Commands", 1)[1])
        return
    if toks[0] in ("estop", "x"):
        if send(ID_ESTOP):
            scroll(">> ESTOP (all disabled)")
        return
    if toks[0] == "stop" and len(toks) == 1:
        if send(ID_SETPOINT, struct.pack("<4h", 0, 0, 0, 0)):
            scroll(">> all targets = 0")
        return
    if toks[0] == "sp":
        try:
            vals = [int(float(v) * 100) for v in toks[1:1 + N_MOTORS]]
            data = struct.pack(f"<{len(vals)}h", *vals)
        except (ValueError, struct.error):
            scroll("?? sp needs up to 4 numbers (rad/s)")
            return
        if send(ID_SETPOINT, data):
            scroll(f">> setpoints {' '.join(f'{v/100:g}' for v in vals)} rad/s")
        return

    ids = parse_ids(toks[0])
    if ids is None or len(toks) < 2 or toks[1] not in (*OPS, "g", "boot", "run", "cal"):
        scroll(f"?? {line.strip()}   (h for help)")
        return
    if toks[1] == "g":
        p = None
        if len(toks) > 2:
            p = PARAMS.index(toks[2]) if toks[2] in PARAMS else int(toks[2]) if toks[2].isdigit() else None
        if p is None or p >= len(PARAMS):
            scroll("?? g needs a parameter: " + " ".join(PARAMS))
            return
        data = bytes([0x09, p])
        try:
            if len(toks) > 3:
                data += struct.pack("<f", float(toks[3]))
        except ValueError:
            scroll(f"?? bad parameter value '{toks[3]}'")
            return
        for i in ids:
            send(ID_CMD + i, data)  # value comes back as a 0x380 reply
        return
    if toks[1] in ("boot", "run", "cal"):
        for i in ids:
            if toks[1] == "boot":
                send(ID_CMD + i, b"\x0bBOOT")
            elif toks[1] == "cal":
                send(ID_CMD + i, b"\x03")
                send(ID_CMD + i, b"\x0cCAL")
            else:
                send(ID_BL_CMD + i, b"\x05")
        scroll(f">> {'all' if len(ids) == N_MOTORS else f'm{ids[0]}'} {toks[1]}")
        return
    op = OPS[toks[1]]
    arg = toks[2] if len(toks) > 2 else None
    try:
        if op in (0x01, 0x04, 0x0D):                 # f32 args
            data = bytes([op]) + struct.pack("<f", float(arg))
        elif op in (0x05, 0x08, 0x0A):               # u16 args
            data = bytes([op]) + struct.pack("<H", int(arg))
        elif op == 0x06:
            data = bytes([op, 1 if arg in ("1", "on") else 0])
        else:
            data = bytes([op])
    except (TypeError, ValueError):
        scroll(f"?? bad argument for '{toks[1]}'")
        return
    if op == OPS["diag"]:
        diag_user.update(ids)
    if all(send(ID_CMD + i, data) for i in ids):
        who = "all" if len(ids) == N_MOTORS else f"m{ids[0]}"
        scroll(f">> {who} {toks[1]}" + (f" {arg}" if arg else ""))


def handle_frame(raw):
    can_id, dlc, data = struct.unpack("<IB3x8s", raw)
    can_id &= socket.CAN_EFF_MASK
    data = data[:dlc]
    if ID_TLM <= can_id < ID_TLM + N_MOTORS and dlc >= 8:
        vel, pos, iq, flags, fault = struct.unpack("<hHhBB", data)
        telem[can_id - ID_TLM] = (vel, pos, iq, flags, fault, time.monotonic())
    elif ID_DIAG <= can_id < ID_DIAG + N_MOTORS and dlc >= 8:
        diag[can_id - ID_DIAG] = (*struct.unpack("<hhhBB", data), time.monotonic())
    elif ID_STAT <= can_id < ID_STAT + N_MOTORS and dlc >= 8:
        stat[can_id - ID_STAT] = struct.unpack_from("<HHBb", data)
    elif ID_PARAM <= can_id < ID_PARAM + N_MOTORS and dlc >= 5:
        p, val = struct.unpack("<Bf", data[:5])
        scroll(f"** m{can_id - ID_PARAM} {PARAMS[p] if p < len(PARAMS) else p} = {val:g}")
    elif ID_HELLO <= can_id < ID_HELLO + N_MOTORS and dlc >= 8:
        bl_seen.pop(data[6], None)
        scroll("** " + Esc.decode(0x300, data))
    elif ID_CAL <= can_id < ID_CAL + N_MOTORS and dlc >= 8:
        scroll(f"** m{can_id - ID_CAL} " + Esc.decode(0x400, data))
    elif ID_BL_RSP <= can_id < ID_BL_RSP + N_MOTORS and dlc >= 2:
        mid = can_id - ID_BL_RSP
        first = time.monotonic() - bl_seen.get(mid, -9) > 2.5
        bl_seen[mid] = time.monotonic()
        if data[0] == 0x01 and dlc >= 8:
            if first:  # announces repeat every 1 s: report entry only
                scroll(f"** m{mid} bootloader v{data[1]}: app {'valid' if data[3] & 1 else 'MISSING'}"
                       f"{', staying' if data[3] & 2 else ''}")
        elif data[0] == 0x05:
            scroll(f"** m{mid} bootloader run: {BL_STATUS.get(data[1], data[1])}")
    elif ID_SCOPE <= can_id < ID_SCOPE + N_MOTORS:
        pass  # capture readout (esc.py)
    elif can_id < ID_TLM or ID_BL_CMD <= can_id < ID_BL_RSP:
        pass  # our own loopbacked commands (other local senders)
    else:
        scroll(f"** 0x{can_id:03X} [{dlc}] {data.hex(' ')}")


stdin_fd = sys.stdin.fileno()
saved = termios.tcgetattr(stdin_fd)
tty.setcbreak(stdin_fd)
sys.stdout.write("\n" * (N_MOTORS + 1))
try:
    redraw()
    last_tick = time.monotonic()
    while True:
        readable, _, _ = select.select([sock, stdin_fd], [], [], 0.25)

        if sock in readable:
            handle_frame(sock.recv(16))
        if time.monotonic() - last_tick > 0.25:
            last_tick = time.monotonic()
            auto_diag()
            redraw()

        if stdin_fd in readable:
            ch = sys.stdin.buffer.read1(1)
            if not ch or ch == b"\x04":
                break
            elif ch in (b"\r", b"\n"):
                line, buf = buf, ""
                run_command(line)
                redraw()
            elif ch in (b"\x7f", b"\x08"):
                buf = buf[:-1]
                redraw()
            else:
                c = ch.decode(errors="ignore")
                if c.isprintable():
                    buf += c
                    redraw()
except (KeyboardInterrupt, EOFError):
    pass
finally:
    for i in diag_asked.keys() - diag_user:
        send(ID_CMD + i, bytes([OPS["diag"], 0, 0]))
    termios.tcsetattr(stdin_fd, termios.TCSADRAIN, saved)
    sock.close()
    print()
