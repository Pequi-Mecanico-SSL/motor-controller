#!/bin/sh
# Battery voltage and ESC state of a robot, read without disturbing a running stack:
#   robotstat.sh user@host
# Listens to the telemetry already on the bus and asks each ESC for a few diag
# frames (two command frames per ESC, ignored by can_bridge). Sends no ping:
# can_bridge reconfigures a motor that answers one.
exec ssh -o ConnectTimeout=8 "${1:?usage: robotstat.sh user@host}" python3 - <<'EOF'
import math, re, socket, struct, subprocess, time

FMT = "=IB3x8s"
FAULTS = ["", "encoder", "overcurrent", "undervoltage", "overvoltage", "not calibrated",
          "current sense", "angle"]
s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
             b"".join(struct.pack("=II", base, 0x7F8) for base in (0x200, 0x280, 0x480)))
s.bind(("can0",))
tlm, diag, stat = {}, {}, {}


def listen(seconds):
    end = time.monotonic() + seconds
    while (left := end - time.monotonic()) > 0:
        s.settimeout(left)
        try:
            can_id, n, d = struct.unpack(FMT, s.recv(16))
        except socket.timeout:
            return
        base, m = can_id & 0x7F8, can_id & 7
        if n == 8:
            {0x200: tlm, 0x280: diag, 0x480: stat}[base].setdefault(m, []).append(d)


def diag_period(m, ms):
    s.send(struct.pack(FMT, 0x100 + m, 3, struct.pack("<BH", 0x0A, ms).ljust(8, b"\0")))


def celsius(raw):
    r = 4700.0 * (255.5 / (min(max(raw, 1), 254) + 0.5) - 1.0)
    return 1.0 / (math.log(r / 10000.0) / 3425.0 + 1.0 / 298.15) - 273.15


listen(0.25)
motors = sorted(tlm)
try:
    for m in motors:
        diag_period(m, 200)
    listen(0.7)
finally:
    for m in motors:
        diag_period(m, 0)

volts = [sum(d[6] for d in diag[m]) / len(diag[m]) / 5 for m in motors if m in diag]
if volts:
    print(f"battery {sum(volts) / len(volts):.1f} V")
else:
    print("battery: no ESC answered" if motors else "no ESC telemetry on can0")
if motors:
    print("motor  state              rad/s    Iq A   bus V  board  encoder errors")
for m in motors:
    frames = [struct.unpack("<hHhBB", d) for d in tlm[m]]
    vel = sum(f[0] for f in frames) / len(frames) / 100
    iq = sum(f[2] for f in frames) / len(frames) / 1000
    flags, fault = frames[-1][3], frames[-1][4]
    state = "enabled" if flags & 1 else "off"
    if not flags & 2:
        state += ",NOT READY"
    if flags & 4:
        state += ",watchdog"
    if flags & 8:
        state = "FAULT " + (FAULTS[fault] if fault < len(FAULTS) else str(fault))
    line = f"{m:<6} {state:<17} {vel:+7.2f}  {iq:+6.2f}"
    if m in diag:
        line += f"   {diag[m][-1][6] / 5:4.1f}   {celsius(diag[m][-1][7]):3.0f} C"
    if m in stat:
        parity, jumps = struct.unpack_from("<HH", stat[m][-1])
        line += f"  {parity} parity, {jumps} jumps"
    print(line)

link = subprocess.run(["ip", "-s", "-d", "link", "show", "can0"], capture_output=True, text=True).stdout
state = re.search(r"can state (\S+)", link)
counts = re.search(r"bus-off\s*\n\s*(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)", link)
if state and counts:
    c = counts.groups()
    print(f"can0   {state.group(1)}, bus errors {c[1]}, error-passive {c[4]}, bus-off {c[5]}, restarts {c[0]}")
EOF
