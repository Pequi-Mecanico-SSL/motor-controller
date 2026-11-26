#!/usr/bin/env python3
"""Flash ESC application firmware over CAN through the bootloader (PROTOCOL.md, "Bootloader").

  canflash.py -m 3 flash firmware/build/firmware.ino.hex
  canflash.py -m 3 info          # enter the bootloader and print its info
  canflash.py -m 3 run           # leave the bootloader, boot the app
  canflash.py -m 3 --wait flash app.hex   # recovery: power-cycle the ESC to catch it
  canflash.py scan                # every board on the bus: full UID, id, termination, firmware
  canflash.py set-id 002D0065-50470007-... 0 --term   # assign id/termination by UID
  canflash.py cfgbin 0 --term -o cfg.bin   # config page image for an SWD install

Stdlib only (AF_CAN raw socket). Takes Intel HEX (absolute addresses: a build
for the wrong flash offset is refused); `make firmware` builds it.
"""
import argparse
import errno
import socket
import struct
import sys
import time
import zlib

APP_BASE = 0x08002000
CFG_ADDR = 0x0801F800
CAL_ADDR = 0x0801F000  # encoder calibration page, written by the app
APP_SIZE = CAL_ADDR - APP_BASE
UNASSIGNED = 63
RAM_START, RAM_END = 0x20000000, 0x20008000
BLOCK = 256

ID_CMD, ID_HELLO, ID_CMD_BL, ID_DATA_BL, ID_RSP_BL = 0x100, 0x300, 0x700, 0x740, 0x780
ID_BCAST = 0x7C0
OP_BOOT = 0x0B
OP_PING, OP_ERASE, OP_COMMIT, OP_CRC, OP_RUN, OP_DISCOVER, OP_SETCFG = 1, 2, 3, 4, 5, 6, 7
STATUS = {0: "ok", 1: "bad opcode", 2: "bad range/alignment", 3: "crc mismatch",
          4: "frames lost", 5: "flash not erased", 6: "flash error", 7: "no valid app"}

FMT = "=IB3x8s"


class BlError(Exception):
    pass


class Bus:
    def __init__(self, iface, motor=None):
        """motor None: listen to the reply/hello IDs of every id 0-63"""
        self.m = motor
        self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        if motor is None:
            flt = struct.pack("=II", ID_RSP_BL, 0x7C0) + struct.pack("=II", ID_HELLO, 0x7C0)
        else:
            flt = struct.pack("=II", ID_RSP_BL + motor, 0x7FF) + struct.pack("=II", ID_HELLO + motor, 0x7FF)
        self.s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, flt)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.s.bind((iface,))

    def send(self, can_id, data, drop=False):
        """drop: give up silently on a full tx queue (nobody acking yet)"""
        frame = struct.pack(FMT, can_id, len(data), bytes(data).ljust(8, b"\0"))
        for _ in range(2000):
            try:
                self.s.send(frame)
                return
            except OSError as e:
                if e.errno != errno.ENOBUFS:
                    raise
                if drop:
                    return
                time.sleep(0.001)
        raise BlError("tx queue stuck (ENOBUFS) — is anything acking on the bus?")

    def recv(self, timeout):
        """-> (id, data) or None"""
        self.s.settimeout(max(timeout, 0.0001))
        try:
            fr = self.s.recv(16)
        except socket.timeout:
            return None
        can_id, n, data = struct.unpack(FMT, fr)
        return can_id & socket.CAN_SFF_MASK, data[:n]

    def drain(self):
        while self.recv(0.0001):
            pass

    def cmd(self, payload, match, timeout, drop=False):
        """send a bootloader command; wait for a response satisfying match(data)"""
        self.send(ID_CMD_BL + self.m, payload, drop)
        end = time.monotonic() + timeout
        while (left := end - time.monotonic()) > 0:
            r = self.recv(left)
            if r and r[0] == ID_RSP_BL + self.m and match(r[1]):
                return r[1]
        return None


def parse_info(d):
    return {"bl_version": d[1], "motor_id": d[2], "app_valid": bool(d[3] & 1),
            "stay": bool(d[3] & 2), "config": bool(d[3] & 4), "term": bool(d[3] & 8),
            "uid0": struct.unpack_from("<I", d, 4)[0]}


def is_info(d):
    return len(d) == 8 and d[0] == OP_PING


def enter(bus, wait):
    """get the ESC into (staying) bootloader mode; returns its info dict"""
    bus.drain()
    d = bus.cmd([OP_PING], is_info, 0.1, drop=True)
    if d is None:
        bus.send(ID_CMD + bus.m, [OP_BOOT] + list(b"BOOT"), drop=True)
        deadline = None if wait else time.monotonic() + 3.0
        if wait:
            print("waiting for the bootloader — power-cycle / reset the ESC now (Ctrl-C to abort)")
        while d is None and (deadline is None or time.monotonic() < deadline):
            d = bus.cmd([OP_PING], is_info, 0.01, drop=True)
    if d is None:
        raise BlError(f"no bootloader answer from motor {bus.m} (no bootloader? try --wait + power cycle)")
    info = parse_info(d)
    if info["motor_id"] != bus.m:
        raise BlError(f"answer from motor id {info['motor_id']}, expected {bus.m}")
    return info


def check(d, what):
    if d is None:
        raise BlError(f"{what}: timeout")
    if d[1] != 0:
        raise BlError(f"{what}: {STATUS.get(d[1], d[1])}")
    return d


def erase(bus, size):
    d = check(bus.cmd(struct.pack("<BI", OP_ERASE, size), lambda d: d[0] == OP_ERASE, 10.0), "erase")
    return d[2]


def crc(bus, off, n):
    req = bytes([OP_CRC]) + off.to_bytes(3, "little") + n.to_bytes(3, "little")
    d = check(bus.cmd(req, lambda d: d[0] == OP_CRC, 2.0), "crc")
    return struct.unpack_from("<I", d, 2)[0]


def write_block(bus, off, data, retries=5):
    commit = bytes([OP_COMMIT]) + off.to_bytes(3, "little") + struct.pack("<I", zlib.crc32(data))
    for attempt in range(retries):
        for i in range(0, len(data), 8):
            bus.send(ID_DATA_BL + bus.m, data[i:i + 8])
        d = bus.cmd(commit, lambda d: d[0] == OP_COMMIT and len(d) == 7 and
                    int.from_bytes(d[4:7], "little") == off, 1.0)
        if d is not None and d[1] == 0:
            return attempt
        why = "timeout" if d is None else STATUS.get(d[1], d[1])
        if d is not None and d[1] in (2, 5, 6):
            raise BlError(f"block 0x{off:05x}: {why}")
        print(f"\n  block 0x{off:05x}: {why}, retrying", file=sys.stderr)
        bus.cmd([OP_PING], is_info, 0.2)  # resets the bootloader's block buffer
    raise BlError(f"block 0x{off:05x}: giving up after {retries} attempts")


def run(bus, timeout=5.0):
    """boot the app; returns its hello payload (or None if it never said hello)"""
    check(bus.cmd([OP_RUN], lambda d: d[0] == OP_RUN, 1.0), "run")
    end = time.monotonic() + timeout
    while (left := end - time.monotonic()) > 0:
        r = bus.recv(left)
        if r and r[0] == ID_HELLO + bus.m and len(r[1]) == 8:
            return r[1]
    return None


def read_hex(path):
    """Intel HEX -> {address: byte}"""
    mem, base = {}, 0
    for n, line in enumerate(open(path), 1):
        line = line.strip()
        if not line:
            continue
        rec = bytes.fromhex(line[1:]) if line[0] == ":" else b""
        if len(rec) < 5 or len(rec) != rec[0] + 5 or sum(rec) & 0xFF:
            raise BlError(f"{path}:{n}: bad hex record")
        addr, kind, data = int.from_bytes(rec[1:3], "big"), rec[3], rec[4:-1]
        if kind == 0:
            for i, b in enumerate(data):
                mem[base + addr + i] = b
        elif kind == 1:
            return mem
        elif kind == 2:
            base = int.from_bytes(data, "big") << 4
        elif kind == 4:
            base = int.from_bytes(data, "big") << 16
    raise BlError(f"{path}: no end-of-file record")


def load_image(path):
    if not path.endswith(".hex"):
        raise BlError(f"{path}: need the .hex (it carries load addresses; .bin does not)")
    mem = read_hex(path)
    lo, hi = min(mem), max(mem) + 1
    if lo != APP_BASE or hi > APP_BASE + APP_SIZE:
        raise BlError(f"{path}: spans 0x{lo:08x}-0x{hi:08x}, app region is 0x{APP_BASE:08x}-"
                      f"0x{APP_BASE + APP_SIZE:08x} — build it with `make firmware`")
    img = bytearray(b"\xff" * (hi - lo))
    for a, b in mem.items():
        img[a - lo] = b
    sp, pc = struct.unpack_from("<II", img)
    if len(img) < 8 or not (RAM_START < sp <= RAM_END and pc & 1 and APP_BASE <= pc < hi):
        raise BlError(f"{path}: bad vector table (sp 0x{sp:08x}, reset 0x{pc:08x})")
    return bytes(img) + b"\xff" * (-len(img) % 8)


def print_hello(h):
    if h is None:
        print("app did not send hello within 5 s")
    else:
        uid0, fw, flags, mid, bl = struct.unpack("<IBBBB", h)
        print(f"app up: motor {mid} fw {fw} bootloader v{bl} init_flags 0x{flags:02x} uid0 0x{uid0:08x}")
        if fw >= 8 and not flags & 2:
            print("encoder not calibrated: run  esc.py -m <id> cal  with the wheel free")


def uid_str(u):
    return "-".join(f"{w:08X}" for w in struct.unpack("<3I", u))


def parse_uid(text):
    """'W0-W1-W2' (as printed by scan) -> 12 UID bytes; 8 hex digits -> None (a hash)"""
    words = text.replace("0x", "").split("-")
    if len(words) != 3:
        return None
    return struct.pack("<3I", *(int(w, 16) for w in words))


def scan(bus, rounds=3, quiet=False):
    """DISCOVER on the broadcast ID; replies arrive in UID-derived time slots.
    Several rounds with different nonces, merged by UID, beat slot collisions.
    -> {uid bytes: dict}"""
    found = {}
    for rnd in range(rounds):
        bus.drain()
        bus.send(ID_BCAST, [OP_DISCOVER, (int(time.monotonic() * 1000) + rnd) & 0xFF])
        parts = {}  # reply can id -> collected parts
        end = time.monotonic() + 0.35
        while (left := end - time.monotonic()) > 0:
            r = bus.recv(left)
            if not r or not (ID_RSP_BL <= r[0] < ID_BCAST) or len(r[1]) != 8 or r[1][0] != OP_DISCOVER:
                continue
            p = parts.setdefault(r[0], {})
            p[r[1][1]] = r[1][2:]
            if r[1][1] == 2 and 0 in p and 1 in p:
                uid = p[0] + p[1]
                d = p[2]
                found[uid] = {"uid": uid, "hash": zlib.crc32(uid), "motor_id": d[0],
                              "app": bool(d[1] & 0x80), "app_valid": bool(d[1] & 1),
                              "config": bool(d[1] & 4), "term": bool(d[1] & 8),
                              "cal": bool(d[1] & 0x10), "bl_version": d[2], "fw": d[3]}
                parts.pop(r[0])
    return found


def print_scan(found):
    if not found:
        print("no boards answered (bootloader v1 / fw < 6 boards don't support scan)")
        return
    print(f"{'UID':<26} {'hash':<8}  id  term  cal  config   running")
    ids = {}
    for b in sorted(found.values(), key=lambda b: (b["motor_id"], b["uid"])):
        ids.setdefault(b["motor_id"], []).append(b)
        mid = "--" if b["motor_id"] == UNASSIGNED else b["motor_id"]
        run = f"app fw {b['fw']} (bl v{b['bl_version']})" if b["app"] else \
            f"bootloader v{b['bl_version']}" + ("" if b["app_valid"] else ", no app")
        cal = ("yes" if b["cal"] else "NO") if b["app"] else "?"  # encoder calibrated; only the app reports it
        print(f"{uid_str(b['uid']):<26} {b['hash']:08x}  {mid:>2}  {'on' if b['term'] else 'off':<4}  "
              f"{cal:<3}  {'ok' if b['config'] else 'NONE':<7}  {run}")
    for mid, bs in ids.items():
        if len(bs) > 1 and mid != UNASSIGNED:
            print(f"WARNING: {len(bs)} boards share motor id {mid}")
    terms = sum(b["term"] for b in found.values())
    if terms != 1:
        print(f"note: {terms} boards have termination on (want exactly 1, the HAT is the other end)")


def set_id(iface, target, new_id, term, timeout=5.0):
    uid = parse_uid(target)
    h = zlib.crc32(uid) if uid else int(target, 16)
    if not 0 <= new_id <= UNASSIGNED:
        raise BlError(f"id must be 0-{UNASSIGNED - 1} ({UNASSIGNED} = unassign)")
    bus = Bus(iface, new_id)
    req = struct.pack("<BIBB", OP_SETCFG, h, new_id, 1 if term else 0)
    # a running app reboots into the bootloader on the first frame; keep sending until it acks
    end = time.monotonic() + timeout
    d = None
    while d is None and time.monotonic() < end:
        bus.send(ID_BCAST, req, drop=True)
        r = bus.recv(0.05)
        if r and r[0] == ID_RSP_BL + new_id and len(r[1]) >= 4 and r[1][0] == OP_SETCFG:
            d = r[1]
    if d is None:
        raise BlError(f"no board with uid hash {h:08x} answered (needs bootloader v2)")
    check(d, "set-id")
    print(f"board {h:08x}: id {'unassigned' if new_id == UNASSIGNED else new_id}, "
          f"termination {'on' if term else 'off'}")
    end = time.monotonic() + 8.0
    while (left := end - time.monotonic()) > 0:
        r = bus.recv(left)
        if r and r[0] == ID_HELLO + new_id and len(r[1]) == 8:
            print_hello(r[1])
            return
    print("no app hello within 8 s (no valid app?)")


def cfg_bin(new_id, term):
    w = [0x47464345, 1 | (new_id << 8) | ((1 if term else 0) << 16), 0xFFFFFFFF]
    raw = struct.pack("<3I", *w)
    return raw + struct.pack("<I", zlib.crc32(raw))


def flash(bus, path, wait, force=False):
    img = load_image(path)
    t0 = time.monotonic()
    info = enter(bus, wait)
    print(f"bootloader v{info['bl_version']} motor {info['motor_id']} uid0 0x{info['uid0']:08x}")
    if info["bl_version"] < 2 and not force:
        raise BlError("bootloader v1: fw >= 6 reads its id from the v2 config page and would come "
                      "up unassigned — upgrade the bootloader over SWD (make install-esc), or --force")
    n = erase(bus, len(img))
    print(f"erased {n} pages ({time.monotonic() - t0:.1f} s)")
    # vector block last: until it is written the bootloader treats the app as absent
    offs = [o for o in range(BLOCK, len(img), BLOCK) if img[o:o + BLOCK].strip(b"\xff")]
    retries = 0
    for k, off in enumerate(offs + [0]):
        retries += write_block(bus, off, img[off:off + BLOCK])
        if off == 0:
            want = zlib.crc32(img[BLOCK:])
            if crc(bus, BLOCK, len(img) - BLOCK) != want:
                raise BlError("image crc mismatch before writing the vector block")
        print(f"\r  {min(k + 1, len(offs) + 1)}/{len(offs) + 1} blocks", end="", flush=True)
    print()
    got, want = crc(bus, 0, len(img)), zlib.crc32(img)
    if got != want:
        raise BlError(f"final crc 0x{got:08x} != 0x{want:08x}")
    dt = time.monotonic() - t0
    print(f"verified crc 0x{want:08x}, {len(img)} bytes in {dt:.1f} s "
          f"({len(img) / dt / 1024:.1f} KiB/s, {retries} block retries)")
    print_hello(run(bus))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("-m", "--motor", type=int, help="motor id (flash/info/run)")
    ap.add_argument("--wait", action="store_true",
                    help="keep pinging until the ESC (re)boots — catches the 200 ms boot window")
    ap.add_argument("--force", action="store_true", help="flash onto a v1 bootloader anyway")
    ap.add_argument("--term", action="store_true", help="set-id/cfgbin: onboard 120R on")
    ap.add_argument("-o", "--output", help="cfgbin output file")
    ap.add_argument("action", choices=["flash", "info", "run", "scan", "set-id", "cfgbin"])
    ap.add_argument("args", nargs="*", help="flash: image | set-id: UID-or-hash id | cfgbin: id")
    a = ap.parse_args()
    try:
        if a.action == "scan":
            print_scan(scan(Bus(a.iface)))
            return
        if a.action == "set-id":
            if len(a.args) != 2:
                ap.error("set-id needs UID (or hash) and id")
            set_id(a.iface, a.args[0], int(a.args[1]), a.term)
            return
        if a.action == "cfgbin":
            if len(a.args) != 1 or not a.output or not 0 <= int(a.args[0]) < UNASSIGNED:
                ap.error(f"cfgbin needs an id 0-{UNASSIGNED - 1} and -o file")
            open(a.output, "wb").write(cfg_bin(int(a.args[0]), a.term))
            return
        if a.motor is None:
            ap.error(f"{a.action} needs -m <motor id>")
        bus = Bus(a.iface, a.motor)
        if a.action == "flash":
            if len(a.args) != 1:
                ap.error("flash needs an image")
            flash(bus, a.args[0], a.wait, a.force)
        elif a.action == "info":
            print(enter(bus, a.wait))
        else:
            print_hello(run(bus))
    except BlError as e:
        sys.exit(f"error: {e}")
    except KeyboardInterrupt:
        sys.exit("aborted")


if __name__ == "__main__":
    main()
