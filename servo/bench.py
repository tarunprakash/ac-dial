#!/usr/bin/env python3
"""Bench tool for the AC-dial servos (Waveshare ST3215 / Feetech STS3215, 12 V).

Talks straight to the servo bus from the Mac through the driver board's
"Serial bus servo Type-C" port (UART control switch set to the USB side).
No ESP32 firmware is involved yet; this is for first power-up, setting IDs,
and watching what the servo reports.

Plan for IDs: 1 = mode dial (right, stiffer), 2 = temperature dial (left).
Both servos ship as ID 1, so set the ID with only ONE servo plugged in.

Usage (from the project folder):
    .venv/bin/python servo/bench.py ports              list serial ports
    .venv/bin/python servo/bench.py scan               find servos on the bus
    .venv/bin/python servo/bench.py info 1             read everything from servo 1
    .venv/bin/python servo/bench.py setid 1 2          change servo 1 into servo 2
    .venv/bin/python servo/bench.py watch 1            torque off; live angle/load while you turn it by hand
    .venv/bin/python servo/bench.py move 1 +30         turn 30 degrees from where it is, then let go
    .venv/bin/python servo/bench.py goto 1 180         go to 180 degrees absolute, then let go
    .venv/bin/python servo/bench.py off                torque off on every servo found

Safety: every move first sets a torque cap (default 30%, --torque to change) and
a slow speed, and the servo is released (torque off) when the move ends, unless
--hold is given. The cap matters once printed gears meet a dial.
"""
import argparse
import glob
import sys
import time

import serial

# --- STS3215 control table (little-endian 16-bit values) ---------------------
ADDR_ID = 5
ADDR_BAUD = 6
ADDR_MIN_ANGLE = 9
ADDR_MAX_ANGLE = 11
ADDR_MAX_TORQUE = 16        # EEPROM, 0-1000 (0.1 %)
ADDR_OFFSET = 31
ADDR_MODE = 33              # 0 position, 1 wheel, 2 PWM, 3 step
ADDR_TORQUE_ENABLE = 40     # 0 off, 1 on
ADDR_ACCEL = 41
ADDR_GOAL_POS = 42          # pos(2) time(2) speed(2)
ADDR_TORQUE_LIMIT = 48      # RAM, 0-1000 (0.1 %)
ADDR_LOCK = 55              # EEPROM write lock, 0 = unlocked
ADDR_PRESENT_POS = 56       # pos(2) speed(2) load(2) volt(1) temp(1)
ADDR_MOVING = 66
ADDR_CURRENT = 69

INST_PING, INST_READ, INST_WRITE = 0x01, 0x02, 0x03
BROADCAST = 0xFE
STEPS = 4096
DEG_PER_STEP = 360.0 / STEPS


def deg(pos):
    return pos * DEG_PER_STEP


def signed(v, sign_bit):
    return -(v & ~(1 << sign_bit)) if v & (1 << sign_bit) else v


class Bus:
    def __init__(self, port, baud=1_000_000):
        self.ser = serial.Serial(port, baud, timeout=0.02)

    def _send(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        pkt = b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        self.ser.flush()
        return pkt

    def _reply(self, sid, sent, timeout=0.03):
        """Return (error, params) of the status packet from servo sid, or None."""
        buf = b""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            buf += self.ser.read(64)
            if buf.startswith(sent):          # some adapters echo what we send
                buf = buf[len(sent):]
            i = buf.find(b"\xff\xff")
            while i >= 0 and len(buf) >= i + 6:
                rid, ln = buf[i + 2], buf[i + 3]
                if len(buf) < i + 4 + ln:
                    break
                body = buf[i + 2:i + 4 + ln - 1]
                chk = buf[i + 3 + ln]
                if (~sum(body)) & 0xFF == chk and rid == sid:
                    return buf[i + 4], buf[i + 5:i + 3 + ln]
                i = buf.find(b"\xff\xff", i + 1)
        return None

    def ping(self, sid, timeout=0.01):
        return self._reply(sid, self._send(sid, INST_PING), timeout) is not None

    def read(self, sid, addr, n):
        r = self._reply(sid, self._send(sid, INST_READ, [addr, n]))
        if r is None:
            raise IOError(f"servo {sid}: no reply reading address {addr}")
        err, data = r
        if err:
            print(f"  (servo {sid} status flags 0x{err:02x}: {decode_err(err)})")
        return data

    def read16(self, sid, addr):
        d = self.read(sid, addr, 2)
        return d[0] | d[1] << 8

    def write(self, sid, addr, data):
        sent = self._send(sid, INST_WRITE, [addr] + list(data))
        if sid != BROADCAST and self._reply(sid, sent) is None:
            raise IOError(f"servo {sid}: no reply writing address {addr}")

    def write16(self, sid, addr, v):
        self.write(sid, addr, [v & 0xFF, v >> 8])


def decode_err(e):
    names = {1: "voltage", 2: "angle sensor", 4: "overheat", 8: "overcurrent", 32: "overload"}
    return ", ".join(n for b, n in names.items() if e & b) or "unknown"


# --- helpers ------------------------------------------------------------------
def find_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.wchusbserial*")
                   + glob.glob("/dev/cu.usbserial*"))
    if not ports:
        sys.exit("No USB serial port found. Is the board's servo Type-C port plugged into the Mac?")
    if len(ports) > 1:
        print(f"Several ports found {ports}; using {ports[0]} (pass --port to choose)")
    return ports[0]


def scan(bus, ids=range(0, 254)):
    found = [i for i in ids if bus.ping(i)]
    return found


def status(bus, sid):
    d = bus.read(sid, ADDR_PRESENT_POS, 8)
    pos = d[0] | d[1] << 8
    speed = signed(d[2] | d[3] << 8, 15)
    load = signed(d[4] | d[5] << 8, 10)
    return dict(pos=pos, speed=speed, load=load / 10.0, volt=d[6] / 10.0, temp=d[7])


def release(bus, sid):
    bus.write(sid, ADDR_TORQUE_ENABLE, [0])


def move_to(bus, sid, target, torque, speed, hold):
    target = max(0, min(STEPS - 1, int(round(target))))
    bus.write16(sid, ADDR_TORQUE_LIMIT, torque)        # cap first, always
    bus.write(sid, ADDR_ACCEL, [20])
    bus.write(sid, ADDR_TORQUE_ENABLE, [1])
    bus.write(sid, ADDR_GOAL_POS, [target & 0xFF, target >> 8, 0, 0, speed & 0xFF, speed >> 8])
    t0 = time.monotonic()
    peak = 0.0
    still_since = None
    try:
        while time.monotonic() - t0 < 8:
            s = status(bus, sid)
            peak = max(peak, abs(s["load"]))
            print(f"\r  at {deg(s['pos']):6.1f} deg  load {s['load']:+5.1f}%  "
                  f"{s['volt']:.1f} V   ", end="", flush=True)
            if abs(s["pos"] - target) <= 3 and s["speed"] == 0:
                break
            # stopped short and not moving for half a second: a switch detent or an end stop is
            # pushing back harder than the servo's last few degrees of effort; report, don't wait
            if s["speed"] == 0 and time.monotonic() - t0 > 0.5:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 0.5:
                    short = deg(target - s["pos"])
                    print(f"\n  settled {short:+.1f} deg short of the target, holding {s['load']:+.1f}% "
                          f"(a switch click or an end stop pushing back)")
                    break
            else:
                still_since = None
            time.sleep(0.03)
        else:
            print("\n  did not arrive within 8 s (blocked, or torque cap too low?)")
    finally:
        if not hold:
            release(bus, sid)
    print(f"\n  done: target {deg(target):.1f} deg, peak load {peak:.1f}% of full torque"
          + ("" if hold else ", released"))


# --- commands -----------------------------------------------------------------
def cmd_ports(_a):
    for p in sorted(glob.glob("/dev/cu.*")):
        print(p)


def cmd_scan(a, bus):
    print(f"Pinging IDs 0-253 at {a.baud} baud...")
    found = scan(bus)
    if not found:
        print("No servos answered. Check: 12 V adapter plugged into the board, servo cable in a "
              "TTL servo header, UART control switch on the USB side.")
    for sid in found:
        try:
            s = status(bus, sid)
        except IOError:
            print(f"  ID {sid}: answers a ping but its readings come back garbled. Usually two servos "
                  f"share ID {sid}: unplug all but one and renumber it with setid.")
            continue
        print(f"  ID {sid}: at {deg(s['pos']):.1f} deg, {s['volt']:.1f} V, {s['temp']} C")


def cmd_info(a, bus):
    sid = a.id
    rows = [
        ("ID", bus.read(sid, ADDR_ID, 1)[0]),
        ("baud code (0 = 1 Mbaud)", bus.read(sid, ADDR_BAUD, 1)[0]),
        ("angle limits (steps)", (bus.read16(sid, ADDR_MIN_ANGLE), bus.read16(sid, ADDR_MAX_ANGLE))),
        ("max torque, EEPROM (0.1 %)", bus.read16(sid, ADDR_MAX_TORQUE)),
        ("torque limit, now (0.1 %)", bus.read16(sid, ADDR_TORQUE_LIMIT)),
        ("position offset", signed(bus.read16(sid, ADDR_OFFSET), 11)),
        ("mode (0 = position)", bus.read(sid, ADDR_MODE, 1)[0]),
        ("torque enabled", bus.read(sid, ADDR_TORQUE_ENABLE, 1)[0]),
        ("current (mA)", round(signed(bus.read16(sid, ADDR_CURRENT), 15) * 6.5)),
    ]
    s = status(bus, sid)
    rows += [("position", f"{s['pos']} steps = {deg(s['pos']):.1f} deg"),
             ("load (%)", s["load"]), ("voltage (V)", s["volt"]), ("temperature (C)", s["temp"])]
    for k, v in rows:
        print(f"  {k:30} {v}")


def cmd_setid(a, bus):
    if a.new in scan(bus, [a.new]) and a.new != a.id:
        sys.exit(f"ID {a.new} is already on the bus; unplug that servo first.")
    others = [i for i in scan(bus) if i != a.id]
    if others:
        sys.exit(f"Other servos on the bus too ({others}); plug in only the one to renumber.")
    bus.write(a.id, ADDR_LOCK, [0])
    bus.write(a.id, ADDR_ID, [a.new])
    time.sleep(0.05)
    bus.write(a.new, ADDR_LOCK, [1])
    ok = bus.ping(a.new, 0.05)
    print(f"Servo {a.id} is now ID {a.new}" if ok else "No reply at the new ID; run scan.")


def cmd_watch(a, bus):
    release(bus, a.id)
    print(f"Servo {a.id} torque off. Turn the horn by hand; Ctrl-C to stop.")
    last = None
    total = 0.0
    try:
        while True:
            s = status(bus, a.id)
            if last is not None:
                step = (s["pos"] - last + STEPS // 2) % STEPS - STEPS // 2   # wraps cleanly
                total += step * DEG_PER_STEP
            last = s["pos"]
            print(f"\r  angle {deg(s['pos']):6.1f} deg   turned {total:+7.1f} deg   "
                  f"load {s['load']:+5.1f}%   {s['volt']:.1f} V  {s['temp']} C   ",
                  end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()


def cmd_move(a, bus):
    here = status(bus, a.id)["pos"]
    move_to(bus, a.id, here + a.degrees / DEG_PER_STEP, a.torque, a.speed, a.hold)


def cmd_goto(a, bus):
    move_to(bus, a.id, a.degrees / DEG_PER_STEP, a.torque, a.speed, a.hold)


def cmd_off(a, bus):
    for sid in scan(bus):
        release(bus, sid)
        print(f"  servo {sid} released")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port")
    p.add_argument("--baud", type=int, default=1_000_000)
    p.add_argument("--torque", type=int, default=300, help="torque cap for moves, 0-1000 (default 300 = 30%%)")
    p.add_argument("--speed", type=int, default=600, help="steps/s for moves (default 600 = ~53 deg/s)")
    p.add_argument("--hold", action="store_true", help="keep torque on after a move")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports")
    sub.add_parser("scan")
    sub.add_parser("off")
    for name in ("info", "watch"):
        sub.add_parser(name).add_argument("id", type=int)
    s = sub.add_parser("setid"); s.add_argument("id", type=int); s.add_argument("new", type=int)
    for name in ("move", "goto"):
        s = sub.add_parser(name); s.add_argument("id", type=int); s.add_argument("degrees", type=float)
    a = p.parse_args()
    if a.cmd == "ports":
        return cmd_ports(a)
    bus = Bus(a.port or find_port(), a.baud)
    try:
        globals()["cmd_" + a.cmd](a, bus)
    except IOError as e:
        print(f"\n{e}")
        found = scan(bus)
        print(f"Servos answering a ping right now: {found or 'none'}. Run `scan` for details.")
        sys.exit(1)


if __name__ == "__main__":
    main()
