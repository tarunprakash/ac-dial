#!/usr/bin/env python3
"""AC panel: a browser page that sets the AC's mode and temperature through both servos.

    .venv/bin/python servo/ac_panel.py         http://127.0.0.1:8779

Mode dial (servo 1)
  Six clicks fill one full dial turn = 240 deg at the servo (30T:20T gears). Clockwise on the dial
  = higher servo angle. Positions within a turn, measured from low cool (servo 118 deg on
  2026-12-16), evenly 40 deg apart (45 deg gaps were tried and dropped the same day):
      low cool 0, warm 40, exhaust 80, off 120, vent 160, high cool 200   (then low cool at 240)
  The switch holds anywhere within a few degrees of a click, so 40 or 45 both land.

  Multi-turn: the servo's angle limits are set to 0/0 (in RAM only, never saved), which lets it
  take goals past 360 deg so every change takes the short way (3 clicks at most). Its position
  READING still wraps at 360, so this program keeps the unwrapped angle itself, in
  servo/mode_state.json:
      internal  the servo's own multi-turn position (its frame starts at power-up)
      offset    dial angle = internal + offset (a multiple of 360, changes after a power cut)
  A power cut resets the RAM limits to 0/4095; seeing that tells us the servo's frame restarted,
  and the saved dial angle picks which turn the new reading is on (assumes nobody turned the
  dial by hand while it was off).

Temperature dial (servo 2): warmest end 76.2 deg, coldest end 269.2 deg (servo/edges_2.json).
Moves are kept inside 80..265 so the servo never pushes into a stop (the mount flexes ~10 deg
when it does). Shown as levels 1 (coldest) to 10 (warmest), evenly spaced; not degrees F yet.

Holds the USB serial port while it runs: stop it before using bench.py or jog.py.
"""
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, str(Path(__file__).parent))
import bench as b  # noqa: E402

HERE = Path(__file__).parent
MODE_ID, TEMP_ID = 1, 2
MODES = ["low cool", "warm", "exhaust", "off", "vent", "high cool"]   # clockwise from the bottom
LAYOUT = {"low cool": 0, "warm": 40, "exhaust": 80, "off": 120, "vent": 160, "high cool": 200}
OVERSHOOT = 3.0                  # servo degrees past the click, in the direction of travel (bracket flex)
LOW_COOL = 118.0
TURN = 240.0                     # servo degrees for one full dial turn
DRIFT_MAX = 1800.0               # keep the servo's multi-turn count within +-5 servo turns
MODE_TORQUE, MODE_SPEED = 400, 600
STATE = HERE / "mode_state.json"

TEMP_COLD, TEMP_WARM = 265.0, 80.0   # 80 is the warm end (confirmed 2026-12-16); a few degrees inside the measured ends (269.2 / 76.2)
LEVELS = 10
TEMP_TORQUE, TEMP_SPEED = 300, 600

LOCK = threading.Lock()


def enc(steps):
    """Goal position: sign-magnitude, bit 15 = negative (multi-turn)."""
    return (-steps) | 0x8000 if steps < 0 else steps


def unwrap(raw_deg, near):
    """The angle equal to raw_deg (mod 360) that is nearest to `near`."""
    return raw_deg + 360.0 * round((near - raw_deg) / 360.0)


def mode_at(dial):
    """Which mode the unwrapped dial angle sits on, or None if it is between clicks."""
    rel = (dial - LOW_COOL) % TURN
    for m, p in LAYOUT.items():
        for q in (p, p + TURN):
            if abs(rel - q) <= 12:
                return m
    return None


def mode_target(name, dial, internal):
    """Nearest dial angle for this mode (short way round); ties go toward less multi-turn drift."""
    base = LOW_COOL + LAYOUT[name]
    k0 = round((dial - base) / TURN)
    cands = [base + TURN * k for k in (k0 - 1, k0, k0 + 1)]
    cands = [c for c in cands if abs(internal + (c - dial)) <= DRIFT_MAX] or cands
    return min(cands, key=lambda c: (round(abs(c - dial), 1), abs(internal + (c - dial))))


def temp_angle(level):
    return TEMP_COLD + (TEMP_WARM - TEMP_COLD) * (level - 1) / (LEVELS - 1)


def temp_level(angle):
    return 1 + (angle - TEMP_COLD) / (TEMP_WARM - TEMP_COLD) * (LEVELS - 1)


class ModeServo:
    """Keeps the unwrapped angle of the multi-turn mode servo."""

    def __init__(self, bus):
        self.bus = bus
        s = json.loads(STATE.read_text()) if STATE.exists() else None
        self.internal = s["internal"] if s else None
        self.offset = s["offset"] if s else 0.0
        self.sync()

    def raw(self):
        v = self.bus.read16(MODE_ID, b.ADDR_PRESENT_POS)
        steps = -(v & 0x7FFF) if v & 0x8000 else v
        return b.deg(steps % b.STEPS)

    def sync(self):
        """Work out the servo's multi-turn position; re-arm multi-turn after a power cut."""
        raw = self.raw()
        multi = self.bus.read16(MODE_ID, b.ADDR_MAX_ANGLE) == 0
        if multi and self.internal is not None:
            self.internal = unwrap(raw, self.internal)          # same frame as before
        else:
            # first run, or the servo lost power: its frame restarted at the plain reading
            dial_before = None if self.internal is None else self.internal + self.offset
            self.internal = raw
            dial = raw if dial_before is None else unwrap(raw + self.offset, dial_before)
            self.offset = dial - raw
            self.bus.write16(MODE_ID, b.ADDR_MIN_ANGLE, 0)       # RAM only: the EEPROM lock stays on
            self.bus.write16(MODE_ID, b.ADDR_MAX_ANGLE, 0)
            print(f"mode servo frame (re)started: reading {raw:.1f}, dial angle {dial:.1f}", flush=True)
        self.save()

    def save(self):
        STATE.write_text(json.dumps({"internal": round(self.internal, 2), "offset": self.offset}))

    def calibrate(self, name):
        """The user says the dial is on `name` right now: re-align without moving."""
        self.sync()
        target = mode_target(name, self.dial, self.internal)
        self.offset += target - self.dial
        self.save()
        return round(self.dial, 1)

    @property
    def dial(self):
        return self.internal + self.offset

    def go(self, dial_target):
        self.sync()
        start = self.internal
        delta = dial_target - self.dial
        aim = delta + (OVERSHOOT if delta > 0 else -OVERSHOOT if delta < 0 else 0.0)
        target_internal = start + aim
        steps = int(round(target_internal / b.DEG_PER_STEP))
        e = enc(steps)
        bus = self.bus
        bus.write16(MODE_ID, b.ADDR_TORQUE_LIMIT, MODE_TORQUE)
        bus.write(MODE_ID, b.ADDR_ACCEL, [20])
        bus.write(MODE_ID, b.ADDR_TORQUE_ENABLE, [1])
        bus.write(MODE_ID, b.ADDR_GOAL_POS, [e & 0xFF, e >> 8, 0, 0, MODE_SPEED & 0xFF, MODE_SPEED >> 8])
        peak = wait(bus, MODE_ID, abs(target_internal - start) / b.DEG_PER_STEP / MODE_SPEED)
        self.internal = unwrap(self.raw(), target_internal)
        self.save()
        return dict(deg=round(self.dial, 1), target=round(dial_target, 1), peak=round(peak, 1),
                    off_by=round(self.dial - dial_target, 1), turned=round(self.internal - start, 1))


def wait(bus, sid, expect_s):
    """Wait for a move to finish or stall, release, return peak load."""
    t0, peak, still = time.monotonic(), 0.0, None
    try:
        while time.monotonic() - t0 < 2 + expect_s * 1.6:
            s = b.status(bus, sid)
            peak = max(peak, abs(s["load"]))
            if s["speed"] == 0 and time.monotonic() - t0 > 0.5:
                still = still or time.monotonic()
                if time.monotonic() - still > 0.4:
                    break
            else:
                still = None
            time.sleep(0.03)
    finally:
        b.release(bus, sid)
    time.sleep(0.15)
    return peak


def temp_go(bus, target_deg):
    target = max(0, min(b.STEPS - 1, int(round(target_deg / b.DEG_PER_STEP))))
    start = b.status(bus, TEMP_ID)["pos"]
    bus.write16(TEMP_ID, b.ADDR_TORQUE_LIMIT, TEMP_TORQUE)
    bus.write(TEMP_ID, b.ADDR_ACCEL, [20])
    bus.write(TEMP_ID, b.ADDR_TORQUE_ENABLE, [1])
    bus.write(TEMP_ID, b.ADDR_GOAL_POS, [target & 0xFF, target >> 8, 0, 0, TEMP_SPEED & 0xFF, TEMP_SPEED >> 8])
    peak = wait(bus, TEMP_ID, abs(target - start) / TEMP_SPEED)
    end = b.status(bus, TEMP_ID)["pos"]
    return dict(deg=round(b.deg(end), 1), target=round(b.deg(target), 1), peak=round(peak, 1),
                off_by=round(b.deg(end - target), 1))


PAGE = HERE / "ac_panel.html"


def main():
    port = sys.argv[sys.argv.index("--port") + 1] if "--port" in sys.argv else b.find_port()
    bus = b.Bus(port)
    mode = ModeServo(bus)

    def state():
        out = {}
        try:
            mode.sync()
            out["mode"] = dict(deg=round(mode.dial, 1), name=mode_at(mode.dial),
                               clock=round((mode.dial - LOW_COOL) * 1.5 + 180, 1))
        except IOError:
            out["mode"] = None
        try:
            t = b.deg(b.status(bus, TEMP_ID)["pos"])
            out["temp"] = dict(deg=round(t, 1), level=round(max(1, min(LEVELS, temp_level(t))), 1))
        except IOError:
            out["temp"] = None
        return out

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, obj, ctype="application/json", code=200):
            body = obj.encode() if isinstance(obj, str) else json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/":
                return self.send(PAGE.read_text(), "text/html; charset=utf-8")
            if u.path == "/state":
                with LOCK:
                    return self.send(dict(state(), modes=MODES, levels=LEVELS))
            self.send({"error": "not found"}, code=404)

        def do_POST(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            try:
                with LOCK:
                    if u.path == "/mode" and q.get("name") in MODES:
                        mode.sync()
                        r = mode.go(mode_target(q["name"], mode.dial, mode.internal))
                        r["landed_on"] = mode_at(r["deg"])
                        r["ok"] = r["landed_on"] == q["name"]
                    elif u.path == "/calibrate" and q.get("name") in MODES:
                        r = dict(deg=mode.calibrate(q["name"]), ok=True)
                    elif u.path == "/temp" and "level" in q:
                        level = max(1.0, min(float(LEVELS), float(q["level"])))
                        r = temp_go(bus, temp_angle(level))
                        r["ok"] = abs(r["off_by"]) <= 4
                    else:
                        return self.send({"error": "bad request"}, code=400)
                    r["state"] = state()
                print(f"{u.path} {q} -> {r}", flush=True)
                return self.send(r)
            except IOError as e:
                return self.send({"error": f"{e}. Is that servo powered and plugged in?"})

    srv = ThreadingHTTPServer(("127.0.0.1", 8779), H)
    print(f"AC panel on http://127.0.0.1:8779 (mode dial angle {mode.dial:.1f}, {mode_at(mode.dial)})", flush=True)
    try:
        srv.serve_forever()
    finally:
        with LOCK:
            for sid in (MODE_ID, TEMP_ID):
                try:
                    b.release(bus, sid)
                except IOError:
                    pass


if __name__ == "__main__":
    main()
