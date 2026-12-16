#!/usr/bin/env python3
"""Jog page: turn one servo in small steps from a browser page, to find a dial's end stops.

    .venv/bin/python servo/jog.py            servo 2 (temperature dial), http://127.0.0.1:8778
    .venv/bin/python servo/jog.py --id 1     another servo

Every step sets a torque cap first (25% by default, the temp dial's figure), moves, and lets go.
If the dial hits an end stop the step stops short within about a second and the page says so,
instead of pushing on. Two buttons save the current angle as one end or the other, into
servo/edges_<id>.json.

Holds the USB serial port while it runs: stop it before using bench.py.
"""
import argparse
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
LOCK = threading.Lock()


def step(bus, sid, degrees, torque, speed):
    """Relative move; returns where it ended, peak load and how far short it stopped."""
    here = b.status(bus, sid)["pos"]
    want = here + degrees / b.DEG_PER_STEP
    target = max(0, min(b.STEPS - 1, int(round(want))))
    clamped = target != int(round(want))
    bus.write16(sid, b.ADDR_TORQUE_LIMIT, torque)
    bus.write(sid, b.ADDR_ACCEL, [20])
    bus.write(sid, b.ADDR_TORQUE_ENABLE, [1])
    bus.write(sid, b.ADDR_GOAL_POS, [target & 0xFF, target >> 8, 0, 0, speed & 0xFF, speed >> 8])
    t0, peak, still, s = time.monotonic(), 0.0, None, None
    try:
        while time.monotonic() - t0 < 6:
            s = b.status(bus, sid)
            peak = max(peak, abs(s["load"]))
            if abs(s["pos"] - target) <= 3 and s["speed"] == 0:
                break
            if s["speed"] == 0 and time.monotonic() - t0 > 0.4:
                still = still or time.monotonic()
                if time.monotonic() - still > 0.4:
                    break
            else:
                still = None
            time.sleep(0.03)
    finally:
        b.release(bus, sid)
    short = b.deg(target - s["pos"])
    return dict(deg=round(b.deg(s["pos"]), 1), peak=round(peak, 1), short=round(short, 1),
                blocked=abs(short) > 1.5, clamped=clamped)


PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>Servo %(id)d jog</title>
<style>
 body{font:16px -apple-system,system-ui,sans-serif;max-width:640px;margin:28px auto;padding:0 16px;color:#1d1d1f}
 h1{font-size:20px;margin:0 0 4px} .sub{color:#6e6e73;margin:0 0 20px}
 .read{display:flex;gap:28px;align-items:baseline;margin-bottom:18px}
 .big{font-size:44px;font-weight:600;font-variant-numeric:tabular-nums}
 .small{color:#6e6e73;font-variant-numeric:tabular-nums}
 .row{display:flex;gap:8px;margin:10px 0;flex-wrap:wrap}
 button{font:inherit;padding:12px 0;width:74px;border-radius:10px;border:1px solid #c7c7cc;background:#fff;cursor:pointer}
 button:hover{background:#f2f2f7} button:disabled{opacity:.4;cursor:wait}
 .neg{border-color:#7aa7e6} .pos{border-color:#e69a7a}
 .wide{width:auto;padding:12px 16px}
 label{color:#6e6e73;font-size:14px} select{font:inherit}
 #msg{min-height:24px;margin:14px 0;font-weight:500} .warn{color:#b3261e} .ok{color:#1e7a34}
 #log{font:13px ui-monospace,monospace;color:#3a3a3c;white-space:pre;max-height:220px;overflow:auto;
      background:#f5f5f7;border-radius:10px;padding:10px}
 .edges{margin:14px 0;padding:12px;border:1px solid #e5e5ea;border-radius:10px}
</style></head><body>
<h1>Servo %(id)d jog</h1>
<p class="sub">Each button turns the servo that many degrees and then lets go. The dial turns 1.5&times; as far.
If it reaches an end stop, the step stops early and says so below.</p>
<div class="read"><div class="big" id="ang">&ndash;</div>
<div class="small">servo degrees<br><span id="extra"></span></div></div>
<div class="row">
 <button class="neg" data-d="-15">&minus;15</button><button class="neg" data-d="-5">&minus;5</button>
 <button class="neg" data-d="-1">&minus;1</button>
 <button class="pos" data-d="1">+1</button><button class="pos" data-d="5">+5</button>
 <button class="pos" data-d="15">+15</button>
</div>
<div class="row"><label>Power ceiling
 <select id="tq"><option value="150">15%%</option><option value="250" selected>25%%</option>
 <option value="350">35%%</option></select></label></div>
<div id="msg"></div>
<div class="edges"><div class="row">
 <button class="wide" data-mark="end_a">Save as end A</button>
 <button class="wide" data-mark="end_b">Save as end B</button></div>
 <div class="small" id="edges"></div></div>
<div id="log"></div>
<script>
const $=id=>document.getElementById(id), log=t=>{$('log').textContent=t+"\\n"+$('log').textContent};
let busy=false;
async function poll(){ if(busy) return;
  try{const s=await (await fetch('/status')).json();
   $('ang').textContent=s.deg.toFixed(1)+'\\u00b0';
   $('extra').textContent='load '+s.load.toFixed(1)+'%%  \\u00b7  '+s.temp+' C';
   $('edges').textContent=Object.entries(s.edges).map(([k,v])=>k.replace('_',' ')+': '+v+'\\u00b0').join('   ')||'No ends saved yet.';
  }catch(e){$('msg').className='warn';$('msg').textContent='No reply from the servo. Is it powered and plugged in?';}}
async function go(d){ busy=true; document.querySelectorAll('button').forEach(b=>b.disabled=true);
  try{const r=await (await fetch('/move?deg='+d+'&torque='+$('tq').value,{method:'POST'})).json();
   if(r.error){$('msg').className='warn';$('msg').textContent=r.error;}
   else{ let t=(d>0?'+':'')+d+'\\u00b0 \\u2192 '+r.deg.toFixed(1)+'\\u00b0, peak '+r.peak+'%%';
     if(r.clamped){$('msg').className='warn';$('msg').textContent='That is as far as the servo itself can go this way (its 0/360 point).';}
     else if(r.blocked){$('msg').className='warn';$('msg').textContent='Stopped '+Math.abs(r.short)+'\\u00b0 early: something is pushing back, probably the end stop.';t+='  STOPPED EARLY';}
     else{$('msg').className='ok';$('msg').textContent='Moved freely.';}
     log(t);}
  }finally{busy=false;document.querySelectorAll('button').forEach(b=>b.disabled=false);poll();}}
document.querySelectorAll('[data-d]').forEach(b=>b.onclick=()=>go(+b.dataset.d));
document.querySelectorAll('[data-mark]').forEach(b=>b.onclick=async()=>{
  const r=await (await fetch('/mark?which='+b.dataset.mark,{method:'POST'})).json();
  log('saved '+b.dataset.mark.replace('_',' ')+' at '+r.deg+'\\u00b0'); poll();});
poll(); setInterval(poll,700);
</script></body></html>"""


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--id", type=int, default=2)
    p.add_argument("--port")
    p.add_argument("--http", type=int, default=8778)
    p.add_argument("--speed", type=int, default=600)
    a = p.parse_args()
    bus = b.Bus(a.port or b.find_port())
    edges_file = HERE / f"edges_{a.id}.json"

    def edges():
        return json.loads(edges_file.read_text()) if edges_file.exists() else {}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, obj, ctype="application/json", code=200):
            body = obj.encode() if isinstance(obj, str) else json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/":
                return self.send(PAGE % {"id": a.id}, "text/html; charset=utf-8")
            if u.path == "/status":
                try:
                    with LOCK:
                        s = b.status(bus, a.id)
                    return self.send(dict(deg=b.deg(s["pos"]), load=s["load"], temp=s["temp"], edges=edges()))
                except IOError as e:
                    return self.send({"error": str(e)}, code=503)
            self.send({"error": "not found"}, code=404)

        def do_POST(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            try:
                if u.path == "/move":
                    d = max(-30.0, min(30.0, float(q["deg"])))
                    torque = max(50, min(400, int(q.get("torque", 250))))
                    with LOCK:
                        r = step(bus, a.id, d, torque, a.speed)
                    print(f"move {d:+.0f} -> {r}", flush=True)
                    return self.send(r)
                if u.path == "/mark" and q.get("which") in ("end_a", "end_b"):
                    with LOCK:
                        here = round(b.deg(b.status(bus, a.id)["pos"]), 1)
                    e = edges()
                    e[q["which"]] = here
                    edges_file.write_text(json.dumps(e, indent=2))
                    print(f"saved {q['which']} = {here}", flush=True)
                    return self.send({"deg": here})
            except IOError as e:
                return self.send({"error": f"{e}. Is the servo powered and plugged in?"})
            self.send({"error": "bad request"}, code=400)

    srv = ThreadingHTTPServer(("127.0.0.1", a.http), H)
    print(f"Servo {a.id} jog page on http://127.0.0.1:{a.http}", flush=True)
    try:
        srv.serve_forever()
    finally:
        with LOCK:
            try:
                b.release(bus, a.id)
            except IOError:
                pass


if __name__ == "__main__":
    main()
