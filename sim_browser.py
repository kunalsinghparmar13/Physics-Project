"""Shows main.py's mouse mode in a web browser instead of a desktop window.

    python sim_browser.py          then open http://localhost:8765

This runs the project's own main.py, kinematics and sim.py unchanged. Only the window is
replaced: each drawn frame goes to the page, and the page's mouse comes back as the mouse.
The first tab shows the arm as a 3D model (web/scara_robot.html) that follows the angles from sim.py.
It listens on this computer only. The second tab, /arm, shows the new robot arm in 3D (web/robot_arm.html).
"See parts" on either tab opens /parts (web/parts.html), which pulls the arm apart and names its main parts.

"Use my camera" on either tab controls the arm: mode 1 with the palm and five fingers, mode 2 with the whole arm.
The page opens the camera and gestures.py reads the pictures. It needs two more packages:

    uv run --no-project --python 3.12 --with pygame --with opencv-python --with "mediapipe<0.10.22" python sim_browser.py
"""
import io
import json
import math
import os
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ["SDL_VIDEODRIVER"] = "dummy"
import pygame  # noqa: E402

import config  # noqa: E402
import main  # noqa: E402
import sim  # noqa: E402

PORT = int(os.environ.get("PORT", 8765))
mouse = {"pos": (400, 350), "down": False}
state = {"png": b"", "info": {}}
WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
eyes = {"tracker": None, "lock": threading.Lock()}
FILES = {"/parts": ("parts.html", "text/html; charset=utf-8"), "/web/parts.js": ("parts.js", "text/javascript; charset=utf-8"),
         "/web/replay.js": ("replay.js", "text/javascript; charset=utf-8"),
         "/web/view.js": ("view.js", "text/javascript; charset=utf-8"), "/web/camera.js": ("camera.js", "text/javascript; charset=utf-8"),
         "/web/load.js": ("load.js", "text/javascript; charset=utf-8"), "/web/torque.js": ("torque.js", "text/javascript; charset=utf-8"),
         "/web/scara_mass.json": ("scara_mass.json", "application/json"), "/web/arm_mass.json": ("arm_mass.json", "application/json"), "/web/scara_robot.json": ("scara_robot.json", "application/json"), "/web/scara_robot.bin": ("scara_robot.bin", "application/octet-stream"), "/arm": ("robot_arm.html", "text/html; charset=utf-8"), "/web/robot_arm.json": ("robot_arm.json", "application/json"), "/web/robot_arm.bin": ("robot_arm.bin", "application/octet-stream")}

# the first tab shows this 3D model; without its data (cad/export_web_scara.py) it shows sim.py's flat drawing
if all(os.path.exists(os.path.join(WEB, "scara_robot" + e)) for e in (".html", ".json", ".bin")):
    FILES["/"] = ("scara_robot.html", "text/html; charset=utf-8")

PAGE = """<!doctype html><meta charset=utf-8><title>SCARA simulation</title>
<style>body{margin:0;padding:16px;font:15px system-ui;background:#f3f4f6;color:#1f2937}
img{display:block;width:100%;max-width:800px;border:1px solid #cbd5e1;border-radius:8px;background:#fff;cursor:crosshair;touch-action:none}
button[aria-pressed=true]{background:#1f2937;color:#fff}button{font:inherit;padding:8px 14px;margin:12px 8px 12px 0;border:1px solid #94a3b8;border-radius:6px;background:#fff;cursor:pointer}
p{max-width:800px;line-height:1.5}nav a{display:inline-block;padding:7px 12px;margin:0 6px 4px 0;border:1px solid #94a3b8;border-radius:6px;background:#fff;color:inherit;text-decoration:none}nav a[aria-current]{background:#1f2937;color:#fff}</style>
<nav><a href="/" aria-current=page>SCARA (team code)</a><a href="/arm">New robot arm (3D)</a></nav>
<button id=auto aria-pressed=false>Start auto demo</button><button id=cam aria-pressed=false>Use my camera</button>
<span id=modes></span>
<div id=eye hidden></div>
<img id=view alt="SCARA arm seen from above" draggable=false>
<p>Move the mouse over the picture to move the arm. Hold the left button to close the gripper.<br>
Palm mode: move your palm left or right, and forward or back, to move the arm the same way. Full-arm mode: the same with your whole arm. In both, pinch or make a fist to close the gripper.<br>
Blue is link 1 (300 mm), orange is link 2 (200 mm), the red ring is the target.</p>
<script>
const v=document.getElementById('view'),b=document.getElementById('auto');let t0=0,down=false,busy=false,next=null;
async function send(x,y,d){next=[x,y,d];if(busy)return;busy=true;while(next){const n=next;next=null;
 await fetch('/mouse',{method:'POST',body:JSON.stringify({x:n[0],y:n[1],down:n[2]})}).catch(()=>{})}busy=false}
function at(e){const r=v.getBoundingClientRect();send((e.clientX-r.left)*800/r.width,(e.clientY-r.top)*600/r.height,down)}
function stop(){t0=0;b.textContent='Start auto demo';b.setAttribute('aria-pressed',false)}
v.onpointermove=e=>{if(!t0&&!eye?.on())at(e)};v.onpointerdown=e=>{if(eye?.on())return;stop();down=true;at(e)};window.onpointerup=e=>{if(down){down=false;at(e)}};
let eye;import('/web/camera.js').then(m=>eye=m.cameraControl({button:document.getElementById('cam'),box:document.getElementById('eye'),modes:document.getElementById('modes'),arm:'scara',onStart:stop}));
b.onclick=()=>{if(t0){stop();return}if(eye?.on())eye.stop();t0=performance.now();b.textContent='Stop auto demo';b.setAttribute('aria-pressed',true)};
// pick at A, carry to B, release, return: x, y in metres, gripper closed
const P=[[.25,.2,0],[.25,.2,1],[.1,.38,1],[-.25,.25,1],[-.25,.25,0],[0,.4,0],[.25,.2,0]];
setInterval(()=>{if(!t0)return;const s=(performance.now()-t0)/1400%(P.length-1),i=Math.floor(s),f=Math.min(1,(s-i)*1.4),k=f*f*(3-2*f),a=P[i],c=P[i+1];
 send(400+700*(a[0]+(c[0]-a[0])*k),560-700*(a[1]+(c[1]-a[1])*k),!!(f<1?a[2]:c[2]))},40);
(async()=>{for(;;){try{const r=await fetch('/frame');const u=URL.createObjectURL(await r.blob());const o=v.src;v.src=u;await v.decode();if(o)URL.revokeObjectURL(o)}catch(e){await new Promise(r=>setTimeout(r,500))}
 await new Promise(r=>setTimeout(r,25))}})();
</script>"""


def start_tracker():
    """Loads the hand and body models once; every start calibrates again."""
    import gestures
    with eyes["lock"]:
        if eyes["tracker"] is None:
            eyes["tracker"] = gestures.GestureTracker()
        eyes["tracker"].reset()


def see(jpg, arm, mode, load=""):
    """One mirrored camera picture -> what the page needs; on the SCARA tab it also moves the team's simulation.
    While a load is chosen (load=1) the page steers instead, because it lines the gripper up with the load."""
    import cv2
    import numpy as np
    if eyes["tracker"] is None:
        raise RuntimeError("press Use my camera again")
    rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
    with eyes["lock"]:
        d = eyes["tracker"].update(rgb, mode)
    hand = d["hand"]
    if arm == "scara" and not load:
        if hand:
            mouse["down"] = bool(hand["pinch"] or sum(hand["bends"][1:]) / 4 > 0.6)
        move = (hand and hand["move"]) if mode == "palm" else (d["arm"] and d["arm"]["move"])
        if move:                                             # right -> x, forward -> y; the whole arm moves further than the palm
            k = 0.02 if mode == "palm" else 0.012
            put_target(min(max(k * move[0], config.X_MIN), config.X_MAX), min(max(0.28 + k * move[2], config.Y_MIN), config.Y_MAX))
    return d


def put_target(x, y):
    mouse["pos"] = (sim.BASE_PX[0] + x * sim.SCALE, sim.BASE_PX[1] - y * sim.SCALE)


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/frame":
            self.reply(state["png"], "image/png")
        elif self.path == "/state":
            self.reply(json.dumps(state["info"]).encode(), "application/json")
        elif self.path in FILES:
            name, kind = FILES[self.path]
            with open(os.path.join(WEB, name), "rb") as f:
                self.reply(f.read(), kind)
        else:
            self.reply(PAGE.encode(), "text/html; charset=utf-8")

    def do_POST(self):
        body = self.rfile.read(int(self.headers["Content-Length"]))
        if self.path.startswith("/camera/"):
            try:
                out = start_tracker() or {} if self.path == "/camera/start" else see(body, *(q.partition("=")[2] for q in self.path.partition("?")[2].split("&")))
            except ImportError as e:
                out = {"error": f"{e.name} is not installed. The start command is at the top of sim_browser.py"}
            except Exception as e:
                out = {"error": str(e)}
            self.reply(json.dumps(out).encode(), "application/json")
            return
        d = json.loads(body)
        mouse["pos"], mouse["down"] = (float(d["x"]), float(d["y"])), bool(d["down"])
        self.reply(b"ok", "text/plain")

    def log_message(self, *a):
        pass


def patch():
    """Swap the desktop window and mouse for the browser's."""
    pygame.mouse.get_pos = lambda: mouse["pos"]
    pygame.mouse.get_pressed = lambda *a: (mouse["down"], False, False)
    draw = sim.ArmSim.draw

    def draw_and_share(self, t1, t2, target=None, pinch=False, clamped=False):
        draw(self, t1, t2, target=target, pinch=pinch, clamped=clamped)
        buf = io.BytesIO()
        pygame.image.save(self.screen, buf, "frame.png")
        state["png"] = buf.getvalue()
        x = sim.L1 * math.cos(self.t1) + sim.L2 * math.cos(self.t1 + self.t2)
        y = sim.L1 * math.sin(self.t1) + sim.L2 * math.sin(self.t1 + self.t2)
        state["info"] = dict(theta1=math.degrees(self.t1), theta2=math.degrees(self.t2), tip=[x, y], target=list(target), closed=bool(pinch), clamped=bool(clamped), fps=self.clock.get_fps())

    sim.ArmSim.draw = main.ArmSim.draw = draw_and_share


if __name__ == "__main__":
    patch()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"open http://localhost:{PORT}", flush=True)
    try:
        main.main("mouse")
    except KeyboardInterrupt:
        sys.exit(0)
