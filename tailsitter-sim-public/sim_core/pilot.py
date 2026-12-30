#!/usr/bin/env python3
"""Flies the simulated aircraft.
   pilot.py auto   <airframe.json> <parameter set>   flies a fixed test and writes test_report.txt
   pilot.py manual <airframe.json> <parameter set>   takes keyboard commands from the 3D view
   pilot.py replay <airframe.json> <parameter set>   climbs, then repeats the sticks in sticks.json (see tools/replay.py)"""
import json, math, os, socket, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

KIND, AIR, TUNE = sys.argv[1], json.load(open(sys.argv[2])), sys.argv[3]
NAME = AIR["name"]
C = dict(height_m=60, climb_throttle=1900, cruise_throttle=1750, low_throttle=1350)
C.update(AIR.get("test") or {})
view = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
m = None
S = dict(lean=0.0, t=0.0, alt=0.0, roll=0.0, pitch=0.0, V=0.0, climb=0.0, mode="", armed=False, ready=False, fw=0, back=0, des=0.0)
rc = [1500, 1500, 1000, 1500]
step_text = "Starting"
notes = []
_last = [0.0, 0.0]


def connect():
    global m
    for _ in range(40):
        try:
            m = mavutil.mavlink_connection("tcp:127.0.0.1:" + os.environ.get("TSIM_PORT", "5760"), source_system=255, retries=1); break
        except OSError:
            time.sleep(.5)
    if m is None or not m.wait_heartbeat(timeout=60):
        sys.exit("ArduPlane did not answer. See arduplane.log in the state folder")
    m.mav.request_data_stream_send(1, 1, 0, 20, 1)


def show():
    d = dict(s=1, kind=KIND, tune=TUNE, mode=S["mode"], armed=S["armed"], ready=S["ready"], step=step_text, thr=rc[2], note=notes[-1] if notes else "")
    view.sendto(json.dumps(d).encode(), ("127.0.0.1", 9010))


def poll():
    """Handle one message; keep sticks and the 3D view updated."""
    x = m.recv_match(blocking=True, timeout=.05)
    now = time.time()
    if now - _last[0] > .05:
        _last[0] = now; m.mav.rc_channels_override_send(1, 1, *[int(c) for c in rc], *([65535] * 4))
    if now - _last[1] > .2:
        _last[1] = now; show()
        m.mav.heartbeat_send(6, 8, 0, 0, 0)
    if x is None:
        return None
    k = x.get_type()
    if k == "ATTITUDE":
        S["t"] = x.time_boot_ms / 1000; S["roll"], S["pitch"] = math.degrees(x.roll), math.degrees(x.pitch)
        # in hover modes ArduPlane reports attitude relative to nose-up, so this is the lean from vertical
        S["lean"] = math.degrees(math.acos(max(-1, min(1, math.cos(x.roll) * math.cos(x.pitch)))))
    elif k == "GLOBAL_POSITION_INT": S["alt"] = x.relative_alt / 1000; S["climb"] = -x.vz / 100
    elif k == "VFR_HUD": S["V"] = x.airspeed
    elif k == "HEARTBEAT" and x.get_srcComponent() == 1: S["armed"] = bool(x.base_mode & 128); S["mode"] = m.flightmode
    elif k == "STATUSTEXT":
        t = x.text.strip()
        if "EKF3 active" in t: S["ready"] = True
        if "Transition FW done" in t: S["fw"] += 1
        if "Transition VTOL done" in t: S["back"] += 1
        if any(w in t for w in ("Arm", "arm", "ransition", "rash", "ailsafe", "assist")): notes.append(t)
    return k


def deg(x): return f"{0 if abs(x) < .5 else x:.0f}"
def mode(n): m.set_mode(n)
def arm(): m.mav.command_long_send(1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)


# ---------------------------------------------------------------- automatic test
class Crash(Exception): pass


def auto():
    global step_text
    R, flying = [], [False]

    def run(sec, until=None):
        """Fly for up to sec simulated seconds. Returns (condition met, samples)."""
        t0, w0, out = S["t"], time.time(), []
        while S["t"] < t0 + sec:
            if time.time() - w0 > sec * 3 + 20: raise Crash("the simulator stopped answering")
            if poll() == "ATTITUDE":
                out.append((S["t"] - t0, S["alt"], S["roll"], S["pitch"], S["V"], S["lean"]))
                if flying[0] and S["alt"] < 1.0: raise Crash("hit the ground")
                if flying[0] and not S["armed"]: raise Crash("motors disarmed in flight")
                if until and until(): return True, out
        return False, out

    def step(t):
        global step_text
        step_text = t; print(f"  [{S['t']:5.0f} s] {t}", flush=True)

    def res(name, ok, detail):
        R.append((name, ok, detail)); print(f"            {'PASS ' if ok else 'CHECK'}  {detail}", flush=True)

    crashed = None
    try:
        step("Waiting for sensors"); run(90, lambda: S["ready"]); run(3)
        mode("QHOVER"); run(1)
        for _ in range(15):
            arm()
            if run(2, lambda: S["armed"])[0]: break
        if not S["armed"]: raise Crash("would not arm: " + (notes[-1] if notes else "no reason given"))
        step(f"Take off and climb to {C['height_m']} m"); rc[2] = C["climb_throttle"]
        run(8, lambda: S["alt"] > 3); flying[0] = S["alt"] > 3
        ok, _ = run(60, lambda: S["alt"] > C["height_m"]); rc[2] = 1500; run(4)
        res("Take off", ok, f"reached {S['alt']:.0f} m")
        step("Hold still in hover"); _, d = run(6); a = [x[1] for x in d]; e = max(x[5] for x in d)
        res("Hover hold", max(a) - min(a) < 2 and e < 6, f"height moved {max(a) - min(a):.1f} m, leaned up to {e:.1f} deg")
        step("Stick steps in hover: roll, pitch, yaw"); worst = 0
        for ch in (0, 1, 3):
            for v in (1700, 1300): rc[ch] = v; _, d = run(1.5); worst = max(worst, max(x[5] for x in d))
            rc[ch] = 1500; _, d = run(3)
            left = max(x[5] for x in d if x[0] > 2)
        res("Hover control", 8 < worst < 30 and left < 5, f"leaned up to {worst:.0f} deg, settled to {left:.1f} deg")
        step("Transition to forward flight"); h0, n = S["alt"], S["fw"]; rc[2] = C["cruise_throttle"]; mode("FBWA")
        ok, d1 = run(15, lambda: S["fw"] > n); tt = d1[-1][0]; _, d2 = run(8)
        low = min(x[1] for x in d1 + d2); mp = min(x[3] for x in d2)
        res("Transition out", ok and h0 - low < 10 and mp > -10, f"took {tt:.1f} s, lost {max(0, h0 - low):.0f} m, nose dropped to {deg(mp)} deg")
        step("Cruise level"); h0 = S["alt"]; _, d = run(8); dp = max(abs(x[3]) for x in d)
        res("Cruise", h0 - S["alt"] < 6 and dp < 5, f"{S['V']:.0f} m/s, height changed {S['alt'] - h0:+.0f} m, nose within {dp:.0f} deg of level")
        step("Turn right, then left"); h0 = S["alt"]; rc[0] = 1800; _, d1 = run(5); rc[0] = 1200; _, d2 = run(7); rc[0] = 1500; _, d3 = run(4)
        br, bl = max(x[2] for x in d1), min(x[2] for x in d2)
        res("Turns", br > 15 and bl < -15 and h0 - S["alt"] < 12 and abs(d3[-1][2]) < 6, f"banked {br:.0f} deg right and {-bl:.0f} deg left, height changed {S['alt'] - h0:+.0f} m")
        step("Low throttle for 4 seconds"); h0 = S["alt"]; rc[2] = C["low_throttle"]; _, d = run(4); rc[2] = C["cruise_throttle"]; _, d2 = run(4); mp = min(x[3] for x in d + d2)
        res("Low throttle", mp > -10, f"slowest {min(x[4] for x in d):.0f} m/s, nose dropped to {deg(mp)} deg, height changed {S['alt'] - h0:+.0f} m")
        step("Back to hover"); h0 = S["alt"]; rc[2] = 1500; mode("QHOVER"); _, d = run(12); low = min(x[1] for x in d); e = S["lean"]
        res("Transition back", h0 - low < 10 and e < 6 and S["V"] < 4, f"lost {max(0, h0 - low):.0f} m, ended {e:.0f} deg from vertical at {S['V']:.1f} m/s")
        step("Land"); mode("QLAND"); flying[0] = False
        down = [None]
        def landed():
            if S["alt"] > .5: down[0] = None
            elif down[0] is None: down[0] = S["t"]
            return not S["armed"] or (down[0] is not None and S["t"] - down[0] > 4)
        ok, d = run(40 + S["alt"] * 1.5, landed); up = S["lean"]
        if up > 45 and S["alt"] < 3: raise Crash(f"hit the ground leaning {up:.0f} deg")
        res("Landing", ok and up < 15, "touched down upright" if ok and up < 15 else f"ended at {S['alt']:.1f} m, leaning {up:.0f} deg")
    except Crash as e:
        crashed = f"{step_text}: {e}"; R.append((step_text, False, f"FAILED, {e}"))
    good = not crashed and all(r[1] for r in R)
    L = [f"{NAME} SIMULATOR TEST   parameters: {TUNE}   {time.strftime('%Y-%m-%d %H:%M')}", ""]
    L += [f"  {'PASS ' if ok else ('FAIL ' if 'FAILED' in d else 'CHECK')}  {n:<34}{d}" for n, ok, d in R]
    L += ["", "RESULT: " + ("CRASHED during " + crashed if crashed else "all steps passed" if good else "flew the whole test, but look at the lines marked CHECK"),
          "This tests the simulated aircraft only. It does not clear the real aircraft to fly."]
    step_text = L[-2]; show()
    print("\n" + "\n".join(L), flush=True)
    open("test_report.txt", "w").write("\n".join(L) + "\n")


# ---------------------------------------------------------------- repeat recorded sticks
def replay():
    """sticks.json: rows of [seconds, mode, roll, pitch, throttle, yaw], in the simulator's own stick units."""
    rows = json.load(open("sticks.json"))
    def until(sec, ok):
        t0, w0 = S["t"], time.time()
        while S["t"] < t0 + sec and not ok():
            if time.time() - w0 > sec * 3 + 20: sys.exit("The simulator stopped answering")
            poll()
        return ok()
    until(90, lambda: S["ready"]); until(3, lambda: False); mode("QHOVER"); until(1, lambda: False)
    for _ in range(15):
        arm()
        if until(2, lambda: S["armed"]): break
    if not S["armed"]: sys.exit("would not arm: " + (notes[-1] if notes else "no reason given"))
    rc[2] = C["climb_throttle"]
    if not until(60, lambda: S["alt"] > C["height_m"]): sys.exit("did not reach the starting height")
    rc[2] = 1500; until(8, lambda: False)
    t0, now, i, w0 = S["t"], None, 0, time.time(); print(f"REPLAY STARTS {t0:.3f}", flush=True)
    while S["t"] - t0 < rows[-1][0]:
        while i + 1 < len(rows) and rows[i + 1][0] <= S["t"] - t0: i += 1
        _, want, rc[0], rc[1], rc[2], rc[3] = rows[i]
        if want != now: mode(want); now = want
        poll()
        if S["alt"] < 1 or not S["armed"]: print(f"HIT THE GROUND {S['t']:.3f}", flush=True); return
        if time.time() - w0 > rows[-1][0] * 3 + 20: sys.exit("The simulator stopped answering")
    print("REPLAY DONE", flush=True)


# ---------------------------------------------------------------- manual control from the 3D view
def manual():
    global step_text
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", 9011)); s.setblocking(False)
    K, seen, climb_to, cruise, tprev = {}, 0.0, None, C["cruise_throttle"], time.time()
    step_text = "Waiting for sensors"
    print("Fly from the 3D view: http://localhost:8010   Press Ctrl+C here to quit.", flush=True)
    while True:
        poll(); now = time.time(); dt, tprev = now - tprev, now
        try:
            while True:
                c = json.loads(s.recv(2048))
                if "k" in c: K, seen = c["k"], now
                a = c.get("a")
                if a == "restart": sys.exit(42)
                if a == "takeoff":
                    if S["armed"] and S["alt"] > 3: step_text = "Already flying"
                    else: rc[2] = 1000; mode("QHOVER"); climb_to = C["height_m"]; step_text = "Arming"; arm()
                elif a == "hover": climb_to = None; mode("QHOVER"); step_text = "Hover: W/S climbs and descends, arrows move"
                elif a == "forward":
                    climb_to = None; cruise = C["cruise_throttle"]; mode("FBWA")
                    step_text = "Forward flight: W/S throttle, arrows bank and pitch" + ("  (low! climb first next time)" if S["alt"] < 30 else "")
                elif a == "land": climb_to = None; mode("QLAND"); step_text = "Landing. Slow to a hover first if you were in forward flight"
        except BlockingIOError:
            pass
        if now - seen > 1: K = {}                         # page closed or hidden: let go of the sticks
        ax = lambda p, n: (1 if K.get(p) else 0) - (1 if K.get(n) else 0)
        fwd = S["mode"] == "FBWA"
        rc[0] = 1500 + (300 if fwd else 200) * ax("right", "left")
        rc[1] = 1500 + (300 if fwd else 200) * ax("down", "up")
        rc[3] = 1500 + 200 * ax("d", "a")
        if not S["ready"]: rc[2] = 1000; continue
        if step_text == "Waiting for sensors": step_text = "Ready. Press 1 to take off"
        if climb_to and not S["armed"]:
            rc[2] = 1000
            if now % 2 < dt: arm()
        elif climb_to:
            rc[2] = C["climb_throttle"]; step_text = f"Climbing to {climb_to:.0f} m"
            if S["alt"] > climb_to or ax("w", "s"): climb_to = None; step_text = "Hover: W/S climbs and descends, arrows move"
        elif fwd:
            cruise = min(1950, max(1200, cruise + 200 * dt * ax("w", "s"))); rc[2] = cruise
        elif S["armed"]: rc[2] = 1500 + 400 * ax("w", "s")
        else: rc[2] = 1000


connect()
try: dict(auto=auto, manual=manual, replay=replay)[KIND]()
except KeyboardInterrupt: pass
