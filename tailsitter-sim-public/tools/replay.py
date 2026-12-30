#!/usr/bin/env python3
"""Fly the sticks from a real flight log in the simulator, once per variation, and compare the motion.

  replay.py --log FILE.BIN --start 702.1 --end 713.2 --airframe .../airframe.json --paramfile .../flown.param --variants v.json --out DIR

The simulated aircraft first climbs to its test height, so compare height CHANGES, not heights. v.json is a list like
  [{"name": "as built"}, {"name": "CG 10 mm back", "cg_shift_mm": 10, "wing": {"cd0": 0.04}, "set": {"PTCH_RATE_P": 0.1}}]
using the names in batch.py (cg_shift_mm, thrust_x, elevon_x...), plus "wing", "motors" and "elevons" to replace airframe.json values and "set" for parameters.
"""
import argparse, concurrent.futures as cf, csv, fcntl, json, os, re, shutil, subprocess, sys, time
import numpy as np
from pymavlink import mavutil
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."); sys.path.insert(0, ROOT + "/tools")
import batch as B, params as P
HOME = os.environ.get("TSIM_HOME", os.path.expanduser("~/.tailsitter-sim")); AP = os.environ.get("ARDUPILOT_DIR", HOME + "/ardupilot")
MODES = {0: "MANUAL", 2: "STABILIZE", 5: "FBWA", 6: "FBWB", 17: "QSTABILIZE", 18: "QHOVER", 19: "QHOVER", 20: "QLAND"}      # QLOITER needs the same position fix as the real flight had, so hover instead


def sticks(path, a, b):
    """Recorded sticks as fractions of travel, then in the simulator's units: 1100 to 1900 (throttle 1000 to 2000), nothing reversed."""
    p, rows, mode, m = {}, [], None, mavutil.mavlink_connection(path)
    while True:
        x = m.recv_match(type=["PARM", "MODE", "RCIN"])
        if x is None: break
        if x.get_type() == "PARM": p[x.Name] = x.Value; continue
        t = x.TimeUS / 1e6
        if x.get_type() == "MODE": mode = x.ModeNum; continue
        if not a <= t <= b: continue
        out = []
        for name in ("ROLL", "PITCH", "THROTTLE", "YAW"):
            c = int(p.get("RCMAP_" + name, 0)); g = lambda k, d: p.get(f"RC{c}_{k}", d); v = getattr(x, f"C{c}")
            lo, hi, mid = g("MIN", 1100), g("MAX", 1900), g("TRIM", 1500)
            f = (v - lo) / (hi - lo) * 2 - 1 if name == "THROTTLE" else (v - mid) / ((hi - mid) if v > mid else (mid - lo)) if abs(v - mid) > g("DZ", 30) else 0
            out.append(round(1500 + (500 if name == "THROTTLE" else 400) * max(-1, min(1, f)) * (-1 if g("REVERSED", 0) else 1)))
        rows.append([round(t - a, 3), MODES.get(mode, "QHOVER"), *out])
    if not rows: raise SystemExit("No stick data between those times")
    return rows


def fly(k, v, slot, o, air, par, ch, st):
    d = f"{o.out}/{k:02d}"; shutil.rmtree(d, ignore_errors=True); os.makedirs(d); inst = slot + 1; here = []
    a = B.vary(air, {**{q: 1.0 if q.endswith("_x") else 0.0 for q in B.draw(0, 0)}, **{q: x for q, x in v.items() if q in B.draw(0, 0)}})
    a["wings"].update(v.get("wing", {})); a["motors"].update(v.get("motors", {})); a["elevons"].update(v.get("elevons", {}))
    for s in a["wings"].get("sections", []): s["cm0"] += v.get("cm0_add", 0)
    json.dump(a, open(d + "/airframe.json", "w"), indent=1); json.dump(st, open(d + "/sticks.json", "w"))
    open(d + "/sim.parm", "w").write("".join(f"{q} {x:.7g}\n" for q, x in {**par, **v.get("set", {})}.items()))
    def start(cmd, log, **q): here.append(subprocess.Popen(cmd, cwd=d, stdout=open(f"{d}/{log}", "w"), stderr=subprocess.STDOUT, **q)); return here[-1]
    try:
        start([HOME + "/env-run/bin/python", ROOT + "/sim_core/jsbsim_bridge.py", "--airframe", "airframe.json", "--channels", json.dumps(ch), "--port", str(9002 + 10 * inst), "--log", "true_motion.csv",
               "--wind", *[str(x) for x in v.get("wind", (0, 0, 0))]], "bridge.log"); time.sleep(1.5)
        start([AP + "/build/sitl/bin/arduplane", "--model", "JSON:127.0.0.1", "--speedup", str(o.speedup), "--instance", str(inst), "--home", "51.05,-114.07,1045,0", "--defaults", AP + "/Tools/autotest/default_params/quadplane.parm,sim.parm"], "arduplane.log")
        start([HOME + "/env-ap/bin/python", ROOT + "/sim_core/pilot.py", "replay", "airframe.json", v["name"]], "pilot.log", env={**os.environ, "TSIM_PORT": str(5760 + 10 * inst)}).wait(400)
    except subprocess.TimeoutExpired: pass
    finally:
        for q in reversed(here):
            if q.poll() is None: q.terminate()
            try: q.wait(5)
            except subprocess.TimeoutExpired: q.kill(); q.wait()
    log = open(d + "/pilot.log").read(); m = re.search(r"REPLAY STARTS ([\d.]+)", log)
    if not m: return dict(name=v["name"], error=log.strip()[-150:] or "no output")
    r = np.genfromtxt(d + "/true_motion.csv", delimiter=",", names=True, invalid_raise=False); t = r["t"] - float(m[1]); g = lambda q: np.interp(T, t, r[q])
    end = re.search(r"HIT THE GROUND ([\d.]+)", log); T = np.arange(0, (float(end[1]) - float(m[1]) if end else st[-1][0]), .05)
    np.savez(d + "/run.npz", t=T, pitch=g("pitch"), roll=g("roll"), speed=g("airspeed"), height=-g("d") + np.interp(0, t, r["d"]), elev=(g("elevL") + g("elevR")) / 2, q=np.degrees(g("q")), thrust=sum(g(f"T{i}") for i in range(1, 5)))
    return dict(name=v["name"], ground=bool(end))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); a = ap.add_argument
    for k in ("log", "airframe", "paramfile", "variants", "out"): a("--" + k, required=True)
    a("--start", type=float, required=True); a("--end", type=float, required=True); a("--jobs", type=int, default=4); a("--speedup", type=float, default=1)
    o = ap.parse_args(); o.out = os.path.abspath(o.out); os.makedirs(o.out, exist_ok=True); os.makedirs(HOME + "/state/batch", exist_ok=True); held = open(HOME + "/state/batch/lock", "w")
    try: fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError: raise SystemExit("PROBLEM: a batch is running, and both use the same ports")
    st = sticks(o.log, o.start, o.end); air = json.load(open(o.airframe)); par, ch = P.convert(P.read(o.paramfile)); V = json.load(open(o.variants)); res = [None] * len(V)
    with cf.ThreadPoolExecutor(o.jobs) as ex:
        free = list(range(o.jobs))
        def one(k):
            s = free.pop(0)
            try: res[k] = fly(k, V[k], s, o, air, par, ch, st)
            finally: free.append(s)
            print(res[k], flush=True)
        for f in [ex.submit(one, k) for k in range(len(V))]: f.result()
    json.dump(res, open(o.out + "/results.json", "w"), indent=1)


if __name__ == "__main__": main()
