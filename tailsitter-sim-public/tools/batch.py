#!/usr/bin/env python3
"""Repeat the automatic test flight with randomized aircraft and wind. Started by ./sim batch

  ./sim batch [aircraft] [params] --runs 20            a fixed number of flights
  ./sim batch [aircraft] [params] --hours 8            keep going until the time is up
  ./sim batch [aircraft] [params] --only 17 --seed 1   repeat one flight exactly as varied before

Run 0 is always the unchanged aircraft in still air. Results are saved after every flight, so stopping early loses nothing.
"""
import argparse, concurrent.futures as cf, copy, csv, fcntl, glob, json, math, os, re, shutil, signal, subprocess, sys, threading, time
import numpy as np
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."); sys.path.insert(0, ROOT + "/tools")
import params as P

# How far each value may be off. These ranges are ASSUMED, not measured: change them to match how well you know your aircraft.
SPREAD = dict(cg_shift_m=.010, mass=.10, inertia=.30, thrust=.15, motor_lag=.50, servo_lag=.50, elevon_effect=.25, wind_ms=6.0, wind_down_ms=.5)
MIN_FREE_GB = 5
stop, procs, lock = threading.Event(), set(), threading.Lock()


def draw(seed, i):
    """The variations for run i. The same seed and run number always give the same values."""
    r = np.random.default_rng([seed, i]); S = SPREAD; u = lambda k: float(r.uniform(-S[k], S[k]))
    v = dict(cg_shift_mm=u("cg_shift_m") * 1000, mass_x=1 + u("mass"), ixx_x=1 + u("inertia"), iyy_x=1 + u("inertia"), izz_x=1 + u("inertia"), thrust_x=1 + u("thrust"),
             motor_lag_x=1 + u("motor_lag"), servo_lag_x=1 + u("servo_lag"), elevon_x=1 + u("elevon_effect"))
    w, d = float(r.uniform(0, S["wind_ms"])), float(r.uniform(0, 2 * math.pi))
    v.update(wind_n=w * math.cos(d), wind_e=w * math.sin(d), wind_d=u("wind_down_ms"))
    if i == 0: v = {k: 1.0 if k.endswith("_x") else 0.0 for k in v}
    return {k: round(x, 4) for k, x in v.items()}


def vary(air, v):
    a = copy.deepcopy(air); d = v["cg_shift_mm"] / 1000           # positive: CG further back, so everything else sits further forward of it
    a["wings"]["cg_x_from_root_le_m"] += d; a["fins"]["x_m"] += d; a["tail_contact_x_m"] += d
    for p in a["motors"]["position_m"]: p[0] += d
    a["mass_kg"] *= v["mass_x"]
    for k in ("ixx", "iyy", "izz"): a["inertia_kgm2"][k] *= v[k + "_x"]
    a["motors"]["max_rev_per_s"] *= math.sqrt(v["thrust_x"]); a["motors"]["time_constant_s"] *= v["motor_lag_x"]      # thrust goes with speed squared
    a["elevons"]["servo_time_constant_s"] *= v["servo_lag_x"]
    for k in ("cl_per_rad", "cm_per_rad"): a["elevons"][k] *= v["elevon_x"]
    return a


def fly(o, air, ch, i, slot, out):
    v = draw(o.seed, i); d = os.path.join(o.state, f"slot{slot}"); shutil.rmtree(d, ignore_errors=True); os.makedirs(d); t0 = time.time()
    json.dump(vary(air, v), open(d + "/airframe.json", "w"), indent=1); inst = slot + 1                               # instance 0 is left for ./sim auto
    here = []

    def start(cmd, log, **k):
        q = subprocess.Popen(cmd, cwd=d, stdout=open(f"{d}/{log}", "w"), stderr=subprocess.STDOUT, **k); here.append(q)
        with lock: procs.add(q)
        return q
    try:
        start([sys.executable, ROOT + "/sim_core/jsbsim_bridge.py", "--airframe", "airframe.json", "--channels", json.dumps(ch), "--port", str(9002 + 10 * inst), "--log", "true_motion.csv",
               "--wind", str(v["wind_n"]), str(v["wind_e"]), str(v["wind_d"])], "bridge.log")
        time.sleep(1.5)
        start([o.arduplane, "--model", "JSON:127.0.0.1", "--speedup", str(o.speedup), "--instance", str(inst), "--home", "51.05,-114.07,1045,0", "--defaults", o.defaults], "arduplane.log")
        pilot = start([o.appy, ROOT + "/sim_core/pilot.py", "auto", "airframe.json", o.params], "pilot.log", env={**os.environ, "TSIM_PORT": str(5760 + 10 * inst)})
        end = time.time() + 1500
        while pilot.poll() is None and time.time() < end and not stop.is_set(): time.sleep(.5)
        took = time.time() - t0 - 1.5
    finally:
        for q in reversed(here):
            if q.poll() is None: q.terminate()
            try: q.wait(5)
            except subprocess.TimeoutExpired: q.kill(); q.wait()
            with lock: procs.discard(q)
    if stop.is_set(): return None
    f = d + "/test_report.txt"; text = open(f).read() if os.path.exists(f) else ""
    steps = {n.strip(): (k, s) for k, n, s in re.findall(r"^  (PASS|CHECK|FAIL)\s+(.{34})(.*)$", text, re.M)}
    m = re.search(r"^RESULT: (.*)$", text, re.M); how = m[1] if m else "no report: the simulator itself failed"
    # keep "the aircraft crashed" apart from "the simulator broke", so tool trouble is never counted as a flight result
    broke = not m or "simulator stopped answering" in how
    res = "ERROR" if broke else "CRASH" if "CRASHED" in how else "PASS" if how == "all steps passed" else "CHECK"
    num = lambda step, pat: (lambda q: float(q[1]) if q else "")(re.search(pat, steps.get(step, ("", ""))[1]))
    try: flown = float(open(d + "/true_motion.csv").read().rstrip().rsplit("\n", 1)[1].split(",")[0])       # simulated seconds
    except (OSError, IndexError, ValueError): flown = 0.0
    row = dict(run=i, result=res, **v, hover_lean_deg=num("Hover hold", r"up to ([\d.]+)"), transition_s=num("Transition out", r"took ([\d.]+)"), out_lost_m=num("Transition out", r"lost (\d+)"),
               out_nose_deg=num("Transition out", r"dropped to (-?\d+)"), cruise_nose_deg=num("Cruise", r"nose within ([\d.]+)"), back_lost_m=num("Transition back", r"lost (\d+)"), problem="; ".join(f"{n}: {s}" for n, (k, s) in steps.items() if k != "PASS") or ("" if res == "PASS" else how),
               minutes=round((time.time() - t0) / 60, 1),
               sim_speed=round(flown / max(took, 1), 2))             # simulated seconds per real second. Well under --speedup means the computer can't keep up, and borderline flights may end differently
    with lock:                                                   # logs are large, so keep only the flights worth looking at, and only so many
        keep = i == 0 or o.only is not None or (res != "PASS" and o.kept < o.keep)
        if keep and i != 0: o.kept += 1
    if keep:
        k = f"{out}/run{i:04d}_{res}"; os.makedirs(k, exist_ok=True)
        for g in ("airframe.json", "test_report.txt", "true_motion.csv", "*.log", "logs/*.BIN"):
            for f in glob.glob(f"{d}/{g}"): shutil.copy(f, k)
    return row


def summary(o, rows, note=""):
    n = len(rows); c = {k: sum(r["result"] == k for r in rows) for k in ("PASS", "CHECK", "CRASH", "ERROR")}; flown = n - c["ERROR"]
    L = [f"BATCH OF {n} SIMULATED FLIGHTS   {o.aircraft} / {o.params}   seed {o.seed}   {time.strftime('%Y-%m-%d %H:%M')}", ""]
    if note: L += [note, ""]
    L += [f"  Passed every step       {c['PASS']}", f"  Flew, outside a limit   {c['CHECK']}", f"  Crashed                 {c['CRASH']}", f"  Simulator error         {c['ERROR']}   (not flight results)"]
    if flown and not c["CRASH"]: L += [f"  No crash in {flown} flights still allows a crash rate up to about {min(100, 300 / flown):.0f}% (95% confidence), for these ranges only"]
    L += ["", "Spread                                    best    median     worst   worst run"]
    for k, t, bad in (("hover_lean_deg", "Lean while holding hover (deg)", 1), ("transition_s", "Time to forward flight (s)", 1), ("out_lost_m", "Height lost going to forward (m)", 1), ("out_nose_deg", "Lowest nose angle after it (deg)", -1), ("cruise_nose_deg", "Nose away from level in cruise (deg)", 1), ("back_lost_m", "Height lost going to hover (m)", 1)):
        q = sorted(((r[k] * bad, r["run"]) for r in rows if r[k] != "" and r["result"] != "ERROR"))
        if q: L += [f"  {t:<36}{q[0][0] * bad + 0:>8g}{float(np.median([x[0] for x in q])) * bad + 0:>10g}{q[-1][0] * bad + 0:>10g}{q[-1][1]:>8}"]
    bad = [r for r in rows if r["result"] != "PASS"]
    if bad: L += ["", f"Flights to look at (logs are in the run folders. If one has none, fly it again with --only N --seed {o.seed}):"] + [f"  run {r['run']:<5}{r['result']:<6} {r['problem'][:170]}" for r in sorted(bad, key=lambda r: ("CRASH", "CHECK", "ERROR").index(r["result"]))[:40]]
    a, b = [r for r in rows if r["result"] == "PASS"], [r for r in rows if r["result"] in ("CHECK", "CRASH")]
    if len(a) >= 5 and len(b) >= 5:
        L += ["", "What the problem flights had in common (average, passed vs problem):"]; k0 = [k for k in draw(0, 1) if k not in ("wind_n", "wind_e", "wind_d")]
        g = lambda R: {**{k: np.array([r[k] for r in R]) for k in k0}, "wind_ms": np.array([math.hypot(r["wind_n"], r["wind_e"]) for r in R])}; A, B = g(a), g(b)
        gap = {k: (B[k].mean() - A[k].mean()) / (np.std(np.r_[A[k], B[k]]) + 1e-9) for k in A}
        L += [f"  {k:<16}{A[k].mean():>8.2f}{B[k].mean():>8.2f}" for k in sorted(gap, key=lambda k: -abs(gap[k]))[:4]]
    L += ["", "Varied (assumed ranges, +/-): " + ", ".join(f"{k} {v:g}" for k, v in SPREAD.items() if not k.startswith("wind")) + f". Steady wind 0 to {SPREAD['wind_ms']:g} m/s, any direction",
          "Not covered: gusts, sensor dropouts, extra latency, battery sag, motor or servo failure, failsafes, vibration, flexing.", "This tests the simulated aircraft only. It does not clear the real aircraft to fly."]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(prog="./sim batch"); a = ap.add_argument
    for k in ("airframe", "paramfile", "arduplane", "appy", "defaults", "state", "aircraft", "params"): a("--" + k, required=True, help=argparse.SUPPRESS)
    a("--runs", type=int, help="number of flights (default 20)"); a("--hours", type=float, help="fly until this many hours have passed"); a("--jobs", type=int, default=2, help="flights at the same time")
    a("--seed", type=int, default=1); a("--only", type=int, help="fly just this run number again"); a("--speedup", type=float, default=1)
    a("--keep", type=int, default=100, help="keep the logs of at most this many problem flights, about 10 MB each (default 100)")
    o = ap.parse_args(); o.kept = 0; air = json.load(open(o.airframe))
    if o.jobs < 1 or (o.runs is not None and o.runs < 1) or (o.hours is not None and o.hours <= 0): ap.error("--jobs, --runs and --hours must be above zero")
    os.makedirs(o.state, exist_ok=True); held = open(o.state + "/lock", "w")
    try: fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)            # two batches would use the same ports and folders
    except OSError: raise SystemExit("PROBLEM: another batch is already running")
    p, ch = P.convert(P.read(o.paramfile)); sim = o.state + "/sim.parm"
    open(sim, "w").write("".join(f"{k} {v:.7g}\n" for k, v in p.items())); o.defaults += "," + sim
    out = os.path.join(ROOT, "results", time.strftime("%Y-%m-%d_%H%M%S_batch_") + f"{o.aircraft}_{o.params}"); os.makedirs(out); out = os.path.realpath(out)
    end = time.time() + o.hours * 3600 if o.hours else None; last = o.runs or (10 ** 9 if o.hours else 20); rows, note, i, broken = [], "", 0, 0; todo = [o.only] if o.only is not None else None
    for s in (signal.SIGINT, signal.SIGTERM): signal.signal(s, lambda *_: stop.set())
    print(f"Results: {out}\nStop any time with Ctrl+C. Finished flights are kept.", flush=True)
    with cf.ThreadPoolExecutor(o.jobs) as ex:
        free, busy = list(range(o.jobs)), {}
        while True:
            while free and not stop.is_set() and not note:
                if todo is not None: n = todo.pop() if todo else None
                else: n = i if i < last and not (end and time.time() > end) else None
                if n is None: break
                if shutil.disk_usage(out).free < MIN_FREE_GB * 1e9: note = f"STOPPED EARLY: less than {MIN_FREE_GB} GB of disk space left"; break
                s = free.pop(0); busy[ex.submit(fly, o, air, ch, n, s, out)] = s; i += 1
            if not busy: break
            for f in cf.wait(busy, return_when=cf.FIRST_COMPLETED)[0]:
                free.append(busy.pop(f))
                try: r = f.result()
                except Exception as e: print(f"  {time.strftime('%H:%M')}  a flight could not be run: {e!r}", flush=True); broken += 1; r = None
                if broken >= 4: note = "STOPPED EARLY: four flights could not be run. See the messages above"
                if r is None: continue
                rows.append(r); rows.sort(key=lambda r: r["run"])
                with open(out + "/runs.csv", "w", newline="") as h: w = csv.DictWriter(h, r.keys()); w.writeheader(); w.writerows(rows)
                print(f"  {time.strftime('%H:%M')}  run {r['run']:<4} {r['result']:<6} {r['minutes']} min  {r['problem'][:110]}", flush=True)
                if len(rows) >= 4 and all(r["result"] == "ERROR" for r in rows[-4:]): note = "STOPPED EARLY: the simulator failed four times in a row. See the logs in the ERROR folders"
                open(out + "/summary.txt", "w").write(summary(o, rows, note))
    if not rows: print("No flights finished"); return
    if stop.is_set(): note = "Stopped by the user"
    s = summary(o, rows, note); open(out + "/summary.txt", "w").write(s); print("\n" + s + f"\nSaved in {out}")


if __name__ == "__main__": main()
