#!/usr/bin/env python3
"""Measure how strongly an aircraft responds to pitch, roll and yaw commands in hover.

  ./sim log FILE.BIN [start end]     times in seconds; without them the longest hover is used

Run it on a real log and on a simulated one (results/*.BIN). If the numbers differ, adjust aircraft.yaml:
response too strong in the simulator -> raise that axis of inertia_kgm2. Hover throttle too high -> raise max_thrust_n.
"""
import sys
import numpy as np
from pymavlink import mavutil
from scipy.signal import butter, lfilter

HOVER = {17, 18, 19}      # QSTABILIZE, QHOVER, QLOITER


def main():
    log = mavutil.mavlink_connection(sys.argv[1]); R, Q, modes = [], [], []
    while True:
        x = log.recv_match(type=["RATE", "QTUN", "MODE"])
        if x is None: break
        t = x.TimeUS / 1e6; k = x.get_type()
        if k == "RATE": R.append((t, x.R, x.ROut, x.P, x.POut, x.Y, x.YOut))
        elif k == "QTUN": Q.append((t, x.ThO))
        else: modes.append((t, x.ModeNum if hasattr(x, "ModeNum") else x.Mode))
    if not R or not Q: raise SystemExit("This log has no RATE or QTUN messages. Set LOG_BITMASK to include them.")
    R, Q = np.array(R), np.array(Q)
    if len(sys.argv) >= 4: a, b = map(float, sys.argv[2:4])
    else:
        # steady hover: hover mode and throttle well above idle
        fly = np.zeros(len(Q), bool)
        for (t0, m), (t1, _) in zip(modes, modes[1:] + [(Q[-1, 0], 0)]):
            if m in HOVER: fly |= (Q[:, 0] > t0) & (Q[:, 0] < t1)
        fly &= Q[:, 1] > .1; best, s = (0, 0), None
        for i, f in enumerate(np.append(fly, False)):
            if f and s is None: s = i
            if not f and s is not None:
                if Q[i - 1, 0] - Q[s, 0] > best[1] - best[0]: best = (Q[s, 0], Q[i - 1, 0])
                s = None
        a, b = best[0] + 2, best[1] - 1
    if b - a < 5: raise SystemExit("No hover of at least 5 seconds found. Give start and end times.")
    print(f"Hover from {a:.0f} to {b:.0f} s. Hover throttle {np.median(Q[(Q[:, 0] > a) & (Q[:, 0] < b), 1]) * 100:.0f}%")
    tt = np.arange(a, b, .0025); B, A = butter(2, [.4 / 200, 9 / 200], "band")
    print("Axis    response (deg/s2 per unit command)   delay    fit (1 = perfect)")
    for name, c in (("roll", 1), ("pitch", 3), ("yaw", 5)):
        w, u = (lfilter(B, A, np.interp(tt, R[:, 0], R[:, i])) for i in (c, c + 1)); y = np.gradient(w, tt)[400::4]; best = None
        for tau in (.01, .02, .03, .05, .08, .12, .16):
            l = lfilter([.0025 / (tau + .0025)], [1, -tau / (tau + .0025)], u); X = np.c_[l, w][400::4]
            p = np.linalg.lstsq(X, y, rcond=None)[0]; r2 = 1 - np.var(y - X @ p) / np.var(y)
            if best is None or r2 > best[0]: best = (r2, tau, p[0])
        print(f"{name:6}  {best[2]:10.0f}{best[1] * 1000:32.0f} ms {best[0]:12.2f}" + ("   weak fit: fly bigger stick steps" if best[0] < .5 else ""))


main()
