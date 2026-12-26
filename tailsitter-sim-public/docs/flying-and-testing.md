# Flying, testing and tuning

## Automatic test: `./sim auto example example`

Takes about three and a half minutes: take off, hover, stick steps, transition, cruise, turns, low throttle, back to hover, land. Each step is marked:

| Mark | Meaning |
|---|---|
| PASS | Within the limits below |
| CHECK | It flew, but outside a limit. Look at that part of the flight |
| FAIL | It hit the ground, disarmed or wouldn't arm. The test stops |

| Step | Limit for PASS |
|---|---|
| Hover hold | Height within 2 m, lean under 6 degrees |
| Hover control | Leans 8 to 30 degrees with the stick, settles under 5 |
| Transition out | Done in 15 s, loses under 10 m, nose never below -10 degrees |
| Cruise | Loses under 6 m in 8 s, nose within 5 degrees of level |
| Turns | Banks over 15 degrees each way, loses under 12 m, levels out |
| Low throttle | Nose never below -10 degrees |
| Transition back | Loses under 10 m, ends upright and slow |
| Landing | Touches down within 15 degrees of upright |

These limits are judgement calls, not a standard. They are in `sim_core/pilot.py`. Heights and throttles can be set per aircraft with `test:` in `aircraft.yaml`.

The included `example` aircraft passes every step with `example.param`, which makes it a quick check that your install works.

## Keyboard: `./sim manual example example`

Click the 3D view, then:

| Key | In hover | In forward flight |
|---|---|---|
| 1 | Arm and climb to 60 m | |
| 2 / 3 / 4 | Hover / forward flight / land | same |
| W, S | Climb, descend | Throttle up, down (stays where you leave it) |
| Left, right | Move sideways | Bank |
| Up, down | Move forward, back | Nose down, nose up |
| A, D | Spin | |
| R | Restart the flight | same |

Letting go of a key centres that stick. If you close or leave the page, the sticks centre within a second.

Drag to look around, scroll to zoom, and use the slider to rewind in slow motion.

## Typed commands: `./sim console example example`

```
mode qhover
arm throttle
rc 3 1900        climb. Type this within a few seconds of arming
rc 3 1500        hold height
mode fbwa        forward flight. Type the next line right away
rc 3 1750        cruise power
rc 1 1700        bank right. rc 1 1500 levels out
mode qhover      back to hover. Type the next line right away
rc 3 1500
param set Q_A_RAT_PIT_P 0.40
```

Changes made with `param set` last only for that flight. **Every flight starts from the parameter file**, so put changes you want to keep in a file. Mission Planner can connect too: TCP, `127.0.0.1`, port `5762`.

Extra options: `MAVPROXY_ARGS="--console --map" ./sim console example` opens MAVProxy's windows. `BRIDGE_ARGS="--wind 0 5 0" ./sim auto example` adds wind (north, east, down, in m/s).

## A tuning loop

1. Copy your current parameters into `params/`.
2. Make a small change file with `# base:` and change one or two things.
3. Run `./sim auto`, and compare its report in `results/` with the previous one.
4. **Check it isn't fragile.** Change `cg_behind_nose_m` by about 10 mm each way, then inertia and thrust by about 30%, rebuild and test again. Keep gains that survive all of them.
5. On the aircraft, start in hover. Compare that log with `./sim log` before going further.

## Before real forward flight

- Props off, disarmed, MANUAL mode, stick back: all elevon trailing edges go up.
- Measured CG matches `aircraft.yaml`, and the build report shows a positive static margin.
- No arming warnings. Don't force-arm past them.
- The simulator predicts the last real flight reasonably well. If it doesn't, find out why first.
- Transition high, with a practised way back to hover.
