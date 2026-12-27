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

## Many flights at once: `./sim batch example example --runs 20`

One flight shows that the aircraft can pass. A batch shows how often it does when the aircraft isn't quite what you think it is. Every flight changes the CG, mass, inertia, thrust, motor and servo lag, elevon effect and wind by random amounts. The ranges are at the top of `tools/batch.py`. They are assumptions, so set them to match how well you know your aircraft.

| Option | Meaning |
|---|---|
| `--runs 20` or `--hours 8` | How many flights, or how long |
| `--jobs 6` | Flights at the same time (default 2). 6 suits an M2 MacBook with 8 cores and leaves it usable |
| `--seed 1` | Same seed, same variations |
| `--only 17 --seed 1` | Fly number 17 again. Give the seed of the batch it came from |
| `--keep 100` | Keep the logs of at most this many problem flights, about 10 MB each |

Run 0 is always the unchanged aircraft in still air. Results go to `results/<date>_batch_<aircraft>_<params>/`: `summary.txt` has the counts, spread, worst case and what the problem flights had in common, and `runs.csv` has every flight. Both are updated after each flight, so stopping early with Ctrl+C loses nothing.

- **How many jobs?** `sim_speed` in `runs.csv` is simulated time per real time. Use fewer jobs if it is well below 1. Six identical flights at full speed gave identical results, but when the same flights were repeated at 0.55 and 0.78, two of the seven compared ended the return to hover differently. Refly a borderline result with `--only` before relying on it.
- **Leave it alone while it runs.** `./sim auto`, `manual` and `console` refuse to start during a batch, because they would stop its flights.
- **On a Mac** the batch keeps the computer awake, but closing the lid still puts it to sleep.
- It stops by itself with less than 5 GB of disk space left, or if the simulator fails four times in a row.
- Repeating a run gives the same variations, not an identical flight: the sensor noise and timing differ slightly.

## Repeat a real flight: `tools/replay.py`

Flies the sticks and modes from a real log on several versions of the simulated aircraft. If none of them behaves like the real one, the model is missing something. If one does, that is a clue, not proof.

```
~/.tailsitter-sim/env-ap/bin/python tools/replay.py --log FLIGHT.BIN --start 700 --end 712 --airframe aircraft/NAME/generated/airframe.json --paramfile aircraft/NAME/params/FILE.param --variants variants.json --out results/replay
```

The top of the file describes `variants.json`. Check a match against a part of the flight you didn't use to find it.

## Before real forward flight

- Props off, disarmed, MANUAL mode, stick back: all elevon trailing edges go up.
- Measured CG matches `aircraft.yaml`, and the build report shows a positive static margin.
- No arming warnings. Don't force-arm past them.
- The simulator predicts the last real flight reasonably well. If it doesn't, find out why first.
- Transition high, with a practised way back to hover.
