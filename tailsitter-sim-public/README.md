# Tailsitter simulator

Flies a quadrotor biplane tailsitter in simulation, using the real ArduPlane code, before you risk the aircraft. You give it three things and can swap any of them:

| What | File | Where it comes from |
|---|---|---|
| Shape for the 3D view | `cad.step` or `.stl` | Your CAD program |
| Wing and fins, for the aerodynamics | `wing.xml` | XFLR5 |
| Autopilot settings | `params/*.param` | Mission Planner or QGroundControl |

A short `aircraft.yaml` holds what those files don't: mass, CG, inertia, motors, props and elevons.

> **Simulator only.** Passing here does not clear the real aircraft to fly. The included `example` aircraft is made up: its shape, mass and parameters don't come from any real aircraft. **Never load its parameters on real hardware.**

## Start (Windows)

1. Double-click **`tailsitter-sim.bat`**. The first time, type the name of your Ubuntu (WSL) system.
2. Choose **7** to install.
3. Double-click it again and choose **1** for an automatic test flight, or **2** to fly it yourself.

The 3D view opens at <http://localhost:8010>. On Linux, run `./sim` instead of the `.bat` file.

## Start (Mac)

You need Apple's Command Line Tools (`xcode-select --install`) and Python 3.10 to 3.12 (`brew install python@3.12`). Then:

```
./sim install
./sim auto example example
```

The install needs about 2 GB, plus 1.5 GB more the first time you build an aircraft. Tested on an Apple M2 with macOS 26.5.

## Everyday use

| I want to | Menu | Command |
|---|---|---|
| Test some parameters automatically | 1 | `./sim auto example example` |
| Fly many randomized flights, for example overnight | | `./sim batch example example --hours 8 --jobs 5` |
| Fly with the keyboard | 2 | `./sim manual example example` |
| Fly by typing MAVProxy commands | 3 | `./sim console example example` |
| **Try a new parameter file** | 1 or 2 | Save it in `aircraft/example/params/`, then pick it by name |
| **Swap the XFLR5 or CAD file** | 4 | Replace it in `aircraft/example/`, then `./sim build example` |
| Add another aircraft | 5 | `./sim new my_plane` |
| Compare a flight log with the simulator | | `./sim log FILE.BIN` |

Reports and `.BIN` logs are saved in `results/`. Parameter files need no rebuild.

**Your own aircraft stay private.** Git ignores everything in `aircraft/` except `example` and `_template`, and all of `results/`. To publish one on purpose, use `git add -f aircraft/<name>`.

## What's in here

```
aircraft/example/    one folder per aircraft
  aircraft.yaml      mass, CG, motors, elevons, and which files to use
  wing.xml           XFLR5 export
  cad.step           CAD, optional (.step, .stp or .stl, plain or .gz). The example has none
  params/            ArduPilot parameter files, as many as you like
  generated/         made by "build". Don't edit
sim_core/            physics bridge, pilot, 3D view
tools/               CAD, XFLR5, parameter and log tools
docs/                the guides below
tests/               ./sim test
sim                  the command that runs everything
```

## Guides

- [Swapping files and adding an aircraft](docs/adding-an-aircraft.md)
- [Flying, testing and tuning](docs/flying-and-testing.md)
- [How the model works, and what it can't tell you](docs/how-it-works.md)
- [Problems and fixes](docs/troubleshooting.md)
