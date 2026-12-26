# How it works

```
ArduPlane (real autopilot code) --motor and servo commands--> jsbsim_bridge.py --forces--> JSBSim
              ^                                                     |                        |
              +---------- simulated sensors, 1200 times a second ---+------- motion ---------+
                                                                    |
                                                                    +--> 3D view in the browser
```

- **ArduPlane 4.7.3** runs unmodified. Modes, PIDs, Q Assist and mixing behave as on the flight controller.
- **`sim_core/jsbsim_bridge.py`** calculates the forces: 36 strips per wing with lift, drag and moment, propwash over the strips behind each prop, a flat-plate model past the stall, fins, thrust that falls with airspeed, and motor and servo lag.
- **JSBSim** turns forces into motion, and handles gravity, air density and ground contact. Its own aerodynamics aren't used, because it has no ready-made propwash or post-stall model for this kind of aircraft.

## What "build" calculates

| Value | From |
|---|---|
| Lift slope, zero-lift angle, induced drag, neutral point | AeroSandbox vortex lattice, both wings together |
| Nose-down moment, stall angle, base drag, elevon effect | NeuralFoil, for your airfoils at cruise speed |
| Strip sizes and positions, fins | XFLR5 file |
| Everything else | `aircraft.yaml` |

## What it can't tell you

- It is only as good as `aircraft.yaml`. CG, thrust, prop data and elevon throw matter most, and guesses there can hide or invent problems.
- If you need a large `aero_overrides` value to match a flight log, it is probably hiding another error.
- Transition and stall are the least certain parts.
- Not modelled: vibration, flexing, sensor noise beyond ArduPilot's defaults, battery sag, ESC faults, the wings disturbing each other's air past the stall.
- Both wings are assumed identical, with no stagger and equal incidence.

Trust it most for signs, modes and comparing two settings. Trust it least for exact numbers.

## Changing the code

- `./sim test` checks motor and elevon directions and parameter handling. Run it after any change to `sim_core/` or `tools/`.
- The 3D view's source is `sim_core/viewer/viewer.src.js`. After editing it: `cd sim_core/viewer && npm install && npm run build`.
- Installed tools and flight state live in `~/.tailsitter-sim`, outside the repo. Set `ARDUPILOT_DIR` to use another ArduPilot build.
