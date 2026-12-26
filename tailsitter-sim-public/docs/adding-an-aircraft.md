# Swapping files and adding an aircraft

## Swap one file

**ArduPilot parameters.** Save the full parameter list from Mission Planner (Config > Full Parameter List > Save to file) into `aircraft/<name>/params/`. It appears in the menu straight away. No rebuild.

You don't need to clean the file. Each time you fly, the simulator makes its own copy without sensor calibration, IDs, radio and battery settings, and it turns off elevon servo reversal, because the simulated servos aren't mounted backwards. It finds the elevons and motors from `SERVOn_FUNCTION` (77 and 78, and 33 to 36). Your file is never changed.

To test a few changes, make a small file that builds on another one:

```
# base: example.param
Q_A_RAT_PIT_P,0.20
Q_A_RAT_PIT_D,0.006
```

**XFLR5.** In XFLR5: Plane > Current plane > Export to XML. Replace `wing.xml`, then `./sim build <name>`. It uses the main wing (both wings are assumed identical) and any fins.

**CAD.** Export the whole assembly as STEP with parts kept separate. Replace the file, set `cad: file:` in `aircraft.yaml` if the name changed, then build. CAD only affects the 3D view and a width check against XFLR5. **It does not set mass, CG or inertia.** Part numbers can change between exports, so check `elevon_parts` again.

New aircraft folders are ignored by git, so they stay private unless you run `git add -f aircraft/<name>`. If you do, keep files under 100 MB for GitHub. A STEP file shrinks a lot with `gzip cad.step`, and `.step.gz` works as it is.

## Add a new aircraft

1. **Create it:** menu 5, or `./sim new my_plane`.
2. **Add files:** put `wing.xml`, your CAD and at least one full parameter file (in `params/`) in `aircraft/my_plane/`.
3. **Fill in `aircraft.yaml`.** Replace every value marked CHANGE. See the table below.
4. **Find the elevons** (only if you use CAD): `./sim parts my_plane` lists each part and where it sits. Put the elevon numbers in `elevon_parts`.
5. **Build:** `./sim build my_plane`, and read the report it prints.
6. **Fly:** `./sim auto my_plane`.

### The build report

Fix these before flying, in the simulator or for real:

| Line | What you want |
|---|---|
| Static margin | About 5 to 10%. Near zero or negative means the nose won't settle by itself |
| Level flight | Elevons using less than half their travel |
| Thrust to weight | Comfortably above 1.6 |
| CAD width | Matches the XFLR5 span. If not, the files are probably different versions |

## What to measure, most important first

| Value in `aircraft.yaml` | How to get it | If it's wrong |
|---|---|---|
| `cg_behind_nose_m` | Balance the aircraft, ready to fly | Pitch stability is wrong, which can hide or invent a crash |
| `max_thrust_n`, `prop_diameter_m` | Thrust stand with the real prop, ESC and battery | Hover throttle and every hover gain are off |
| `max_deflection_deg` | Move the elevons and measure | Pitch and roll control in forward flight is off |
| `inertia_kgm2` | Hang it from two strings (below) | Gains look too strong or too weak |
| `time_constant_s` | Thrust stand step test | Too small hides oscillation |
| `mass_kg` | Scale | Small errors matter little |

**Inertia from two strings.** Hang the aircraft from two equal vertical strings on either side of the CG, twist it slightly about the vertical axis and time the swings:

`I = m * 9.81 * D^2 * T^2 / (16 * pi^2 * L)`

`D` is the distance between the strings, `L` their length (metres) and `T` the time for one full swing (seconds). Hang it nose-up for `ixx` (roll), wingtip-up for `iyy` (pitch) and level for `izz` (yaw).

**Motors** are assumed to sit one on each wing, each side, numbered as ArduPilot's QuadX seen from the nose: 1 lower right, 2 upper left, 3 lower left, 4 upper right. "Lower" is the belly wing in forward flight.

## Airfoils

Names are looked up in AeroSandbox's library. If one isn't found, save its coordinates as `<airfoil name>.dat` beside `wing.xml`, or point to a library name:

```yaml
airfoil_names: {"MY FOIL (12%)": "mh60"}
```

## Matching a flight log

After a real hover, compare the two:

```
./sim log real_flight.BIN
./sim log results/<simulated flight>.BIN
```

- Hover throttle too high in the simulator: raise `max_thrust_n`.
- Response too strong: raise that axis of `inertia_kgm2`.
- Forward flight doesn't match: use `aero_overrides`. Each line replaces one calculated value, so note why you added it.

Fitted numbers are not measurements. An inertia fitted to a log can hide errors in thrust or prop data, so note which values are fitted.
