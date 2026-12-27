# Problems and fixes

| What you see | What to do |
|---|---|
| Install sits still for minutes | Normal while it downloads. If the window title says "Select", press Esc |
| `Error: Timeout was reached` or `systemd user session` warnings | Harmless if the install carries on to the next step |
| `INSTALL STOPPED` | Run the install again. It continues from what's already done |
| Wrong Ubuntu system chosen | Delete `distro.txt` and open the `.bat` file again |
| The 3D page doesn't load | Check that the simulator window is still open, then reload <http://localhost:8010> |
| 3D view says "Waiting" | Give it 10 seconds. Then look at `bridge.log` in `~/.tailsitter-sim/state/<aircraft>/<params>/` |
| Aircraft just sits there | It waits for you. In manual flight press 1 once it says Ready |
| Keys do nothing | Click the 3D view first. Keys only work in manual flight |
| `would not arm` | The report gives the reason. `arduplane.log` in the state folder has more |
| `no output for: elevon_left...` | The parameter file is only a list of changes. Add `# base: full_file.param` as its first line |
| `Airfoil ... isn't in the built-in library` | See "Airfoils" in [adding-an-aircraft.md](adding-an-aircraft.md) |
| "files look newer than its last build" | Run `./sim build <aircraft>` if you changed something. After a fresh download you can ignore it |
| 3D model lies on its side or is upside down | Change `nose_axis` and `up_axis` under `cad:`, then build |
| Elevons don't move, or the wrong part moves | Update `elevon_parts` using `./sim parts <aircraft>`, then build |
| Only one can run at a time | Starting a flight closes any other flight, except a batch: stop that first |
| `ArduPlane did not build` | The last lines of the build are shown, and all of them are in `~/.tailsitter-sim/build.log` |
| Mac: `'type_traits' file not found` | The Command Line Tools have an incomplete copy of the C++ headers. `./sim install` works around it. If it can't, reinstall the tools |

If you're stuck, keep the last 20 lines of the window and the files in the state folder.
