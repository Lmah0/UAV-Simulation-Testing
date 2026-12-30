#!/usr/bin/env python3
"""Turn a real ArduPilot parameter file into one the simulator can use.

Accepts Mission Planner / QGroundControl style files: NAME,VALUE or NAME VALUE.
A file may start with "# base: other.param": it then only lists what differs from that file.
Prints the servo channels it found, as JSON, for the bridge.
"""
import json, os, re, sys

# Tied to one physical flight controller, its sensors, radio or battery. Meaningless in the simulator.
DROP = re.compile(r"^(COMPASS|INS_|BATT|GPS|SERIAL|BRD|CAN|BARO|AHRS|NTF|LOG|ARSPD|STAT|SYSID|MAV|SR\d|OSD|VTX|FENCE|RALLY|MIS_|EK|SID|TERR|RNG|"
                  r"CAM|MNT|RSSI|ARMING|GND|FORMAT|SCR|RC_|RC\d|FLTMODE|SIM|HEAT|DEV|INITIAL|EAHRS|ADSB|AVD|RPM|ICE|FLOW|KDE|ESC|SERVO_|TEMP|"
                  r"RELAY|CUST|DID|FRSKY|MSP|NMEA|TUNE|BTN|PRX|GEN|EFI|AIS|FILT|LAND|FWD|Q_AUTO|CRASH|DSP|THR_FA|THR_FS)")
KEEP = {"INS_GYRO_FILTER", "INS_ACCEL_FILTER"}      # filter lag affects tuning, so these stay
LOADED = .86                                        # battery voltage in flight, as a fraction of Q_M_BAT_VOLT_MAX
FORCE = {"ARSPD_USE": 1, "THR_FAILSAFE": 0}         # simulated airspeed sensor, no RC receiver


def read(path, seen=()):
    path = os.path.abspath(path)
    if path in seen: raise SystemExit(f"{path}: '# base:' files refer to each other in a circle")
    if not os.path.exists(path): raise SystemExit(f"Parameter file not found: {path}")
    out = {}
    for n, line in enumerate(open(path, encoding="utf-8-sig", errors="replace"), 1):
        line = line.strip()
        b = re.match(r"#\s*base:\s*(.+)$", line, re.I)
        if b: out.update(read(os.path.join(os.path.dirname(path), b.group(1).strip()), (*seen, path))); continue
        line = line.split("#")[0].strip()
        if not line: continue
        f = [x for x in re.split(r"[,\s]+", line) if x]
        if len(f) >= 5 and f[0].isdigit() and f[1].isdigit(): f = f[2:4]    # QGroundControl: sysid compid NAME VALUE type
        try: out[f[0].upper()] = float(f[1])
        except (IndexError, ValueError): raise SystemExit(f"{path}, line {n}: can't read '{line}'. Expected NAME,VALUE")
    return out


def convert(p):
    out = {k: v for k, v in p.items() if k in KEEP or not DROP.match(k)}
    out.update(FORCE)
    if p.get("BATT_MONITOR", 0) > 0 and p.get("Q_M_BAT_VOLT_MAX", 0) > 0:
        # the aircraft raises its motor commands as the battery sags, which also raises the real hover gains: give it a battery under load
        out.update(BATT_MONITOR=4, SIM_BATT_VOLTAGE=round(LOADED * p["Q_M_BAT_VOLT_MAX"], 2))
    ch, motors = {}, {}
    for k, v in p.items():
        m = re.match(r"SERVO(\d+)_FUNCTION$", k)
        if not m: continue
        n, v = int(m[1]), int(v)
        if v in (77, 78):
            ch.setdefault("elevon_left" if v == 77 else "elevon_right", n)
            out[f"SERVO{n}_REVERSED"] = 0           # reversal undoes how a real servo is mounted; the simulated one isn't
        elif 33 <= v <= 36: motors[v] = n
    if len(motors) == 4: ch["motors"] = [motors[i] for i in range(33, 37)]
    missing = [x for x in ("elevon_left", "elevon_right", "motors") if x not in ch]
    if missing:
        raise SystemExit("These parameters have no output for: " + ", ".join(missing) + ".\nThe simulator needs SERVOn_FUNCTION 77 and 78 (elevons) and "
                         "33 to 36 (motors 1 to 4). A file with only changes needs a first line like '# base: flown.param'")
    if any(n > 16 for n in (ch["elevon_left"], ch["elevon_right"], *ch["motors"])): raise SystemExit("Only outputs 1 to 16 are supported")
    return out, ch


if __name__ == "__main__":
    src, dst = sys.argv[1:3]
    out, ch = convert(read(src))
    with open(dst, "w") as f:
        f.write(f"# Simulator copy of {os.path.basename(src)}. DO NOT load on a real aircraft.\n")
        f.writelines(f"{k} {v:.7g}\n" for k, v in out.items())
    print(json.dumps(ch))
