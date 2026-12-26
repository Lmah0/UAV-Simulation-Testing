#!/usr/bin/env python3
"""Build a simulator aircraft from aircraft/<name>/aircraft.yaml, an XFLR5 plane file and (optionally) CAD.

  build.py aircraft/example            writes generated/airframe.json, mesh.json, mesh.bin and report.txt
  build.py aircraft/example --parts    lists the CAD parts, to help pick out the elevons
"""
import glob, gzip, json, math, os, re, sys, tempfile
import xml.etree.ElementTree as ET
import numpy as np, yaml
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim_core"))
RHO = 1.1
notes = []


def die(m): raise SystemExit("\nPROBLEM: " + m)
def note(m): notes.append(m)


# ------------------------------------------------------------------ XFLR5
def read_xflr5(path):
    try: root = ET.parse(path).getroot()
    except ET.ParseError as e: die(f"{path} is not a readable XML file ({e}). In XFLR5 use Plane > Current plane > Export to XML.")
    plane = root.find("Plane")
    if plane is None: die(f"{path} has no <Plane>. Export the plane definition, not an analysis.")
    u = float(root.findtext("Units/length_unit_to_meter", "1"))
    tx = lambda e, n, d="0": (e.findtext(n) or d).strip()
    yes = lambda e, n: tx(e, n, "false").lower() == "true"
    main, fins = None, []
    for w in plane.findall("wing"):
        pos = [float(v) * u for v in tx(w, "Position", "0,0,0").split(",")]
        S = [dict(y=float(tx(s, "y_position")) * u, c=float(tx(s, "Chord")) * u, x=float(tx(s, "xOffset")) * u, twist=float(tx(s, "Twist")),
                  dihedral=float(tx(s, "Dihedral")), foil=tx(s, "Right_Side_FoilName")) for s in w.iter("Section")]
        if yes(w, "isFin"):
            h = S[-1]["y"] - S[0]["y"]; area = xq = c2 = 0.0
            for a, b in zip(S, S[1:]):
                t = np.linspace(0, 1, 21); c = a["c"] + (b["c"] - a["c"]) * t; x = a["x"] + (b["x"] - a["x"]) * t; dy = b["y"] - a["y"]
                area += np.trapezoid(c, t) * dy; xq += np.trapezoid(c * (x + c / 4), t) * dy; c2 += np.trapezoid(c * c, t) * dy
            fins.append(dict(y=[-abs(pos[1]), abs(pos[1])] if yes(w, "isDoubleFin") and pos[1] else [pos[1]], x_qc=pos[0] + xq / area, area=area, chord=c2 / area, height=h))
        elif tx(w, "Type") == "MAINWING" or main is None:
            main = dict(sections=S, tilt=float(tx(w, "Tilt_angle")), x0=pos[0])
        else: note(f"Ignored '{tx(w, 'Name')}': only main wings and fins are modelled")
    if main is None: die("No main wing found in the XFLR5 file")
    if any(abs(s["twist"]) > .01 for s in main["sections"]): note("The wing has twist. It is included in the lift and moment calculation, but not strip by strip, so tip stall is approximate")
    if any(abs(s["dihedral"]) > .01 for s in main["sections"]): note("Dihedral is ignored")
    return main, fins


def airfoil(name, folder, alias):
    import aerosandbox as asb
    if name in alias: name = alias[name]
    for f in glob.glob(os.path.join(folder, "*.dat")):
        if os.path.splitext(os.path.basename(f))[0].lower() == name.lower(): return asb.Airfoil(name, coordinates=f)
    base = re.sub(r"\(.*?\)|airfoils?", "", name, flags=re.I).strip()
    for g in (name, base, re.sub(r"[\s\-_]", "", base)):
        try:
            a = asb.Airfoil(g.lower())
            if a.coordinates is not None: return a
        except Exception: pass
    die(f"Airfoil '{name}' isn't in the built-in library. Put its coordinates in {folder}/{name}.dat, or add it under 'airfoil_names' in aircraft.yaml.")


# ------------------------------------------------------------------ aerodynamics
def aerodynamics(cfg, main, folder):
    import aerosandbox as asb
    alias = cfg.get("airfoil_names") or {}; V = cfg["cruise_speed_ms"]; gap = cfg["wing_gap_m"]; S = main["sections"]
    foils = {n: airfoil(n, folder, alias) for n in {s["foil"] for s in S}}
    area = sum((b["y"] - a["y"]) * (a["c"] + b["c"]) for a, b in zip(S, S[1:]))
    mac = 2 / area * sum((b["y"] - a["y"]) * (a["c"] ** 2 + a["c"] * b["c"] + b["c"] ** 2) / 3 for a, b in zip(S, S[1:]))
    sec = {}
    for n, a in foils.items():
        c = np.mean([s["c"] for s in S if s["foil"] == n]); al = np.array([0., 2, 4, 6])
        r = a.get_aero_from_neuralfoil(alpha=al, Re=V * c / 1.5e-5)
        sec[n] = dict(cm0=float(np.mean(r["CM"])), slope=float(np.polyfit(np.radians(al), r["CL"], 1)[0]), cd0=float(np.min(r["CD"])))
        fine = np.arange(4, 20.); cl = a.get_aero_from_neuralfoil(alpha=fine, Re=V * c / 1.5e-5)["CL"]
        sec[n]["stall"] = float(fine[int(np.argmax(cl))])

    xr = .1
    def vlm(alpha):
        ws = [asb.Wing(name=str(z), symmetric=True, xsecs=[asb.WingXSec(xyz_le=[s["x"], s["y"], z], chord=s["c"], twist=s["twist"] + main["tilt"], airfoil=foils[s["foil"]]) for s in S]) for z in (-gap / 2, gap / 2)]
        ap = asb.Airplane(xyz_ref=[xr, 0, 0], wings=ws, s_ref=2 * area, c_ref=mac, b_ref=2 * S[-1]["y"])
        r = asb.VortexLatticeMethod(ap, asb.OperatingPoint(asb.Atmosphere(cfg["elevation_m"]), velocity=V, alpha=alpha), spanwise_resolution=5, chordwise_resolution=12).run()
        return {k: float(np.squeeze(r[k])) for k in ("CL", "CD", "Cm")}
    a, b = vlm(0.), vlm(6.)
    slope = (b["CL"] - a["CL"]) / math.radians(6); np_x = xr - mac * (b["Cm"] - a["Cm"]) / (b["CL"] - a["CL"])
    k = (b["CD"] - a["CD"]) / (b["CL"] ** 2 - a["CL"] ** 2)

    outer = foils[S[-1]["foil"]]; Re = V * S[-1]["c"] / 1.5e-5; cf = cfg["elevons"]["chord_fraction"]; al = np.array([3., 5, 7, 9]); dl, dm = [], []
    f0 = outer.get_aero_from_neuralfoil(alpha=al, Re=Re)
    for d in (10, 15, 20):
        f = outer.add_control_surface(deflection=-d, hinge_point_x=1 - cf).get_aero_from_neuralfoil(alpha=al, Re=Re)
        dl.append(np.mean(f0["CL"] - f["CL"]) / math.radians(d)); dm.append(np.mean(f["CM"] - f0["CM"]) / math.radians(d))
    return dict(area=area, mac=mac, slope=slope, alpha0=-math.degrees(a["CL"] / slope), np_x=np_x, k=k, sec=sec, foils=foils,
                el_cl=float(np.mean(dl)) * slope / sec[S[-1]["foil"]]["slope"], el_cm=-float(np.mean(dm)))


def airframe(cfg, main, fins, A):
    S, o, m, e = main["sections"], cfg.get("aero_overrides") or {}, cfg["motors"], cfg["elevons"]
    cg, gap = cfg["cg_behind_nose_m"], cfg["wing_gap_m"]
    # shift the strips so the simple model's neutral point agrees with the vortex-lattice one
    t = np.linspace(0, S[-1]["y"], 2001); ys = [s["y"] for s in S]; c = np.interp(t, ys, [s["c"] for s in S]); x = np.interp(t, ys, [s["x"] for s in S])
    shift = A["np_x"] - np.trapezoid(c * (x + c / 4), t) / np.trapezoid(c, t)
    cm = {**{n: v["cm0"] for n, v in A["sec"].items()}, **(o.get("cm0_by_airfoil") or {})}
    mx, my, D, ct = cg - m["behind_nose_m"], m["sideways_m"], m["prop_diameter_m"], m.get("ct0", .11)
    rev = m.get("max_rev_per_s") or math.sqrt(m["max_thrust_n"] / (RHO * D ** 4 * ct)) if (m.get("max_rev_per_s") or m.get("max_thrust_n")) else die("motors: give max_thrust_n or max_rev_per_s")
    z = gap / 2
    f = dict(y_m=[0.0], x_m=0.0, area_m2=0, chord_m=.1, lift_slope_per_rad=1.9, stall_deg=18)
    if fins:
        f.update(y_m=[y for q in fins for y in q["y"]], x_m=cg - float(np.mean([q["x_qc"] for q in fins])), area_m2=float(np.mean([q["area"] for q in fins])), chord_m=float(np.mean([q["chord"] for q in fins])))
        if len(fins) > 1: note("Several fins: averaged into one size and position")
    r = lambda v: round(float(v), 4)
    return dict(_note="Generated by tools/build.py. Edit aircraft.yaml instead.", name=cfg["name"], mass_kg=cfg["mass_kg"], inertia_kgm2=cfg["inertia_kgm2"],
        elevation_m=cfg["elevation_m"], cruise_speed_ms=cfg["cruise_speed_ms"],
        wings=dict(z_m=[-z, z], cg_x_from_root_le_m=cg, span_m=2 * S[-1]["y"], strips=36, sections=[dict(y_m=s["y"], chord_m=r(s["c"]), x_le_m=r(s["x"] + shift), cm0=r(cm[s["foil"]])) for s in S],
                   lift_slope_per_rad=r(o.get("lift_slope_per_rad", A["slope"])), alpha0_deg=r(o.get("alpha0_deg", A["alpha0"])), stall_deg=o.get("stall_deg", A["sec"][S[-1]["foil"]]["stall"]),
                   cd0=r(o.get("cd0", A["sec"][S[-1]["foil"]]["cd0"] + .008)), k_induced=r(o.get("k_induced", A["k"]))),
        elevons=dict(y_inner_m=e["y_inner_m"], y_outer_m=e["y_outer_m"], max_deflection_deg=e["max_deflection_deg"], cl_per_rad=r(o.get("elevon_cl_per_rad", A["el_cl"])), cm_per_rad=r(o.get("elevon_cm_per_rad", A["el_cm"])),
                     servo_time_constant_s=e.get("servo_time_constant_s", .04), servo_rate_limit_deg_s=e.get("servo_rate_limit_deg_s", 400)),
        fins=f, motors=dict(position_m=[[mx, my, z], [mx, -my, -z], [mx, -my, z], [mx, my, -z]], ccw=[True, True, False, False], prop_diameter_m=D, max_rev_per_s=r(rev), ct0=ct, cq0=m.get("cq0", .0075),
                            zero_thrust_advance_ratio=m.get("zero_thrust_advance_ratio", .8), time_constant_s=m.get("time_constant_s", .05), slipstream_factor=1.7),
        tail_contact_x_m=r(cg - cfg["tail_behind_nose_m"]), test=cfg.get("test") or {})


# ------------------------------------------------------------------ CAD
def cad_parts(cfg, folder):
    """Triangles of each CAD part, in metres and body axes (x forward, y right, z down) from the nose."""
    c = cfg.get("cad") or {}
    if not c.get("file"): return None
    path = os.path.join(folder, c["file"])
    if not os.path.exists(path): die(f"CAD file not found: {path}. Fix 'cad: file:' in aircraft.yaml, or leave it empty to draw the XFLR5 shape.")
    import trimesh
    raw, name = path, path.lower()
    if name.endswith(".gz"):
        raw = tempfile.NamedTemporaryFile(suffix=os.path.splitext(path[:-3])[1], delete=False).name; open(raw, "wb").write(gzip.open(path).read()); name = name[:-3]
    if name.endswith((".step", ".stp")):
        from OCP.STEPControl import STEPControl_Reader
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_SOLID
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.StlAPI import StlAPI_Writer
        q = STEPControl_Reader()
        if int(q.ReadFile(raw)) != 1: die(f"Could not read {path} as a STEP file")
        q.TransferRoots(); shape = q.OneShape(); BRepMesh_IncrementalMesh(shape, .4, False, .3, True)
        ms, ex, tmp = [], TopExp_Explorer(shape, TopAbs_SOLID), tempfile.mkdtemp()
        while ex.More():
            f = f"{tmp}/{len(ms)}.stl"; w = StlAPI_Writer(); w.ASCIIMode = False; w.Write(ex.Current(), f); ms.append(trimesh.load(f)); ex.Next()
        if not ms: die("The STEP file holds no solid parts (only surfaces?). Export it as solids.")
    else:
        ms = trimesh.load(raw, force="mesh").split(only_watertight=False)
    ax = {"x": 0, "y": 1, "z": 2}
    def vec(s): v = np.zeros(3); v[ax[s[-1].lower()]] = -1 if s[0] == "-" else 1; return v
    nose, up = vec(c.get("nose_axis", "+z")), vec(c.get("up_axis", "+y"))
    if abs(nose @ up) > 0: die("cad: nose_axis and up_axis must be different axes")
    B = np.array([nose, np.cross(nose, up), -up]); k = c.get("unit_m", .001)
    lo = np.min([(m.vertices @ B.T).min(0) for m in ms], 0); hi = np.max([(m.vertices @ B.T).max(0) for m in ms], 0)
    org = np.array([hi[0], (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2])
    if c.get("origin"): org = B @ np.array(c["origin"], float)
    for m in ms: m.vertices = (m.vertices @ B.T - org) * k
    return ms, (hi - lo) * k


def mesh(cfg, main, A, cad, out, af):
    import trimesh
    tris, meta = [], []
    cg = cfg["cg_behind_nose_m"]; e = cfg["elevons"]
    def add(name, t, hinge=None):
        meta.append(dict(name=name, start=sum(len(q) for q in tris) * 3, count=len(t) * 3, hinge=hinge)); tris.append(np.asarray(t, "<f4"))
    def hinge(name, t):
        v = t.reshape(-1, 3); h = [float(v[:, 0].max() - .003), 0.0, float((v[:, 2].min() + v[:, 2].max()) / 2)]; add(name, t - np.array(h), h)
    if cad:
        import fast_simplification as fs
        ids = set((cfg.get("cad") or {}).get("elevon_parts") or []); total = sum(len(m.faces) for m in cad[0]); ratio = min(1, 60000 / total); body = []
        for i, m in enumerate(cad[0]):
            m.merge_vertices(); n = max(300, int(len(m.faces) * ratio)); v, f = m.vertices, m.faces
            if n < len(f) and i not in ids: v, f = fs.simplify(v.astype(np.float32), f, target_count=n)
            t = (np.asarray(v) + [cg, 0, 0])[np.asarray(f)]
            if i in ids: hinge("elev" + ("U" if t[..., 2].mean() < 0 else "L") + ("L" if t[..., 1].mean() < 0 else "R") + str(i), t)
            else: body.append((float(m.extents.max()), t))
        add("body", np.concatenate([t for _, t in body]))
        if not ids: note("No 'elevon_parts' chosen, so elevons won't move in the 3D view. Run './sim parts' to find them")
    else:
        S = main["sections"]; T = []; P = 40
        def ring(s, sy, z):
            q = A["foils"][s["foil"]].repanel(P).coordinates
            return np.c_[cg - s["x"] - q[:, 0] * s["c"], np.full(len(q), sy * s["y"]), z - q[:, 1] * s["c"]]
        for z in af["wings"]["z_m"]:
            for sy in (-1, 1):
                for a, b in zip(S, S[1:]):
                    p, q = ring(a, sy, z), ring(b, sy, z)
                    for i in range(len(p) - 1): T += [[p[i], p[i + 1], q[i]], [q[i], p[i + 1], q[i + 1]]]
                c = lambda y: [np.interp(y, [s["y"] for s in S], [s[k] for s in S]) for k in ("x", "c")]
                r = []
                for y in (e["y_inner_m"], e["y_outer_m"]):
                    x, ch = c(y); r += [[cg - x - ch * (1 - e["chord_fraction"]), sy * y], [cg - x - ch, sy * y]]
                t = []
                for dz in (-.004, .004): p = [np.array([*v, z + dz]) for v in r]; t += [[p[0], p[1], p[2]], [p[2], p[1], p[3]]]
                hinge(("elevU" if z < 0 else "elevL") + ("L" if sy < 0 else "R"), np.array(t))
        add("body", np.array(T))
    b = np.concatenate([t.reshape(-1, 3) for t in tris]); open(f"{out}/mesh.bin", "wb").write(b.astype("<f4").tobytes())
    m = af["motors"]; tmax = RHO * m["max_rev_per_s"] ** 2 * m["prop_diameter_m"] ** 4 * m["ct0"]
    json.dump(dict(name=cfg["name"], span=af["wings"]["span_m"], weight=cfg["mass_kg"] * 9.807, max_thrust=round(tmax, 1), prop=m["prop_diameter_m"], motors=[dict(p=p, ccw=c) for p, c in zip(m["position_m"], m["ccw"])], parts=meta), open(f"{out}/mesh.json", "w"), indent=1)


# ------------------------------------------------------------------ checks
def report(cfg, main, A, af, cad):
    from scipy.optimize import least_squares
    import jsbsim_bridge as J
    W = cfg["mass_kg"] * 9.807; ae = J.Aero(af); m = af["motors"]; mr = m["max_rev_per_s"]
    tw = 4 * RHO * mr ** 2 * m["prop_diameter_m"] ** 4 * m["ct0"] / W; margin = (A["np_x"] - cfg["cg_behind_nose_m"]) / A["mac"]
    L = [f"{cfg['name']}: build report", "", f"Span {af['wings']['span_m']:.3f} m, area {A['area']:.3f} m2 per wing, mean chord {A['mac'] * 1000:.0f} mm",
         f"Neutral point (calculated)  {A['np_x'] * 1000:.0f} mm behind the nose", f"CG (from aircraft.yaml)     {cfg['cg_behind_nose_m'] * 1000:.0f} mm behind the nose",
         f"Static margin               {margin * 100:.0f}% of mean chord", f"Thrust to weight            {tw:.1f}"]
    if margin < .05: note(f"Static margin is {margin * 100:.0f}%. Below about 5% the aircraft has little or no natural pitch stability")
    if tw < 1.6: note("Thrust to weight is under 1.6: little is left for control in hover")
    V = cfg["cruise_speed_ms"]; em = math.radians(af["elevons"]["max_deflection_deg"])
    def g(x):
        ae.n[:] = mr * x[2]; ae.de[:] = x[1]
        F, M = ae.step(np.full(4, x[2]), np.full(2, x[1] / em), V * np.array([math.cos(x[0]), 0, math.sin(x[0])]), np.zeros(3), RHO, 1e-6)
        return [F[0] - W * math.sin(x[0]), F[2] + W * math.cos(x[0]), M[1] * 20]
    b = min((least_squares(g, [s, .1, .5], bounds=([-.1, -em, 0], [.25, em, 1])) for s in (.04, .1, .16)), key=lambda q: q.cost)
    if b.cost < .05:
        up = math.degrees(b.x[1]); L.append(f"Level flight at {V:g} m/s      nose {math.degrees(b.x[0]):.0f} deg up, elevons {abs(up):.0f} deg {'up' if up >= 0 else 'down'} if the motors don't help")
        if abs(up) > .5 * math.degrees(em): note("Holding cruise uses more than half of the elevon travel")
    else: L.append(f"Level flight at {V:g} m/s      NOT POSSIBLE on elevons alone"); note("The model can't hold level cruise on elevons alone. It would depend on the motors for pitch")
    if cad:
        s = cad[1][1]; L.append(f"CAD width                   {s:.3f} m")
        if abs(s - af["wings"]["span_m"]) > .03 * s: note(f"CAD is {s:.3f} m wide but the XFLR5 span is {af['wings']['span_m']:.3f} m. Are they the same version, and is 'cad: unit_m' right?")
    if cfg.get("aero_overrides"): L += ["", "Values set by hand in aero_overrides replace the calculated ones: " + ", ".join(cfg["aero_overrides"])]
    if notes: L += ["", "Look at these:"] + ["  - " + n for n in notes]
    return "\n".join(L)


def main():
    folder = os.path.abspath(sys.argv[1]); y = os.path.join(folder, "aircraft.yaml")
    if not os.path.exists(y): die(f"{y} not found")
    cfg = yaml.safe_load(open(y))
    for k in ("name", "xflr5", "mass_kg", "inertia_kgm2", "cg_behind_nose_m", "tail_behind_nose_m", "wing_gap_m", "cruise_speed_ms", "elevation_m", "elevons", "motors"):
        if cfg.get(k) is None: die(f"aircraft.yaml is missing '{k}'")
    if "--parts" in sys.argv:
        cad = cad_parts(cfg, folder) or die("No CAD file is set in aircraft.yaml")
        print("Part   forward of nose (mm)   right (mm)        up (mm)")
        for i, m in enumerate(cad[0]):
            lo, hi = m.bounds * 1000; print(f"{i:3d}   {lo[0]:7.0f} to {hi[0]:5.0f}    {lo[1]:6.0f} to {hi[1]:5.0f}   {-hi[2]:6.0f} to {-lo[2]:5.0f}")
        print("\nElevons are long sideways, short front to back, and sit at the back of the wing."); return
    out = os.path.join(folder, "generated"); os.makedirs(out, exist_ok=True)
    print("Reading XFLR5 file"); mw, fins = read_xflr5(os.path.join(folder, cfg["xflr5"]))
    print("Calculating aerodynamics (about a minute)"); A = aerodynamics(cfg, mw, folder); af = airframe(cfg, mw, fins, A)
    print("Reading CAD" if (cfg.get("cad") or {}).get("file") else "No CAD: drawing the XFLR5 shape"); cad = cad_parts(cfg, folder); mesh(cfg, mw, A, cad, out, af)
    rep = report(cfg, mw, A, af, cad)
    json.dump(af, open(f"{out}/airframe.json", "w"), indent=2); open(f"{out}/report.txt", "w").write(rep + "\n"); print("\n" + rep)


if __name__ == "__main__": main()
