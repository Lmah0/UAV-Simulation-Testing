#!/usr/bin/env python3
"""ArduPilot SITL <-> JSBSim bridge for a quadrotor biplane tailsitter.

JSBSim does the equations of motion, atmosphere and ground contact. This file
computes propeller and strip-theory wing forces (with propwash and a flat-plate
post-stall model) and passes them to JSBSim as external reactions.

  Started by ./sim. --launch-rail starts wings level and accelerates to cruise.
"""
import argparse, csv, json, math, os, socket, struct, tempfile
import numpy as np
import jsbsim

FT, LBF, SLUGFT2, G = 0.3048, 4.4482216, 1.3558179, 9.80665
LBFFT = LBF * FT

XML = """<?xml version="1.0"?>
<fdm_config name="tailsitter" version="2.0" release="ALPHA">
 <fileheader><author>bridge</author></fileheader>
 <metrics>
  <wingarea unit="M2">{S}</wingarea><wingspan unit="M">{b}</wingspan><chord unit="M">{c}</chord>
  <location name="AERORP" unit="M"><x>0</x><y>0</y><z>0</z></location>
  <location name="EYEPOINT" unit="M"><x>0</x><y>0</y><z>0</z></location>
  <location name="VRP" unit="M"><x>0</x><y>0</y><z>0</z></location>
 </metrics>
 <mass_balance>
  <ixx unit="KG*M2">{ixx}</ixx><iyy unit="KG*M2">{iyy}</iyy><izz unit="KG*M2">{izz}</izz>
  <emptywt unit="KG">{m}</emptywt>
  <location name="CG" unit="M"><x>0</x><y>0</y><z>0</z></location>
 </mass_balance>
 <ground_reactions>{gear}</ground_reactions>
 <external_reactions>
{ext}
 </external_reactions>
 <propulsion/><flight_control name="none"/><aerodynamics/>
</fdm_config>"""


def strips(w):
    """Per-strip y, dy, chord, quarter-chord x from the CG and section cm0, for one wing."""
    b, n = w["span_m"], w["strips"]
    dy = b / n
    y = -b / 2 + dy * (np.arange(n) + .5)
    if "sections" not in w:
        return y, dy, np.full(n, w["chord_m"]), np.full(n, w["x_qc_m"]), np.full(n, w["cm0"])
    sec = np.array([[s["y_m"], s["chord_m"], s["x_le_m"], s["cm0"]] for s in w["sections"]])
    c, xle, cm0 = (np.interp(np.abs(y), sec[:, 0], sec[:, i]) for i in (1, 2, 3))
    return y, dy, c, w["cg_x_from_root_le_m"] - xle - c / 4, cm0


def build_model(a, root):
    # JSBSim structural frame: x aft, y right, z up.
    k, d = a["mass_kg"] * 400.0, a["mass_kg"] * 12.0
    gear = ""
    for i, (y, z) in enumerate([(y, z) for y in (-.3 * a["wings"]["span_m"], .3 * a["wings"]["span_m"]) for z in a["wings"]["z_m"]]):
        gear += f"""<contact type="STRUCTURE" name="T{i}"><location unit="M"><x>{-a['tail_contact_x_m']}</x><y>{y}</y><z>{-z}</z></location>
  <static_friction>0.8</static_friction><dynamic_friction>0.6</dynamic_friction>
  <spring_coeff unit="N/M">{k}</spring_coeff><damping_coeff unit="N/M/SEC">{d}</damping_coeff></contact>"""
    ext = ""
    for kind, unit in (("force", "f"), ("moment", "m")):
        for ax, v in (("x", "1 0 0"), ("y", "0 1 0"), ("z", "0 0 1")):
            x, y, z = v.split()
            loc = '<location unit="M"><x>0</x><y>0</y><z>0</z></location>' if kind == "force" else ""
            ext += (f'<{kind} name="{unit}{ax}" frame="BODY">{loc}'
                    f"<direction><x>{x}</x><y>{y}</y><z>{z}</z></direction></{kind}>\n")
    w, I = a["wings"], a["inertia_kgm2"]
    d = os.path.join(root, "aircraft", "tailsitter")
    os.makedirs(d)
    os.makedirs(os.path.join(root, "engine")); os.makedirs(os.path.join(root, "systems"))
    with open(os.path.join(d, "tailsitter.xml"), "w") as f:
        _, dy, c, _, _ = strips(w)
        f.write(XML.format(S=2 * dy * c.sum(), b=w["span_m"], c=(c ** 2).sum() / c.sum(),
                           m=a["mass_kg"], gear=gear, ext=ext, **I))


class Aero:
    def __init__(self, a):
        w, e, fn, m = a["wings"], a["elevons"], a["fins"], a["motors"]
        self.a, self.m = a, m
        ys, dy, c, xq, cm0 = strips(w)
        self.r = np.array([[x, y, z] for z in w["z_m"] for x, y in zip(xq, ys)])
        self.c, self.cm0 = np.tile(c, len(w["z_m"])), np.tile(cm0, len(w["z_m"]))
        self.S = dy * self.c
        y = self.r[:, 1]
        self.elev = (np.abs(y) > e["y_inner_m"]) & (np.abs(y) < e["y_outer_m"])
        self.left = y < 0
        self.mp = np.array(m["position_m"], float)
        self.dir = np.where(m["ccw"], -1.0, 1.0)      # reaction torque about +x
        self.D = m["prop_diameter_m"]
        self.A = math.pi * self.D ** 2 / 4
        # fraction of each strip inside each (contracted) slipstream
        R = 0.5 * self.D * 0.8
        self.wash = np.zeros((len(self.r), 4))
        for j, p in enumerate(self.mp):
            lo, hi = np.maximum(y - dy / 2, p[1] - R), np.minimum(y + dy / 2, p[1] + R)
            self.wash[:, j] = np.clip(hi - lo, 0, None) / dy * (np.abs(self.r[:, 2] - p[2]) < R)
        self.fr = np.array([[fn["x_m"], y, 0.0] for y in fn["y_m"]])
        self.n = np.zeros(4); self.de = np.zeros(2); self.T = np.zeros(4)

    @staticmethod
    def polar(alpha, slope, a0, stall, cd0, kind, dcl):
        cl_lin = slope * (alpha - a0) + dcl
        s = 1 / (1 + np.exp(np.clip((np.abs(alpha) - stall) / math.radians(2.0), -50, 50)))
        cl = s * cl_lin + (1 - s) * (1.1 * np.sin(2 * alpha) + 0.4 * dcl * np.cos(alpha))
        cd = s * (cd0 + kind * cl_lin ** 2) + (1 - s) * (cd0 + 2.0 * np.sin(alpha) ** 2)
        return cl, cd, s

    def step(self, thr, elevon, v, w, rho, dt):
        """thr 0..1 x4, elevon -1..1 (left, right); v air-relative and w in body axes."""
        a, m, e, wg, fn = self.a, self.m, self.a["elevons"], self.a["wings"], self.a["fins"]
        self.n += (m["max_rev_per_s"] * thr - self.n) * (1 - math.exp(-dt / m["time_constant_s"]))
        dmax = math.radians(e["max_deflection_deg"])
        d = (elevon * dmax - self.de) * (1 - math.exp(-dt / e["servo_time_constant_s"]))
        lim = math.radians(e["servo_rate_limit_deg_s"]) * dt
        self.de += np.clip(d, -lim, lim)

        # propellers
        vp = v + np.cross(w, self.mp)
        va = vp[:, 0]
        J = np.where(self.n > 1, va / np.maximum(self.n * self.D, 1e-6), 0)
        f = np.clip(1 - J / m["zero_thrust_advance_ratio"], -0.5, 1.3)
        self.T = rho * self.n ** 2 * self.D ** 4 * m["ct0"] * f
        Q = rho * self.n ** 2 * self.D ** 5 * m["cq0"] * np.clip(0.4 + 0.6 * f, 0, 1.3)
        F = np.array([self.T.sum(), 0.0, 0.0])
        Fm = np.zeros((4, 3)); Fm[:, 0] = self.T
        M = np.cross(self.mp, Fm).sum(0) + np.array([(self.dir * Q).sum(), 0, 0])
        Tp, vax = np.maximum(self.T, 0), np.maximum(va, 0)
        vi = -vax / 2 + np.sqrt((vax / 2) ** 2 + Tp / (2 * rho * self.A))

        # wing strips, angle of attack taken at 3/4 chord (gives pitch damping)
        U = v + np.cross(w, self.r - np.outer(self.c / 2, [1, 0, 0]))
        q_def = np.where(self.left, self.de[0], self.de[1]) * self.elev
        for blown in (False, True):
            frac = self.wash.sum(1) if blown else 1 - self.wash.sum(1)
            u = U[:, 0] + (self.wash > 0) @ (vi * m["slipstream_factor"]) * blown
            wz = U[:, 2]
            al = np.arctan2(wz, u); qS = .5 * rho * (u * u + wz * wz) * self.S * frac
            cl, cd, s = self.polar(al, wg["lift_slope_per_rad"], math.radians(wg["alpha0_deg"]),
                                   math.radians(wg["stall_deg"]), wg["cd0"], wg["k_induced"],
                                   -e["cl_per_rad"] * q_def)
            ca, sa = np.cos(al), np.sin(al)
            f3 = np.zeros((len(al), 3))
            f3[:, 0] = qS * (cl * sa - cd * ca); f3[:, 2] = -qS * (cl * ca + cd * sa)
            cn = cl * ca + cd * sa
            cm = s * self.cm0 - e["cm_per_rad"] * q_def * (.4 + .6 * s) - (1 - s) * .25 * cn
            F += f3.sum(0); M += np.cross(self.r, f3).sum(0); M[1] += (qS * self.c * cm).sum()

        # fins
        if fn["area_m2"] > 0:
            U = v + np.cross(w, self.fr)
            be = np.arctan2(U[:, 1], U[:, 0]); qS = .5 * rho * (U[:, 0] ** 2 + U[:, 1] ** 2) * fn["area_m2"]
            cl, cd, _ = self.polar(be, fn["lift_slope_per_rad"], 0, math.radians(fn["stall_deg"]), .015, .1, 0.0)
            f3 = np.zeros((len(be), 3))
            f3[:, 0] = qS * (cl * np.sin(be) - cd * np.cos(be)); f3[:, 1] = -qS * (cl * np.cos(be) + cd * np.sin(be))
            F += f3.sum(0); M += np.cross(self.fr, f3).sum(0)
        return F, M


def dcm(phi, th, psi):
    """body -> NED"""
    cp, sp, ct, st, cy, sy = math.cos(phi), math.sin(phi), math.cos(th), math.sin(th), math.cos(psi), math.sin(psi)
    return np.array([[ct*cy, sp*st*cy - cp*sy, cp*st*cy + sp*sy],
                     [ct*sy, sp*st*sy + cp*cy, cp*st*sy - sp*cy],
                     [-st, sp*ct, cp*ct]])


def quat(phi, th, psi):
    c1, s1, c2, s2, c3, s3 = (f(x / 2) for x in (phi, th, psi) for f in (math.cos, math.sin))
    return [c1*c2*c3 + s1*s2*s3, s1*c2*c3 - c1*s2*s3, c1*s2*c3 + s1*c2*s3, c1*c2*s3 - s1*s2*c3]


class Vehicle:
    def __init__(self, a, dt, wind=(0, 0, 0)):
        self.a, self.dt, self.wind = a, dt, np.array(wind, float)
        self.tmp = tempfile.TemporaryDirectory()
        build_model(a, self.tmp.name)
        self.f = jsbsim.FGFDMExec(self.tmp.name); self.f.set_debug_level(0)
        self.f.load_model("tailsitter"); self.f.set_dt(dt)
        self.aero = Aero(a); self.elev = a["elevation_m"]

    def reset(self, agl, pitch_deg, speed=0.0, vdown=0.0):
        f = self.f
        f["ic/terrain-elevation-ft"] = self.elev / FT
        f["ic/lat-geod-deg"], f["ic/long-gc-deg"] = 51.05, -114.07
        f["ic/h-agl-ft"] = agl / FT
        th = math.radians(pitch_deg)
        f["ic/phi-rad"], f["ic/theta-rad"], f["ic/psi-true-rad"] = 0, th, 0
        f["ic/u-fps"] = speed * math.cos(th) / FT; f["ic/v-fps"] = 0; f["ic/w-fps"] = speed * math.sin(th) / FT
        f.run_ic()

    def state(self):
        f = self.f
        e = [f[f"attitude/{k}-rad"] for k in ("phi", "theta", "psi")]
        return dict(
            euler=e, quat=quat(*e),
            gyro=np.array([f[f"velocities/{k}-rad_sec"] for k in "pqr"]),
            acc=np.array([f[f"accelerations/n-pilot-{k}-norm"] for k in "xyz"]) * G,
            vel=np.array([f[f"velocities/v-{k}-fps"] for k in ("north", "east", "down")]) * FT,
            pos=np.array([f["position/from-start-neu-n-ft"] * FT, f["position/from-start-neu-e-ft"] * FT,
                          -f["position/h-agl-ft"] * FT]))

    def step(self, thr, elevon):
        f, s = self.f, self.state()
        v = dcm(*s["euler"]).T @ (s["vel"] - self.wind)
        F, M = self.aero.step(thr, elevon, v, s["gyro"], f["atmosphere/rho-slugs_ft3"] * 515.379, self.dt)
        for i, ax in enumerate("xyz"):
            f[f"external_reactions/f{ax}/magnitude"] = F[i] / LBF
            f[f"external_reactions/m{ax}/magnitude-lbsft"] = M[i] / LBFFT
        f.run()
        return np.linalg.norm(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--airframe", required=True, help="generated/airframe.json of an aircraft")
    ap.add_argument("--channels", help="servo channels as JSON, from tools/params.py")
    ap.add_argument("--port", type=int, default=9002)
    ap.add_argument("--launch-rail", action="store_true", help="start wings level at altitude and accelerate to cruise")
    ap.add_argument("--rail-height", type=float, default=100.0)
    ap.add_argument("--wind", type=float, nargs=3, default=(0, 0, 0), metavar=("N", "E", "D"), help="wind velocity, m/s")
    ap.add_argument("--log", help="write true states to this CSV")
    o = ap.parse_args()
    a = json.load(open(o.airframe)); ch = json.loads(o.channels) if o.channels else dict(elevon_left=1, elevon_right=2, motors=[5, 6, 7, 8])

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", o.port))
    view = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)      # optional browser view
    print(f"Waiting for SITL on UDP {o.port}", flush=True)
    veh, last, t, rail, rail_v, rail_n, n0 = None, None, 0.0, False, 0.0, 0.0, np.zeros(3)
    log = csv.writer(open(o.log, "w", newline="")) if o.log else None
    if log:
        log.writerow("t n e d roll pitch yaw p q r airspeed elevL elevR T1 T2 T3 T4".split())
    while True:
        pkt, addr = sock.recvfrom(256)
        magic, = struct.unpack_from("<H", pkt)
        nch = {18458: 16, 29569: 32}.get(magic)
        if not nch:
            continue
        _, rate, count = struct.unpack_from("<HHI", pkt)
        pwm = np.array(struct.unpack_from(f"<{nch}H", pkt, 8), float)
        if veh is None or last is None or count < last:
            veh = Vehicle(a, 1.0 / rate, o.wind); t = 0.0; rail = o.launch_rail; rail_v = rail_n = 0.0; n0 = np.zeros(3)
            veh.reset(o.rail_height if rail else -a["tail_contact_x_m"], 3 if rail else 89.0)
            print(f"SITL connected, {rate} Hz physics", flush=True)
        elif count == last:            # resend after a lost packet: answer, don't step
            sock.sendto(msg, addr); continue
        last = count
        p = lambda c: pwm[c - 1]
        thr = np.clip((np.array([p(c) for c in ch["motors"]]) - 1000) / 1000, 0, 1)
        el = np.array([p(ch["elevon_left"]), p(ch["elevon_right"])])
        el = np.where(el > 500, np.clip((el - 1500) / 500, -1, 1), 0)
        t += veh.dt
        if rail:
            acc = 0.0
            if thr.mean() > 0.3:
                acc = 5.0; rail_v += acc * veh.dt; rail_n += rail_v * veh.dt
            R = dcm(0, math.radians(3), 0); aspd = rail_v
            s = dict(euler=[0, math.radians(3), 0], quat=quat(0, math.radians(3), 0), gyro=np.zeros(3),
                     acc=R.T @ np.array([acc, 0, -G]), vel=np.array([rail_v, 0, 0]),
                     pos=np.array([rail_n, 0, -o.rail_height]))
            if rail_v >= a["cruise_speed_ms"]:
                rail = False; n0 = np.array([rail_n, 0, 0])
                veh.reset(o.rail_height, 3, rail_v); veh.aero.n[:] = a["motors"]["max_rev_per_s"] * thr
                print("Released from launch rail", flush=True)
        else:
            aspd = veh.step(thr, el); s = veh.state(); s["pos"] = s["pos"] + n0
        if not np.isfinite(s["pos"]).all():
            raise SystemExit("Simulation diverged: check the airframe file")
        L = lambda x: [round(float(i), 7) for i in x]
        msg = ("\n" + json.dumps({"timestamp": round(t, 7), "imu": {"gyro": L(s["gyro"]), "accel_body": L(s["acc"])},
               "position": L(s["pos"]), "quaternion": L(s["quat"]), "velocity": L(s["vel"]),
               "airspeed": round(float(aspd), 4)}, separators=(",", ":")) + "\n").encode()
        sock.sendto(msg, addr)
        if count % max(1, round(rate / 30)) == 0:
            r = lambda x: [round(float(i), 4) for i in x]
            try:
                view.sendto(json.dumps(dict(t=round(t, 3), p=r(s["pos"]), q=r(s["quat"]), v=r(s["vel"]), V=round(float(aspd), 2),
                                            de=r(np.degrees(veh.aero.de)), T=r(veh.aero.T))).encode(), ("127.0.0.1", 9010))
            except OSError:
                pass                                              # viewer not running
        if log and count % 12 == 0:
            log.writerow([round(x, 4) for x in (t, *s["pos"], *np.degrees(s["euler"]), *s["gyro"], aspd,
                                                *np.degrees(veh.aero.de), *veh.aero.T)])


if __name__ == "__main__":
    main()
