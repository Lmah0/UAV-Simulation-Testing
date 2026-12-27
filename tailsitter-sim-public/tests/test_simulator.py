"""Quick checks of signs and file handling. Run with ./sim test"""
import copy, json, os, sys, tempfile, unittest
import numpy as np
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."); sys.path[:0] = [ROOT + "/sim_core", ROOT + "/tools"]
import jsbsim_bridge as J, params as P
AIR = json.load(open(ROOT + "/aircraft/example/generated/airframe.json"))


class Physics(unittest.TestCase):
    def loads(self, thr, elevon, v=(0, 0, 0)):
        a = J.Aero(AIR); a.n[:] = AIR["motors"]["max_rev_per_s"] * np.array(thr); a.de[:] = np.radians(AIR["elevons"]["max_deflection_deg"]) * np.array(elevon, float)
        return a.step(np.array(thr, float), np.array(elevon, float), np.array(v, float), np.zeros(3), 1.1, 1e-6)

    def test_free_fall_reads_zero_acceleration(self):
        v = J.Vehicle(AIR, 1 / 1200); v.reset(100, 89); v.step(np.zeros(4), np.zeros(2)); self.assertLess(np.abs(v.state()["acc"]).max(), .3)

    def test_motor_directions(self):
        base = self.loads([.5] * 4, [0, 0])[1]
        want = {0: (1, -1), 1: (-1, 1), 2: (1, 1), 3: (-1, -1)}      # motor: (pitch up, yaw right) when it speeds up
        for i, (pitch, yaw) in want.items():
            t = [.5] * 4; t[i] = .6; d = self.loads(t, [0, 0])[1] - base
            self.assertGreater(d[1] * pitch, 0, f"motor {i + 1} pitch"); self.assertGreater(d[2] * yaw, 0, f"motor {i + 1} yaw")

    def test_elevon_directions(self):
        v = (20, 0, 1); base = self.loads([.4] * 4, [0, 0], v)[1]
        self.assertGreater((self.loads([.4] * 4, [.5, .5], v)[1] - base)[1], 0, "both up should pitch the nose up")
        self.assertGreater((self.loads([.4] * 4, [0, .5], v)[1] - base)[0], 0, "right one up should roll right")


class Parameters(unittest.TestCase):
    def write(self, d, name, text):
        p = os.path.join(d, name); open(p, "w").write(text); return p

    def test_formats_and_base_file(self):
        with tempfile.TemporaryDirectory() as d:
            self.write(d, "a.param", "Q_OPTIONS,4\nQ_A_RAT_PIT_P 0.2\n1\t1\tQ_A_RAT_PIT_D\t0.005\t9\n")
            p = P.read(self.write(d, "b.param", "# base: a.param\nQ_OPTIONS,8  # comment\n"))
            self.assertEqual(p, {"Q_OPTIONS": 8, "Q_A_RAT_PIT_P": .2, "Q_A_RAT_PIT_D": .005})

    def test_real_file_is_made_safe_for_the_simulator(self):
        real = {"SERVO1_FUNCTION": 77, "SERVO2_FUNCTION": 78, "SERVO2_REVERSED": 1, "SERVO5_FUNCTION": 33, "SERVO6_FUNCTION": 34, "SERVO7_FUNCTION": 35,
                "SERVO8_FUNCTION": 36, "Q_OPTIONS": 8, "COMPASS_OFS_X": 12, "BATT_MONITOR": 4, "INS_ACC1_CALTEMP": 30, "INS_GYRO_FILTER": 40}
        out, ch = P.convert(real)
        self.assertEqual(ch, {"elevon_left": 1, "elevon_right": 2, "motors": [5, 6, 7, 8]}); self.assertEqual(out["Q_OPTIONS"], 8); self.assertEqual(out["INS_GYRO_FILTER"], 40)
        self.assertEqual(out["SERVO2_REVERSED"], 0); self.assertFalse([k for k in out if k.startswith(("COMPASS", "BATT", "INS_ACC1"))])

    def test_battery_compensation_stays_on(self):
        real = {"SERVO1_FUNCTION": 77, "SERVO2_FUNCTION": 78, **{f"SERVO{n}_FUNCTION": 28 + n for n in range(5, 9)}, "BATT_MONITOR": 3, "Q_M_BAT_VOLT_MAX": 16.8}
        out, _ = P.convert(real)
        self.assertEqual(out["BATT_MONITOR"], 4); self.assertAlmostEqual(out["SIM_BATT_VOLTAGE"], 14.45, 2)

    def test_missing_outputs_are_reported(self):
        with self.assertRaises(SystemExit): P.convert({"Q_OPTIONS": 8})


if __name__ == "__main__": unittest.main()
