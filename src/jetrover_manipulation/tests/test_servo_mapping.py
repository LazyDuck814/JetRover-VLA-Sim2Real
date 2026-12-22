import importlib.util, unittest, math
from pathlib import Path
import yaml
ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('servo_mapping', ROOT / 'scripts/servo_mapping.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


class MappingTests(unittest.TestCase):
    def setUp(self): self.c = yaml.safe_load((ROOT / 'config/servo_real.yaml').read_text())

    def test_hardware_home_arm_matches_sim_home(self):
        q = m.pulse_to_model([500, 700, 15, 215, 500, 200], self.c)
        expected = [0, -.837, 2.0365, 1.1917, 0, 1.5]
        for a, b in zip(q, expected):
            self.assertAlmostEqual(a, b, delta=.006)

    def test_gripper_anchors_and_roundtrip(self):
        for grip, pulse in [(1.5, 200), (.5, 540), (1., 370)]:
            q = [.1, -.8, 2., 1.1, -.2, grip]
            p = m.model_to_pulse(q, self.c)
            self.assertAlmostEqual(p[-1], pulse, places=6)
            for a, b in zip(q, m.pulse_to_model(p, self.c)):
                self.assertAlmostEqual(a, b)

    def test_invalid_command_rejected(self):
        for q in [[float('nan')] * 6, [0, 0, 0, 0, 0, 3.]]:
            with self.assertRaises(ValueError):
                m.model_to_pulse(q, self.c)

    def test_wrist_only_angles_use_existing_physical_calibration(self):
        self.assertAlmostEqual(m.joint_angle_to_pulse(.955), 272, delta=.1)
        self.assertAlmostEqual(m.joint_angle_to_pulse(1.1938), 215, delta=.1)


if __name__ == '__main__':
    unittest.main()
