import unittest
from fractions import Fraction

from entrance import enforce_equalities, load_capture, prove_bounds, sqrt_upper


class EntranceProofTests(unittest.TestCase):
    def test_dyadic_square_root_enclosure(self):
        for value in (Fraction(0), Fraction(9, 16), Fraction(2), Fraction(1, 2**300)):
            with self.subTest(value=value):
                upper = sqrt_upper(value)
                self.assertGreaterEqual(upper**2, value)
                if upper:
                    self.assertLess((upper - Fraction(1, 2**128))**2, value)

    def test_bilateral_reconstruction_with_dependent_rows(self):
        rows = [[Fraction(2), Fraction(-3)], [Fraction(4), Fraction(-6)]]
        solution, rank = enforce_equalities(rows, [1, 2], [0, Fraction(1, 3)])
        self.assertEqual([1, Fraction(1, 3)], solution)
        self.assertEqual(1, rank)
        with self.assertRaisesRegex(ValueError, "bilateral equation"):
            enforce_equalities(rows, [1, 3], [0, Fraction(1, 3)])

    def test_exact_duplicate_normal_has_one_motion_and_free_reaction_split(self):
        running_row = [0, 0, 1, 0, 0, 0]
        tangents = [[1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0]]
        fixture = {
            "Free": [0, 0, -1, 0, 0, 0],
            "Friction": 0.25,
            "Equalities": 0,
            "Rows": [running_row, running_row, [0, 0, -1, 0, 0, 0]],
            "Tangents": tangents * 3,
            "Lower": [0, 0, -2],
            "NumericVelocity": [0] * 6,
            "NumericRowImpulses": [Fraction(1, 4), Fraction(3, 4), 0],
            "MassBlocks": [{"LinearDiagonal": 1, "Angular": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}],
            "Contacts": [{"WheelId": name} for name in ("left/running", "right/running", "upstop")],
        }
        for left in (0, Fraction(1, 4), Fraction(1, 2), 1):
            with self.subTest(left=left):
                fixture["NumericRowImpulses"] = [left, 1 - left, 0]
                proof = prove_bounds(fixture)
                self.assertEqual(1, proof["exact_reduced_running_rank"])
                self.assertEqual(0, proof["mass_metric_radius"])
                self.assertEqual([0, 0, 1], proof["resultant_linear_center_N_s"])
                self.assertEqual(2, proof["min_guide_upstop_slack_m_per_s"])
        # Opposed zero-clearance rows defeat the strict-point condition.
        fixture["Lower"][-1] = 0
        with self.assertRaisesRegex(ValueError, "strict comparison velocity"):
            prove_bounds(fixture)

    def test_retained_payload_bounds(self):
        for name in ("symmetric", "eccentric"):
            with self.subTest(payload=name):
                proof = prove_bounds(load_capture(name))
                self.assertEqual(123, proof["bilateral_rank"])
                self.assertGreaterEqual(proof["exact_reduced_running_rank"], 6)
                self.assertGreater(proof["strict_margin_m_per_s"], Fraction("0.0078"))
                self.assertLess(proof["sum_normal_impulse_upper_N_s"], Fraction("17.014"))
                self.assertLess(proof["max_body_linear_velocity_radius_m_per_s"], Fraction("3.8e-7"))
                self.assertLess(proof["max_body_angular_velocity_radius_rad_per_s"], Fraction("7.4e-6"))
                self.assertLess(proof["resultant_linear_radius_N_s"], Fraction("3.5e-5"))
                self.assertGreater(proof["min_guide_upstop_slack_m_per_s"], Fraction("1.999999"))


if __name__ == "__main__":
    unittest.main()
