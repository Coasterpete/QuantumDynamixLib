import unittest
from copy import deepcopy
from fractions import Fraction as Q
from itertools import product

from verify_entrance import (BASIS_BUDGET, box_norm_upper, check_publication, dot, equation_digest,
                             independent_indices, load_capture, load_pose, matvec, norm,
                             running_row_errors, scalar_force_error, verify)


class FrozenEntranceVerificationTests(unittest.TestCase):
    def test_ill_conditioned_row_retains_a_nonzero_exact_tail(self):
        tiny = Q(1, 2**48)
        exact = [[Q(1), Q(0)], [Q(1), tiny]]
        comparison = [exact[0], exact[0]]
        self.assertEqual([0, 1], independent_indices(exact))
        self.assertEqual([0], independent_indices(comparison))
        self.assertEqual(tiny, norm([Q(0), tiny], [[1, 0], [0, 1]]))
        # The tiny component still changes the sign of the original slack.
        x = [0, -1]
        self.assertEqual([0, -tiny], matvec(exact, x))
        self.assertEqual([0, 0], matvec(comparison, x))

    def test_asymmetric_box_bound_covers_all_vertices(self):
        metric = [[Q(2), Q(-1)], [Q(-1), Q(3)]]
        center, width = [Q(1), Q(-3)], [Q(1, 2), Q(1, 3)]
        radius = box_norm_upper(center, width, metric)
        for signs in product((-1, 1), repeat=2):
            vertex = [a + s*b for a, s, b in zip(center, signs, width, strict=True)]
            self.assertGreaterEqual(radius**2, dot(vertex, matvec(metric, vertex)))

    def test_publication_rounding_can_cross_the_exact_gate(self):
        tolerance = Q(1e-10)
        radii = [Q(0), tolerance / 2, tolerance / 2]
        self.assertTrue(all(check_publication([0, 0, 0], radii).values()))
        checks = check_publication([0, 0, tolerance / 16], radii)
        self.assertTrue(checks["angular_velocity"])
        self.assertFalse(checks["linear_impulse"])

    def test_projected_tail_support_keeps_both_tangents_in_each_original_disk(self):
        normals = [[Q(2), 0], [0, Q(1)]]
        tangents = [[Q(3), 0], [Q(4), 0], [0, Q(-1)], [0, Q(2)]]
        first, second = running_row_errors(normals, tangents, [[1, 1], [1, -1]])
        self.assertEqual([(2, 3, 4), (1, -1, 2)], first)
        self.assertEqual([(2, 3, 4), (-1, 1, -2)], second)
        # The first contact's disk has support sqrt(3^2 + 4^2) in either test.
        self.assertEqual(Q(21), scalar_force_error(first, Q(7), Q(1, 5)))
        self.assertEqual(Q(21), scalar_force_error(second, Q(7), Q(1, 5)))

    def test_pose_rejects_modified_original_equations(self):
        capture = load_capture("symmetric")
        pose = load_pose("symmetric", capture)
        self.assertEqual([2.5, 0, 0], pose["WorldMomentDatum"])
        changed = deepcopy(capture)
        changed["Lower"][0] += 1e-15
        self.assertNotEqual(pose["EquationSha256"], equation_digest(changed))
        with self.assertRaisesRegex(ValueError, "Pose equation hash"):
            load_pose("symmetric", changed)

    def test_exhausted_work_keeps_the_original_all_solutions_ball(self):
        capture = load_capture("symmetric")
        report = verify(capture, load_pose("symmetric", capture), budget=1)
        self.assertEqual("work_exhausted", report["status"])
        self.assertEqual(1, report["tested_bases"])
        self.assertEqual(report["b1_mass_radius"], report["mass_radius"])
        self.assertFalse(any(report["research_threshold_checks"].values()))
        self.assertIsNone(report["linear_impulse_refinement"])

    def test_both_archived_entrances_pass_the_refined_independent_gate(self):
        for name in ("symmetric", "eccentric"):
            with self.subTest(name=name):
                capture = load_capture(name)
                report = verify(capture, load_pose(name, capture))
                self.assertEqual("complete", report["status"])
                self.assertEqual(BASIS_BUDGET, report["tested_bases"])
                self.assertEqual(252, report["independent_bases"])
                self.assertEqual({"linear_velocity": True, "angular_velocity": True, "linear_impulse": False},
                                 report["b2_threshold_checks"])
                self.assertEqual({"linear_velocity": True, "angular_velocity": True, "linear_impulse": True},
                                 report["research_threshold_checks"])
                self.assertLess(report["mass_radius"], Q("7.1e-12"))
                self.assertLess(report["radii"][2], Q("2.65e-10"))
                self.assertLess(report["radii"][3], Q("7.38e-10"))
                residuals = report["original_center_body_momentum_residuals_linear_N_s_angular_N_m_s"]
                self.assertEqual(26, len(residuals))
                self.assertLess(max(max(pair) for pair in residuals), Q("3e-13"))
                self.assertGreater(report["min_guide_upstop_slack_m_per_s"], Q("1.999999"))
                expected_roll = Q("0.27468") if name == "eccentric" else Q(0)
                self.assertLess(abs(report["angular_impulse_center_N_m_s"][0] - expected_roll), Q("1e-11"))

                refinement = report["linear_impulse_refinement"]
                self.assertTrue(refinement["passes_publication_bound"])
                self.assertLess(refinement["twice_rounded_radius_N_s"], Q("1e-11"))
                self.assertLess(refinement["rounded_component_sum_N_s"], Q("1e-11"))
                self.assertLessEqual(refinement["rounded_l1_radius_N_s"], refinement["rounded_component_sum_N_s"])
                self.assertLess(refinement["coupled_radius_N_s"], Q("5e-12"))
                self.assertLess(refinement["rounding_N_s"], Q("2e-15"))
                self.assertEqual([float(value) for value in refinement["center_N_s"]],
                                 refinement["binary64_center_N_s"])


if __name__ == "__main__":
    unittest.main()
