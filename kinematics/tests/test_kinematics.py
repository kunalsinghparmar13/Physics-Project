"""Unit tests for kinematics.py (Member 2)."""

import math
import unittest

from config import L1, L2, T1_MAX, T1_MIN, T2_MAX, T2_MIN
from kinematics import _joint_change, clamp_to_reach, fk, ik, ik_continuous


class TestKinematics(unittest.TestCase):
    """Comprehensive unit tests for forward kinematics, reach clamping, and IK."""

    def test_fk_zero_angles(self) -> None:
        """FK with both joint angles at zero aligns along +x at max reach."""
        x, y = fk(0.0, 0.0)
        self.assertAlmostEqual(x, L1 + L2, places=9)
        self.assertAlmostEqual(y, 0.0, places=9)

    def test_fk_90_degree_first_joint(self) -> None:
        """FK with t1 = 90 degrees points along +y when t2 = 0, and bends when t2 != 0."""
        x1, y1 = fk(math.radians(90), 0.0)
        self.assertAlmostEqual(x1, 0.0, places=9)
        self.assertAlmostEqual(y1, L1 + L2, places=9)

        x2, y2 = fk(math.radians(90), math.radians(-90))
        self.assertAlmostEqual(x2, L2, places=9)
        self.assertAlmostEqual(y2, L1, places=9)

    def test_fk_ik_round_trip_reachable_targets(self) -> None:
        """FK -> IK -> FK recovers reachable targets on the positive elbow branch."""
        test_angles = [
            (math.radians(0), math.radians(30)),
            (math.radians(45), math.radians(60)),
            (math.radians(-45), math.radians(90)),
            (math.radians(120), math.radians(75)),
            (math.radians(170), math.radians(60)),
            (math.radians(-80), math.radians(120)),
        ]
        for t1_expected, t2_expected in test_angles:
            with self.subTest(t1_deg=math.degrees(t1_expected), t2_deg=math.degrees(t2_expected)):
                x, y = fk(t1_expected, t2_expected)
                t1_got, t2_got, was_clamped = ik(x, y)
                self.assertFalse(was_clamped)
                self.assertAlmostEqual(t1_got, t1_expected, places=7)
                self.assertAlmostEqual(t2_got, t2_expected, places=7)

                x_back, y_back = fk(t1_got, t2_got)
                self.assertAlmostEqual(x_back, x, places=9)
                self.assertAlmostEqual(y_back, y, places=9)

    def test_ik_at_maximum_radial_reach(self) -> None:
        """IK at max radial reach produces t2 = 0 and recovers the target."""
        r_max = L1 + L2
        for angle_deg in (0.0, 45.0, 90.0, 180.0, -90.0):
            angle = math.radians(angle_deg)
            tx = r_max * math.cos(angle)
            ty = r_max * math.sin(angle)
            with self.subTest(angle_deg=angle_deg):
                # Pull slightly inside by 1e-15 only if float cos/sin nudges hypot over r_max.
                t1, t2, was_clamped = ik(tx, ty)
                self.assertGreaterEqual(t1, T1_MIN)
                self.assertLessEqual(t1, T1_MAX)
                self.assertAlmostEqual(t2, 0.0, places=7)
                x_back, y_back = fk(t1, t2)
                self.assertAlmostEqual(x_back, tx, places=9)
                self.assertAlmostEqual(y_back, ty, places=9)
                if math.hypot(tx, ty) <= r_max:
                    self.assertFalse(was_clamped)

    def test_ik_at_minimum_radial_reach(self) -> None:
        """At r_min = abs(L1 - L2), radial clamping is False but t2=pi hits T2_MAX."""
        r_min = abs(L1 - L2)
        cx, cy, radial_clamped = clamp_to_reach(r_min, 0.0)
        self.assertFalse(radial_clamped)
        self.assertAlmostEqual(cx, r_min, places=9)
        self.assertAlmostEqual(cy, 0.0, places=9)

        # Geometric IK at r_min requires t2 = 180 deg, which exceeds T2_MAX = 150 deg.
        t1, t2, was_clamped = ik(r_min, 0.0)
        self.assertTrue(was_clamped)
        self.assertGreaterEqual(t1, T1_MIN)
        self.assertLessEqual(t1, T1_MAX)
        self.assertAlmostEqual(t2, T2_MAX, places=9)

    def test_unreachable_far_target(self) -> None:
        """A target well beyond L1 + L2 is radially clamped along the same direction."""
        tx, ty = 1.0, 1.0
        cx, cy, radial_clamped = clamp_to_reach(tx, ty)
        self.assertTrue(radial_clamped)
        self.assertAlmostEqual(math.hypot(cx, cy), L1 + L2, places=9)
        self.assertAlmostEqual(math.atan2(cy, cx), math.atan2(ty, tx), places=9)

        t1, t2, ik_clamped = ik(tx, ty)
        self.assertTrue(ik_clamped)
        self.assertAlmostEqual(t1, math.atan2(ty, tx), places=7)
        self.assertAlmostEqual(t2, 0.0, places=7)
        x_end, y_end = fk(t1, t2)
        self.assertAlmostEqual(x_end, cx, places=9)
        self.assertAlmostEqual(y_end, cy, places=9)

    def test_joint_angle_limit_enforcement(self) -> None:
        """IK clips joint angles that violate T1_MIN, T1_MAX, or T2_MAX."""
        # Target in the -x/-y forbidden shoulder sector where both branches violate T1_MIN (-90 deg).
        t1_low, t2_low, clamped_low = ik(-0.24, -0.4157)
        self.assertTrue(clamped_low)
        self.assertAlmostEqual(t1_low, T1_MIN, places=9)
        self.assertGreaterEqual(t2_low, T2_MIN)
        self.assertLessEqual(t2_low, T2_MAX)

        # Target in the -x/-y forbidden shoulder sector closer to T1_MAX (+180 deg).
        t1_high, t2_high, clamped_high = ik(-0.45, -0.20)
        self.assertTrue(clamped_high)
        self.assertAlmostEqual(t1_high, T1_MAX, places=9)
        self.assertGreaterEqual(t2_high, T2_MIN)
        self.assertLessEqual(t2_high, T2_MAX)

        # Target inside radial reach but requiring t2 > T2_MAX (150 deg).
        t1_elbow, t2_elbow, clamped_elbow = ik(0.12, 0.0)
        self.assertTrue(clamped_elbow)
        self.assertGreaterEqual(t1_elbow, T1_MIN)
        self.assertLessEqual(t1_elbow, T1_MAX)
        self.assertAlmostEqual(t2_elbow, T2_MAX, places=9)

    def test_origin_handling(self) -> None:
        """Origin (0, 0) is handled deterministically without division by zero."""
        cx, cy, radial_clamped = clamp_to_reach(0.0, 0.0)
        self.assertTrue(radial_clamped)
        self.assertAlmostEqual(cx, abs(L1 - L2), places=9)
        self.assertAlmostEqual(cy, 0.0, places=9)

        # Repeated calls must be identical and finite.
        self.assertEqual(clamp_to_reach(0.0, 0.0), (cx, cy, radial_clamped))

        t1, t2, ik_clamped = ik(0.0, 0.0)
        self.assertTrue(ik_clamped)
        self.assertTrue(math.isfinite(t1))
        self.assertTrue(math.isfinite(t2))
        self.assertGreaterEqual(t1, T1_MIN)
        self.assertLessEqual(t1, T1_MAX)
        self.assertGreaterEqual(t2, T2_MIN)
        self.assertLessEqual(t2, T2_MAX)

    def test_nan_and_infinite_input_rejection(self) -> None:
        """NaN and +/-inf inputs raise ValueError across fk, clamp_to_reach, and ik."""
        bad_values = [float("nan"), float("inf"), float("-inf")]
        for func in (fk, clamp_to_reach, ik):
            for bad in bad_values:
                with self.subTest(func=func.__name__, arg="first", value=bad):
                    with self.assertRaises(ValueError):
                        func(bad, 0.2)
                with self.subTest(func=func.__name__, arg="second", value=bad):
                    with self.assertRaises(ValueError):
                        func(0.2, bad)

    def test_numerical_stability_near_reach_boundaries(self) -> None:
        """Points within epsilon of r_min and r_max do not trigger acos domain errors."""
        r_min = abs(L1 - L2)
        r_max = L1 + L2
        boundary_radii = [
            r_max - 1e-12,
            r_max,
            r_max + 1e-12,
            r_min - 1e-12,
            r_min,
            r_min + 1e-12,
        ]
        for angle_deg in (0.0, 30.0, 73.5, 135.0, 180.0, -45.0):
            angle = math.radians(angle_deg)
            for r in boundary_radii:
                tx = r * math.cos(angle)
                ty = r * math.sin(angle)
                with self.subTest(angle_deg=angle_deg, r=r):
                    cx, cy, _ = clamp_to_reach(tx, ty)
                    c_r = math.hypot(cx, cy)
                    self.assertGreaterEqual(c_r, r_min - 1e-12)
                    self.assertLessEqual(c_r, r_max + 1e-12)

                    t1, t2, _ = ik(tx, ty)
                    self.assertTrue(math.isfinite(t1))
                    self.assertTrue(math.isfinite(t2))
                    self.assertGreaterEqual(t1, T1_MIN)
                    self.assertLessEqual(t1, T1_MAX)
                    self.assertGreaterEqual(t2, T2_MIN)
                    self.assertLessEqual(t2, T2_MAX)

    def test_branch_selection_positive_when_both_valid(self) -> None:
        """Target (0.30, 0.20) has both branches valid and defaults to positive elbow."""
        tx, ty = 0.30, 0.20
        t1, t2, was_clamped = ik(tx, ty)
        self.assertFalse(was_clamped)
        self.assertGreater(t2, 0.0)
        self.assertAlmostEqual(t1, 0.0, places=7)
        self.assertAlmostEqual(t2, math.pi / 2.0, places=7)
        fx, fy = fk(t1, t2)
        self.assertLess(math.hypot(fx - tx, fy - ty), 1e-9)

    def test_branch_selection_negative_when_only_negative_valid(self) -> None:
        """Targets where positive branch violates T1_MIN select the valid negative branch."""
        for tx, ty in ((0.15, -0.25), (0.0, -0.40)):
            with self.subTest(x=tx, y=ty):
                t1, t2, was_clamped = ik(tx, ty)
                self.assertFalse(was_clamped)
                self.assertLess(t2, 0.0)
                self.assertGreaterEqual(t1, T1_MIN)
                self.assertLessEqual(t1, T1_MAX)
                self.assertGreaterEqual(t2, T2_MIN)
                self.assertLessEqual(t2, T2_MAX)
                fx, fy = fk(t1, t2)
                self.assertLess(math.hypot(fx - tx, fy - ty), 1e-9)

    def test_branch_selection_positive_when_only_positive_valid(self) -> None:
        """Target (-0.32, 0.12) violates T1_MAX on negative branch, so selects positive."""
        tx, ty = -0.32, 0.12
        t1, t2, was_clamped = ik(tx, ty)
        self.assertFalse(was_clamped)
        self.assertGreater(t2, 0.0)
        self.assertGreaterEqual(t1, T1_MIN)
        self.assertLessEqual(t1, T1_MAX)
        self.assertGreaterEqual(t2, T2_MIN)
        self.assertLessEqual(t2, T2_MAX)
        fx, fy = fk(t1, t2)
        self.assertLess(math.hypot(fx - tx, fy - ty), 1e-9)

    def test_both_branches_invalid_selects_smaller_fk_error(self) -> None:
        """When neither branch is valid, ik clips both and picks smaller FK error."""
        # At (-0.24, -0.4157), both branches clip to T1_MIN; negative t2 gives smaller error.
        t1_a, t2_a, clamped_a = ik(-0.24, -0.4157)
        self.assertTrue(clamped_a)
        self.assertAlmostEqual(t1_a, T1_MIN, places=9)
        self.assertLess(t2_a, 0.0)
        fx_a, fy_a = fk(t1_a, t2_a)
        fx_opp, fy_opp = fk(t1_a, -t2_a)
        self.assertLessEqual(
            math.hypot(fx_a - (-0.24), fy_a - (-0.4157)),
            math.hypot(fx_opp - (-0.24), fy_opp - (-0.4157)),
        )

        # Target inside r_min (0.05, 0.0) is clamped radially and by T2_MAX.
        t1_b, t2_b, clamped_b = ik(0.05, 0.0)
        self.assertTrue(clamped_b)
        self.assertGreaterEqual(t1_b, T1_MIN)
        self.assertLessEqual(t1_b, T1_MAX)
        self.assertGreaterEqual(t2_b, T2_MIN)
        self.assertLessEqual(t2_b, T2_MAX)

    def test_ik_continuous_starts_from_positive_and_negative_branches(self) -> None:
        """Starting from positive or negative elbow stays on that branch when feasible."""
        tx, ty = 0.30, 0.20

        # Previous angles near positive elbow branch (0 deg, +90 deg)
        t1_p, t2_p, clamped_p = ik_continuous(tx, ty, math.radians(5), math.radians(85))
        self.assertFalse(clamped_p)
        self.assertGreater(t2_p, 0.0)
        self.assertAlmostEqual(t1_p, 0.0, places=7)
        self.assertAlmostEqual(t2_p, math.pi / 2.0, places=7)

        # Previous angles near negative elbow branch (+67.38 deg, -90 deg)
        t1_n, t2_n, clamped_n = ik_continuous(tx, ty, math.radians(65), math.radians(-85))
        self.assertFalse(clamped_n)
        self.assertLess(t2_n, 0.0)
        self.assertAlmostEqual(t2_n, -math.pi / 2.0, places=7)
        fx_n, fy_n = fk(t1_n, t2_n)
        self.assertLess(math.hypot(fx_n - tx, fy_n - ty), 1e-9)

    def test_ik_continuous_preserves_branch_over_sequence(self) -> None:
        """A sequence of nearby targets preserves the negative elbow branch smoothly."""
        prev_t1, prev_t2 = math.radians(67.0), math.radians(-90.0)
        targets = [
            (0.30 - 0.01 * i, 0.20 + 0.005 * i) for i in range(10)
        ]
        for tx, ty in targets:
            with self.subTest(x=tx, y=ty):
                t1, t2, was_clamped = ik_continuous(tx, ty, prev_t1, prev_t2)
                self.assertFalse(was_clamped)
                self.assertLess(t2, 0.0)
                self.assertGreaterEqual(t1, T1_MIN)
                self.assertLessEqual(t1, T1_MAX)
                self.assertGreaterEqual(t2, T2_MIN)
                self.assertLessEqual(t2, T2_MAX)
                fx, fy = fk(t1, t2)
                self.assertLess(math.hypot(fx - tx, fy - ty), 1e-9)
                prev_t1, prev_t2 = t1, t2

    def test_ik_continuous_both_feasible_picks_nearest_physical(self) -> None:
        """When both branches are feasible, nearest physical joint posture is selected."""
        tx, ty = 0.30, 0.20
        t1_n, t2_n, clamped_n = ik_continuous(tx, ty, math.radians(65.0), math.radians(-85.0))
        self.assertFalse(clamped_n)
        self.assertLess(t2_n, 0.0)
        self.assertGreaterEqual(t1_n, T1_MIN)
        self.assertLessEqual(t1_n, T1_MAX)
        self.assertGreaterEqual(t2_n, T2_MIN)
        self.assertLessEqual(t2_n, T2_MAX)

        t1_p, t2_p, clamped_p = ik_continuous(tx, ty, math.radians(2.0), math.radians(85.0))
        self.assertFalse(clamped_p)
        self.assertGreater(t2_p, 0.0)

    def test_ik_continuous_only_one_branch_feasible(self) -> None:
        """When only one branch is feasible, it is selected even from opposite previous angles."""
        # (0.15, -0.25) is only feasible on negative branch; start from positive branch.
        t1_neg, t2_neg, clamped_neg = ik_continuous(
            0.15, -0.25, math.radians(10), math.radians(80)
        )
        self.assertFalse(clamped_neg)
        self.assertLess(t2_neg, 0.0)
        self.assertGreaterEqual(t1_neg, T1_MIN)
        self.assertLessEqual(t1_neg, T1_MAX)
        self.assertGreaterEqual(t2_neg, T2_MIN)
        self.assertLessEqual(t2_neg, T2_MAX)

        # (-0.32, 0.12) is only feasible on positive branch; start from negative branch.
        t1_pos, t2_pos, clamped_pos = ik_continuous(
            -0.32, 0.12, math.radians(-20), math.radians(-90)
        )
        self.assertFalse(clamped_pos)
        self.assertGreater(t2_pos, 0.0)
        self.assertGreaterEqual(t1_pos, T1_MIN)
        self.assertLessEqual(t1_pos, T1_MAX)
        self.assertGreaterEqual(t2_pos, T2_MIN)
        self.assertLessEqual(t2_pos, T2_MAX)

    def test_ik_continuous_neither_feasible_error_and_tie_break(self) -> None:
        """When neither branch is feasible, smallest FK error wins; ties break by proximity."""
        # (-0.24, -0.4157): negative clipped branch has smaller FK error even from +t2 prev.
        t1_a, t2_a, clamped_a = ik_continuous(
            -0.24, -0.4157, math.radians(-85), math.radians(30)
        )
        self.assertTrue(clamped_a)
        self.assertAlmostEqual(t1_a, T1_MIN, places=9)
        self.assertLess(t2_a, 0.0)
        fx_a, fy_a = fk(t1_a, t2_a)
        fx_opp, fy_opp = fk(t1_a, -t2_a)
        self.assertLessEqual(
            math.hypot(fx_a - (-0.24), fy_a - (-0.4157)),
            math.hypot(fx_opp - (-0.24), fy_opp - (-0.4157)),
        )

        # (0.12, 0.0): both clipped branches tie on endpoint error -> choose nearest to prev (-120 deg).
        t1_b, t2_b, clamped_b = ik_continuous(0.12, 0.0, 0.0, math.radians(-120))
        self.assertTrue(clamped_b)
        self.assertAlmostEqual(t2_b, T2_MIN, places=9)
        self.assertGreaterEqual(t1_b, T1_MIN)
        self.assertLessEqual(t1_b, T1_MAX)

    def test_ik_continuous_invalid_previous_angles_raise_value_error(self) -> None:
        """Invalid or non-finite previous angles raise ValueError."""
        invalid_values = [float("nan"), float("inf"), float("-inf"), None, "0.0", True]
        for bad in invalid_values:
            with self.subTest(arg="previous_t1", value=bad):
                with self.assertRaises(ValueError):
                    ik_continuous(0.30, 0.20, bad, 0.0)  # type: ignore[arg-type]
            with self.subTest(arg="previous_t2", value=bad):
                with self.assertRaises(ValueError):
                    ik_continuous(0.30, 0.20, 0.0, bad)  # type: ignore[arg-type]

    def test_physical_joint_displacement_near_limits(self) -> None:
        """Physical displacement does not wrap across forbidden joint-limit gaps."""
        # Moving from +179 deg to -89 deg within [-90, 180] is 268 deg, not 92 deg.
        self.assertAlmostEqual(
            _joint_change(math.radians(-89.0), 0.0, math.radians(179.0), 0.0),
            math.radians(268.0),
            places=9,
        )
        # Moving from +145 deg to -145 deg within [-150, 150] is 290 deg, not 70 deg.
        self.assertAlmostEqual(
            _joint_change(0.0, math.radians(-145.0), 0.0, math.radians(145.0)),
            math.radians(290.0),
            places=9,
        )

        # Near T1_MAX (+179 deg), target at (-45 deg, r=0.25 m) has:
        # - positive branch (-86.2 deg, +124.2 deg): physical 359.4 deg (wrapped would say 189 deg)
        # - negative branch ( -3.8 deg, -124.2 deg): physical 337.0 deg (wrapped would say 331.4 deg)
        tx = 0.25 * math.cos(math.radians(-45.0))
        ty = 0.25 * math.sin(math.radians(-45.0))
        t1, t2, was_clamped = ik_continuous(tx, ty, math.radians(179.0), math.radians(30.0))
        self.assertFalse(was_clamped)
        self.assertLess(t2, 0.0)
        self.assertGreater(t1, math.radians(-10.0))
        fx, fy = fk(t1, t2)
        self.assertLess(math.hypot(fx - tx, fy - ty), 1e-9)

    def test_continuous_trajectory_stays_on_negative_branch(self) -> None:
        """The 12-step continuous trajectory remains smoothly on the negative branch."""
        prev_t1 = math.radians(60.0)
        prev_t2 = math.radians(-90.0)
        targets = [
            (0.32, 0.16),
            (0.31, 0.12),
            (0.30, 0.08),
            (0.29, 0.04),
            (0.28, 0.00),
            (0.27, -0.04),
            (0.26, -0.08),
            (0.25, -0.12),
            (0.23, -0.16),
            (0.21, -0.20),
            (0.18, -0.23),
            (0.15, -0.25),
        ]
        for tx, ty in targets:
            with self.subTest(x=tx, y=ty):
                t1, t2, was_clamped = ik_continuous(tx, ty, prev_t1, prev_t2)
                self.assertFalse(was_clamped)
                self.assertLess(t2, 0.0)
                self.assertGreaterEqual(t1, T1_MIN)
                self.assertLessEqual(t1, T1_MAX)
                self.assertGreaterEqual(t2, T2_MIN)
                self.assertLessEqual(t2, T2_MAX)
                fx, fy = fk(t1, t2)
                self.assertLess(math.hypot(fx - tx, fy - ty), 1e-9)
                prev_t1, prev_t2 = t1, t2

    def test_ik_continuous_rejects_previous_angles_outside_joint_limits(self) -> None:
        """Previous angles outside [T1_MIN, T1_MAX] or [T2_MIN, T2_MAX] raise ValueError."""
        out_of_limits_t1 = [
            T1_MIN - 1e-9,
            math.radians(-120.0),
            T1_MAX + 1e-9,
            math.radians(200.0),
        ]
        for bad_t1 in out_of_limits_t1:
            with self.subTest(previous_t1=bad_t1):
                with self.assertRaises(ValueError):
                    ik_continuous(0.30, 0.20, bad_t1, 0.0)

        out_of_limits_t2 = [
            T2_MIN - 1e-9,
            math.radians(-160.0),
            T2_MAX + 1e-9,
            math.radians(160.0),
        ]
        for bad_t2 in out_of_limits_t2:
            with self.subTest(previous_t2=bad_t2):
                with self.assertRaises(ValueError):
                    ik_continuous(0.30, 0.20, 0.0, bad_t2)

    def test_ik_continuous_accepts_exact_joint_limit_boundaries(self) -> None:
        """Previous angles exactly on T1_MIN, T1_MAX, T2_MIN, T2_MAX are accepted."""
        boundary_pairs = [
            (T1_MIN, 0.0),
            (T1_MAX, 0.0),
            (0.0, T2_MIN),
            (0.0, T2_MAX),
            (T1_MIN, T2_MIN),
            (T1_MAX, T2_MAX),
        ]
        for prev_t1, prev_t2 in boundary_pairs:
            with self.subTest(prev_t1_deg=math.degrees(prev_t1), prev_t2_deg=math.degrees(prev_t2)):
                tx, ty = fk(prev_t1, prev_t2)
                t1, t2, was_clamped = ik_continuous(tx, ty, prev_t1, prev_t2)
                self.assertFalse(was_clamped)
                self.assertAlmostEqual(t1, prev_t1, places=9)
                self.assertAlmostEqual(t2, prev_t2, places=9)


if __name__ == "__main__":
    unittest.main()
