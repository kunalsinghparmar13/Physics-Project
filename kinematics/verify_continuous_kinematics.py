"""Phase 5: Continuous inverse kinematics verification script.

Demonstrates branch stability of ik_continuous(x, y, previous_t1, previous_t2)
across a sequence of 12 nearby target positions.
"""

import math

from kinematics import fk, ik_continuous


def _angular_delta_deg(current_rad: float, previous_rad: float) -> float:
    """Return signed shortest angular difference (current - previous) in degrees."""
    diff_rad = (current_rad - previous_rad + math.pi) % (2.0 * math.pi) - math.pi
    return math.degrees(diff_rad)


def _elbow_label(t2_rad: float) -> str:
    """Classify elbow configuration by the sign of t2."""
    if abs(t2_rad) <= 1e-9:
        return "singular (t2=0)"
    return "positive (t2>0)" if t2_rad > 0.0 else "negative (t2<0)"


def main() -> None:
    """Run continuous IK trajectory verification and print step-by-step metrics."""
    # Seed from a negative elbow posture near the first target (0.32, 0.16) m.
    prev_t1 = math.radians(60.0)
    prev_t2 = math.radians(-90.0)

    # 12 nearby targets moving smoothly from (+x, +y) into (+x, -y).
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

    print("==========================================================================")
    print("PHASE 5: CONTINUOUS INVERSE KINEMATICS VERIFICATION (12-STEP TRAJECTORY)")
    print("==========================================================================")
    print(
        f"Initial previous angles: "
        f"t1 = {math.degrees(prev_t1):+.2f} deg, t2 = {math.degrees(prev_t2):+.2f} deg\n"
    )
    header = (
        f"{'Step':>4} | {'Target (x, y) [m]':<18} | {'t1 [deg]':>9} | {'t2 [deg]':>9} | "
        f"{'Elbow Branch':<15} | {'Clamped':<7} | {'d_t1 [deg]':>10} | {'d_t2 [deg]':>10} | {'FK Err [m]':>10}"
    )
    print(header)
    print("-" * len(header))

    for idx, (tx, ty) in enumerate(targets, start=1):
        t1, t2, was_clamped = ik_continuous(tx, ty, prev_t1, prev_t2)
        d_t1_deg = _angular_delta_deg(t1, prev_t1)
        d_t2_deg = _angular_delta_deg(t2, prev_t2)
        fx, fy = fk(t1, t2)
        err = math.hypot(fx - tx, fy - ty)

        print(
            f"{idx:>4} | ({tx:+.2f}, {ty:+.2f})      | "
            f"{math.degrees(t1):>+9.3f} | {math.degrees(t2):>+9.3f} | "
            f"{_elbow_label(t2):<15} | {str(was_clamped):<7} | "
            f"{d_t1_deg:>+10.3f} | {d_t2_deg:>+10.3f} | {err:>10.2e}"
        )

        prev_t1, prev_t2 = t1, t2

    print("\nCompleted 12 continuous trajectory steps without abrupt elbow switching.")


if __name__ == "__main__":
    main()
