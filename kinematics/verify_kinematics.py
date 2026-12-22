"""Independent numerical verification script for kinematics.py (Phase 2.1)."""

import math

import config
from kinematics import clamp_to_reach, fk, ik


def main() -> None:
    """Run and display the four requested numerical verification cases."""
    print("=== SCARA Kinematics Independent Verification ===")
    print(
        f"Config: L1={config.L1:.2f} m, L2={config.L2:.2f} m, "
        f"r_min={abs(config.L1 - config.L2):.2f} m, "
        f"r_max={config.L1 + config.L2:.2f} m"
    )
    print()

    # CASE 1: t1 = 0 deg, t2 = 0 deg
    t1_c1 = math.radians(0.0)
    t2_c1 = math.radians(0.0)
    x1, y1 = fk(t1_c1, t2_c1)
    print("CASE 1: FK at t1 = 0 deg, t2 = 0 deg")
    print(f"  Input : t1 = {t1_c1:.6f} rad (0.00 deg), t2 = {t2_c1:.6f} rad (0.00 deg)")
    print(f"  Output: x = {x1:.6f} m, y = {y1:.6f} m")
    print()

    # CASE 2: t1 = 90 deg, t2 = 0 deg
    t1_c2 = math.radians(90.0)
    t2_c2 = math.radians(0.0)
    x2, y2 = fk(t1_c2, t2_c2)
    print("CASE 2: FK at t1 = 90 deg, t2 = 0 deg")
    print(f"  Input : t1 = {t1_c2:.6f} rad (90.00 deg), t2 = {t2_c2:.6f} rad (0.00 deg)")
    print(f"  Output: x = {x2:.6f} m, y = {y2:.6f} m")
    print()

    # CASE 3: Target (0.30, 0.20) m -> IK -> FK
    target_x3, target_y3 = 0.30, 0.20
    t1_c3, t2_c3, clamped_c3 = ik(target_x3, target_y3)
    rec_x3, rec_y3 = fk(t1_c3, t2_c3)
    err_c3 = math.hypot(rec_x3 - target_x3, rec_y3 - target_y3)
    print("CASE 3: IK -> FK round-trip for target (0.30, 0.20) m")
    print(f"  Target            : x = {target_x3:.6f} m, y = {target_y3:.6f} m")
    print(f"  t1 (radians)      : {t1_c3:.6f} rad")
    print(f"  t2 (radians)      : {t2_c3:.6f} rad")
    print(f"  t1 (degrees)      : {math.degrees(t1_c3):.4f} deg")
    print(f"  t2 (degrees)      : {math.degrees(t2_c3):.4f} deg")
    print(f"  was_clamped       : {clamped_c3}")
    print(f"  Reconstructed FK  : x = {rec_x3:.6f} m, y = {rec_y3:.6f} m")
    print(f"  Position error    : {err_c3:.3e} m")
    print()

    # CASE 4: Target (1.00, 0.00) m -> unreachable target handling
    target_x4, target_y4 = 1.00, 0.00
    clamped_x4, clamped_y4, radial_clamped_c4 = clamp_to_reach(target_x4, target_y4)
    t1_c4, t2_c4, ik_clamped_c4 = ik(target_x4, target_y4)
    end_x4, end_y4 = fk(t1_c4, t2_c4)
    print("CASE 4: Unreachable target (1.00, 0.00) m")
    print(f"  Target            : x = {target_x4:.6f} m, y = {target_y4:.6f} m")
    print(
        f"  clamp_to_reach    : x = {clamped_x4:.6f} m, y = {clamped_y4:.6f} m "
        f"(was_clamped={radial_clamped_c4})"
    )
    print(f"  t1 (radians)      : {t1_c4:.6f} rad ({math.degrees(t1_c4):.4f} deg)")
    print(f"  t2 (radians)      : {t2_c4:.6f} rad ({math.degrees(t2_c4):.4f} deg)")
    print(f"  ik was_clamped    : {ik_clamped_c4}")
    print(f"  Resulting FK      : x = {end_x4:.6f} m, y = {end_y4:.6f} m")


if __name__ == "__main__":
    main()
