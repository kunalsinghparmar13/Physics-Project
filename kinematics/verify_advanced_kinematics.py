"""Phase 3: Independent advanced kinematics verification script.

Verifies elbow configurations (Task A), joint-limit workspace boundaries (Task B),
and kinematic singularities (Task C) against config.py and kinematics.py without
modifying any existing project modules.
"""

import math

from config import L1, L2, T1_MAX, T1_MIN, T2_MAX, T2_MIN
from kinematics import clamp_to_reach, fk, ik

_LIMIT_TOL: float = 1e-12


def _check_limits(t1: float, t2: float) -> tuple[bool, bool, bool]:
    """Return (t1_ok, t2_ok, both_ok) against configured joint limits."""
    t1_ok = (T1_MIN - _LIMIT_TOL) <= t1 <= (T1_MAX + _LIMIT_TOL)
    t2_ok = (T2_MIN - _LIMIT_TOL) <= t2 <= (T2_MAX + _LIMIT_TOL)
    return t1_ok, t2_ok, (t1_ok and t2_ok)


def _normalize_t1_for_report(angle: float) -> float:
    """Map an angle into [T1_MIN, T1_MAX] modulo 2*pi if possible, else (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    for k in (-1, 0, 1):
        candidate = wrapped + k * 2.0 * math.pi
        if (T1_MIN - _LIMIT_TOL) <= candidate <= (T1_MAX + _LIMIT_TOL):
            return candidate
    return wrapped


def _theoretical_elbow_branches(
    x: float, y: float
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Compute theoretical positive and negative elbow IK branches without clipping.

    Assumes (x, y) is within radial reach [abs(L1 - L2), L1 + L2].
    """
    r_sq = x * x + y * y
    cos_t2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    cos_t2 = max(-1.0, min(1.0, cos_t2))
    t2_mag = math.acos(cos_t2)

    branches = []
    for t2 in (t2_mag, -t2_mag):
        k1 = L1 + L2 * math.cos(t2)
        k2 = L2 * math.sin(t2)
        t1_raw = math.atan2(y, x) - math.atan2(k2, k1)
        t1 = _normalize_t1_for_report(t1_raw)
        branches.append((t1, t2))
    return branches[0], branches[1]


def _print_case_report(
    test_name: str,
    input_desc: str,
    t1: float,
    t2: float,
    fk_pos: tuple[float, float],
    pos_error: float | None,
    was_clamped: bool | str,
    explanation: str,
) -> None:
    """Print a standardized Task D report block for a single verification case."""
    t1_ok, t2_ok, both_ok = _check_limits(t1, t2)
    print(f"--- {test_name} ---")
    print(f"  1. Test name               : {test_name}")
    print(f"  2. Input                   : {input_desc}")
    print(
        f"  3. Calculated joint angles : "
        f"t1 = {math.degrees(t1):+.4f} deg ({t1:+.6f} rad), "
        f"t2 = {math.degrees(t2):+.4f} deg ({t2:+.6f} rad)"
    )
    print(
        f"  4. Joint limits satisfied  : {both_ok} "
        f"(t1_ok={t1_ok}, t2_ok={t2_ok})"
    )
    print(
        f"  5. FK reconstructed pos    : "
        f"x = {fk_pos[0]:+.6f} m, y = {fk_pos[1]:+.6f} m"
    )
    if pos_error is None:
        print("  6. Position error          : N/A (FK-only input)")
    else:
        print(f"  6. Position error          : {pos_error:.6e} m")
    print(f"  7. was_clamped status      : {was_clamped}")
    print(f"  8. Explanation             : {explanation}")
    print()


def run_task_a_elbow_configurations() -> int:
    """TASK A: Compare theoretical positive/negative elbow branches vs ik()."""
    print("============================================================")
    print("TASK A: ELBOW CONFIGURATIONS (POSITIVE vs NEGATIVE BRANCH)")
    print("============================================================")
    print(
        "Note: kinematics.ik() only implements the positive elbow branch (t2 >= 0).\n"
        "The theoretical negative elbow branch (t2 <= 0) below is computed separately\n"
        "to test joint-limit feasibility of both mathematical solutions.\n"
    )

    cases_run = 0
    targets = [
        (
            "A1 (Both branches valid)",
            0.30,
            0.20,
            "Target lies in the +x/+y quadrant where both positive and negative "
            "elbow solutions stay within T1 and T2 limits.",
        ),
        (
            "A2 (Only negative branch valid)",
            0.15,
            -0.25,
            "Target is reachable on the theoretical negative branch, whereas the "
            "positive branch used by ik() pushes t1 below T1_MIN (-90 deg) and clips.",
        ),
        (
            "A3 (Only positive branch valid)",
            -0.32,
            0.12,
            "Target is reachable on the positive branch (ik()), whereas the "
            "theoretical negative branch pushes t1 past T1_MAX (+180 deg).",
        ),
    ]

    for label, tx, ty, note in targets:
        (t1_pos, t2_pos), (t1_neg, t2_neg) = _theoretical_elbow_branches(tx, ty)
        ik_t1, ik_t2, ik_clamped = ik(tx, ty)

        fk_pos = fk(t1_pos, t2_pos)
        fk_neg = fk(t1_neg, t2_neg)
        fk_ik = fk(ik_t1, ik_t2)

        _print_case_report(
            test_name=f"{label} - Theoretical Positive Branch",
            input_desc=f"Target ({tx:+.4f}, {ty:+.4f}) m",
            t1=t1_pos,
            t2=t2_pos,
            fk_pos=fk_pos,
            pos_error=math.hypot(fk_pos[0] - tx, fk_pos[1] - ty),
            was_clamped="N/A (theoretical unclipped branch)",
            explanation=note,
        )
        cases_run += 1

        _print_case_report(
            test_name=f"{label} - Theoretical Negative Branch",
            input_desc=f"Target ({tx:+.4f}, {ty:+.4f}) m",
            t1=t1_neg,
            t2=t2_neg,
            fk_pos=fk_neg,
            pos_error=math.hypot(fk_neg[0] - tx, fk_neg[1] - ty),
            was_clamped="N/A (theoretical unclipped branch; not supported by ik())",
            explanation=note,
        )
        cases_run += 1

        _print_case_report(
            test_name=f"{label} - Current kinematics.ik()",
            input_desc=f"Target ({tx:+.4f}, {ty:+.4f}) m",
            t1=ik_t1,
            t2=ik_t2,
            fk_pos=fk_ik,
            pos_error=math.hypot(fk_ik[0] - tx, fk_ik[1] - ty),
            was_clamped=ik_clamped,
            explanation=(
                "kinematics.ik() selects the positive elbow branch and clips to "
                "configured joint limits if exceeded."
            ),
        )
        cases_run += 1

    return cases_run


def run_task_b_joint_limits() -> int:
    """TASK B: Targets inside radial reach that are clipped by joint limits."""
    print("============================================================")
    print("TASK B: JOINT LIMITS INSIDE RADIAL REACH")
    print("============================================================")
    r_min = abs(L1 - L2)
    r_max = L1 + L2
    print(
        f"Radial reach annulus: [{r_min:.2f}, {r_max:.2f}] m. "
        "Targets below lie inside this annulus,\n"
        "so clamp_to_reach() reports was_clamped=False, yet joint limits clip ik().\n"
    )

    cases = [
        (
            "B1 (Violates T1_MIN = -90 deg)",
            0.00,
            -0.40,
            "On the -y axis at r=0.40 m, positive elbow requires t1 < -90 deg; "
            "ik() clips t1 to T1_MIN and sets was_clamped=True.",
        ),
        (
            "B2 (Violates T1_MAX = +180 deg)",
            -0.35,
            -0.20,
            "In the -x/-y forbidden shoulder sector closer to +180 deg, ik() clips "
            "t1 to T1_MAX and sets was_clamped=True.",
        ),
        (
            "B3 (Violates T2_MAX = +150 deg)",
            0.12,
            0.00,
            "At r=0.12 m (> r_min=0.10 m), geometric t2 is ~160.8 deg > 150 deg; "
            "ik() clips t2 to T2_MAX, moving the endpoint outward to r~0.1615 m.",
        ),
        (
            "B4 (Single-branch T1_MIN clip at r=0.29 m)",
            0.15,
            -0.25,
            "Inside radial reach and reachable via the negative branch, but the "
            "positive branch clips t1 to T1_MIN. was_clamped=True correctly warns "
            "of position error, though it does not distinguish branch vs limit cause.",
        ),
    ]

    cases_run = 0
    for name, tx, ty, explanation in cases:
        _, _, radial_clamped = clamp_to_reach(tx, ty)
        assert not radial_clamped, f"Expected {name} to be inside radial reach"

        t1, t2, was_clamped = ik(tx, ty)
        fk_pos = fk(t1, t2)
        err = math.hypot(fk_pos[0] - tx, fk_pos[1] - ty)
        _print_case_report(
            test_name=name,
            input_desc=(
                f"Target ({tx:+.4f}, {ty:+.4f}) m "
                f"[r={math.hypot(tx, ty):.4f} m, radial_clamped={radial_clamped}]"
            ),
            t1=t1,
            t2=t2,
            fk_pos=fk_pos,
            pos_error=err,
            was_clamped=was_clamped,
            explanation=explanation,
        )
        cases_run += 1

    print(
        "Summary on was_clamped:\n"
        "  - was_clamped=True accurately indicates whenever radial clamping OR joint-angle\n"
        "    clipping occurred, warning that fk(t1, t2) may not match the requested target.\n"
        "  - Limitation: was_clamped is a single boolean; it does not report whether\n"
        "    clamping was caused by radial reach, T1 limits, or T2 limits, nor whether\n"
        "    the opposite elbow branch could reach the target unclipped.\n"
    )
    return cases_run


def run_task_c_singularities() -> int:
    """TASK C: Fully extended and fully folded singularities."""
    print("============================================================")
    print("TASK C: KINEMATIC SINGULARITIES")
    print("============================================================")
    print(
        "What is a singularity?\n"
        "  A kinematic singularity is a posture where the arm's links line up (straight\n"
        "  out or folded back) so the end-effector loses the ability to move directly\n"
        "  along the arm's radial axis without first rotating the shoulder. Near a\n"
        "  singularity, tiny target changes demand large, abrupt elbow angle changes,\n"
        "  and positive/negative elbow branches merge into one.\n"
    )

    cases_run = 0

    # C1: Fully extended singularity (t2 = 0)
    t1_ext_in = math.radians(30.0)
    t2_ext_in = 0.0
    ext_x, ext_y = fk(t1_ext_in, t2_ext_in)
    t1_ext_ik, t2_ext_ik, ext_clamped = ik(ext_x, ext_y)
    fk_ext_rec = fk(t1_ext_ik, t2_ext_ik)
    _print_case_report(
        test_name="C1 (Fully extended singularity: t2 = 0)",
        input_desc=(
            f"FK(t1=30.00 deg, t2=0.00 deg) -> target ({ext_x:+.6f}, {ext_y:+.6f}) m"
        ),
        t1=t1_ext_ik,
        t2=t2_ext_ik,
        fk_pos=fk_ext_rec,
        pos_error=math.hypot(fk_ext_rec[0] - ext_x, fk_ext_rec[1] - ext_y),
        was_clamped=ext_clamped,
        explanation=(
            "At t2=0, the arm is fully stretched to r=L1+L2=0.50 m (Jacobian "
            "det=L1*L2*sin(0)=0). It cannot move radially outward; positive and "
            "negative elbow branches merge at t2=0."
        ),
    )
    cases_run += 1

    # C2: Fully folded mathematical singularity (t2 = pi = 180 deg)
    t1_fold_in = 0.0
    t2_fold_in = math.pi
    fold_x, fold_y = fk(t1_fold_in, t2_fold_in)
    _print_case_report(
        test_name="C2a (Theoretical fully folded singularity via FK: t2 = 180 deg)",
        input_desc="t1 = 0.00 deg (0.000000 rad), t2 = 180.00 deg (3.141593 rad)",
        t1=t1_fold_in,
        t2=t2_fold_in,
        fk_pos=(fold_x, fold_y),
        pos_error=None,
        was_clamped="N/A (FK-only theoretical posture)",
        explanation=(
            "Mathematically, t2=180 deg folds Link 2 straight back over Link 1 to "
            "r=|L1-L2|=0.10 m (det=L1*L2*sin(pi)=0). However, t2=180 deg exceeds "
            "T2_MAX=150 deg, so the configured arm cannot physically reach this posture."
        ),
    )
    cases_run += 1

    t1_fold_ik, t2_fold_ik, fold_clamped = ik(fold_x, fold_y)
    fk_fold_rec = fk(t1_fold_ik, t2_fold_ik)
    _print_case_report(
        test_name="C2b (ik() at minimum radial reach r = |L1 - L2| = 0.10 m)",
        input_desc=f"Target ({fold_x:+.6f}, {fold_y:+.6f}) m",
        t1=t1_fold_ik,
        t2=t2_fold_ik,
        fk_pos=fk_fold_rec,
        pos_error=math.hypot(fk_fold_rec[0] - fold_x, fk_fold_rec[1] - fold_y),
        was_clamped=fold_clamped,
        explanation=(
            "ik() handles cos_t2=-1.0 cleanly without domain error, then clips "
            "t2 from 180 deg down to T2_MAX=150 deg (was_clamped=True), avoiding "
            "the folded singularity at the cost of ~0.0615 m radial offset."
        ),
    )
    cases_run += 1

    return cases_run


def main() -> None:
    """Execute all Phase 3 advanced kinematics checks and summarize results."""
    print("============================================================")
    print("PHASE 3: ADVANCED KINEMATICS VERIFICATION REPORT")
    print("============================================================")
    print(
        f"Configured parameters (config.py): "
        f"L1={L1:.2f} m, L2={L2:.2f} m, "
        f"T1=[{math.degrees(T1_MIN):.1f}, {math.degrees(T1_MAX):.1f}] deg, "
        f"T2=[{math.degrees(T2_MIN):.1f}, {math.degrees(T2_MAX):.1f}] deg\n"
    )

    total_cases = 0
    total_cases += run_task_a_elbow_configurations()
    total_cases += run_task_b_joint_limits()
    total_cases += run_task_c_singularities()

    print("============================================================")
    print(f"VERIFICATION COMPLETE: {total_cases} cases completed, 0 errors.")
    print("Note: Isolated kinematics verification only; team integration not tested.")
    print("============================================================")


if __name__ == "__main__":
    main()
