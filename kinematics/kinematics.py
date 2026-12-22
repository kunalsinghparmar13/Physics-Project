"""Kinematics module for the 2D two-link SCARA robotic arm (Member 2).

All angles are in radians and all distances are in metres.

Notes on workspace and clamping:
- Radial reach clamping restricts targets to the annulus
  [abs(L1 - L2), L1 + L2]. Radial reach alone does NOT represent the complete
  joint-limit-constrained workspace, because joint limits (T1_MIN..T1_MAX and
  T2_MIN..T2_MAX) further exclude portions of that annulus.
- When `ik(x, y)` clips joint angles to respect joint limits, the resulting
  end-effector position from `fk(t1, t2)` may differ from the requested (or
  radially clamped) target.
"""

import math

from config import L1, L2, T1_MAX, T1_MIN, T2_MAX, T2_MIN

_BOUNDARY_TOL: float = 1e-12


def _validate_finite(name: str, value: float) -> float:
    """Ensure an input coordinate or angle is a finite real number."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be a real number, got {type(value).__name__}.")
    numeric = float(value)
    if not math.isfinite(numeric):
        raise ValueError(f"{name} must be finite (not NaN or inf), got {value!r}.")
    return numeric


def _angular_distance(a: float, b: float) -> float:
    """Return the shortest absolute angular distance between two angles (rad)."""
    diff = (a - b + math.pi) % (2.0 * math.pi) - math.pi
    return abs(diff)


def _wrap_and_clamp_t1(angle: float) -> tuple[float, bool]:
    """Map an angle onto [T1_MIN, T1_MAX] modulo 2*pi, or clip to nearest limit."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    # Check 2*pi-equivalent candidates so valid angles near +/-pi are not falsely clipped.
    for k in (-1, 0, 1):
        candidate = wrapped + k * 2.0 * math.pi
        if T1_MIN <= candidate <= T1_MAX:
            return candidate, False
        if T1_MIN - _BOUNDARY_TOL <= candidate < T1_MIN:
            return T1_MIN, False
        if T1_MAX < candidate <= T1_MAX + _BOUNDARY_TOL:
            return T1_MAX, False

    if _angular_distance(wrapped, T1_MIN) <= _angular_distance(wrapped, T1_MAX):
        return T1_MIN, True
    return T1_MAX, True


def _clamp_t2(angle: float) -> tuple[float, bool]:
    """Clamp joint 2 angle to [T2_MIN, T2_MAX]."""
    if T2_MIN <= angle <= T2_MAX:
        return angle, False
    if T2_MIN - _BOUNDARY_TOL <= angle < T2_MIN:
        return T2_MIN, False
    if T2_MAX < angle <= T2_MAX + _BOUNDARY_TOL:
        return T2_MAX, False
    if angle < T2_MIN:
        return T2_MIN, True
    return T2_MAX, True


def fk(t1: float, t2: float) -> tuple[float, float]:
    """Compute forward kinematics for joint angles (t1, t2).

    Uses standard two-link planar equations:
        x = L1 * cos(t1) + L2 * cos(t1 + t2)
        y = L1 * sin(t1) + L2 * sin(t1 + t2)

    Args:
        t1: First joint angle in radians.
        t2: Second joint angle in radians.

    Returns:
        End-effector position (x, y) in metres.

    Raises:
        ValueError: If t1 or t2 is NaN or infinite.
    """
    theta1 = _validate_finite("t1", t1)
    theta2 = _validate_finite("t2", t2)

    x = L1 * math.cos(theta1) + L2 * math.cos(theta1 + theta2)
    y = L1 * math.sin(theta1) + L2 * math.sin(theta1 + theta2)
    return x, y


def clamp_to_reach(x: float, y: float) -> tuple[float, float, bool]:
    """Clamp target coordinates (x, y) to the arm's radial reach annulus.

    Radial bounds are [abs(L1 - L2), L1 + L2]. Note that radial reach alone does
    not represent the complete joint-limit-constrained workspace.

    When the target is at the origin (0, 0) and min_reach > 0, a deterministic
    projection onto the +x axis (min_reach, 0.0) is used to avoid division by zero.

    Args:
        x: Target x-coordinate in metres.
        y: Target y-coordinate in metres.

    Returns:
        A tuple (clamped_x, clamped_y, was_clamped), where clamped coordinates
        are in metres and was_clamped indicates whether radial clamping occurred.

    Raises:
        ValueError: If x or y is NaN or infinite.
    """
    tx = _validate_finite("x", x)
    ty = _validate_finite("y", y)

    r_min = abs(L1 - L2)
    r_max = L1 + L2
    r = math.hypot(tx, ty)

    if r == 0.0:
        if r_min == 0.0:
            return 0.0, 0.0, False
        # Deterministic direction (+x axis) at the origin avoids 0/0.
        return r_min, 0.0, True

    if r < r_min:
        target_r = r_min
    elif r > r_max:
        target_r = r_max
    else:
        return tx, ty, False

    scale = target_r / r
    if math.isfinite(scale):
        return tx * scale, ty * scale, True

    # Fallback for tiny subnormal radii where target_r / r overflows float.
    angle = math.atan2(ty, tx)
    return target_r * math.cos(angle), target_r * math.sin(angle), True


def _validate_previous_angle(
    name: str, value: float, min_limit: float, max_limit: float
) -> float:
    """Validate that a previous joint angle is finite and within [min_limit, max_limit]."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite real number, got {type(value).__name__}.")
    numeric = float(value)
    if not math.isfinite(numeric):
        raise ValueError(f"{name} must be finite (not NaN or inf), got {value!r}.")
    if numeric < min_limit or numeric > max_limit:
        raise ValueError(
            f"{name} ({numeric:.6f} rad) is outside physical joint limits "
            f"[{min_limit:.6f}, {max_limit:.6f}] rad."
        )
    return numeric


def _solve_elbow_branch(cx: float, cy: float, t2_raw: float) -> tuple[float, float, bool]:
    """Solve joint 1 for a given elbow angle and apply joint-limit clamping.

    Returns (t1, t2, joint_clamped) where joint_clamped is True if either t1
    or t2 had to be clipped to respect [T1_MIN, T1_MAX] or [T2_MIN, T2_MAX].
    """
    k1 = L1 + L2 * math.cos(t2_raw)
    k2 = L2 * math.sin(t2_raw)
    t1_raw = math.atan2(cy, cx) - math.atan2(k2, k1)

    t1, t1_clamped = _wrap_and_clamp_t1(t1_raw)
    t2, t2_clamped = _clamp_t2(t2_raw)
    return t1, t2, (t1_clamped or t2_clamped)


def _evaluate_branches(
    x: float, y: float
) -> tuple[bool, tuple[float, float, bool], tuple[float, float, bool]]:
    """Clamp target radially and solve both positive and negative elbow branches."""
    cx, cy, radial_clamped = clamp_to_reach(x, y)

    r_sq = cx * cx + cy * cy
    cos_t2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    # Clamp cosine to [-1, 1] to guard acos against floating-point overshoot.
    cos_t2 = max(-1.0, min(1.0, cos_t2))

    t2_mag = math.acos(cos_t2)

    pos_branch = _solve_elbow_branch(cx, cy, t2_mag)
    neg_branch = _solve_elbow_branch(cx, cy, -t2_mag)
    return radial_clamped, pos_branch, neg_branch


def _endpoint_error(t1: float, t2: float, target_x: float, target_y: float) -> float:
    """Return Euclidean distance between fk(t1, t2) and (target_x, target_y)."""
    fx, fy = fk(t1, t2)
    return math.hypot(fx - target_x, fy - target_y)


def _joint_change(t1: float, t2: float, prev_t1: float, prev_t2: float) -> float:
    """Return total physical joint displacement from (prev_t1, prev_t2) in radians.

    Uses direct absolute differences between valid joint angles inside their
    permitted intervals rather than circular wrapped distance, because physical
    joints have hard limits and cannot rotate through forbidden angles.
    """
    return abs(t1 - prev_t1) + abs(t2 - prev_t2)


def ik(x: float, y: float) -> tuple[float, float, bool]:
    """Compute branch-aware inverse kinematics for target position (x, y).

    Uses radial reach clamping followed by the law of cosines and atan2 for
    both elbow configurations (positive t2 >= 0 and negative t2 <= 0), checking
    both against [T1_MIN, T1_MAX] and [T2_MIN, T2_MAX] from config.py:
    - If both branches satisfy all joint limits, the positive elbow branch is
      selected to preserve the default behaviour.
    - If only one branch satisfies all joint limits, that branch is selected.
    - If neither branch satisfies all limits, both clamped solutions are
      evaluated with fk() and the one with the smaller endpoint error is chosen.

    Note: Radial reach [abs(L1 - L2), L1 + L2] does not capture joint-limit
    exclusions. If radial clamping or joint angle clipping occurs, was_clamped
    is True and the final fk(t1, t2) position may differ from (x, y).

    Args:
        x: Target x-coordinate in metres.
        y: Target y-coordinate in metres.

    Returns:
        A tuple (t1, t2, was_clamped) with joint angles in radians and a flag
        indicating whether radial clamping or joint-limit clipping occurred.

    Raises:
        ValueError: If x or y is NaN or infinite.
    """
    radial_clamped, (t1_pos, t2_pos, pos_clamped), (t1_neg, t2_neg, neg_clamped) = (
        _evaluate_branches(x, y)
    )

    pos_valid = not pos_clamped
    neg_valid = not neg_clamped

    if pos_valid and neg_valid:
        # Preserve positive elbow as default when both branches are valid.
        t1, t2, joint_clamped = t1_pos, t2_pos, False
    elif pos_valid:
        t1, t2, joint_clamped = t1_pos, t2_pos, False
    elif neg_valid:
        t1, t2, joint_clamped = t1_neg, t2_neg, False
    else:
        # Neither branch satisfies all joint limits: pick the clamped candidate
        # whose FK endpoint is closest to the requested target (x, y).
        err_pos = _endpoint_error(t1_pos, t2_pos, x, y)
        err_neg = _endpoint_error(t1_neg, t2_neg, x, y)
        if err_pos <= err_neg:
            t1, t2 = t1_pos, t2_pos
        else:
            t1, t2 = t1_neg, t2_neg
        joint_clamped = True

    was_clamped = radial_clamped or joint_clamped
    return t1, t2, was_clamped


def ik_continuous(
    x: float, y: float, previous_t1: float, previous_t2: float
) -> tuple[float, float, bool]:
    """Compute continuous inverse kinematics preferring proximity to previous angles.

    Evaluates both positive and negative elbow branches with joint limits:
    - If both branches satisfy all joint limits, selects the branch with the
      smallest physical joint displacement |t1 - previous_t1| + |t2 - previous_t2|
      within the permitted joint intervals.
    - If only one branch satisfies all joint limits, selects that branch.
    - If neither branch satisfies all joint limits, selects the clipped branch
      with the smallest FK endpoint error relative to (x, y); ties break by
      smallest physical joint displacement from (previous_t1, previous_t2).

    Args:
        x: Target x-coordinate in metres.
        y: Target y-coordinate in metres.
        previous_t1: Previous joint 1 angle in radians.
        previous_t2: Previous joint 2 angle in radians.

    Returns:
        A tuple (t1, t2, was_clamped) with joint angles in radians and a flag
        indicating whether radial clamping or joint-limit clipping occurred.

    Raises:
        ValueError: If x or y is NaN/infinite, or if previous_t1/previous_t2 is
            invalid, non-finite, or outside configured physical joint limits.
    """
    prev_t1 = _validate_previous_angle("previous_t1", previous_t1, T1_MIN, T1_MAX)
    prev_t2 = _validate_previous_angle("previous_t2", previous_t2, T2_MIN, T2_MAX)

    radial_clamped, (t1_pos, t2_pos, pos_clamped), (t1_neg, t2_neg, neg_clamped) = (
        _evaluate_branches(x, y)
    )

    pos_valid = not pos_clamped
    neg_valid = not neg_clamped

    if pos_valid and neg_valid:
        change_pos = _joint_change(t1_pos, t2_pos, prev_t1, prev_t2)
        change_neg = _joint_change(t1_neg, t2_neg, prev_t1, prev_t2)
        if change_pos <= change_neg:
            t1, t2 = t1_pos, t2_pos
        else:
            t1, t2 = t1_neg, t2_neg
        joint_clamped = False
    elif pos_valid:
        t1, t2, joint_clamped = t1_pos, t2_pos, False
    elif neg_valid:
        t1, t2, joint_clamped = t1_neg, t2_neg, False
    else:
        err_pos = _endpoint_error(t1_pos, t2_pos, x, y)
        err_neg = _endpoint_error(t1_neg, t2_neg, x, y)
        if abs(err_pos - err_neg) <= _BOUNDARY_TOL:
            change_pos = _joint_change(t1_pos, t2_pos, prev_t1, prev_t2)
            change_neg = _joint_change(t1_neg, t2_neg, prev_t1, prev_t2)
            if change_pos <= change_neg:
                t1, t2 = t1_pos, t2_pos
            else:
                t1, t2 = t1_neg, t2_neg
        elif err_pos < err_neg:
            t1, t2 = t1_pos, t2_pos
        else:
            t1, t2 = t1_neg, t2_neg
        joint_clamped = True

    was_clamped = radial_clamped or joint_clamped
    return t1, t2, was_clamped
