# tests/test_cad.py -- run with: python -m pytest (or just python tests/test_cad.py)
# Checks that the CAD dimensions and the measured Blender reach agree with config.py.
import json, math, os, sys
ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "cad"))
import config
import dimensions as D


def test_link_lengths_match_config():
    assert abs(D.L1 - config.L1 * 1000) < 1e-9
    assert abs(D.L2 - config.L2 * 1000) < 1e-9
    assert D.L1 == 300 and D.L2 == 200          # the values in the work plan


def test_reach_matches_simulation_circles():
    # sim.py draws its workspace circles at |L1 - L2| and L1 + L2 (metres)
    assert abs(D.REACH_MAX / 1000 - (config.L1 + config.L2)) < 1e-12
    assert abs(D.REACH_FOLDED / 1000 - abs(config.L1 - config.L2)) < 1e-12


def test_joint_limit_inner_reach():
    t2 = math.radians(150)
    expected = math.sqrt(0.30 ** 2 + 0.20 ** 2 + 2 * 0.30 * 0.20 * math.cos(t2)) * 1000
    assert abs(D.REACH_MIN_LIMITED - expected) < 1e-9
    assert 161 < D.REACH_MIN_LIMITED < 162


def test_links_stack_without_overlap():
    assert D.LINK2_Z == D.J1_Z + D.LINK1_T           # link 2 sits on top of link 1
    assert D.PIN_D < min(D.LINK1_W, D.LINK2_W) / 2   # pin hole leaves material around it


def test_blender_measured_reach():
    path = os.path.join(ROOT, "cad", "reach_check.json")
    with open(path) as f:
        r = json.load(f)
    assert r["pass"] is True
    assert abs(r["full_stretch"] - 500.0) < 0.01
    assert abs(r["fully_folded"] - 100.0) < 0.01
    assert r["fk_max_error_mm"] < 0.01
    assert r["quill_clearance_to_link1_at_limit"] > 0


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_") and callable(v)]
    for t in tests:
        t()
    print(f"all {len(tests)} CAD tests passed")
