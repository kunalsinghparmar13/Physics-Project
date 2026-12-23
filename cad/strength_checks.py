"""Hand-calculation strength checks for the parts that carry the most load. Run: python cad/strength_checks.py

Uses the section weights from web/*_mass.json and the worst-case torques shown on the web page (3 rad/s2, heaviest load).
Stress from simple beam and shaft formulas; holes, threads, welds, bolts and fatigue are not covered.
"""
import json
import math
import os

W = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "web")
G, E_ALU, ALU, STEEL = 9.81, 69000.0, 276.0, 350.0      # m/s2, MPa: 6061-T6 stiffness and yield, medium-carbon steel yield
KEYWAY = 2.0                                            # stress raiser at a keyway or step


def shaft(d, bend, twist, k=KEYWAY):
    """Von Mises stress (MPa) in a round shaft: d mm, moments N m."""
    s, t = 32e3 * bend / (math.pi * d ** 3), 16e3 * twist / (math.pi * d ** 3)
    return k * math.sqrt(s * s + 3 * t * t)


def bar(b, h, bend):
    return 6e3 * bend / (b * h * h)


m = json.load(open(os.path.join(W, "scara_mass.json")))
quill = sum(v["kg"] for n, v in m.items() if n.startswith("Grip") or n == "J3_Quill")
LOAD = .388
# weight and distance (m) past each joint, stretched out
on2 = [(m["J2_Elbow"]["kg"], m["J2_Elbow"]["c"][0]), (quill + LOAD, .2)]
on1 = [(m["J1_Shoulder"]["kg"], m["J1_Shoulder"]["c"][0])] + [(w, x + .3) for w, x in on2]
M1, M2 = (G * sum(w * x for w, x in q) for q in (on1, on2))


def sag(loads, length, b, h, reach):
    """Drop (mm) at `reach` from bending of one straight bar held at its start, by adding up small slices."""
    I, n, y = b * h ** 3 / 12, 2000, 0.0
    for i in range(n):
        x = (i + .5) * length / n
        y += G * sum(w * (a - x) for w, a in loads if a > x) * 1e3 * (reach - x) * 1e3 / (E_ALU * I) * length * 1e3 / n
    return y


drop = sag(on1, .3, 70, 30, .5) + sag(on2, .2, 56, 25, .2)
T = dict(scara_j1=4.11, scara_j2=1.37, arm_j2=37.3, arm_j3=14.7, arm_j5=2.05)
rows = [("SCARA link 1 at the shoulder", bar(70, 30, M1), ALU), ("SCARA link 2 at the elbow", bar(56, 25, M2), ALU),
        ("SCARA shoulder shaft, 15 mm", shaft(15, M1, T["scara_j1"]), STEEL), ("SCARA elbow shaft, 15 mm", shaft(15, M2, T["scara_j2"]), STEEL),
        ("Robot arm shoulder yoke plates", bar(21, 42, T["arm_j2"]), ALU),
        ("Robot arm shoulder shaft end, 10 mm", shaft(10, 0, T["arm_j2"], 1), STEEL), ("Robot arm shoulder motor shaft, 8 mm", shaft(8, 0, T["arm_j2"], 1), STEEL),
        ("Robot arm elbow shaft end, 10 mm", shaft(10, 0, T["arm_j3"], 1), STEEL), ("Robot arm elbow motor shaft, 8 mm", shaft(8, 0, T["arm_j3"], 1), STEEL),
        ("Robot arm wrist motor shaft, 6 mm", shaft(6, 0, T["arm_j5"], 1), STEEL)]
if __name__ == "__main__":
    print(f"SCARA bending moment: {M1:.1f} N m at the shoulder, {M2:.1f} N m at the elbow. Links sag {drop:.3f} mm at the tool.")
    for n, s, y in rows:
        print(f"| {n} | {s:.0f} | {y:.0f} | {y / s:.1f} | {'OK' if y / s >= 2 else 'Too weak' if y / s < 1 else 'Low'} |")
    for n, t in (("shoulder", T["arm_j2"]), ("elbow", T["arm_j3"])):
        print(f"robot arm {n}: shaft for margin 2 = {(2 * math.sqrt(3) * 16e3 * t / math.pi / STEEL) ** (1 / 3):.1f} mm")
    print({n: round(sum(v["kg"] for k, v in json.load(open(os.path.join(W, f))).items() if k != "Base"), 2) for n, f in (("scara moving kg", "scara_mass.json"), ("arm moving kg", "arm_mass.json"))})
