"""robot_arm_parts_list.csv and robot_arm_retention.csv, straight from the parts table. Pure Python."""
import csv
import os

import robot_arm_parts as A

HERE = os.path.dirname(os.path.abspath(__file__))
t = A.table()
rows = {}
for p in t.parts.values():
    r = rows.setdefault((p["bom"], p["size"], p["make"]), [0, p["why"], p["loc"]])
    r[0] += 1
for s in t.screws:
    r = rows.setdefault((f"{s['kind'].capitalize()} screw", f"M{s['d']:g} x {s['len']:g}", "buy"), [0, s["why"], ""])
    r[0] += 1
with open(os.path.join(HERE, "robot_arm_parts_list.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["Part", "Size (mm)", "Quantity", "Purpose", "Location", "Make or buy"])
    w.writerows([n, z, q, why, loc, m] for (n, z, m), (q, why, loc) in sorted(rows.items(), key=lambda x: (x[0][2], x[0][0], x[0][1])))
with open(os.path.join(HERE, "robot_arm_retention.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["Pin, shaft or bearing", "Supported by", "Stopped at end A by", "Stopped at end B by"])
    w.writerows(t.retain)
print(len(rows), "list rows,", len(t.retain), "retention rows")
