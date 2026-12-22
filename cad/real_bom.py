"""bill_of_materials.csv and the retention table, straight from the parts table. Pure Python."""
import csv
import os

import real_hand as R
import real_parts as P

HERE = os.path.dirname(os.path.abspath(__file__))
KIND = {"button": "Button head screw ISO 7380", "cap": "Cap head screw ISO 4762", "grub": "Grub screw ISO 4026"}


def tidy(seq, n=4):
    s = list(dict.fromkeys(x for x in seq if x))
    return "; ".join(s[:n]) + (f"; and {len(s) - n} more" if len(s) > n else "")


def rows():
    t = R.add_to(P.table())
    g = {}
    for p in t.parts.values():
        b = p["bom"]
        g.setdefault((b, p["size"], p["make"]), []).append((p["why"], p["loc"]))
    std = lambda v: min((2, 3, 4, 5, 6, 8, 10, 12, 14, 16, 18, 20, 22, 25, 30, 35), key=lambda q: abs(q - v))
    for s in t.screws:
        loc = (t.parts.get(s["into"]) or {}).get("loc") or "Base"
        g.setdefault((KIND[s["kind"]], f"M{s['d']:g} x {std(s['len'])}", "buy"), []).append((s["why"], loc))
    out = [(b, z, len(v), tidy(w for w, _ in v), tidy(l for _, l in v), m) for (b, z, m), v in g.items()]
    out += [("Flexor cord, red, low stretch", "0.8 dia x about 400 long", 6, "Bends the fingers and turns the thumb", "Forearm to fingertips", "buy"),
            ("Return cord, blue, elastic", "0.8 dia x about 150 long", 6, "Opens the hand when the motor releases", "Back of the fingers", "buy"),
            ("Silicone skin", "1.8 thick", 1, "Realistic outer surface", "Hand and forearm", "make"),
            ("Fingernails", "0.8 thick", 5, "Realistic outer surface", "Fingertips", "make")]
    return sorted(out, key=lambda r: (r[4], r[0], r[1])), t


if __name__ == "__main__":
    out, t = rows()
    with open(os.path.join(HERE, "bill_of_materials.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Part", "Standard size (mm)", "Quantity", "Purpose", "Location", "Make or buy"])
        w.writerows(out)
    with open(os.path.join(HERE, "retention_table.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Pin, shaft or bearing", "Supported by", "Stopped at end A by", "Stopped at end B by"])
        w.writerows(t.retain)
    print(len(out), "lines,", sum(r[2] for r in out), "pieces;", len(t.retain), "retention rows;", len(t.parts), "parts", len(t.screws), "screws")
