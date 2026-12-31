"""Cutting plan v8m of scow loop 50: inner corners of the bottom frames rounded to 15 mm; pads, hatch lids and hardtop blocks. Before it, v8l of loop 49: saloon floor 9 mm instead of 12. Before it, v8k of loop 47: webs at the keel cases lapped along the case walls. Before it, v8j of loop 46: keel cases tied to the frames before and behind them. Before it, v8i of loop 45: lighter keel cases, slot doublers and floor frames. Before it, v8h of loop 44: thinner plywood of loop 43, no step, no consoles, frame layers only where needed. Needs scow31, 32, 39, 43. Study only."""
import contextlib, io, json, os
from shapely.geometry import box, Polygon
import scow31 as C, scow32 as Q
HERE = os.path.dirname(os.path.abspath(__file__)); B = lambda a, b: box(0, 0, a, b); O43 = json.load(open(os.path.join(HERE, "scow43_out.json")))
N4, N6, N9, N12, N18 = .004, .006, .009, .012, .018
EXTRA = [("step", "wall beside the step", N12, B(1.95, .40), 2), ("step", "drop-in board, step", N18, B(.658, .20), 2), ("step", "drop-in board, cockpit door", N18, B(.758, .20), 2), ("step", "side of the step well", N18, B(.28, .40), 2),
         ("stern", "swim platform skin", N9, B(1.66, .90), 2), ("stern", "corner plate", N18, Polygon([(0, 0), (.66, 0), (.66, .10), (0, .60)]), 2),
         ("drain", "side channel, bottom", N9, B(1.72, .12), 4), ("drain", "side channel, side", N9, B(1.72, .065), 8), ("drain", "door channel, bottom", N6, B(1.66, .10), 1), ("drain", "trench, bottom", N12, B(1.52, .19), 1), ("drain", "trench, outer bottom", N9, B(.19, .19), 2), ("drain", "frame in front of the trench", N18, Polygon([(0, .33), (0, 0), (1.30, .28), (1.30, .33)]), 2),
         ("lids", "seat lid over a drive", N18, B(.68, .48), 2), ("lids", "coaming strip, long", N12, B(.62, .05), 4), ("lids", "coaming strip, short", N12, B(.42, .05), 4), ("lines", "pad behind cleats and winch", N18, B(.60, .30), 2), ("mast", "step beam, solid part, layer", N18, B(.62, .24), 4),
         ("steering", "pad for a sheave bracket", N18, B(.18, .18), 20), ("steering", "hatch lid in the cockpit side", N12, B(.36, .46), 4), ("cabin", "block in the hardtop, layer", N18, B(.30, .25), 4),
         ("keel cases", "web to the frame at 5.39 m, short layer", N12, B(.48, .64), 2), ("keel cases", "web to the frame at 5.39 m, layer that runs on along the case", N12, B(1.23, .64), 2), ("keel cases", "web to the frame at 9.41 m, short layer", N12, B(.40, .49), 2), ("keel cases", "web to the frame at 9.41 m, layer that runs on along the case", N12, B(1.10, .57), 2),
         ("frames", "frame at 5.39 m, extra layer at the case", N12, B(.70, .62), 2), ("frames", "frame at 9.41 m, extra layer, outer", N12, B(.70, .52), 4), ("frames", "frame at 9.41 m, extra layer, middle", N12, B(.95, .72), 4)]
DROP = ("step over the steering bar", "line console", "console knee", "pad, stern frame foot x")


def change(P):
    o = []; n = {"bilge strip, layer 1": [], "bilge strip, layer 2": []}
    ends = [q for q in P if q[1].startswith("bottom, ")]; y0 = min(q[3].bounds[1] for q in ends); y1 = max(q[3].bounds[3] for q in ends); cut = y1-(11.95-9.0); used = []
    for q in P:
        g, m, t, poly, k = q
        if m.startswith(DROP): continue
        if m.startswith("bottom, "):
            t = N12 if poly.bounds[1] > cut-.35 else t; used.append((round(poly.bounds[1]-y0, 2), t))
        elif m in n: n[m].append(q); continue
        elif m == "aft bulkhead": t = N12
        elif m == "toilet wall aft": t = N6
        elif m == "saloon floor": t = N9
        elif m == "wall under the floor": t = N9
        elif m.startswith("battery box"): t = N6
        elif m == "cockpit side": t = N9
        elif m == "case wall skin": o.append((g, m+", dry side", N4, poly, k//2)); k //= 2                                  # wet side stays 6 mm
        elif m == "floor frame web, 2 layers": o.append((g, "floor frame web, thin layer", N6, poly, k//2)); k //= 2; m = "floor frame web, thick layer"
        elif m == "floor frame, extra layer at the case": t = N18                                                         # 12 + 6 + 18 = 36 mm there
        elif m == "slot doubler": poly = B(1.00, .30)
        elif m == "slot doubler, second layer": poly = B(.60, .20)
        elif m == "mast step beam, layer": k = 4
        elif m.startswith("bottom frame at"):
            x = m.split()[3]; w = O43["taper"].get(str(float(x)))
            if w and float(x) != 5.02:
                e = w["ends"]; L = [round(v/12) for v in w["w"]]; o.append((g, m, N12, poly, 1)); s = 1 if poly.centroid.x > 0 else -1
                for lv in range(2, max(L)+1):
                    i = 0
                    while i < 20:
                        if L[i] >= lv:
                            j = i
                            while j < 20 and L[j] >= lv: j += 1
                            a, b = max(0, e[i]-.05), e[j]+.05; o += [(g, m+", extra layer", N12, r, 1) for r in C.polys(poly.intersection(box(min(s*a, s*b), -9, max(s*a, s*b), 9)))]; i = j
                        else: i += 1
                continue
        o.append((g, m, t, poly, k))
    o = [(g, m, t, C.polys(q.buffer(.015, 16).buffer(-.015, 16))[0] if m.startswith("bottom frame at") else q, k) for g, m, t, q, k in o]
    for m, l in n.items():
        tot = sum(q[3].area for q in l); s = 0.
        for q in reversed(l): s += q[3].area; o.append((q[0], q[1], N6 if s < .30*tot else q[2], q[3], q[4]))
    return o, used


def cutting(out):
    src = open(os.path.join(HERE, "scow39.py")).read()
    for a, b in (("    NEW = [(g, n, t, dbl if q is None else q, k) for g, n, t, q, k in NEW]", "    NEW = [(g, n, t, dbl if q is None else q, k) for g, n, t, q, k in NEW]+EXTRA"), ('box(0, 0, .85, .60), 4)]+NEW', 'box(0, 0, .85, .60), 4)]+NEW)'), ("        return [(q[0], q[1], t(q), q[3], q[4]) for q in N]", "        return CHANGE([(q[0], q[1], t(q), q[3], q[4]) for q in N]"), ("cutting_plan_v8f", "cutting_plan_v8m"), ("CUTTING PLAN v8f", "CUTTING PLAN v8m"), ('{"6": 99.,', '{"4": 99., "6": 99.,'), ('{"6": 145.08,', '{"4": 145.08, "6": 145.08,')): assert src.count(a) >= 1, a; src = src.replace(a, b)
    rec = {}
    def ch(P): r, u = change(P); rec["u"] = u; rec["P"] = r; return r
    ns = {"__name__": "s39k", "__file__": os.path.join(HERE, "scow39.py"), "EXTRA": EXTRA, "CHANGE": ch}; exec(compile(src, "scow39k", "exec"), ns); o = {}; f = io.StringIO()
    with contextlib.redirect_stdout(f): ns["cutting"](o)
    print("\n".join(l for l in f.getvalue().splitlines() if "LAYOUT" in l or "v8m" in l or "used" in l)); print("  bottom pieces, start behind the bow and thickness:", sorted(set(rec["u"]))); A = {}
    for g, m, t, q, k in rec["P"]: A[t] = A.get(t, 0)+q.area*k*t*500
    print("  plywood in the plan %.0f kg at 500 kg/m3" % sum(A.values())); out["sheets"] = o["sheets"]; return rec


if __name__ == "__main__": cutting({})
