"""Scow loop 39: weight review and cutting plan v8f.
Design study, NOT for construction. [A] = assumed. Weights before the 8% growth allowance unless said."""
import contextlib, io, json, math, os
import numpy as np
from shapely.geometry import box, Polygon
import scow38 as S, scow34 as L, scow37 as M37, scow31 as C, scow32 as Q
HERE = os.path.dirname(os.path.abspath(__file__)); p = print
PLYKG, FILL = 500., 1.10            # kg/m3 as in the whole list; 10% more for glue, fillets and coats [A]


def model():
    v = {}
    for l in open(os.path.join(HERE, "vol38.txt")):
        g, n, vol, area, k, x, z = l.strip().split("|"); v[n] = (float(vol), float(area), float(x), float(z))
    return v


def lists():
    """Weight list of loop 38, item by item."""
    with contextlib.redirect_stdout(io.StringIO()): o = S.report()
    e, _ = M37.K.boat(); j = json.load(open(os.path.join(HERE, "scow37_out.json"))); base = [("loads", "anchor gear as sized", 79., .7, 0, 1.2), ("systems", "two ServoProp 15 instead of 54 kg pods", 2*M37.SP["kg"]+16.-108., 9.78, 0, .1), ("hull", "cleats", j["cleat_kg"], 5.5, 0, .9), ("cabin", "arch feet beyond the 12 kg allowed", max(0, j["feet_kg"]-12), 6.8, 0, .45), ("hull", "posts carried down", j["posts_kg"], 2.95, 0, 0.)]
    with contextlib.redirect_stdout(io.StringIO()): it, Z, W = L.boat(e+base)
    at = [("Mast post", 4.95, -.1), ("Forestay", .45, 1.25), ("Bow roller", .2, 1.6), ("Hardtop posts", 10.6, 1.38), ("Sheet winches", 10.6, 1.4), ("Stern", 11.75, 1.4), ("Line", 8.4, 1.1), ("Wheel", 10.9, .3), ("Steering", 11.69, .35), ("Anchor w", .77, 1.5), ("Anchor p", 1.05, 1.), ("Battery", 6., -.3), ("Water", 4.57, -.3), ("Washer", 4.6, .55), ("Middle", 7.4, .3), ("Toilet", 4.7, .28)]
    new = [("hull", "loop 38: "+r["item"], r["kg"], *[(x, 0, z) for k, x, z in at if r["item"].startswith(k)][0]) for r in S.R]
    return it+new, Z, W


WHY = {"safety and strength": ("tight floor", "loop 30", "loop 32", "loop 33", "cleats", "arch feet beyond", "posts carried", "loop 38", "bilge pumps", "less: Fore", "less: Bow", "less: Cock", "less: Cabin", "hardtop joint", "pads under"),
       "windows": ("windows and frames", "acrylic windscreen", "band of short"), "mast and its gear": ("mast raising", "larger winch", "rollers", "wider rollers", "carbon mast", "chainplates, straps"),
       "rudders and steering": ("rudder stocks", "rudders and steering, counted"), "two drives and cables": ("two pods", "two 15 kW", "cables, fuses", "two ServoProp"), "anchor gear, fenders": ("anchor gear as", "fenders"),
       "taken out": ("less: hardtop", "less: alum", "less: lighter", "less: 7", "less: fewer", "less: small", "less: clothes", "solar panels as chosen")}


def history(it, out):
    g = {k: 0. for k in WHY}; base = 0.
    for q in it:
        kg = q[2]*(1. if q[0] == "loads" else 1.08); h = [k for k, w in WHY.items() if q[1].startswith(w) or ("(" in q[1] and False)]
        if h: g[h[0]] += kg
        else: base += kg
    p("SINCE LOOP 20 (with growth):", {k: round(v) for k, v in g.items()}, "sum %.0f; rest of the list %.0f + lead 2000" % (sum(g.values()), base)); out["why"] = g; out["base"] = base+2000


def audit(v, out):
    """What the list allows against what is drawn."""
    kg = lambda *n: sum(v[k][0] for k in n)/1e3*PLYKG*FILL; R = [
        ("beams, stiffeners and webs of loop 33", 47+24+54+54+21+34+38., kg("bilge stringers", "hull side posts and rails", "wall stiffeners", "deck beams", "windscreen beam and posts", "cockpit bearers", "lengthwise webs"), 5.9, .8),
        ("tabernacle; chainplates and old crutches counted twice", 90., (2*.48*.022*.88+.52*.50*.019+.12*.20*.11)*2700+3.9, 5.1, 2.6),
        ("walls under the floors", 39., kg("walls under the floors"), 7.2, .1), ("battery boxes", 26., kg("battery box 1", "battery box 2"), 6., 0.), ("coaming, board and sill", 9., kg("step coaming", "step board", "cockpit door sill"), 5., .6),
        ("step over the steering bar, never on the list", 0., v["step over the steering bar"][1]/2*.012*PLYKG*FILL, 11.65, .55), ("two line consoles, never on the list", 0., kg("line console 1", "line console -1"), 8.5, 1.2)]
    p("LIST AGAINST THE MODEL, kg:"); [p("  %-56s list %4.0f, drawn %4.0f: %+.0f" % (n, a, b, b-a)) for n, a, b, *_ in R]; d = sum(b-a for _, a, b, *_ in R); p("  together %+.0f kg" % d); out["audit"] = [(r[0], r[1], r[2]) for r in R]; return [("hull", "audit: "+n, b-a, x, 0, z) for n, a, b, x, z in R]


def cuts(out):
    """Weight that can go without losing anything on board; each one checked."""
    r = []; old = S.section; f0 = S.grid()[0]
    def sec(web, d, top, *a, **k): return old(.144 if web == .200 else web, d, top, *a, **k)
    S.section = sec
    try: f1 = S.grid()[0]
    finally: S.section = old
    w = {k: (f0[k][0], f1[k][0]) for k in f0}; worst = min(v[0] for v in f1.values()); edge = 20e6/(118e3/(.144*.30)); r.append(("step beam under the mast 200 to 144 mm", .056*.62*1.*500, "bottom x%.1f to x%.1f, beam x%.1f to x%.1f, crushing x%.0f" % (min(v[0] for v in f0.values()), worst, f0["step beam"][0], f1["step beam"][0], edge), 4.95, -.1))
    F, h = 4e3, .85; s = lambda t: 240e6/(F*h/2/(.48*t*t/6)); r.append(("tabernacle cheeks 22 to 14 mm", 2*.48*.88*.008*2700, "4 kN sideways at the pin [A]: x%.1f to x%.1f" % (s(.022), s(.014)), 5.03, 2.85))
    k = (12/15.)**2; r.append(("five roof windows 15 to 12 mm", 1.78*.003*1190, "20 kPa x6.4 to x%.1f, hard step of 300 kg x3.7 to x%.1f" % (6.4*k, 3.7*k), 6.4, 2.43))
    r.append(("lighter watermaker, 22 kg for 30 L/h", 13., "maker's figure from trimaran loop 17, not checked again", 8.9, .5))
    p("CUTS THAT COST NOTHING ON BOARD:"); [p("  %-44s -%.0f kg  %s" % q[:3]) for q in r]; p("  bottom under the mast, 200 and 144 mm:", {a: (round(b, 1), round(c, 1)) for a, (b, c) in w.items()}); p("  together -%.0f kg" % sum(q[1] for q in r)); out["cuts"] = [q[:3] for q in r]; return [("hull", "cut: "+q[0], -q[1], q[3], 0, q[4]) for q in r]


OPT = [  # choice, group, kg, x, z, what is lost
    ("paint without yacht-quality filling [A]", "hull", 50., 6., .6, "plywood joints show in the sun"),
    ("one battery pack fewer, 36 kWh instead of 41", "systems", 43.5, 7.38, -.1, "range and dull days down by an eighth"),
    ("no linings on the roof and sides, painted instead", "furniture", 39., 6., 1.8, "plainer look; noisier in rain [A]"),
    ("washer-dryer out, with its stand", "systems", 24.5, 4.63, .7, "laundry ashore"),
    ("shrouds in Dyneema instead of steel wire [A]", "rig", 22., 5.5, 9.2, "chafe and sun; new ones sooner; mast to be recalculated"),
    ("recirculating shower out, plain one instead", "systems", 16., 4.9, .4, "more water used"),
    ("two sheet winches out, sheets led to the console winches [A]", "deck gear", 16., 10.6, 1.5, "queue for the winch when tacking")]


def compare(it, Z, W, extra, out):
    import scow18; rows = []
    def one(n, l):
        b = io.StringIO()
        with contextlib.redirect_stdout(b): s = Z.show2(n, l)
        p(b.getvalue().strip()); return s
    a = one("LOOP 38", it); b = one("LOOP 39", it+extra); c = one("  and all seven choices", it+extra+[(g, n, -k, x, 0, z) for n, g, k, x, z, _ in OPT]); d = one("  a boat of 9,525 kg (as loop 20)", [q for q in it if not any(q[1].startswith(w) for v in WHY.values() for w in v)])
    out["m"] = [float(s["m"]) for s in (a, b, c, d)]
    for n, s in (("LOOP 38", a), ("LOOP 39", b), ("all choices", c), ("loop 20 weight", d)):
        try:
            t = scow18.sail(s); out.setdefault("sail", {})[n] = t; p("  sailing, %s:" % n, t)
        except Exception as e: p("  sail", n, type(e).__name__, e); break
    return b


def cutting(out):
    """Cutting plan v8f: plan v8e with the plywood parts of loops 36 to 38 and older ones that were never on it."""
    keep = {}; plan, dxf, chk = C.plan, C.dxf, C.check; T = 0.018; J = .012; B = lambda a, b: box(0, 0, a, b); web = Polygon([(0, 0), (1.03, 0), (1.03, .42), (.62, .42), (.62, .76), (0, .76)])
    fr = Q.frame if hasattr(Q, "frame") else C.frame; h = C.halves(fr(5.02), T)[0]
    NEW = [("mast", "mast step beam, layer", T, B(1.0, .62), 8), ("mast", "mast block, layer on edge", T, B(.24, .15), 13), ("mast", "frame at 5.02 m, doubler", J, None, 2), ("bow", "bow web, 2 layers", J, web, 4), ("bow", "cleat pad", T, B(.30, .30), 2), ("bow", "pad round the anchor post", T, B(.30, .235), 1), ("bow", "pad at the post heel", T, B(.20, .20), 1),
           ("cockpit", "line console, 2 layers", T, B(.735, .35), 4), ("cockpit", "console knee", T, Polygon([(0, 0), (.30, .30), (0, .30)]), 2), ("cockpit", "pad, stern frame foot", T, B(.12, .11), 2),
           ("below", "bearer under battery or tank, 2 layers", T, B(.65, .30), 12), ("below", "washer stand", T, B(.43, .32), 2), ("below", "battery box side", J, B(.65, .41), 4), ("below", "battery box end", J, B(.65, .38), 4), ("below", "battery box top and bottom", J, B(.65, .65), 4), ("below", "pad behind the chainplate", J, B(.70, .52), 2)]
    b = h.intersection(box(-9, -9, 9, 9)); x0, y0, x1, y1 = b.bounds; dbl = b.intersection(box(x0+.40, y0, x1, y1)) if b.intersection(box(x0, y0, x0+.05, y1)).area > b.intersection(box(x1-.05, y0, x1, y1)).area else b.intersection(box(x0, y0, x1-.40, y1)); dbl = max(C.polys(dbl), key=lambda k: k.area)
    NEW = [(g, n, t, dbl if q is None else q, k) for g, n, t, q, k in NEW]
    def mod(N):
        t = lambda q: .009 if q[1] in ("foredeck", "bow storage wall", "anchor locker wall") else .012 if q[1] == "saloon floor" else q[2]
        return [(q[0], q[1], t(q), q[3], q[4]) for q in N]+[("frames", "lengthwise web, bow", .018, q, 2) for q in (box(0, 0, 1.40, .52), box(0, 0, 1.40, .40))]+[("frames", "lengthwise web, stern", .018, box(0, 0, 1.75, .40), 2), ("frames", "pad under a drive", .018, box(0, 0, .85, .60), 4)]+NEW
    C.plan = lambda P_, t: keep.setdefault("N", plan(keep.setdefault("P", mod(P_)), 1)); C.check = lambda P_, N: chk(keep["P"], N); C.dxf = lambda N, path: dxf(N, os.path.join(HERE, "scow_39ft_cutting_plan_v8f.dxf")); Q.WEBS[2.40] = .048; o = {}
    try:
        with contextlib.redirect_stdout(io.StringIO()): Q.frames(o)
        Q.cutting(o)
    finally: C.plan, C.dxf, C.check = plan, dxf, chk
    n = o["sheets"]; buy = {k: math.ceil(1.1*v) for k, v in n.items()}; lo, hi = {"6": 99., "9": 135., "12": 165., "18": 215.}, {"6": 145.08, "9": 175.80, "12": 228.20, "18": 274.33}; a = {k: sum(q[4]*q[3].area for q in keep["P"] if "%g" % (q[2]*1e3) == k) for k in n}
    p("CUTTING PLAN v8f: %d new pieces, %.1f m2; all pieces %d, sheets %s = %d; to buy with 10%% spare %s = %d; $%.0f to %.0f" % (sum(q[4] for q in NEW), sum(q[4]*q[3].area for q in NEW), sum(q[4] for q in keep["P"]), n, sum(n.values()), buy, sum(buy.values()), sum(lo[k]*v for k, v in buy.items()), sum(hi[k]*v for k, v in buy.items()))); p("  used:", {k: "%.0f%%" % (100*a[k]/(n[k]*2.44*1.22)) for k in n})
    out["sheets"] = n; out["new"] = [(g, x, t*1e3, k, round(q.bounds[2]-q.bounds[0], 3), round(q.bounds[3]-q.bounds[1], 3)) for g, x, t, q, k in NEW]


def report(cut=True):
    out = {}; v = model(); it, Z, W = lists(); history(it, out); ex = audit(v, out)+cuts(out); compare(it, Z, W, ex, out)
    if cut: cutting(out)
    json.dump(out, open(os.path.join(HERE, "scow39_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
