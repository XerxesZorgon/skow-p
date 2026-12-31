"""Scow loop 31: plywood cutting plan (every hull, deck, floor and bulkhead part laid out on 2.44 x 1.22 m sheets), weights from that plan, materials.
Own design, study only: NOT for construction. Run: python scow31.py (needs parts31.json, measured from scow30_model.py, and earlier loops). Lengths in m; [A] = assumed, [S] = published."""
import json, math, os, re
import numpy as np
import scow7 as R
from shapely.geometry import Polygon, box, LineString, MultiPolygon
from shapely.affinity import rotate, translate, scale
from shapely.ops import unary_union
HERE = os.path.dirname(os.path.abspath(__file__)); SL, SW, KERF, RES = 2.44, 1.22, .010, .010; SCARF = 8                # sheet, saw cut and clearance, raster, scarf length over thickness [S: West System]
L = [np.array(l)/1e3 for l in eval(re.search(r"^LINES = (.*)$", open(os.path.join(HERE, "scow30_model.py")).read(), re.M).group(1))]; PARTS = json.load(open(os.path.join(HERE, "parts31.json")))


def turn(p, deg): return rotate(p, deg, origin=(0, 0))


def polys(g): return [k for k in (g.geoms if hasattr(g, "geoms") else [g]) if k.area > .004]


def cumlen(q): return np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]


def strip(f, t, first, second=None, grain_reach=1.6):
    """Pieces of the bilge or side strip, one layer, both sides of the boat. The first piece lies across the bow centreline; the joints follow the straight lines of the surface. Returns [(polygon with the grain along x, distance from the centreline of its start and end, kind)]."""
    a, c = f["a"], f["c"]; u = a[0]-c[0]; u = u/np.hypot(*u); m = lambda q: 2*((q-c[0])@u)[:, None]*u+2*c[0]-q; l = np.maximum(cumlen(a), cumlen(c)); lap = SCARF*t; at = lambda d: int(np.argmax(l >= d)) if d < l[-1] else len(l)-1; out = []; J = []
    def piece(i, k, kind):
        P = Polygon(np.vstack([a[i:k+1:4], a[k:k+1], c[k:k+1], c[i:k+1:4][::-1]])).buffer(0)
        if kind == "across": j = (i+k)//2; v = a[j]-c[j]
        else: v = (a[k]+c[k])-(a[i]+c[i])
        return turn(P, -math.degrees(math.atan2(v[1], v[0])))
    fits = lambda p: p.bounds[2]-p.bounds[0] <= SL and p.bounds[3]-p.bounds[1] <= SW
    k = at(first); P = Polygon(np.vstack([m(a[:k+1:4])[::-1], a[0:k+1:4], c[0:k+1:4][::-1], m(c[:k+1:4])])).buffer(0); P = turn(P, -math.degrees(math.atan2(u[1], u[0]))); assert fits(P), P.bounds; out.append((P, "bow", 1)); s = l[k]-lap; J.append(l[k]); n = 0
    while True:
        i = at(s); kind = "across" if s < grain_reach else "along"; k = i+4; lim = second if second and n == 0 else 9.
        while k < len(l)-1 and l[min(k+4, len(l)-1)]-s <= lim and fits(piece(i, min(k+4, len(l)-1), kind)): k = min(k+4, len(l)-1)
        if k >= len(l)-1 or l[-1]-l[k] < .02: out.append((piece(i, len(l)-1, kind), kind, 2)); break
        out.append((piece(i, k, kind), kind, 2)); J.append(l[k]); s = l[k]-lap; n += 1
    return out, J


def split(p, t, grain="x", sheet=(SL, SW)):
    """Cut a flat part into sheet-sized pieces with scarf laps. Grain along x or y of the part. Pieces come back with the grain along x."""
    lap = SCARF*t; p = p if grain == "x" else turn(p, 90); x0, y0, x1, y1 = p.bounds; n = lambda d, s: 1 if d <= s+1e-6 else math.ceil((d-lap)/(s-lap)-1e-9); nx, ny = n(x1-x0, sheet[0]), n(y1-y0, sheet[1]); dx, dy = (x1-x0-lap)/nx, (y1-y0-lap)/ny; r = []
    if nx == 1: dx = x1-x0-lap
    if ny == 1: dy = y1-y0-lap
    for i in range(nx):
        for j in range(ny): r += polys(p.intersection(box(x0+i*dx, y0+j*dy, x0+(i+1)*dx+lap, y0+(j+1)*dy+lap)))
    return r


def lengths(p, t, s=SL, first=None):
    """Cut a long strip across, every piece at most s long; first = length of the first piece, to move the joints."""
    lap = SCARF*t; x0, y0, x1, y1 = p.bounds; e = [x0]
    if first: e.append(x0+first)
    d = x1-e[-1]; n = math.ceil((d-lap)/(s-lap)-1e-9); w = (d-lap)/n; e += [e[-1]+w*(i+1) for i in range(n)]; return [q for a, b in zip(e[:-1], e[1:]) for q in polys(p.intersection(box(a, y0-1, b+lap, y1+1)))]


def part(name, k=0): q = PARTS[name]["parts"][k]; return Polygon(np.array(q["poly"])/1e3, [np.array(h)/1e3 for h in q["holes"] if len(h) > 3]).buffer(0)


def section(x): return [(float(np.interp(x, l[:, 0], l[:, 1])), float(np.interp(x, l[:, 0], l[:, 2]))) for l in L]


def frame(x, deep=.20):
    """Bottom frame: from chine to chine over the V bottom and up the bilge strips; deep over the bottom, tapering to 0.11 m at the upper chine. Notched over the stringers."""
    s = section(x); e = s[2]; up = [(0, s[0][1]+.018), (s[1][0]-.01, s[1][1]+.022), (e[0]-.03, e[1])]; inn = [(e[0]-.14, e[1]), (s[1][0]-.10, s[1][1]+deep+.02), (0, s[0][1]+deep)]; P = Polygon(up+inn); P = unary_union([P, scale(P, -1, 1, origin=(0, 0))]).buffer(0)
    for y in STR: P = P.difference(box(y-.024, -2, y+.024, zskin(x, y)+.116)); 
    return max(polys(P), key=lambda q: q.area)


STR = [s*y for y in (.15, .45, .75, 1.05, 1.35) for s in (-1, 1)]; FRAMES = (2.40, 3.25, 5.02, 7.73, 9.20, 11.10)
def zskin(x, y): s = section(x); return float(np.interp(abs(y), [k[0] for k in s], [k[1] for k in s]))


def parts(b, grain_bottom="y"):
    """Every plywood part: (group, name, thickness, polygon with grain along x, how many)."""
    r = []; F = R.flat(b); J = {}; add = lambda g, n, t, ps, q=1: r.extend((g, n, t, p, q) for p in ps); f = F[0]; B = Polygon(np.vstack([f["a"][::3], f["a"][-1:], f["c"][-1:], f["c"][::3][::-1]])).buffer(0); mid = ((f["a"][-1]+f["c"][-1])-(f["a"][0]+f["c"][0])); B = turn(B, -math.degrees(math.atan2(mid[1], mid[0]))); J["bottom"] = B
    add("hull", "bottom, port", .018, [turn(q, 90) for q in lengths(B, .018, SW)] if grain_bottom == "y" else split(B, .018, "x")); add("hull", "bottom, starboard", .018, [turn(q, 90) for q in lengths(B, .018, SW, .60)] if grain_bottom == "y" else split(B, .018, "x"))
    for j, n, t, o in ((1, "bilge strip", .009, ((.50, None), (.25, None))), (2, "side strip", .006, ((.50, None), (.25, None)))):
        for k, (a_, s_) in enumerate(o):
            q, jj = strip(F[j], t, a_, s_); J[n, k] = jj; [r.append(("hull", "%s, layer %d" % (n, k+1), t, p, m)) for p, _, m in q]
    q = b.s[-1]; T = Polygon([(v[1], v[2]) for v in q]+[(-v[1], v[2]) for v in q[::-1]]).buffer(0); add("hull", "transom", .012, split(T, .012, "x"))
    for x in FRAMES: add("frames", "bottom frame at %.2f m" % x, .018, halves(frame(x), .018))
    e = L[3]; D_ = Polygon([(x, y) for x, y in e[:, :2]]+[(x, -y) for x, y in e[::-1, :2]]).buffer(0); hole = Polygon([(2.95+.06, -.8), (3.441+.03, -1.59), (8.24, -1.59), (8.24, 1.59), (3.471, 1.59), (3.01, .8)]).union(box(8.24, -1.5, 13, 1.5)); hat = unary_union([box(a, c, b_, d) for a, b_, c, d in ((.42, .96, -.28, .28), (1.65, 2.35, -.35, .35), (2.25, 2.80, -1.05, -.50), (2.25, 2.80, .50, 1.05))]); D_ = D_.difference(hole).difference(hat); J["deck"] = D_
    add("deck", "foredeck", .012, split(D_.intersection(box(-1, -3, 3.45, 3)), .012, "y")); add("deck", "side deck", .012, [p for s in (-1, 1) for p in lengths(D_.intersection(box(3.45-.096, 0 if s > 0 else -3, 13, 3 if s > 0 else 0)), .012)])
    add("deck", "cockpit floor", .012, split(box(8.33, -1.5, 11.93, 1.5), .012, "x")); add("deck", "cockpit side", .012, split(part("cockpit side 1"), .012, "x"), 2); add("deck", "cockpit seat top", .009, [box(0, 0, 1.75, .545)], 2); add("deck", "cockpit seat front", .009, [box(0, 0, 1.75, .45)], 2); add("deck", "cockpit seat end", .009, [box(0, 0, .545, .45)], 4)
    add("floors", "saloon floor", .018, split(part("saloon floor"), .018, "x")); add("floors", "cabin floor", .012, [box(0, 0, 1.25, .585)]*2+[box(0, 0, .66, .25)]*2); add("floors", "ledge beside the bed", .012, [box(0, 0, .655, .63), box(0, 0, .585, .38)], 2)
    for n, t in (("bow storage wall", .012), ("anchor locker wall", .012)): add("bulkheads", n, t, split(part(n), t, "x"))
    [add("bulkheads", "aft bulkhead", .018, split(part("aft bulkhead", k), .018, "x")) for k in (0, 1)]; [add("bulkheads", n, .009, split(part(n), .009, "x")) for n in ("toilet wall aft", "toilet wall side")]
    for k, d in enumerate(PARTS["walls under the floors"]["parts"]):
        if d["area"] > .3: add("bulkheads", "wall under the floor", .018, split(part("walls under the floors", k), .018, "x"))
    add("bulkheads", "upstand at the step", .018, [box(0, 0, 1.85, .23)], 2); add("bulkheads", "step coaming, board, sill", .018, [box(0, 0, .28, .2)]*2+[box(0, 0, .66, .2), box(0, 0, .76, .2)])
    for k in (0, 1): add("frames", "floor frame web, 2 layers", .012, split(part("floor frames 1", k), .012, "y" if np.ptp(np.array(PARTS["floor frames 1"]["parts"][k]["poly"])[:, 1]) > 1300 else "x"), 4); add("frames", "floor frame, extra layer at the case", .012, [box(0, 0, 1.0, .42)], 2)
    add("keel cases", "case wall skin", .006, split(part("keel case 1"), .006, "x"), 8); add("keel cases", "case top", .006, split(box(0, 0, 3.12, .22), .006, "x"), 4); add("keel cases", "slot doubler", .018, [box(0, 0, 1.9, .22)], 4); add("keel cases", "slot doubler, second layer", .018, [box(0, 0, .9, .22)], 4)
    ring = part("arch 1"); x0, y0, x1, y1 = ring.bounds; c = [p for bx in (box(x0-1, y0-1, x0+1.15, (y0+y1)/2+.05), box(x0-1, (y0+y1)/2-.05, x0+1.15, y1+1), box(x0+1.05, y0-1, (x0+x1)/2+.05, y1+1)) for p in polys(ring.intersection(bx))]; add("frames", "arch side, pieces", .012, c, 12)
    add("frames", "hull side doubler round the windows", .018, [box(0, 0, 2.30, .45).difference(unary_union([box(.10+.7*i, .08, .70+.7*i, .37) for i in range(3)]))], 6)
    add("frames", "rudder ring frame", .018, [part("rudder ring frame 1")], 2); add("deck", "step over the steering bar", .012, [p for k in (0, 1, 2) for p in split(part("step over the steering bar", k), .012, "x" if k < 2 else "y")])
    return r, J


def halves(p, t):
    """A frame in two halves, joined on the centreline with a lap plate."""
    return [q for a, b in ((-9, .0), (.0, 9)) for q in polys(p.intersection(box(a, -9, b, 9)))]


class Sheet:
    H, W = int(round((SL+KERF)/RES)), int(round((SW+KERF)/RES))
    def __init__(s): s.full = np.zeros((s.H, s.W), np.float32); s.area = 0.; s.put = []; s.F = None
    def fft(s):
        if s.F is None: s.F = np.fft.rfft2(s.full, (2*s.H, 2*s.W))
        return s.F


def raster(p):
    """Cells touched by the part grown by half the saw cut."""
    from matplotlib.path import Path
    q = p.buffer(KERF/2-.001, join_style=2); x0, y0, x1, y1 = q.bounds; h, w = math.ceil((x1-x0)/RES-1e-6), math.ceil((y1-y0)/RES-1e-6); X, Y = np.meshgrid((np.arange(h)+.5)*RES+x0, (np.arange(w)+.5)*RES+y0, indexing="ij"); pts = np.c_[X.ravel(), Y.ravel()]; g = q.buffer(RES*.55); m = np.zeros(h*w, bool)
    for k in polys(g):
        a = Path(np.array(k.exterior.coords)).contains_points(pts)
        for i in k.interiors: a &= ~Path(np.array(i.coords)).contains_points(pts)
        m |= a
    return m.reshape(h, w).astype(np.float32), (x0, y0)


def nest(items, seed=None):
    """Largest first, lowest free place in the first sheet that takes it; turned by 0 or 180 degrees or flipped, so the grain stays right."""
    rng = np.random.default_rng(seed); key = lambda k: -(items[k][3].bounds[2]-items[k][3].bounds[0])*(items[k][3].bounds[3]-items[k][3].bounds[1])*(1 if seed is None else rng.uniform(.8, 1.2)); order = sorted(range(len(items)), key=key); S = []
    for k in order:
        p = items[k][3]; done = False; V_ = [p, scale(p, -1, -1, origin=(0, 0)), scale(p, 1, -1, origin=(0, 0)), scale(p, -1, 1, origin=(0, 0))]; M = [raster(v) for v in V_]
        for s in S+[None]:
            if s is None: s = Sheet(); S.append(s)
            if s.area+p.area > SL*SW: continue
            best = None
            for v, (m, o) in zip(V_, M):
                h, w = m.shape
                if h > s.H or w > s.W: continue
                hit = np.fft.irfft2(s.fft()*np.conj(np.fft.rfft2(m, (2*s.H, 2*s.W))), (2*s.H, 2*s.W))[:s.H-h+1, :s.W-w+1]; ok = np.argwhere(hit < .5)
                if len(ok): c = ok[:, 0]+h+.6*(ok[:, 1]+w); i = int(np.argmin(c)); best = min(best, (c[i], *ok[i], v, m, o), key=lambda q: q[0]) if best else (c[i], *ok[i], v, m, o)
            if best:
                _, i, j, v, m, o = best; s.full[i:i+m.shape[0], j:j+m.shape[1]] += m; s.F = None; s.area += p.area; s.put.append((items[k][1], translate(v, i*RES-o[0]-KERF/2, j*RES-o[1]-KERF/2))); done = True; break
        assert done, (items[k][1], p.bounds)
    return S


def plan(P, tries=4):
    out = {}
    for t in sorted({p[2] for p in P}):
        it = [(g, n, t_, p) for g, n, t_, p, q in P if t_ == t for _ in range(q)]; best = min((nest(it, s) for s in [None]+list(range(tries))), key=lambda S: (len(S), min(k.area for k in S))); out[t] = best
    return out


def dxf(N, path):
    """All sheets in millimetres, one row for each thickness. Layers: SHEET, CUT, TEXT."""
    e = ["0", "SECTION", "2", "ENTITIES"]; y0 = 0.
    def line(p, q, lay): e.extend(["0", "LINE", "8", lay, "10", "%.1f" % p[0], "20", "%.1f" % p[1], "11", "%.1f" % q[0], "21", "%.1f" % q[1]])
    def text(p, t, h): e.extend(["0", "TEXT", "8", "TEXT", "10", "%.1f" % p[0], "20", "%.1f" % p[1], "40", str(h), "1", t])
    for t, S in N.items():
        for k, s in enumerate(S):
            ox = k*2700.; c = [(ox, y0), (ox+2440, y0), (ox+2440, y0+1220), (ox, y0+1220)]; [line(a, b, "SHEET") for a, b in zip(c, c[1:]+c[:1])]; text((ox, y0+1250), "%g mm, sheet %d of %d, face grain ->" % (t*1e3, k+1, len(S)), 60)
            for n, p in s.put:
                for g in polys(p):
                    for r in [g.exterior]+list(g.interiors): q = np.array(r.simplify(.0005).coords)*1e3+[ox, y0]; [line(a, b, "CUT") for a, b in zip(q[:-1], q[1:])]
                    c_ = g.representative_point(); text((ox+1e3*c_.x-200, y0+1e3*c_.y), n, 35)
        y0 += 1700
    open(path, "w").write("\n".join(e+["0", "ENDSEC", "0", "EOF", ""]))


def boat():
    import scow30 as P; it, Z, W = P.boat(); return it, W.Q_["b"], P


def weights(P, out, it):
    """Hull weight put together from the cutting plan, against the weight list."""
    p = print; A = lambda n, t=None: sum(q*g.area for _, m, t_, g, q in P if m.startswith(n)); kg = lambda n: sum(k[2] for k in it if k[1] == n); rows = []; bot = 34.3; bil, sid = 21.8, 21.4
    SKIN = lambda t: 2*t*1650                                               # glass and resin on both faces, kg/m2 at t each face [A]
    seam = 4*12.4+12.2+2*12.4; seamkg = .0024*.20*2*1700; st = .3755*450; COAT = .35       # tapes 0.20 m wide, 2.4 mm each face (loop 3); stringers 0.30 m apart, 375 litres in the model; sealing coats
    for rho in (500., 610.):
        w = {"bottom": bot*(.018*rho+SKIN(.0012)+2*COAT)+st, "bilge strips": bil*(.018*rho+.4+SKIN(.0006)+2*COAT), "topsides": sid*(.012*rho+.4+SKIN(.0004)+2*COAT), "transom": 4.4*(.012*rho+SKIN(.0006)+2*COAT)}; f = sum(q*g.area for _, n, t, g, q in P if n.startswith("bottom frame")); w["frames in the bottom and bilges, 8 [A]"] = f*(.018*rho+1.)+len(FRAMES)*4.6*.045*.07*450; w["seams"] = seam*seamkg+seam*2*.35; w["fairing and paint"] = 1.6*90
        a = {"bottom": 630., "bilge strips": 334., "topsides": 243., "transom": 43., "frames in the bottom and bilges, 8 [A]": 136., "seams": 0., "fairing and paint": 168.}; rows.append((rho, w, a)); p("HULL SHELL from the plan, plywood %.0f kg/m3:" % rho, {k: round(v) for k, v in w.items()}, "total %.0f kg; weight list %.0f (%.0f with its 8%%)" % (sum(w.values()), sum(a.values()), 1.08*sum(a.values())))
    out["hull"] = [(r, sum(w.values()), w) for r, w, a in rows]; out["seam"] = seam; p("  seams to tape: %.0f m, %.1f kg a metre; stringers %.0f kg" % (seam, seamkg, st))
    g = sum((bot*.0012*2+bil*.0006*2+sid*.0004*2+4.4*.0012, seam*.0024*.4)); gl = g*1650; p("  glass laminate %.0f kg: about %.0f kg of cloth and %.0f kg of resin; coats and glue lines about %.0f kg more" % (gl, gl*.5, gl*.5, 2*COAT*82+.4*43+seam*.7))


def check(P, N):
    """Independent check of the layout: every piece there, inside its sheet, none touching."""
    n = 0; worst = 9.; out_ = 0
    for t, S in N.items():
        for s in S:
            q = [p for _, p in s.put]; n += len(q); u = [k.bounds for k in q]; out_ = max(out_, *[max(-k[0], -k[1], k[2]-SL, k[3]-SW) for k in u]); [worst := min(worst, a.distance(b_)) for i, a in enumerate(q) for b_ in q[i+1:]]
    print("LAYOUT CHECK: %d of %d pieces placed; furthest over a sheet edge %.1f mm; least gap between pieces %.1f mm" % (n, sum(k[4] for k in P), 1e3*max(out_, 0), 1e3*worst)); return worst


def rest(P, out, it):
    p = print; V = sum(q*g.area*t for _, _, t, g, q in P); p("ALL PLYWOOD %.2f m3: %.0f kg at 500 kg/m3, %.0f at 610: %.0f kg apart" % (V, 500*V, 610*V, 110*V)); out["ply"] = V
    w = out["hull"][0][1]-out["hull"][0][2]["fairing and paint"]*.6; bk = sum(q*g.area*t*500*1.3 for g_, n, t, g, q in P if g_ == "bulkheads" and "toilet" not in n); k = {"hull shell, primed": w, "bulkheads and walls": bk, "floor frames": 139., "keel cases": 191., "window frames, lower arches": 57.+45.}; out["turn"] = sum(k.values()); p("TURNING THE HULL: %.0f kg" % sum(k.values()), {a: round(b) for a, b in k.items()})
    import scow30 as Q; _, Z, W = Q.boat(); i2 = [((*k[:5], k[5]+.12) if k[1].startswith(("battery", "fresh water")) else k) for k in it]+[("systems", "loop 30 items, sills as measured", 96./1.0+6., 6.2, 0, .1)]; s = Z.show2("LOOP 31", i2); out["weight"] = s["m"]
    lay = [("bilge", .009), ("side", .006)]; [p("  %s strip: the outer layer is %.0f mm longer round the bow than the inner one" % (n, 1e3*t*math.pi*f)) for (n, t), f in zip(lay, (.72, .99))]
    H = [("jig, frames, bulkheads, stringers, keel cases", 700), ("hull panels, scarfs, seams, glass outside, fairing", 800), ("turn over; seams, glass and paint inside", 400), ("floors, tanks, batteries, pipes, cables", 700), ("deck, cockpit, cabin, windows, hardtop", 1000), ("furniture, galley, toilet, washing", 700), ("keels, rudders, pods, mast, deck gear", 500), ("painting, tests, launching", 400)]; out["hours"] = H; p("HOURS, own split [A]:", sum(h for _, h in H), H)


def report(tries=4):
    p = print; out = {}; it, b, P0 = boat(); best = None
    for g in ("y", "x"): q, J = parts(b, g); n = [k for k in q if k[1].startswith("bottom, ")]; s = nest([(a, m, t, pp) for a, m, t, pp, c in n for _ in range(c)]); p("BOTTOM, face grain %s: %d pieces, %d sheets alone, %.0f%% used" % ("across the boat" if g == "y" else "along the boat", sum(k[4] for k in n), len(s), 100*sum(k.area for k in s)/len(s)/SL/SW))
    P, J = parts(b); out["n"] = sum(k[4] for k in P); p("PARTS: %d pieces from %d patterns, %.0f m2" % (out["n"], len(P), sum(k[3].area*k[4] for k in P)))
    for n in ("bilge strip", "side strip"): a, c = J[n, 0], J[n, 1]; p("  %s joints, m from the bow centreline: layer 1 %s | layer 2 %s | least distance between joints of the two layers %.2f m" % (n, np.round(a, 2), np.round(c, 2), min(abs(x-y) for x in a for y in c)))
    N = plan(P, tries); tot = 0; out["sheets"] = {}
    for t, S in N.items(): a = sum(s.area for s in S); out["sheets"]["%g" % (t*1e3)] = (len(S), a); tot += len(S); p("  %2g mm: %3d sheets, parts %.1f m2, %.0f%% used" % (t*1e3, len(S), a, 100*a/len(S)/SL/SW))
    G = {}
    for g, n, t, q, c in P: G[g] = G.get(g, 0)+q.area*c
    p("  by group, m2:", {k: round(v, 1) for k, v in G.items()}); out["groups"] = G; lo, hi = {6: 99., 9: 135., 12: 165., 18: 215.}, {6: 145.08, 9: 175.80, 12: 228.20, 18: 274.33}; buy = {int(round(t*1e3)): math.ceil(1.1*len(S)) for t, S in N.items()}; c = [sum(buy[k]*q[k] for k in buy) for q in (lo, hi)]; out["buy"], out["cost"] = buy, c; p("  to buy with 10%% spare: %s = %d sheets, $%.0f to %.0f" % (buy, sum(buy.values()), *c))
    sc = sum(1 for k in P for _ in range(k[4])); weights(P, out, it); check(P, N); rest(P, out, it); dxf(N, os.path.join(HERE, "scow_39ft_cutting_plan_v8.dxf")); json.dump(out, open(os.path.join(HERE, "scow31_out.json"), "w"), default=float); return out, P, N, J


if __name__ == "__main__": report()
