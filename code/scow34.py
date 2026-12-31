"""Scow loop 34: weight cut in plywood, and what the pods' weight limit means for a 10 t boat.
Own design, study only: NOT for construction. Run: python scow34.py (needs scow3.py, scow30.py to scow33.py). SI units; [A] = assumed, [S] = published."""
import inspect, json, math, os
import numpy as np
from shapely.geometry import box
import scow3 as S3, scow31 as C, scow32 as Q, scow33 as V
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, KN = 9.81, 1025., .514444; P = V.P; panel, beam, PLY, FIR, FLAP = V.panel, V.beam, V.PLY, V.FIR, V.FLAP


def fem_t(t):
    """The bottom frame model of loop 32 with another bottom thickness."""
    s = inspect.getsource(Q.fem).replace(".27*.018", ".27*%g" % t).replace("-.009)", "-%g)" % (t/2)).replace("y0+.018", "y0+%g" % t); d = dict(vars(Q)); exec(s, d); return d["fem"]


def frames(t):
    F, old = fem_t(t), Q.fem; Q.WEBS[2.40] = .036; Q.fem = F
    import io, contextlib
    try:
        with contextlib.redirect_stdout(io.StringIO()): n = len(V.ROWS); f = V.frames({}); del V.ROWS[n:]
    finally: Q.fem = old
    return {x: v[1] for x, v in f.items()}


def stringers(t):
    W = sorted(set(Q.FRAMES) | {1.505, 4.146, 6.034, 6.78, 8.285, 10.2, 11.95}); r = []
    for a, b in zip(W[:-1], W[1:]):
        m = (a+b)/2; st = S3.stringer(Q.P_SLAM*Q.KL(m), .30, b-a, .060 if m < 4.15 else .045, Q.STRH(m), t); r.append((min(FIR/1e6/st[0], FLAP/1e6/(st[1]*max(.3, 1-2*.113/(b-a)))), a, b))
    return min(r)


def foot(L, t, P_=1.5e3, w=.30): return PLY/(P_*L/8/w/(t*t/6))                # person on one heel, spread over 0.30 m [A]


def cuts(out):
    p = print; _, J = C.parts(C.boat()[1]); D_ = J["deck"]; fore = D_.intersection(box(-1, -3, 2.95, 3)).area; wall = sum(q.area for n in ("bow storage wall", "anchor locker wall") for q in C.split(C.part(n), .012, "x")); f18, f15 = frames(.018), frames(.015); s18, s15 = stringers(.018), stringers(.015); s12 = stringers(.012)
    p("BOTTOM in a severe slam, 162 kPa: " + ", ".join("%.0f mm x%.1f" % (t*1e3, panel(162e3, .90, .255, t, .0012)) for t in (.018, .015, .012)), "| at the rule pressure: " + ", ".join("x%.0f" % panel(P["bottom"], .90, .255, t, .0012) for t in (.018, .015, .012)), "| hard knock from a log, against 18 mm: %.0f%% and %.0f%%" % (100*(15/18)**2, 100*(12/18)**2))
    p("  weakest stringer bay with 18 / 15 / 12 mm: x%.2f / x%.2f / x%.2f at %.1f m" % (s18[0], s15[0], s12[0], s15[1])); p("  bottom frames with 18 -> 15 mm:", ", ".join("%.2f m x%.2f -> %.2f" % (x, f18[x], f15[x]) for x in f18))
    sk = lambda tf, M, d: PLY/(M/(tf*d)); Mw = .125*P["front"]*.95**2; M1 = V.strip(1.65, 0, 0); st = FIR/(M1*.445/(.045*.095**2/6*1.35)); b0, b1 = [min(beam(P["deck"], s, 1.12, .045, .07, .012)[:2]) for s in (.40, .50)]
    R = [  # part, change, plywood or timber saved kg, x, z, before, after, need
        ("Bottom", "18 to 15 mm plywood", 34.3*.003*500, 6.3, -.24, min(3.93, 1e9), panel(162e3, .90, .255, .015, .0012), 1.),
        ("Bilge strips", "9 + 9 to 9 + 6 mm", 21.8*.003*500, 6.2, .27, panel(P["bottom"], .99, .45, .018, .0006), panel(P["bottom"], .99, .45, .015, .0006), 2.),
        ("Foredeck and bow locker deck", "12 to 9 mm", fore*.003*500, 1.9, 1.52, foot(.255, .012), foot(.255, .009), 2.),
        ("Bow storage and anchor locker walls", "12 to 9 mm, stiffeners as they are", wall*.003*500, 1.2, .8, min(st, panel(12e3, 1.65, .40, .012)), min(st, panel(12e3, 1.65, .40, .009)), 2.),
        ("Cockpit floor bearers", "6 instead of 8", 2*3.6*.045*.07*500, 10.1, .3, b0, min(b1, foot(.455, .012)), 2.),
        ("Cabin walls", "inner skin 6 to 4 mm", 10*.002*500, 5.9, 1.9, sk(.006, Mw, .024), sk(.004, Mw, .023), 2.)]
    for n, c, kg, x, z, a, b, k in R: p("  %-38s %-36s -%.0f kg  x%.1f -> x%.1f (needs %.0f)" % (n, c, kg, a, b, k))
    p("  NOT cut: side decks (person on 12 mm x%.1f, on 9 mm x%.1f as a plate 0.66 x 0.70 m, foot 0.15 m across); hull sides (local slap already x1.06); holes in the bottom frames (shear in the web already governs)" % tuple(PLY/(3*1.5e3/(2*math.pi*t*t)*(1.3*math.log(2*.66/(math.pi*.075))-.238)) for t in (.012, .009))); out["cuts"] = R; out["frames15"] = f15; out["str"] = (s18[0], s15[0], s12[0]); out["areas"] = (fore, wall); return R


CHOICES = [  # item, kg now -> kg then (all [A] unless marked), x, z
    ("bendable solar panels, 3 kg/m2, instead of framed ones", 90.-13.7*3-8, 8.46, 2.53), ("small coastal life raft instead of an offshore one", 22., 10.6, .8), ("clothes, bedding, galley kit: 100 kg instead of 130", 30., 3.6, .6), ("deck gear: weigh the real parts, aim 10% under the allowance", 23., 6.6, 1.75)]


def boat(extra=()):
    import scow30 as B; it, Z, W = B.boat(); o32, o33 = [json.load(open(os.path.join(HERE, "scow%d_out.json" % k))) for k in (32, 33)]; add = Q.KG[0][1]+Q.KG[1][1]+Q.KG[2][1]+max(0, o32["fkg"]-136); r = o33["rows"]; kg, have = o33["kg"]; x, z = [sum(k["kg"]*k[c] for k in r)/kg for c in "xz"]
    return [((*k[:5], k[5]+.12) if k[1].startswith(("battery", "fresh water")) else k) for k in it]+[("systems", "loop 30 items", 102., 6.2, 0, .1), ("cabin", "loop 32", add, 6.2, 0, .6), ("deck", "loop 33: beams, posts, stiffeners", kg-have, x, 0, z)]+list(extra), Z, W


def weights(out):
    R = out["cuts"]; a = [("hull", "less: "+r[0], -r[2], r[3], 0, r[4]) for r in R]; b = [("loads" if "raft" in c[0] or "clothes" in c[0] else "systems", "less: "+c[0], -c[1], c[2], 0, c[3]) for c in CHOICES]; s = []
    for n, e in (("LOOP 33", []), ("LOOP 34, plywood cuts", a), ("  and the four equipment choices", a+b)):
        it, Z, W = boat(e)
        s.append((n, Z.show2(n, it)["m"]))
    out["w"] = s; return W, Z


PODS = {"two pods 7.5 kW (chosen)": (2, 200*4.448, .35, 7.5e3), "one of them failed": (1, 200*4.448, .35, 7.5e3), "two pods 15 kW, 380 mm propeller": (2, 160*G, .38, 15e3), "two pods 15 kW, 212 mm propeller, 48 V": (2, 195*G, .212, 15e3)}       # standing thrust: SeaDrive 7.5 and 15 kW, Rim Drive Technology steerable pod 15 [S]; 350 and 380 mm [A]
WAVE = ((0, 1.), (10, 1.1), (15, 1.2), (20, 1.35), (25, 1.5), (30, 1.65))                                              # wind ahead, kn; hull drag grows with the waves by [A]


def motoring(out):
    """Speed under motor against the wind. Low reading: the standing thrust is all the propeller can do. High reading: half the power becomes thrust, up to the standing thrust."""
    import scow19 as M; CDA = 14*.9+4.; v = np.arange(.4, 9, .02); r = {}
    for less in (0., 2362/1.08):
        it, Z, W = boat([("hull", "less", -less, 6.4, 0, .5)]); s = Z.W.float_(*Z.W.total(it)); w = dict(Z.W.Q_["w"], m=s["m"], me=s["me"], ke=s["ke"], xg=s["xg"], xe=s["xe"]); calm = np.array([M.motor(w, q)*1e3*.5/(q*KN) for q in v])
        drag = lambda u, k: calm*k-.5*1.225*(v*KN)**2*14*.9*k+.5*1.225*((v+u)*KN)**2*CDA
        for n, (k, T0, d, kw) in PODS.items():
            A = math.pi/4*d*d; Pe = T0**1.5/math.sqrt(2*RHO*A); T = np.full_like(v, T0)
            for _ in range(80): T = .5*T+.5*Pe/(v*KN/2+np.sqrt((v*KN)**2/4+T/(2*RHO*A)))
            hi = np.minimum(k*T0, .5*k*kw/(v*KN)); lo = np.minimum(k*T, hi); q = [[float(v[np.nonzero(t >= drag(u, wv))[0][-1]]) if (t >= drag(u, wv)).any() else 0. for t in (lo, hi)] for u, wv in WAVE]; r["%s|%.0f" % (n, s["m"])] = q
            print("  %6.0f kg, %-40s wind ahead: " % (s["m"], n)+"; ".join("%d kn %.1f to %.1f" % (u, *k_) for (u, _), k_ in zip(WAVE, q)))
    print("  wind of 25 kn on the standing boat: %.0f N; standing thrust of two 7.5 kW pods %.0f N" % (.5*1.225*(25*KN)**2*CDA, 2*200*4.448)); out["motor"] = r


def cutting(out):
    """Cutting plan with the thinner parts. 15 mm sheets are new."""
    keep = {}; plan, dxf, chk = C.plan, C.dxf, C.check
    def mod(N):
        t = lambda q: .015 if q[1].startswith("bottom,") else .006 if q[1] == "bilge strip, layer 2" else .009 if q[1] in ("foredeck", "bow storage wall", "anchor locker wall") else .012 if q[1] == "saloon floor" else q[2]
        return [(q[0], q[1], t(q), q[3], q[4]) for q in N]+[("frames", "lengthwise web, bow", .018, q, 2) for q in (box(0, 0, 1.40, .52), box(0, 0, 1.40, .40))]+[("frames", "lengthwise web, stern", .018, box(0, 0, 1.75, .40), 2)]
    C.plan = lambda P_, t: keep.setdefault("N", plan(keep.setdefault("P", mod(P_)), 1)); C.check = lambda P_, N: chk(keep["P"], N); C.dxf = lambda N, path: dxf(N, os.path.join(HERE, "scow_39ft_cutting_plan_v8d.dxf")); Q.WEBS[2.40] = .048; o = {}; Q.frames(o)
    try: Q.cutting(o)
    finally: C.plan, C.dxf, C.check = plan, dxf, chk
    n = o["sheets"]; buy = {k: math.ceil(1.1*v) for k, v in n.items()}; lo, hi = {"6": 99., "9": 135., "12": 165., "15": 190., "18": 215.}, {"6": 145.08, "9": 175.80, "12": 228.20, "15": 251., "18": 274.33}; print("   pieces %d, sheets %s = %d; to buy with 10%% spare: %s = %d; $%.0f to %.0f (15 mm price taken between 12 and 18)" % (sum(q[4] for q in keep["P"]), n, sum(n.values()), buy, sum(buy.values()), sum(lo[k]*v for k, v in buy.items()), sum(hi[k]*v for k, v in buy.items()))); out["sheets"] = n


def report():
    out = {}; cuts(out); W, Z = weights(out); print("UNDER MOTOR AGAINST THE WIND, %.0f kg" % out["w"][0][1]); motoring(out); cutting(out); json.dump(out, open(os.path.join(HERE, "scow34_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
