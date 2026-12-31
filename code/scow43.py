"""Scow loop 43: steering link moved under the cockpit floor, level way out to the swim platform; every plywood thickness looked at again; weight taken out by better design.
Design study, NOT for construction. [A] = assumed. x = strength divided by load. Weights before the 8% growth allowance unless said."""
import contextlib, inspect, io, json, math, os
import numpy as np
from shapely.geometry import box
import scow31 as C, scow32 as Q, scow33 as V, scow34 as L34, scow38 as S, scow39 as R, scow40 as F
HERE = os.path.dirname(os.path.abspath(__file__)); p = print; G, pi = 9.81, math.pi; P = V.P; panel, beam, strip, PLY, FIR = V.panel, V.beam, V.strip, V.PLY, V.FIR
XA = 9.0                                                         # just behind the keel cases: the hull aft of here may be lighter
TUBE = dict(x=10.60, z=.225, D=.080, t=.004, half=1.57); ARM, WL_ = .14, .25; SH = dict(x=11.50, y=1.70, z=.50, lean=math.radians(8))      # cross tube; rudder arm and its lever; lever for wheels and cylinder; rudder shaft
ZP, ZS = .66, .95                                                # height of the arm: port, pointing inboard; starboard, pointing outboard


# ---------------------------------------------------------------- steering
def shaft_pt(s, z, r, d):
    """Tip of an arm of length r on the rudder shaft, side s = +1 starboard, arm at height z, pointing outboard (d = 1) or inboard (-1); returned as a function of the rudder angle (positive: turned the same way seen from above on both sides)."""
    a = SH["lean"]*s; h = (z-SH["z"])/math.cos(a); base = np.array([SH["x"], s*SH["y"]-h*math.sin(a), SH["z"]+h*math.cos(a)]); ax = np.array([0, -math.sin(a), math.cos(a)]); u0 = np.array([0, math.cos(a), math.sin(a)])*s*d; w = np.cross(ax, u0)
    return lambda t: base+r*(u0*math.cos(t)+w*math.sin(t))


def linkage(out):
    from scipy.optimize import brentq
    T = TUBE; tips = {-1: shaft_pt(-1, ZP, ARM, -1), 1: shaft_pt(1, ZS, ARM, 1)}; yl = {-1: -1.572, 1: 1.572}; lev = lambda s, f: np.array([T["x"]+ARM*math.sin(f), yl[s], T["z"]+ARM*math.cos(f)]); res = {}
    f0 = {s: 0. for s in tips}; Lr = {s: np.linalg.norm(tips[s](0.)-lev(s, 0.)) for s in tips}; p("CROSS TUBE under the cockpit floor at %.2f m, middle %.3f m above the waterline; rods %.2f m (port) and %.2f m (starboard) long" % (T["x"], T["z"], Lr[-1], Lr[1])); rows = []
    for deg in range(-40, 41, 5):
        f = math.radians(deg); d = {}
        for s in tips: g = lambda t: np.linalg.norm(tips[s](t)-lev(s, f))-Lr[s]; ts = np.radians(np.arange(-75, 76)); k = [(a, b) for a, b in zip(ts, ts[1:]) if g(a)*g(b) <= 0]; d[s] = math.degrees(min((brentq(g, a, b) for a, b in k), key=lambda t: abs(abs(t)-abs(f)))) if k else None
        rows.append((deg, d[-1], d[1]))
    for r in rows[::2]: p("  tube turned %+3d deg: port rudder %+.1f, starboard %+.1f" % r)
    out["link"] = rows; return rows, Lr


def tube(out):
    T = TUBE; J = json.load(open(os.path.join(HERE, "scow28_out.json")))["loads"]; Tw, Tn = J["14"]["T"]*1.2, J["7"]["T"]*.25; D, t = T["D"], T["t"]; rm = (D-t)/2; Ip = 2*pi*rm**3*t; A = pi*(D-t)*t; tau = Tw/(2*pi*rm**2*t); tw = lambda M: math.degrees(M*2*1.535/(26e9*Ip)); Fr = Tw/ARM*1.25; I = pi/64*(.035**4-.029**4); Pb = pi**2*70e9*I/1.09**2; Fw = Tw/WL_
    p("  worst turning moment %.2f kNm (one rudder, 14 kn, hard over), normal %.2f: aluminium tube %.0f x %.0f mm %.0f MPa, x%.1f; it winds up by %.1f and %.1f degrees; %.1f kg" % (Tw/1e3, Tn/1e3, D*1e3, t*1e3, tau/1e6, 145e6/tau, tw(Tw), tw(Tn), A*2*T["half"]*2700)); p("  rods %.1f kN at worst; aluminium 35 x 3 mm buckles at x%.1f; (25%% more because they run at a slant); wires from the wheels %.1f kN, 6 mm stainless 7x19 of 20 kN [A] x%.1f" % (Fr/1e3, Pb/Fr, Fw/1e3, 20e3/Fw))
    q = .95*1.5e3*.0; out["tube"] = dict(T=Tw, tau=145e6/tau, wind=tw(Tw), windn=tw(Tn), rod=Pb/Fr, wire=20e3/Fw, kg=A*2*T["half"]*2700)
    sk = lambda x, y: C.zskin(x, y); p("  room: hull skin %.3f m at 1.45 m off the middle, stringers up to %.3f, tube %.3f to %.3f, side channels from 0.276, floor from 0.338" % (sk(T["x"], 1.45)+.018, max(sk(T["x"], y) for y in (1.05, 1.35))+.018+.070, T["z"]-D/2, T["z"]+D/2))
    K = {"cross tube": out["tube"]["kg"], "three bearings, pads": 3.5, "four levers and clamps": 3.0, "two rods with rod ends": 2*(.95*.0003016*2700+.6), "longer wires, eight sheaves": 5.0, "less: bar and its two joints": -.0016*3.35*2700*.35-3.}
    out["steer_kg"] = K; p("  weights:", {k: round(v, 1) for k, v in K.items()}, "%.1f kg" % sum(K.values()))


def platform(out):
    """Panel from the floor up, no step in front of it."""
    b = F.boat(); q = F.solve(b, []); sea = q["stern"]; W_, lo, hi, th, sk = 1.66, .352, 1.25, .055, .009; h = hi-lo; be = float(np.interp(h/W_, [.5, .667, .8, 1.], [.060, .083, .097, .112])); r = {}
    p("LEVEL WAY OUT: panel %.2f x %.2f m, hinged at floor level. Down: top level with the cockpit floor, %.2f m above the sea at the stern, reaches %.2f m behind the transom" % (W_, h, lo-sea, .055+h))
    for t in (.006, .009): M = lambda pr: be*pr*W_**2; cap = 20e6*t*(th-t); r[t] = (cap/M(20e3), cap/M(28e3)); p("  shut, held on three edges: skins %.0f mm: x%.1f at 20 kPa, x%.1f at 28 kPa" % (t*1e3, *r[t]))
    Mk = 20e6*sk*(th-sk); Pp = 2*100*G*1.5; edge = Pp*W_/4; s = .30*Mk+FIR*(.07*(th-2*sk)**2/6*(th-2*sk)/th); mid = Pp*h/4/(Mk*.8); ang = math.atan((1.40-lo)/h); T_ = Pp/math.sin(ang); p("  down, two people on the outer edge, 3 kN: edge x%.1f; ropes %.1f kN together, x%.0f on one of 30 kN" % (s/edge, T_/1e3, 30e3/T_))
    Rk = 28e3*h*W_/2; p("  shut, 28 kPa: %.0f kN goes into each side post; a corner plate 18 mm, 0.60 x 0.60 m, at rail height ties the post to the cockpit side: plywood sheared with %.1f MPa of 6, x%.0f; post 70 x 90 mm from floor to corner plate x%.1f" % (Rk/1e3, .6*Rk/(.018*.60)/1e6, 6e6/(.6*Rk/(.018*.60)), FIR/(Rk*1.0/8/(.07*.09**2/6)))); A = W_*h; kg = A*(2*sk*550+2*.6)+(2*(W_+h)+3*h)*.07*(th-2*sk)*500; old = json.load(open(os.path.join(HERE, "scow41_out.json")))["panel_kg"]
    sl = 4*.375*.118; p("  four slots 375 x 118 mm in the foot of the panel, %.3f m2 (0.176 before), with bars and rubber flaps; three outlets 0.078 m2 now straight through the transom, no ducts; so it drains as in loop 42" % sl); Kp = {"panel, bigger, 9 mm skins": kg-old, "corner plates and posts": 2*.27*.018*550+2*1.0*(.07*.09-.043*.07)*500, "less: step over the bar": -22.3, "less: ducts and their frame": -(1.1*.33*.012*3+.018*1.3*.30)*550*1.1, "less: recess sides and ledge": -(2*.9*.07+1.67*.07)*.018*550, "floor carried on to the transom": .27*3.0*.012*500*0.}; p("  weights:", {k: round(v, 1) for k, v in Kp.items()}, "%.1f kg" % sum(Kp.values())); out["plat_kg"] = Kp; out["plat"] = dict(above=lo-sea, skins=r, edge=s/edge)


# ---------------------------------------------------------------- plywood
def strip_area(i, x0, x1):
    """Area of one hull strip, both sides, between two distances from the bow; i = 0 bottom, 1 bilge, 2 topside."""
    a, b = C.L[i], C.L[i+1]; m = min(len(a), len(b)); s = 0.
    for j in range(m-1):
        if x0 <= (a[j, 0]+b[j, 0])/2 < x1: s += .5*np.linalg.norm(np.cross(a[j+1]-a[j], b[j]-a[j]))+.5*np.linalg.norm(np.cross(b[j+1]-a[j+1], b[j]-a[j+1]))
    return 2*s


CUT = []
def cut(part, was, now, kg, x, z, a, b, need, load, note="", ok=True):
    CUT.append(dict(part=part, was=was, now=now, kg=kg, x=x, z=z, a=float(a), b=float(b), need=need, load=load, note=note, ok=ok)); p("  %-46s %-22s -> %-30s %s%5.1f kg  x%.1f -> x%.1f (needs %.0f; %s) %s" % (part, was, now, "-" if ok else "NOT TAKEN -", kg, a, b, need, load, note))


def bay(p0, a, b, t): return panel(p0, a, b, t)


def plywood(out):
    p("PLYWOOD, zone by zone"); D = 500.*1.0; Ab, Al, At = [strip_area(i, XA, 12.) for i in (0, 1, 2)]; out["areas"] = [[strip_area(i, 0, XA), strip_area(i, XA, 12.)] for i in (0, 1, 2)]; p("  hull aft of 9.0 m: bottom %.1f, bilge strips %.1f, topsides %.1f m2; in front of it %.1f, %.1f, %.1f" % (Ab, Al, At, *[k[0] for k in out["areas"]]))
    ps = Q.P_SLAM*Q.KL(XA); cut("Bottom aft of 9.0 m", "18 mm", "12 mm", Ab*.006*D, 10.0, -.12, panel(ps, .9, .255, .018, .0012), panel(ps, .9, .255, .012, .0012), 1., "slam %.0f kPa" % (ps/1e3), "a log rarely gets there: the bow and the keels meet it first")
    cut("Bottom in front of it", "18 mm", "15 mm", (out["areas"][0][0])*.003*D, 5., -.3, panel(162e3, .9, .255, .018, .0012), panel(162e3, .9, .255, .015, .0012), 1., "slam 162 kPa", "John chose 18 mm for logs: 15 mm takes 69% of the knock", False)
    cut("Bilge strips aft of 9.0 m", "9 + 9 mm", "6 + 6 mm", Al*.006*D, 10., .45, panel(P["bottom_aft"], .99, .45, .018, .0006), panel(P["bottom_aft"], .99, .45, .012, .0006), 2., "rule pressure 28 kPa")
    cut("Topsides beside the cockpit", "6 + 6 mm", "one 9 mm layer", At*.003*D, 10., 1.05, panel(P["slap"], .70, .45, .012, .0004), panel(P["slap"], .70, .45, .009, .0004), 1., "local slap 50 kPa", "", False)
    cut("Topsides beside the saloon", "6 + 6 mm", "9 mm", (out["areas"][2][0])*.003*D, 4.5, 1.05, panel(P["slap"], .70, .55, .012, .0004), panel(P["slap"], .70, .55, .009, .0004), 1., "local slap 50 kPa", "", False)
    M = strip(1.10, 0, .018); st = FIR/(M*.50/(.045*.045**2/6*1.35)); cut("Aft bulkhead, stiffened every 0.50 m", "18 mm", "12 mm", 6.6*.006*D, 8.29, .9, st, min(st, panel(11e3, 1.1, .455, .012)), 2., "cockpit full of water", "the stiffeners are the weakest, as before")
    Mw = strip(.90, .20, .018); st2 = FIR/(Mw*.45/(.045*.045**2/6*1.35)); st3 = FIR/(Mw*.45/(.045*.070**2/6*1.35)); Aw = 118.4/18.; cut("Four walls under the floors", "18 mm", "9 mm, uprights 45 x 70 at 0.45 m", Aw*.009*D-Aw/.45*.045*.07*500*.8, 7.16, .1, PLY/(Mw/(.018**2/6)), min(st3, panel(11e3, .9, .405, .009)), 2., "one side flooded")
    u = FIR/(8e3*.50*.95**2/8/(.045*.045**2/6*1.35)); cut("Cockpit sides (had no uprights)", "12 mm", "9 mm, an upright each 0.50 m", 2*3.6*.95*.003*D-2*6*.9*.045*.045*500, 10.1, .85, panel(8e3, 3.2, .95, .012), min(u, panel(8e3, .95, .455, .009)), 2., "cockpit full, 8 kPa mean [A]", "a repair, not a saving")
    cut("Cockpit floor", "12 mm", "9 mm", 9.*.003*D, 10., .34, L34.foot(.455, .012), L34.foot(.455, .009), 2., "person on one heel", "", False)
    f = lambda t, a=.66, r=.075: PLY/(3*1.5e3/(2*pi*t*t)*(1.3*math.log(2*a/(pi*r))-.238)); cut("Side decks", "12 mm", "9 mm", 6.9*.003*D, 5.9, 1.48, f(.012), f(.009), 2., "person on one heel", "", False)
    cut("Transom", "12 mm", "9 mm", 3.*.003*D, 11.95, .8, panel(P["topside"], .55, 1.0, .012, .0006), panel(P["topside"], .55, 1.0, .009, .0006), 2., "following sea 20 kPa", "", False)
    b1, b2 = panel(16e3, .65, .38, .012), panel(16e3, .65, .38, .006, .0004); cut("Two battery boxes", "12 mm", "6 mm with glass", 74.5/12*.006*550-74.5/12*2*.0004*1650, 6., 0., b1, b2, 2., "one bank flooded or a gas burst of 16 kPa [A]")


def fem_taper():
    s = inspect.getsource(Q.fem).replace("web*h**3", "web[i]*h**3").replace("web*h", "web[i]*h").replace("(web[i]*hn)", "(web[i]*hn)").replace("    return w", "    w['el'] = EL; return w").replace("w = dict(fl=9e9, sh=9e9, M=0, V=0)", "w = dict(fl=9e9, sh=9e9, M=0, V=0); EL = []").replace("w[\"M\"] = max(w[\"M\"], M)", "EL.append((i, m[0], m[1], h, .55*FIR/st, PLYV/tau, M, V)); w[\"M\"] = max(w[\"M\"], M)"); d = dict(vars(Q)); exec(s, d); return d["fem"]


def fem_aft(t):
    s = inspect.getsource(fem_taper).replace("def fem_taper", "def ft").replace("s = inspect.getsource(Q.fem)", 's = inspect.getsource(Q.fem).replace(".27*.018", ".27*%g").replace("-.009)", "-%g)").replace("y0+.018", "y0+%g")' % (t, t/2, t)); d = dict(globals()); exec(s, d); return d["ft"]()


def tidy(w):
    """Extra layers as pieces a builder can cut: no gap and no piece shorter than four elements, about 0.4 m."""
    n = [int(round(v/.012)) for v in w[:20]]; o = [1]*20
    for lv in range(2, max(n)+1):
        a = [k >= lv for k in n]; i = 0
        while i < 20:                                              # close short gaps
            if not a[i]:
                j = i
                while j < 20 and not a[j]: j += 1
                if j-i < 4 and i > 0 and j < 20: a[i:j] = [True]*(j-i)
                i = j
            else: i += 1
        i = 0
        while i < 20:                                              # lengthen short pieces
            if a[i]:
                j = i
                while j < 20 and a[j]: j += 1
                while j-i < 4: i, j = max(0, i-1), min(20, j+1)
                a[i:j] = [True]*(j-i); i = j
            else: i += 1
        o = [max(k, lv) if b else k for k, b in zip(o, a)]
    return [k*.012 for k in o]+w[20:]


def taper(out):
    """Bottom frames: plywood webs only as thick as the shear at that place asks for."""
    fem0, femA = fem_taper(), fem_aft(.012); W = sorted(set(Q.FRAMES) | {1.505, 4.146, 6.034, 6.78, 8.285, 10.2, 11.95}); WE = dict(Q.WEBS); WE[2.40] = .048; tot = [0, 0]; mx = [0, 0]; out["taper"] = {}; p("BOTTOM FRAMES: web layer by layer (12 mm each). Shear is greatest near the chines, small in the middle")
    for x in Q.FRAMES:
        i = W.index(x); pr = P["bottom"] if x < 11.95-.4*11.95 else P["bottom_aft"]; s = (W[i+1]-W[i-1])/2*pr/Q.P_BOT; ti, to = Q.TOPZ[x]; e = C.section(x)[2][1]; top = lambda y: ti if y < .85 else to; d = lambda m, k: max(.11, min(top(m[0])-m[1], .60)) if k < 14 else min(.45, max(.20-.09*max(0., (m[1]-to)/max(.05, e-to)), 1.44*(to-m[1]))); WB = x < 4 or x > 11
        fem = femA if x > XA else fem0; run = lambda w: fem(x, s, d, Q.FL, w, True, Q.STRH(x), prop=(.75 if x > 4 else .80) if WB else None, bilge=.098); n0 = int(round(WE[x]/.012)); w = [WE[x]]*25; a = run(w); a0 = fem0(x, s, d, Q.FL, w, True, Q.STRH(x), prop=(.75 if x > 4 else .80) if WB else None, bilge=.098); x0 = min(a0["fl"], a0["sh"]); goal = min(2., x0, a["fl"], a["sh"])-.005
        if x == 5.02: lo = 1                                       # the mast stands on this one: left alone
        ch = True; w = list(w)
        while ch and x != 5.02:
            ch = False; r = run(w); order = sorted([k for k in r["el"] if w[k[0]] > .0121], key=lambda k: -k[5])
            for k in order:
                v = list(w); v[k[0]] -= .012; q = run(v)
                if min(q["fl"], q["sh"]) >= goal: w = v; ch = True; break
        w = tidy(w) if x != 5.02 else w; r = run(w); poly = Q.frame(x); ar = lambda u0, u1: sum(k.area for k in C.polys(poly.intersection(box(u0, -9, u1, 9)))); q = C.section(x); ends = [np.interp(k, [0, 14, 20], [q[0][0], q[1][0], q[2][0]]) for k in range(21)]; kg0 = kg1 = 0.
        for k in range(20): m2 = 2*ar(ends[k], ends[k+1]); kg0 += m2*WE[x]*500; kg1 += m2*w[k]*500
        tot[0] += kg0; tot[1] += kg1; mx[0] += (kg0-kg1)*x; out["taper"][x] = dict(w=[round(v*1e3) for v in w[:20]], ends=[float(v) for v in ends], a=x0, b=min(r["fl"], r["sh"]), kg=(kg0, kg1)); p("  %5.2f m: %2.0f mm all over, x%.2f, %4.1f kg -> layers from the middle out %s, x%.2f, %4.1f kg" % (x, WE[x]*1e3, x0, kg0, "/".join("%d" % round(v/.012) for v in w[:20]), min(r["fl"], r["sh"]), kg1))
    k = tot[0]-tot[1]; CUT.append(dict(part="Bottom frames, layers stopped where not needed", was="24 to 48 mm all over", now="12 to 48 mm", kg=k*.9, x=mx[0]/max(k, 1e-6), z=0., a=min(v["a"] for v in out["taper"].values()), b=min(v["b"] for v in out["taper"].values()), need=2., load="rule pressure over the frame", note="a tenth kept back for the laps; the after frames with the 12 mm bottom", ok=True)); p("  together %.0f -> %.0f kg" % tuple(tot))


def stringers_aft():
    import scow3 as S3; W = sorted(set(Q.FRAMES) | {1.505, 4.146, 6.034, 6.78, 8.285, 10.2, 11.95}); r = {}
    for t in (.018, .012):
        v = []
        for a, b in zip(W[:-1], W[1:]):
            if b > XA: m = (a+b)/2; st = S3.stringer(Q.P_SLAM*Q.KL(m), .30, b-a, .045, Q.STRH(m), t); v.append((float(min(FIR/1e6/st[0], V.FLAP/1e6/(st[1]*max(.3, 1-2*.113/(b-a))))), a, b))
        r[t] = min(v)
    p("  stringers aft in the slam, bottom 18 mm x%.2f, 12 mm x%.2f (bay %.2f to %.2f m)" % (r[.018][0], *r[.012])); return r


def roof(out):
    import scow16 as R16
    def mk(tf, c):
        old = R16.sandwich; R16.sandwich = lambda a, b: old(tf, c)
        try: q = R16.roof("ribs")
        finally: R16.sandwich = old
        o = {}
        for n, a in R16.CASES: q.solve(**a); o[n] = (R16.PLY["s"]/max(q.worst("skin")[0], 1), R16.TIMBER["s"]*.55/max(q.worst("timber")[0], 1), R16.FOAM["tau"]/max(q.shear.max(), 1))
        return o
    a, b = mk(.006, .038), mk(.004, .042); out["roof"] = {n: (a[n], b[n]) for n in a}; p("  roof 50 mm thick, skins 6 and 4 mm; x in skin, timber, foam:"); [p("    %-48s %s -> %s" % (n, "/".join("%.1f" % v for v in a[n]), "/".join("%.1f" % v for v in b[n]))) for n in a]
    k = "upside down, floating on the roof, 7 kPa"; o = [n for n in a if n != k]; A = 11.0; kg = A*(2*.002*550-.004*80); x0, x1 = min(min(a[n]) for n in o), min(min(b[n]) for n in o); cut("Cabin roof, skins", "6 mm", "4 mm, foam 42 mm", kg, 6., 2.42, x0, x1, 2., "people, mast raising, jib sheet", "upside down x%.1f -> x%.1f (needs 1)" % (min(a[k]), min(b[k])), x1 >= 2. and min(b[k]) >= 1.)


def better(out):
    out["str_aft"] = stringers_aft(); roof(out)
    p("BETTER DESIGN"); old = S.section
    def sec(web, d, top, *a, **k): return old(.072 if web == .200 else web, d, top, *a, **k)
    def sec0(web, d, top, *a, **k): return old(.144 if web == .200 else web, d, top, *a, **k)
    try: S.section = sec0; g0 = S.grid()[0]; S.section = sec; g1 = S.grid()[0]
    finally: S.section = old
    m0, m1 = [min(v[0] for v in g.values()) for g in (g0, g1)]; cr = Q.PLYV/(1.5*59e3/(.072*.62)); p("  step beam as two 36 mm webs with a solid block 0.24 m long under the post:", {k: (round(float(g0[k][0]), 2), round(float(g1[k][0]), 2)) for k in g0}, "web shear alone x%.1f" % cr); cut("Step beam under the mast", "solid, 144 mm", "two webs of 36 mm, solid under the post", .62*.76*.072*500*1.1, 4.95, -.1, m0, m1, 2., "mast 118 kN, bottom under it")
    # inner glass aft: only a seal
    A = out["areas"]; ps = Q.P_SLAM*Q.KL(XA); cut("Glass inside the hull aft of 9.0 m", "1.2 mm / 0.6 mm", "0.4 mm, as a seal", (A[0][1]*.0008+A[1][1]*.0002)*1650, 10., 0., panel(ps, .9, .255, .012, .0012), panel(ps, .9, .255, .012, .0008), 1., "slam, 12 mm bottom", "glass taken as 0.8 mm a side on average")


MOVE = [("fenders and mooring lines from the stern to the bow storage", 35., 10.5, 1.4, .7), ("tools and spares from the aft locker to under the saloon floor", 40., 8.6, 5.0, .0), ("life raft from the stern to the side deck by the cabin door", 25., 10.6, 8.6, .9)]
OPT = [q for q in R.OPT]


def weight(out):
    it, Z, W = R.lists(); o = {}
    with contextlib.redirect_stdout(io.StringIO()): ex = R.audit(R.model(), o)+R.cuts(o)
    import scow42 as T; K = {}
    f = io.StringIO(); src = inspect.getsource(T.weight).replace('s = Z.show2("LOOP 42", it+ex+K+N)', 's = Z.show2("LOOP 42", it+ex+K+N); KEEP.extend(it+ex+K+N)'); keep = []; ns = dict(vars(T), KEEP=keep); exec(src, ns)
    with contextlib.redirect_stdout(f): ns["weight"](None, K)
    base = keep; a = [("rudders", k, v, 10.7, 0, .35) for k, v in out["steer_kg"].items()]+[("hull", k, v, 11.8, 0, .6) for k, v in out["plat_kg"].items()]; c = [("hull", "cut: "+q["part"], -q["kg"], q["x"], 0, q["z"]) for q in CUT if q["ok"]]; mv = [g for n, m, x0, x1, z in MOVE for g in (("loads", "from: "+n, -m, x0, 0, z), ("loads", "to: "+n, m, x1, 0, z))]; opt = [(g, n, -k, x, 0, z) for n, g, k, x, z, _ in OPT]; res = {}
    def one(n, l):
        b = io.StringIO()
        with contextlib.redirect_stdout(b): s = Z.show2(n, l)
        p(b.getvalue().strip()); res[n] = {k: (float(s[k]) if not isinstance(s[k], dict) else None) for k in ("m", "bow", "stern", "zero")}; res[n]["rm"] = max(s["gz"].values()); return s
    p("WEIGHT"); one("LOOP 42", base); one("with the new steering and level way out", base+a); s = one("LOOP 43, with the cuts", base+a+c); one("LOOP 43, and stores moved forward", base+a+c+mv); one("  and all seven choices of loop 39", base+a+c+mv+opt); p("  cuts taken %.0f kg before growth, %.0f with it; steering and platform %+.0f" % (sum(q["kg"] for q in CUT if q["ok"]), 1.08*sum(q["kg"] for q in CUT if q["ok"]), 1.08*(sum(out["steer_kg"].values())+sum(out["plat_kg"].values()))))
    grp = {}
    for q in base+a+c: grp[q[0]] = grp.get(q[0], 0)+q[2]*(1 if q[0] == "loads" else 1.08)
    grp["lead"] = 2000.; out["groups"] = grp; p("  where the weight is:", {k: round(v) for k, v in sorted(grp.items(), key=lambda k: -k[1])}); out["res"] = res; out["big"] = sorted([(q[1], q[2]) for q in base+a+c], key=lambda k: -k[1])[:25]


def report():
    out = {}; CUT.clear(); linkage(out); tube(out); platform(out); plywood(out); taper(out); better(out); weight(out); out["cuts"] = CUT; json.dump(out, open(os.path.join(HERE, "scow43_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
