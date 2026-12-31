"""Scow loop 46: frames and walls round the two keel slots worked out as one grid of crossing beams, loaded by water under the bottom and by a stuck keel; choice of frame sizes; weight.
Own design, study only: NOT for construction. Run: python scow46.py. Needs scow45.py and the files it needs. SI units; [A] = assumed. Plain beam theory, no ISO text."""
import contextlib, inspect, io, json, math, os
import numpy as np
import scow31 as C31, scow32 as Q, scow38 as S, scow45 as F
HERE = os.path.dirname(os.path.abspath(__file__)); EP, EF, GP, ES = S.EP, S.EF, S.GP, 200e9; FIRL, PLT, PLV = .55*Q.FIR, Q.PLYT, Q.PLYV
def p(*a): print(*a, flush=True)
XS = [5.02, 5.39, 5.88, 6.034, 6.354, 6.674, 7.20, 7.73, 8.285, 8.65, 9.00, 9.41, 10.20]; Y0 = [0., .35, .75, 1.11, 1.36, 1.575]; YS = [-y for y in Y0[:0:-1]]+Y0; SLOT_X = (5.88, 9.00)      # the keel case as drawn in the model, 1.11 to 1.36 m off the middle; the outermost nodes are the chines, held by the hull strips (loop 32)
TAP = json.load(open(os.path.join(HERE, "scow43_out.json")))["taper"]; STEEL = 460e6
M_STUCK = 81e3*112/109                                                                            # moment of the stuck keel about the bottom, loop 20, for today's righting moment
OLD = dict(near=(.036, .060, .090), far=(.024, .060, .090), strap=.006, cross=False, wall=.012); L45 = dict(near=(.036, .060, .090), far=(.018, .060, .060), strap=.004, cross=False, wall=.010)


def foot(s0, web, d, top, tim, t=.018):
    """Section of S.section with a timber (b, h) glued along the foot of the web as well."""
    be = 15*t+web; A = [(web*d, d/2, web*d**3/12, EP), (be*t, -t/2, be*t**3/12, EP*.6), (top[0]*top[1], d-top[1]/2, top[0]*top[1]**3/12, EF), (tim[0]*tim[1], tim[1]/2, tim[0]*tim[1]**3/12, EF)]; ea = sum(a*e for a, _, _, e in A); y = sum(a*e*c for a, c, _, e in A)/ea
    return sum(e*(i+a*(c-y)**2) for a, c, i, e in A), GP*web*d*.83, y, d-y, web*d


def grid(v, load):
    """v: sizes. load: 'water' = 20 kPa under the whole bottom, less toward the stern (loop 32); 'keel' = starboard keel stuck. Returns the lowest factor of every member and the nodes' movements."""
    nx, ny = len(XS), len(YS); I = lambda i, j: 3*(i*ny+j); n = nx*ny; K = np.zeros((3*n, 3*n)); mem = []
    def el(a, b, l, s, dr, name, y=0.):
        EI, GA = s[0], s[1]; f = 12*EI/(GA*l*l); k = EI/(l**3*(1+f))*np.array([[12, 6*l, -12, 6*l], [6*l, (4+f)*l*l, -6*l, (2-f)*l*l], [-12, -6*l, 12, -6*l], [6*l, (2-f)*l*l, -6*l, (4+f)*l*l]]); d = [a, a+dr, b, b+dr]; K[np.ix_(d, d)] += k; mem.append((d, k, s, name, y))
        t = 3-dr; gj = 2e3/l; e = [a+t, b+t]; K[np.ix_(e, e)] += gj*np.array([[1, -1], [-1, 1]])     # a little stiffness in twist
    thin = S.section(.001, .02, None)
    for i, x in enumerate(XS):
        for j in range(ny-1):
            ym = abs(YS[j]+YS[j+1])/2; l = YS[j+1]-YS[j]; bot = float(C31.zskin(min(x, 11.9), ym)); slot = abs(ym-1.235) < .05 and SLOT_X[0] <= x <= SLOT_X[1]; tap = lambda k: np.interp(ym, (np.array(TAP[k]["ends"])[:-1]+np.array(TAP[k]["ends"])[1:])/2, TAP[k]["w"])/1e3; nm = None
            if x in (6.034, 6.674):
                if slot: h = .55; A1 = .12*v["strap"]; A2 = .018*.40*.6; EI = h*h/(1/(ES*A1)+1/(EP*A2)); s = (EI, 1e4, 0, 0, A1, h); nm = "strap over the slot, frame %.2f" % x
                else: w, fb, fh = v["near"] if abs(ym-1.235) < .5 else v["far"]; s = (*S.section(w, .31-bot, (fb, fh)), 0); nm = "floor frame %.2f, %s" % (x, "near the case" if abs(ym-1.235) < .5 else "further off")
            elif x in (5.39, 7.73, 9.41):
                if slot: s = (v["cross"], v["cross"]/.3**2*3, 0, 0, 1, 0) if v["cross"] else (1e3, 1e4, 0, 0, 1, 0); nm = "tie over the slot, 7.73" if v["cross"] else None
                else: k = {5.39: "5.39", 7.73: "7.73", 9.41: "9.41"}[x]; top = .10 if x == 5.39 and ym < .85 else .30; t = tap(k)+(v.get("add", {}).get(x, 0.) if ym > .9 else v.get("mid", {}).get(x, 0.)); s = (*S.section(t, top-bot, v.get("fedge", {}).get(x, (.045, .07)), .012 if x > 9 else .018), 0); nm = "bottom frame %.2f" % x
            elif x in (5.02, 8.285, 10.2): s = (1e3, 1e4, 0, 0, 1, 0) if slot else (*S.section(.024 if x == 5.02 else .009, .30-bot, (.045, .07)), 0); nm = None if slot or x != 8.285 else "wall at 8.29"
            elif x in SLOT_X and slot: s = (*S.section(.025, .5, None), 0); nm = None
            elif x == 6.354 and slot: EI = ES*math.pi/64*(.1**4-.06**4); s = (EI, 1e9, .05, .05, math.pi/4*(.1**2-.06**2), 0); nm = "keel shaft"
            else: s = (*thin, 0)
            el(I(i, j), I(i, j+1), l, s, 1, nm, (YS[j]+YS[j+1])/2)
    for j, y in enumerate(YS):
        for i in range(nx-1):
            xm = (XS[i]+XS[i+1])/2; l = XS[i+1]-XS[i]; bot = float(C31.zskin(min(xm, 11.9), abs(y)))
            if abs(y) > 1.5: s, nm = (*thin, 0), None
            elif abs(abs(y)-1.235) < .13 and SLOT_X[0] < xm < SLOT_X[1]: t = .025 if xm < 6.8 else v["wall"]+(v.get("ends", 0.) if xm > v.get("from", 8.285) and abs(y) < 1.2 else 0.); s, nm = (*(foot(0, t, .32-bot, v.get("edge", (.03, .06)), v["foot"]) if v.get("foot") and abs(y) < 1.2 and 6.80 < xm < 8.28 else S.section(t, .32-bot, v.get("edge", (.03, .06)))), 0), "keel case wall, %.2f to %.2f m" % (XS[i], XS[i+1])
            elif v.get("stub") and abs(abs(y)-1.11) < .01 and (5.39 < xm < SLOT_X[0] or SLOT_X[1] < xm < 9.41): s, nm = (*S.section(v["stub"], .30-bot, v.get("edge", (.03, .06))), 0), "web from the case to the frame, %.2f" % xm
            else:
                b, h = .045, .095; be = 15*.018+b; t = .018 if xm < 9 else .012; A1, A2 = b*h, be*t*.6*EP/EF; yb = (A1*h/2-A2*t/2)/(A1+A2); Ii = b*h**3/12+A1*(h/2-yb)**2+A2*(yb+t/2)**2; s, nm = (EF*Ii, .07*EF*b*h*.83, yb, h-yb, b*h, 1), "stringers"
            el(I(i, j), I(i+1, j), l, s, 2, nm, y)
    P = np.zeros(3*n)
    if load == "water":
        for i, x in enumerate(XS):
            a = ((XS[min(i+1, nx-1)]-XS[max(i-1, 0)])/2)
            for j, y in enumerate(YS):
                lo, hi = YS[max(j-1, 0)], YS[min(j+1, ny-1)]; b = (hi-lo)/2-(.125 if abs(abs(y)-1.235) < .13 and SLOT_X[0] < x < SLOT_X[1] else 0.); P[I(i, j)] += Q.P_BOT*Q.KL(x)*a*b
    else:                                                                                          # pads: top one pushes the inboard half of the frames, slot edge the outboard bottom
        for x in (6.034, 6.674): P[I(XS.index(x), YS.index(1.11))+1] += M_STUCK/2
    fix = [I(i, j) for i in range(nx) for j in (0, ny-1)]+[I(i, j) for i in (0, nx-1) for j in range(ny)]; fix = sorted(set(fix)); K[np.diag_indices(3*n)] += 1.; free = np.setdiff1d(np.arange(3*n), fix); u = np.zeros(3*n); u[free] = np.linalg.solve(K[np.ix_(free, free)], P[free]); R = K[np.ix_(fix, free)]@u[free]; assert load != "water" or abs(R.sum()+P[0::3].sum()) < .02*P[0::3].sum()+abs(P[fix].sum()), (R.sum(), P[0::3].sum()); res = {}
    for d, k, s, nm, y in mem:
        if nm is None: continue
        q = k@u[d]; Mo, Sh = max(abs(q[1]), abs(q[3])), abs(q[0])
        if nm.startswith("strap"): c = [("steel pull", STEEL/max(Mo/s[5]/s[4], 1), Mo/s[5]/s[4]/1e6)]
        elif nm == "keel shaft": st = Mo/(math.pi*.1**3/32*(1-.6**4)); c = [("bending", STEEL/max(st, 1), st/1e6)]
        elif nm.startswith("tie"): c = [("moment, kNm", 99., Mo/1e3), ("push across, kN", 99., Sh/1e3)]
        else:
            t = nm == "stringers"; E = EF if t else EP; fir = Mo/s[0]*EF*(s[3]); ply = Mo/s[0]*EP*(s[2] if not t else 0); tau = 1.5*Sh/s[4]; c = [("timber edge", FIRL/max(fir, 1), fir/1e6), ("plywood", PLT/max(ply, 1), ply/1e6), ("web shear", (Q.FLAP if t else PLV)/max(tau, 1), tau/1e6)]
        for a, f, val in c:
            if (nm, a) not in res or f < res[(nm, a)][0]: res[(nm, a)] = (float(f), float(val), float(y), float(Mo/1e3), float(Sh/1e3))
    return res, u, float(np.abs(u[0::3]).max()*1e3)


def show(v, t, out):
    r = {}; p(t)
    for l, n in (("water", "20 kPa of water under the bottom"), ("keel", "keel tip stuck")):
        a, _, sag = grid(v, l); r[l] = a; p("  %s: moves %.1f mm" % (n, sag)); g = {}
        for (m, k), q in a.items(): g.setdefault(m, []).append((q[0], k, *q[1:]))
        for m, L in g.items():
            f = min(L); p("    %-34s x%-5.1f %s %.1f MPa at %.2f m from the middle (%.1f kNm, %.1f kN)%s" % (m, *f[:3], *f[3:], "  <-- under 2" if f[0] < 2 else ""))
    out[t] = {l: {"%s | %s" % k: q for k, q in a.items()} for l, a in r.items()}; return r


# Case walls: 25 mm solid plywood round the pivot up to 6.80 m (30% of the wall, loop 19), foam core with thin skins behind it
def added(v):
    """Weight of what is added to the sizes before loop 45's case skins, kg; plywood 650 with glue and glass, timber 500."""
    dep = lambda x, y: .32-float(C31.zskin(x, y)); L = 9.00-v["from"]; k = {}
    k["case walls, dry skin back to 6 mm"] = (v["wall"]-.010)/.002*7.6; k["12 mm layer on the inner case walls, behind %.2f m" % v["from"]] = 2*L*.57*v["ends"]*650; k["45 x 70 mm timber along the foot of the inner walls"] = 2*1.6*v["foot"][0]*v["foot"][1]*500; k["webs from the cases to the frames at 5.39 and 9.41 m"] = 2*(.49*.64+.41*.49)*v["stub"]*650
    for x in (5.39, 9.41): k["frame at %.2f m, extra plywood near the cases" % x] = 2*.70*dep(x, 1.2)*v["add"].get(x, 0)*650
    k["frame at 9.41 m, extra plywood in the middle and larger edge"] = 1.8*dep(9.41, .45)*v["mid"].get(9.41, 0)*650+3.2*(v["fedge"][9.41][0]*v["fedge"][9.41][1]-.045*.07)*500; return k


def lowest(v):
    q = {}
    for l in ("water", "keel"):
        for (m, _), k in grid(v, l)[0].items(): q[m] = min(q.get(m, 99), k[0])
    return q


NEW = dict(L45, ends=.012, foot=(.045, .07), stub=.024, add={5.39: .012, 9.41: .024}, mid={9.41: .024}, fedge={9.41: (.045, .07)}); NEW["from"] = 8.285      # lightest of 432 combinations in which every part reaches 2


def hand():
    w = Q.P_BOT*Q.KL(8.)*(2*1.11)/2; p("  by hand: bottom between the two cases 2.22 m wide, half to each inner wall %.1f kN/m; 2.74 m from the frame at 6.67 m to the one at 9.41 m, half to each end %.0f kN" % (w/1e3, w*2.74/2/1e3))


def weight(out):
    src = inspect.getsource(F.weight); a = '; out["res"] = {}; p("WEIGHT")'; assert src.count(a) == 1; src = src.replace(a, "+EXTRA"+a).replace('"LOOP 45', '"LOOP 46').replace('("LOOP 44", B)', '("LOOP 45", B+d+kg+e[:2]), ("LOOP 44", B)'); k = out["kg"]; x = {"case": 8.6, "45 x": 7.5, "webs": 7.6, "frame at 5": 5.39, "frame at 9": 9.41, "keel heads": 6.35}; ex = [("keel gear" if n.startswith("keel") else "hull", "loop 46: "+n, m, next((v for q, v in x.items() if n.startswith(q)), 8.6), 0, -.15) for n, m in k.items() if m > .05]; ns = dict(vars(F), EXTRA=ex); exec(src, ns); o45 = json.load(open(os.path.join(HERE, "scow45_out.json"))); o = dict(cable=o45["cable"], pkg=o45["pkg"]); f = io.StringIO()
    with contextlib.redirect_stdout(f): ns["weight"](o)
    t = f.getvalue(); p(t[t.index("WEIGHT"):].strip()); out["res"] = o["res"]; out["groups"] = o["groups"]


def report():
    out = {}; r = {n: show(v, n, out) for n, v in (("BEFORE LOOP 45", OLD), ("LOOP 45 SIZES", L45), ("LOOP 46 SIZES", NEW))}; hand(); out["kg"] = added(NEW); hole = 3*math.pi/4*.09**2*4*.008*7800; out["kg"]["keel heads: three 90 mm holes a plate, clear of the pads, not 20% of the plate"] = 13.7-hole; p("  keel heads: the pads sweep the ring beyond 0.25 m from the shaft; only three 90 mm holes fit inside it: %.1f kg saved, not the 13.7 of loop 45" % hole); p("ADDED, kg before growth:"); [p("  %-75s %5.1f" % (a, b)) for a, b in out["kg"].items()]; p("  together %.1f" % sum(out["kg"].values()))
    out["low"] = {n: lowest(v) for n, v in (("before", OLD), ("45", L45), ("46", NEW))}; p("no foam-core skins thinner than 4 + 6 mm; the 20 kPa is assumed (loop 32)"); weight(out); json.dump(out, open(os.path.join(HERE, "scow46_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
