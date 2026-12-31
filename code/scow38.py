"""Scow loop 38: load paths. Every post, arch and heavy item followed down to the hull.
Design study, NOT for construction. Open class rules (loop 33) and plain beam theory; no ISO 12215 text used. [A] = assumed.
Factors are strength divided by the stated load; target 2.0."""
import json, math, os, io, contextlib
import numpy as np
import scow32 as Q, scow33 as V, scow34 as L, scow37 as M37
HERE = os.path.dirname(os.path.abspath(__file__)); p = print
PLY, FIR, PLYT, PLYV, GLUE, ALU = V.PLY, V.FIR, Q.PLYT, Q.PLYV, Q.PLYR, 240e6
CROSS, EDGE, FACE = 4e6, 20e6, 6e6            # crushing: fir across the grain, plywood on its edge, plywood on its face [A]
A4 = {8: 36.6, 10: 58., 12: 84.3}             # bolt stress areas, mm2; A4-70 yields at 450 MPa
g = 9.81
R = []


def add(item, load, was, now, how, kg, part=""):
    R.append(dict(item=item, load=load, was=was, now=now, how=how, kg=kg)); p("%-34s %-32s was %-22s now x%.1f  %s  +%.1f kg" % (item, load, was if isinstance(was, str) else "x%.2f" % was, now, how, kg))


def spot(F, r, b, t, nu=.3):
    """Clamped-ish plate b wide, load F on a round patch of radius r: greatest bending stress (Roark's form for a centre patch, constant 0.24 taken off)."""
    return 3*F/(2*math.pi*t*t)*((1+nu)*math.log(2*b/(math.pi*r))-.24)


def bend(M, b, h): return FIR/(M/(b*h*h/6))


# ---------------------------------------------------------------- bottom under the mast: beams crossing each other
SK = lambda x, y: np.interp(x, [4.146, 4.55, 4.95, 5.02, 5.39, 6.034], [-.527, -.551, -.568, -.570, -.578, -.584])+.2117*abs(y)      # bottom, from the model
EP, EF, GP = 9e9, 11e9, .6e9


def section(web, d, top, t=.018, top2=True):
    """Plywood web `web` thick and `d` deep, timber `top` (b, h) on the upper edge, strip of bottom plywood below. Returns EI, GA, distances, web area."""
    A = [(web*d, d/2, web*d**3/12, EP)]; be = 15*t+web; A.append((be*t, -t/2, be*t**3/12, EP*.6))
    if top: A.append((top[0]*top[1], d-top[1]/2, top[0]*top[1]**3/12, EF))
    ea = sum(a*e for a, _, _, e in A); y = sum(a*e*c for a, c, _, e in A)/ea; EI = sum(e*(i+a*(c-y)**2) for a, c, i, e in A); return EI, GP*web*d*.83, y, d-y, web*d


def grid(P=118e3, beam=True, out_web=.036, top=.070):
    xs = [4.146, 4.421, 4.95, 5.02, 5.39, 5.85, 6.45]; ys = [-2.05, -1.70, -1.35, -1.05, -.75, -.45, -.15, .15, .45, .75, 1.05, 1.35, 1.70, 2.05]
    n = len(xs)*len(ys); I = lambda i, j: 3*(i*len(ys)+j); K = np.zeros((3*n, 3*n)); mem = []
    def el(a, b, l, s, dr):
        EI, GA = s[0], s[1]; f = 12*EI/(GA*l*l); k = EI/(l**3*(1+f))*np.array([[12, 6*l, -12, 6*l], [6*l, (4+f)*l*l, -6*l, (2-f)*l*l], [-12, -6*l, 12, -6*l], [6*l, (2-f)*l*l, -6*l, (4+f)*l*l]]); d = [a, a+dr, b, b+dr]
        K[np.ix_(d, d)] += k; mem.append((d, k, l, s, dr))
    for i, x in enumerate(xs):
        for j in range(len(ys)-1):
            ym = (ys[j]+ys[j+1])/2; bot = SK(x, ym)+(.0 if abs(ym) < 1.45 else .10*(abs(ym)-1.45)/.5)
            if x == 4.146: s = section(.018, (.325 if abs(ym) < .35 else .55)-bot, (.045, .07))      # the wall beside the steps stands at least 0.2 m above the floor
            elif x == 5.02: s = section(.024 if abs(ym) < .5 else out_web, .300-bot, (top, .07))
            elif x == 5.39: s = section(.024, (.10 if abs(ym) < .9 else .30)-bot, (.045, .07))
            elif x in (5.85, 6.45): s = section(.036, .31-bot, (.045, .07))
            elif x == 4.95 and beam and abs(ym) < .5: s = section(.200, .60, None)
            else: s = section(.001, .02, None)
            el(I(i, j), I(i, j+1), ys[j+1]-ys[j], (*s, "frame %.2f" % x if x != 4.95 else "step beam"), 1)
    for j, y in enumerate(ys):
        for i in range(len(xs)-1):
            if abs(y) > 1.4: s = section(.001, .02, None)
            else:
                b, h = .045, .095; be = 15*.018+b; t = .018; A1, A2 = b*h, be*t*.6*EP/EF; yb = (A1*h/2-A2*t/2)/(A1+A2); Ii = b*h**3/12+A1*(h/2-yb)**2+A2*(yb+t/2)**2; s = (EF*Ii, .07*EF*b*h*.83, yb, h-yb, b*h)
            el(I(i, j), I(i+1, j), xs[i+1]-xs[i], (*s, "stringer"), 2)
    F = np.zeros(3*n); a = xs.index(4.95); m = [ys.index(-.15), ys.index(.15)]
    for j in m: F[I(a, j)] = -P/2
    if beam:                                    # the step beam is glued to the frame at 5.02 along its length
        for j, y in enumerate(ys):
            if abs(y) <= .5: d = [I(a, j), I(a+1, j)]; K[np.ix_(d, d)] += 5e8*np.array([[1, -1], [-1, 1]])
    fix = [I(i, j) for i in range(len(xs)) for j in (0, len(ys)-1)]
    K[np.diag_indices(3*n)] += 1.; free = np.setdiff1d(np.arange(3*n), fix); u = np.zeros(3*n); u[free] = np.linalg.solve(K[np.ix_(free, free)], F[free]); res = {}
    for d, k, l, s, dr in mem:
        q = k@u[d]; Mo = max(abs(q[1]), abs(q[3])); Sh = abs(q[0]); e = "stringer" in s[5]; E = EF if e else EP; sig = Mo/s[0]*E*max(s[2], s[3]); tau = 1.5*Sh/s[4]; f = min((FIR if e else PLYT)/max(sig, 1), (V.FLAP if e else PLYV)/max(tau, 1)); c = res.setdefault(s[5], [99, 0, 0, 0]); 
        if f < c[0]: res[s[5]] = [f, sig/1e6, tau/1e6, Sh/1e3]
    rs = K[np.ix_(fix, free)]@u[free]; assert abs(rs.sum()-P) < .01*P, rs.sum(); return res, -u.min()*1e3, u


def mast(out):
    P = 118e3; hole = PLY/spot(P, .055, .45, .012); p("MAST POST 118 kN: ended on the saloon floor; underside of the floor to the step beam 125 mm, nothing between; floor alone x%.2f" % hole)
    p("  other thicknesses of the frame outside the step beam: "+", ".join("%.0f mm x%.1f" % (1e3*w, min(v[0] for v in grid(out_web=w)[0].values())) for w in (.024, .030, .036, .042))); old = grid(out_web=.024, top=.045)[0]["frame 5.02"][0]; res, sag, _ = grid(); p("  frame at 5.02 m as it was, 24 mm plywood and a 45 mm edge, x%.1f; now 12 mm added outside the step beam and the edge 70 x 70 mm:" % old); out["frame24"] = old; p("  bottom under the step beam, water pressure left out: sinks %.1f mm" % sag)
    for k, v in res.items(): p("    %-16s x%.1f  (bending %.1f MPa, shear %.1f MPa, %.1f kN)" % (k, *v))
    ft = {}
    for t in (.012, .015, .020): c = (.200-.110)/2; q = P/.200**2; ft[t] = ALU/(q*c*c/2*6/t**2)
    p("  foot plate 200 x 200 mm: ", {k*1e3: round(v, 1) for k, v in ft.items()}, " on plywood standing on edge: x%.1f; on a plywood face x%.1f" % (EDGE/(P/.04), FACE/(P/.04)))
    sb = PLYT/(P/2*.25/(.2*.62**2/6)); low = min(v[0] for v in res.values()); out["grid"] = res; out["sag"] = sag; out["foot"] = {str(k): v for k, v in ft.items()}
    vb = (.2*.62*1.-.0)*500; p("  step beam solid as modelled %.0f kg, on the list with the post 50 (post alone about 11); bending in it x%.1f" % (vb, sb)); add("Mast post", "118 kN, knocked flat", hole, min(low, ft[.015], EDGE/(P/.04)), "step beam through the floor, frame thicker", vb+11-50+.15*.24*.24*500+1.6+9.+3.6*.025*.07*500); return res


def forestay(out):
    F = 38.8e3; w, t, d = .060, .006, .020; up = F*math.cos(math.atan(4.65/15.1)); aft = F*math.sin(math.atan(4.65/15.1)); per = F/2
    net = 240e6/(per/((w-d)*t)); brg = 1.5*240e6/(per/(d*t)); bolts = 12; plyb = 30e6/(per/(6*.012*.024)); shear = PLYV/(1.5*F/2/(.024*.55)); glue = GLUE/(F/2/(2*.045*.60)); skin = PLYV/(up/2/(.012*1.0)); Mm = up*.17; tip = GLUE/Q.polar(Mm/2, up/2, .09, .60, 1)
    p("FORESTAY %.1f kN: %.1f up, %.1f aft. Two plates %d x %d mm, one each side of the bow roller, on two webs of 24 mm plywood from the bow to the anchor wall" % (F/1e3, up/1e3, aft/1e3, w*1e3, t*1e3)); p("  plates between holes x%.1f, at the 20 mm pin x%.1f; six M12 a side, plywood crushes x%.1f; web shear x%.1f; web glued to the bow with corner strips x%.1f, with tipping x%.1f; bow plywood beside it x%.1f" % (net, brg, plyb, shear, glue, tip, skin)); out["forestay"] = (net, brg, plyb, shear, glue, tip, skin)
    kg = 2*.024*(.95*.65)*500+2*.8*w*t*7900+4*.045*.045*.65*500+12*.12+1.5; add("Forestay", "39 kN, knocked flat", "nothing drawn", min(out["forestay"]), "plates and two webs in the bow", kg)
    Fr = 10.5e3*math.sin(math.radians(45)); Tb = Fr*.25/.30; add("Bow roller", "10.5 kN at 45 degrees", PLY/spot(Tb/2, .03, .75, .012), min(450*A4[10]*4/Tb, V.FLAP/(Tb/2/(.045*.30))), "bolts into the same webs", .6)


def cockpit(out):
    F = 15e3*(1.42+1.2)/2.84; h = PLY/spot(F, .05, .66, .012); g1 = GLUE/(F/(.12*.40)); cr = CROSS/(F/(.07*.15)); bl = 450*A4[10]*4/F; wl = PLYT/(F*1.69/4/(.03*1.0**2/6)); sh = PLYV/(1.5*F/(.03*1.0)); p("HARDTOP POST, whole mainsheet on one block: %.1f kN up; deck beside the wall alone x%.2f; block glued to the cockpit side x%.1f, washer plate x%.1f, bolts x%.1f, side wall x%.0f" % (F/1e3, h, g1, cr, bl, min(wl, sh)))
    add("Hardtop posts", "%.1f kN up" % (F/1e3), h, min(g1, cr, bl, wl, sh), "block on the cockpit side wall", 2*(.07*.12*.95*500+1.0))
    W = 2*2850.; Mt = W*.12; pb = Mt/.11; add("Sheet winches", "%.1f kN, rope turned back" % (W/1e3), PLY/spot(pb, .03, .66, .012), min(GLUE/Q.polar(Mt, W, .12, .40, 1), CROSS/(pb/(.05*.10))), "same block", .8)
    Fs = 3.9e3; add("Stern roller frame, feet", "3.9 kN a leg", 30e6/(Fs*.69/(.01*.012)), 30e6/(Fs*.69/(2*.01*(.012+.018))), "pads 18 mm, two pins; stands over the cockpit side", 1.6)
    U = 20e3; a = .045*(.735+.35)+.045*.25; k = PLYT/(U*.35/8/(.35*.04**2/6)); add("Line consoles, clutches, winches", "20 kN of ropes [A]", "nothing drawn", min(GLUE/(U/a), k), "strips on two walls, one knee", 2*(1.085*.045*.045*500+.25*.30*.018*500*.6+.35*.735*.0))
    Fw = 1.0e3; Mw = Fw*1.0; c = Mw/.16; add("Wheel pedestals", "1 kN at the rim [A]", PLY/spot(c, .04, .46, .012), bend(c*.456/4, .045, .07), "two cross pieces under the floor", 4*.456*.045*.07*500)
    Fc = 4.66e3; Mc = Fc*.13; c = Mc/.15; add("Steering cylinder", "4.7 kN, hard over at 14 kn", PLY/spot(c, .04, .46, .012), min(bend(c*.456/4, .07, .07), 450*A4[10]*2/c), "bracket on a cross piece", 1.1+1.2)


def bow(out):
    F = 1.5*3.1e3; Mw = F*.18; c = Mw/.165; add("Anchor winch", "4.7 kN, stalled [A]", "nothing drawn", min(bend(c*.756/4, .07, .07), V.FLAP/(1.5*c/2/(.07*.07))), "two bearers under the deck", 2*.756*.07*.07*500+.8)
    T = 10.5e3; H = T*.13/(1.587-.47); Pn = T+H; w = PLY/spot(H, .10, 1.0, .015); d = EDGE/(Pn/(.09*.030)); p("ANCHOR POST: heel pushes AFT with %.1f kN, away from the wall in front of it; deck edge carries %.1f kN, 12 mm deck alone x%.1f" % (H/1e3, Pn/1e3, EDGE/(Pn/(.09*.012)))); add("Anchor post, heel", "%.1f kN aft" % (H/1e3), "free to swing", min(w, 450*A4[12]*2/H), "two M12 bolts and a pad on the wall", 1.2); add("Anchor post, at the deck", "%.1f kN" % (Pn/1e3), EDGE/(Pn/(.09*.012)), d, "pad 18 mm under the deck", .8)


def heavy(out):
    n = 3.; mb = 174.+10; F = n*g*mb; s = .87; Ms = F/4*s/4; Zs = .045*.095**2/6*1.35; f = FIR/(Ms/Zs); fw = CROSS/(F/2/(.036*.65)); st = 2*15e3/(2*g*mb); up = GLUE/(g*mb*2/(2*.65*.036)); p("BATTERY BANK %.0f kg: %.1f kN at 3 g [A]; stringers x%.1f, bearers x%.0f; upside down with 2 g on two straps of 15 kN [A] x%.1f, bearers' glue x%.0f" % (mb, F/1e3, f, fw, st, up)); add("Battery banks, two", "3 g down, 2 g upside down [A]", "nothing drawn", min(f, fw, st, up), "two bearers and two straps each", 4*1.9+4*.6)
    mt = 108.; F = n*g*mt; add("Water tank", "3 g down, 2 g upside down [A]", "nothing drawn", min(FIR/(F/4*s/4/Zs), 2*15e3/(2*g*mt)), "two bearers and two straps", 2*1.9+1.2)
    add("Washer", "3 g [A]", "nothing drawn", min(9.9, math.pi**2*EP*.32*.018**3/12/.43**2/(n*g*65/2)), "two side boards to the floor", 2*.32*.43*.018*500)
    Mf, Nf = 6.1e3, 10.8e3; a2 = GLUE/Q.polar(Mf, Nf, .35, .345, 1); a3 = GLUE/Q.polar(Mf, Nf, .25, .70, 1); p("ARCH FEET: middle one 48 mm from the floor frame at 6.67 m, aft one 30 mm from the wall at 8.28 m; packers glued and bolted x%.1f and x%.1f" % (a2, a3)); add("Middle and aft arch, feet", "6.1 kNm and 10.8 kN", "gap of 48 and 30 mm", min(a2, a3), "timber packers", 2*(.35*.345*.048+.25*.70*.030)*500)
    Pr = V.P["roof"]*1.3*1.2; add("Toilet wall under the roof beam", "%.1f kN" % (Pr/1e3), PLY/(Pr*.58/8/(.30*.012**2/6)), bend(Pr*.58/8, .045, .095), "timber under the floor", .58*.045*.095*500)


def weights(out):
    e, _ = M37.K.boat(); o = json.load(open(os.path.join(HERE, "scow37_out.json"))); base = [("loads", "anchor gear as sized", 79., .7, 0, 1.2), ("systems", "two ServoProp 15 instead of 54 kg pods", 2*M37.SP["kg"]+16.-108., 9.78, 0, .1), ("hull", "cleats", o["cleat_kg"], 5.5, 0, .9), ("cabin", "arch feet beyond the 12 kg allowed", max(0, o["feet_kg"]-12), 6.8, 0, .45), ("hull", "posts carried down", o["posts_kg"], 2.95, 0, 0.)]
    at = {"Mast post": (4.95, -.1), "Forestay": (.45, 1.25), "Bow roller": (.2, 1.6), "Hardtop posts": (10.6, 1.38), "Sheet winches": (10.6, 1.4), "Stern": (11.75, 1.4), "Line": (8.4, 1.1), "Wheel": (10.9, .3), "Steering": (11.69, .35), "Anchor w": (.77, 1.5), "Anchor p": (1.05, 1.), "Battery": (6., -.3), "Water": (4.57, -.3), "Washer": (4.6, .55), "Middle": (7.4, .3), "Toilet": (4.7, .28)}
    new = [("hull", r["item"], r["kg"], *[(v[0], 0, v[1]) for k, v in at.items() if r["item"].startswith(k)][0]) for r in R]
    for n, ex in (("LOOP 37", base), ("LOOP 38", base+new)):
        it, Z, W = L.boat(e+ex); s = Z.show2(n, it); out[n] = dict(m=s["m"])
    out["added"] = sum(r["kg"] for r in R); p("  parts added %.0f kg" % out["added"])


def report():
    out = {}; R.clear(); mast(out); forestay(out); cockpit(out); bow(out); heavy(out); weights(out); out["rows"] = R; json.dump(out, open(os.path.join(HERE, "scow38_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
