"""Scow loop 33: strength review of every part that had a weight but no calculation, with pressures from published small-vessel rules.
Own design, study only: NOT for construction. Run: python scow33.py (needs scow16.py, scow31.py, scow32.py). SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
import scow16 as R, scow31 as C, scow32 as Q
HERE = os.path.dirname(os.path.abspath(__file__)); G = 9.81; LR = 11.1                                                         # length for the rules, m: mean of hull and waterline [A]
PLY, FIR, FLAP = 28e6, 85e6*.55, 7e6; EP, EG, EF = 5e9, 14e9, 11e9                                                                 # plywood in bending (low end); fir, 55% of clear wood; fir in shear; stiffness of plywood, glass laminate, fir
GL = dict(bottom=(3.29*LR-1.41)*1e3, bottom_aft=(2.63*LR-1.13)*1e3, deck=(.26*LR+8.24)*1e3)                                        # Germanischer Lloyd, yachts up to 24 m, sailing craft [S]
CR = dict(deck=(.2*LR+4.5)*1e3, front=(.30*LR+6)*1e3, side=(.15*LR+3)*1e3, roof=(.10*LR+3)*1e3)                                     # Croatian Register of Shipping, vessels under 24 m [S]
P = dict(bottom=GL["bottom"], bottom_aft=GL["bottom_aft"], deck=max(GL["deck"], CR["deck"]), front=CR["front"], cabin=CR["side"], roof=CR["roof"], topside=20e3, slap=50e3)      # topside 20 kPa and local slap 50 kPa [A]; BV has 50 to 80 kPa on a patch 0.6 m wide
BETA = ([1, 1.2, 1.4, 1.6, 1.8, 2, 9], [.0513, .0639, .0726, .0780, .0812, .0829, .0833])                                          # clamped plate, moment at the long edge / (pressure x short side squared) [S: Timoshenko]


def panel(p, a, b, t, g=0.):
    """Clamped plywood panel a x b under pressure p, with glass g thick on both faces: strength over stress in the wood."""
    a, b = max(a, b), min(a, b); M = np.interp(a/b, *BETA)*p*b*b; Iw = EP*t**3/12; Ig = 2*EG*g*((t+g)/2)**2; return PLY/(M/(t*t/6)*Iw/(Iw+Ig))


def beam(p, s, L, b, h, t, k=8.):
    """Timber beam b x h glued to plywood t, load p over width s, span L; k = 8 free ends, 10 partly held. Bending and shear."""
    be = min(s, 15*t+b); A1, A2 = b*h, be*t*EP/EF; y = (A1*h/2+A2*(h+t/2))/(A1+A2); I = b*h**3/12+A1*(h/2-y)**2+A2*(h+t/2-y)**2+be*t**3/12*EP/EF; M = p*s*L*L/k; V = p*s*L/2*(1-2*h/L); return FIR/(M*y/I), FLAP/(1.5*V/(b*h)), I


ROWS = []
def row(part, load, kpa, was, now, change, kg=0., x=6., z=0., need=2.):
    ROWS.append(dict(part=part, load=load, kpa=kpa, was=was, now=now, change=change, kg=kg, x=x, z=z, need=need)); print("%-44s %-34s %5.0f kPa  was x%.1f  now x%.1f (needs %.1f)  %s  +%.0f kg" % (part, load, kpa/1e3, was, now, need, change, kg))


def shell():
    print("HULL SHELL"); sp = .90
    row("Bottom panels, 18 mm, stringers 0.30 m apart", "severe slam 3 m/s", 162e3, *[panel(162e3, sp, .255, .018, .0012)]*2, "none", need=1.)
    row("Bilge strips, 2 x 9 mm, 0.95 m wide", "rule pressure, bottom", P["bottom"], panel(P["bottom"], .95, .99, .018, .0006), panel(P["bottom"], .99, .45, .018, .0006), "one stringer 45 x 95 mm along the middle, each side", 2*11.*.045*.095*500, 6., .1)
    b = beam(P["bottom"], .475, 1.01, .045, .095, .018, 10); row("   that stringer, longest bay 1.01 m", "rule pressure, bottom", P["bottom"], min(b[:2]), min(b[:2]), "new part")
    row("Topsides beside the saloon, 0.70 x 0.55 m", "rule-like pressure", P["topside"], *[panel(P["topside"], .70, .55, .012, .0004)]*2, "none"); row("   the same", "local slap", P["slap"], *[panel(P["slap"], .70, .55, .012, .0004)]*2, "none", need=1.)
    row("Topsides beside the cockpit, 3.2 x 0.89 m", "rule-like pressure", P["topside"], panel(P["topside"], 3.2, .89, .012, .0004), panel(P["topside"], .70, .45, .012, .0004), "posts every 0.70 m and a rail at mid height", 2*(4*.9*.045*.07+3.6*.045*.045)*500, 10., 1.0); row("   the same", "local slap", P["slap"], panel(P["slap"], 3.2, .89, .012, .0004), panel(P["slap"], .70, .45, .012, .0004), "as above", need=1.)
    row("Topsides beside the bed, 1.1 x 1.0 m", "rule-like pressure", P["topside"], panel(P["topside"], 1.085, 1.0, .012, .0004), panel(P["topside"], .54, .50, .012, .0004), "one post at 2.05 m and a rail", 2*(1.0*.045*.07+1.1*.045*.045)*500, 2.1, 1.0)
    row("Transom, 12 mm, 4.2 x 1.0 m", "following sea, as topsides", P["topside"], panel(P["topside"], 2.1, 1.0, .012, .0006), panel(P["topside"], .55, 1.0, .012, .0006), "stiffeners every 0.55 m", 6*.9*.045*.07*500, 11.9, .8)


def decks():
    p = P["deck"]; print("DECKS")
    row("Foredeck over the bed, 12 mm", "rule pressure, deck", p, panel(p, 4.0, 1.445, .012, .0004), panel(p, 1.445, .30, .012, .0004), "beams fore and aft, 45 x 70 mm every 0.30 m", 12*1.445*.045*.07*500, 2.2, 1.5)
    b = beam(p, .30, 1.445, .045, .07, .012); row("   those beams, span 1.45 m", "rule pressure, deck", p, min(b[:2]), min(b[:2]), "new part")
    c0 = beam(p, .74, 4.10, .090, .160, .012); c = beam(p, .74, 1.72, .070, .110, .012); print("   without posts a laminated beam 90 x 160 mm reaches only x%.1f" % min(c0[:2])); row("Beam under the foot of the windscreen, 4.1 m", "half the foredeck", p, .1, min(c[:2]), "beam 70 x 110 mm on two posts 60 x 60 mm beside the bed", (4.1*.07*.11+2*1.4*.06*.06)*500, 2.95, 1.2)
    row("Bow locker deck, bays 0.98 and 0.53 m", "rule pressure, deck", p, panel(p, 1.6, .96, .012, .0004), panel(p, .96, .40, .012, .0004), "beams every 0.40 m", 5*.95*.045*.045*500, .8, 1.55)
    row("Side decks, 0.66 m wide", "rule pressure, deck", p, panel(p, 1.4, .66, .012, .0004), panel(p, .70, .66, .012, .0004), "a half beam 45 x 70 at every hull post", 2*6*.66*.045*.07*500, 5.5, 1.48)
    row("Side decks beside the cockpit, 0.80 m wide", "rule pressure, deck", p, panel(p, 3.2, .80, .012, .0004), panel(p, .80, .70, .012, .0004), "the same", 2*4*.8*.045*.07*500, 10., 1.43)
    w = max(p, 11e3); row("Cockpit floor, 12 mm, 3.0 m wide", "cockpit full of water, 1.1 m", w, panel(w, 3.0, 1.12, .012, .0004), panel(w, 1.12, .355, .012, .0004), "bearers fore and aft, 45 x 70 mm every 0.40 m", 8*3.6*.045*.07*500, 10.1, .3); b = beam(w, .40, 1.12, .045, .07, .012); row("   those bearers, span 1.12 m", "the same", w, min(b[:2]), min(b[:2]), "new part")
    q = 7e3; row("Saloon floor, 18 mm on bearers 0.40 m apart", "water from below, 0.7 m", q, panel(q, 1.1, .355, .018), panel(q, 1.1, .355, .012), "12 mm instead of 18: saves weight", -17.*.006*500, 6.2, .34); s = R.PLY; pt = 1.5e3; M = pt*.355/8/.30; row("   the same", "one person on a heel, 1.5 kN [A]", 0, *[PLY/(M/(t*t/6)) for t in (.018, .012)], "12 mm")


def strip(h, top, t):
    """Vertical strip of a wall under water that rises linearly from the top; head top + h at the foot; both ends free to turn."""
    z = np.linspace(0, h, 201); w = 1e4*(top+z); Ra = np.trapezoid(w*(h-z), z)/h; M = [Ra*u-np.trapezoid((w*(u-z))[z <= u], z[z <= u]) for u in z]; return max(M)


def walls():
    print("BULKHEADS, water on one side, 10 kPa for each metre")
    M = strip(1.65, 0, .012); st = lambda b, h, s, M: FIR/(M*s/(b*h*h/6*1.35)); row("Bow storage wall, 12 mm, 1.65 m high", "bow flooded to the deck", 16.5e3, PLY/(M/(.012**2/6)), min(panel(12e3, 1.65, .40, .012), st(.045, .095, .445, M)), "upright stiffeners 45 x 95 mm every 0.45 m", 8*1.4*.045*.095*500, 1.5, .8)
    M = strip(1.5, 0, .012); row("Anchor locker wall, 12 mm, 1.5 m high", "locker flooded to the deck", 15e3, PLY/(M/(.012**2/6)), min(panel(11e3, 1.5, .40, .012), st(.045, .07, .445, M)), "the same", 7*1.2*.045*.07*500, .9, .8)
    M = strip(1.10, 0, .018); row("Aft bulkhead, 18 mm, 1.1 m high", "cockpit full of water", 11e3, PLY/(M/(.018**2/6)), st(.045, .045, .50, M), "stiffeners 45 x 45 mm every 0.50 m", 7*1.1*.045*.045*500, 8.3, .9)
    M = strip(.90, .20, .018); row("Walls under the floor, 18 mm, 0.9 m deep", "one side flooded to 0.55 m", 11e3, *[PLY/(M/(.018**2/6))]*2, "none")


def cabin():
    p = print; p("CABIN AND HARDTOP"); sk = lambda tf, c, M: PLY/(M/(tf*(c+tf)))
    M = .125*P["front"]*.95**2; row("Cabin walls, 6 + 18 + 6 mm, 0.95 m high", "rule pressure, front wall", P["front"], *[sk(.006, .018, M)]*2, "none"); f = P["front"]*.95/2/.024; p("   foam shear %.2f MPa of %.2f, x%.1f" % (f/1e6, R.FOAM["tau"]/1e6, R.FOAM["tau"]/f))
    M = P["front"]*.70*.95**2/8; row("Uprights between windscreen panes, 40 x 40 x 4 mm", "rule pressure, front wall", P["front"], *[240e6/(M/((.04**4-.032**4)/6/.04))]*2, "none, size [A]"); row("Roof plate with arches (loops 16 to 19)", "boat upside down, 7.4 kPa", Q.P_OVER, 1.7*7.0/7.4*1.2, 1.7*7.0/7.4*1.2, "none", need=1.)
    out = {}
    for n, tf, c_, block in (("as drawn: skins 5 mm", .005, .038, .12), ("lighter one of loop 26: skins 3 mm", .003, .042, .12), ("skins 3 mm, solid cross band and pads", .003, .042, .30)):
        b = .06; e, tm, tx = R.sandwich(tf, c_), R.timber(.048, "y"), R.timber(.048, "x"); pad = R.beamed(.35, .045, .038, .006)
        band = lambda x: abs(x-10.45) < (.06 if block < .2 else .10)
        def prop(x, y): return tx if abs(y) > 1.44 else tm if x < (8.37 if block < .2 else 8.43) or x > 11.09 or band(x) else e
        X = R.lines(8.31, 8.37, 8.43, 10.35, 10.39, 10.45, 10.51, 10.55, 11.05, 11.09, 11.15); Y = R.lines(*[s*v for v in (0, .85, 1.10, 1.2, 1.42, 1.44, 1.5) for s in (1, -1)]); q = R.Plate(X, Y, prop, lambda x, y: (x < 8.41 and .849 < abs(y) < 1.101) or (abs(x-10.45) < 1e-6 and abs(abs(y)-1.42) < 1e-6))
        r = {}
        for l, a in (("mainsheet 15 kN up", dict(spots=[(10.45, s*1.2, 7.5e3, block) for s in (1, -1)])), ("two people on top, 2 kN", dict(spots=[(9.4, 0, -2e3, .30)])), ("wind 60 kn lifting, 1.0 kPa", dict(press=1.0e3))):
            q.solve(**a); s_ = min([R.PLY["s"]/max(q.worst("skin")[0], 1), R.TIMBER["s"]*.55/max(q.worst("timber")[0], 1), R.FOAM["tau"]/max(q.shear.max(), 1)]); r[l] = s_; p("   HARDTOP %-40s %-28s x%.1f  %s" % (n, l, s_, R.line(q)))
        out[n] = r
    k = list(out); w = lambda n: min(out[n].values()); row("Hardtop panel, lighter version", "mainsheet, people, wind", 1e3, w(k[1]), w(k[2]), "solid timber band 0.20 m wide under the mainsheet, 0.12 m at the cabin", (.08*2.9+.06*2.9)*.042*(530-80), 9.6, 2.5); return out


def frames(out):
    print("BOTTOM FRAMES with the rule pressure (%.0f kPa forward, %.0f aft of 0.4 of the length) over the whole frame" % (P["bottom"]/1e3, P["bottom_aft"]/1e3)); W = sorted(set(Q.FRAMES) | {1.505, 4.146, 6.034, 6.78, 8.285, 10.2, 11.95}); f = {}
    for x in Q.FRAMES:
        i = W.index(x); pr = P["bottom"] if x < 11.95-.4*11.95 else P["bottom_aft"]; s = (W[i+1]-W[i-1])/2*pr/Q.P_BOT; ti, to = Q.TOPZ[x]; e = C.section(x)[2][1]; top = lambda y: ti if y < .85 else to; d = lambda m, i: max(.11, min(top(m[0])-m[1], .60)) if i < 14 else min(.45, max(.20-.09*max(0., (m[1]-to)/max(.05, e-to)), 1.44*(to-m[1]))); g = lambda **k: Q.fem(x, s, d, Q.FL, k.pop('w', Q.WEBS[x]), True, Q.STRH(x), **k); a = g(); WB = x < 4 or x > 11; b = g(prop=(.75 if x > 4 else .80) if WB else None, w={2.40: .048}.get(x, Q.WEBS[x]), bilge=.098)
        f[x] = (min(a["fl"], a["sh"]), min(b["fl"], b["sh"])); print("  %.2f m: x%.1f; with a notch for the bilge stringer%s x%.2f" % (x, f[x][0], " and a lengthwise web 0.75 to 0.80 m off the middle" if WB else "", f[x][1]))
    for x in (2.40, 3.25, 11.10): row("Bottom frame at %.2f m, helped by the hull strips" % x, "rule pressure over the whole frame", P["bottom"] if x < 7 else P["bottom_aft"], f[x][0], f[x][1], "lengthwise webs 18 mm each side, " + ("under the bed" if x < 4 else "under the cockpit")+("; frame 48 mm" if x == 2.4 else ""), {2.40: 6., 3.25: 2*2.64*.42*.018*500*1.2, 11.10: 2*1.75*.38*.018*500*1.2}[x], x, 0.)
    out["frames"] = f; return f


def cutting(out):
    """Cutting plan with the changed plywood parts; beams and stiffeners are solid timber and not in it."""
    Q.WEBS[2.40] = .048; o = {}; Q.frames(o); plan, dxf, chk = C.plan, C.dxf, C.check; keep = {}
    def mod(P):
        r = [(q[0], q[1], .012, q[3], q[4]) if q[1] == "saloon floor" else q for q in P]; bed = [C.box(0, 0, 1.40, .52), C.box(0, 0, 1.40, .40)]; return r+[("frames", "lengthwise web, bow", .018, q, 2) for q in bed]+[("frames", "lengthwise web, stern", .018, C.box(0, 0, 1.75, .40), 2)]
    C.plan = lambda P, t: keep.setdefault("N", plan(keep.setdefault("P", mod(P)), 1)); C.check = lambda P, N: chk(keep["P"], N); C.dxf = lambda N, path: dxf(N, os.path.join(HERE, "scow_39ft_cutting_plan_v8c.dxf"))
    try: Q.cutting(o)
    finally: C.plan, C.dxf, C.check = plan, dxf, chk
    out["sheets"] = o["sheets"]; buy = {k: math.ceil(1.1*v) for k, v in o["sheets"].items()}; lo, hi = {"6": 99., "9": 135., "12": 165., "18": 215.}, {"6": 145.08, "9": 175.80, "12": 228.20, "18": 274.33}; print("   to buy with 10%% spare: %s = %d; $%.0f to %.0f" % (buy, sum(buy.values()), sum(lo[k]*v for k, v in buy.items()), sum(hi[k]*v for k, v in buy.items())))


def report():
    p = print; out = {}; ROWS.clear(); p("PRESSURES, kPa, for a length of %.1f m:" % LR, {k: round(v/1e3, 1) for k, v in P.items()}, "| deck: GL %.1f, Croatian %.1f" % (GL["deck"]/1e3, CR["deck"]/1e3)); shell(); decks(); walls(); out["hardtop"] = cabin(); frames(out); kg = sum(r["kg"] for r in ROWS)
    have = 240-21.8*(.012*500+1.65*.8+.7); p("ADDED %.0f kg; the deck line of the weight list holds %.0f kg for beams that were never drawn, so the list grows by %.0f kg" % (kg, have, kg-have)); bad = [r for r in ROWS if r["was"] < r["need"]*.95 and "new part" not in r["change"]]; p("PARTS BELOW THE TARGET BEFORE: %d of %d" % (len(bad), len([r for r in ROWS if "new part" not in r["change"]])), [r["part"].strip() for r in bad]); p("STILL BELOW:", [(r["part"].strip(), round(r["now"], 1), r["need"]) for r in ROWS if r["now"] < r["need"]*.95])
    import scow30 as B; it, Z, W = B.boat(); o32 = json.load(open(os.path.join(HERE, "scow32_out.json"))); add = Q.KG[0][1]+Q.KG[1][1]+Q.KG[2][1]+max(0, o32["fkg"]-136); x = sum(r["kg"]*r["x"] for r in ROWS)/kg; z = sum(r["kg"]*r["z"] for r in ROWS)/kg
    i2 = [((*k[:5], k[5]+.12) if k[1].startswith(("battery", "fresh water")) else k) for k in it]+[("systems", "loop 30 items", 102., 6.2, 0, .1), ("cabin", "loop 32", add, 6.2, 0, .6), ("deck", "loop 33: beams, posts, stiffeners", kg-have, x, 0, z)]; s = Z.show2("LOOP 33", i2); out["weight"] = s["m"]; cutting(out); out["rows"] = ROWS; out["kg"] = (kg, have); json.dump(out, open(os.path.join(HERE, "scow33_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
