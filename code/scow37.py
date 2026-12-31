"""Scow loop 37: two Oceanvolt ServoProp 15 saildrives; ends of the new beams, gussets at the arch feet, stern end of the bilge strips.
Own design, study only: NOT for construction. Run: python scow37.py (needs scow32.py to scow36.py). SI units; [A] = assumed, [S] = published."""
import contextlib, io, json, math, os
import numpy as np
import scow32 as Q, scow33 as V, scow34 as L, scow36 as K
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, KN = 9.81, 1025., .514444; p = print
SP = dict(n=2, kw=12e3, peak=15e3, kg=65., d=.381, y=1.25, x=9.78)                # ServoProp 15: 12 kW lasting, 15 peak, 65 kg [S]; propeller 15 inch [S]
GLUE = V.P["deck"]*0+1.7e6                                                        # rolling shear of plywood, the weakest layer at a glued plywood gusset [S]
FACE = 7e6*.6                                                                     # glue on side grain of fir, 60% of its shear strength [A]


def turn(out):
    """One drive ahead, one astern; standing thrust from an ideal propeller times 0.6 [A]."""
    A = math.pi/4*SP["d"]**2; T = lambda P: .6*(2*RHO*A*P*P)**(1/3); wind = lambda k: .5*1.225*(k*KN)**2*27*.9; Ta = T(SP["peak"]*.85); Tr = .8*Ta; p("THRUST standing still, one drive at 15 kW: %.0f N [A], astern 80%% of that [A]" % Ta); r = {}
    for n, f in (("both at full", 1.), ("both at 70%", .7)): M = f*(Ta+Tr)*SP["y"]; r[n] = (M, math.sqrt(M/wind(1))); p("  one ahead, one astern, %s: %.1f kNm, holds the bow against %.0f kn of side wind" % (n, M/1e3, r[n][1]))
    M = .7*Ta*SP["y"]; p("  one drive failed, the other at 70%%: turns only one way, %.1f kNm = %.0f kn" % (M/1e3, math.sqrt(M/wind(1)))); I = 10500*(.27*11.95)**2*1.4; a = r["both at 70%"][0]/I; C = .5*RHO*11*.6*1.1*(5.5**4/4)*2/11*1.0
    w = math.sqrt(r["both at 70%"][0]/C); p("  spinning in calm: about %.0f degrees a second once moving, half a turn in about %.0f s [A]" % (math.degrees(w), math.pi/w+w/a/2)); th = 600*(6.35-2.5); r["thruster"] = math.sqrt((r["both at 70%"][0]+th)/wind(1)); p("  with a 0.6 kN bow thruster added later: %.0f kn; 40 kg" % r["thruster"]); r["side"] = "none"; out["turn"] = r; out["T"] = Ta


def speed(out):
    L.PODS = {"two ServoProp, 12 kW lasting": (2, out["T"], SP["d"], 12e3), "one alone, 12 kW": (1, out["T"], SP["d"], 12e3), "two, 15 kW peak": (2, out["T"], SP["d"], 15e3)}; o = {}; b = io.StringIO()
    with contextlib.redirect_stdout(b): L.motoring(o)
    [p(l) for l in b.getvalue().splitlines() if "10362" in l]; out["speed"] = {k: v for k, v in o["motor"].items() if "10362" in k}
    p("  current at 12 kW: %.0f A a drive, %.0f A a battery pack of 100; at 15 kW %.0f and %.0f" % (12e3/48, 12e3/48/4, 15e3/48, 15e3/48/4))


def ends(out):
    """Every beam added in loop 33: force at its end, and what holds it."""
    P = V.P; R = [("foredeck beams, 45 x 70", P["deck"]*.30*1.445/2, .045, .07, 24), ("cockpit bearers, 45 x 70", 11e3*.50*1.12/2, .045, .07, 36), ("half beams of the side decks", P["deck"]*.70*.80/2, .045, .07, 20), ("bow wall stiffeners, foot, bow flooded", 1e4*1.65**2/3*.445, .045, .095, 8), ("anchor wall stiffeners, foot", 1e4*1.5**2/3*.445, .045, .07, 7), ("bilge stringers at a frame", P["bottom"]*.475*1.01/2, .045, .095, 26), ("transom stiffeners", P["topside"]*.55*1.0/2, .045, .07, 12)]; out["ends"] = []
    p("BEAM ENDS: end glued to end grain only (counted as nothing), against a cleat 45 x 45 mm along the wall")
    for n, F, b, h, k in R:
        need = 2*F; notch = F/(b*.045); cl = F/(2*.045*h*1.); tau = F/(h*.09*2); f = min(FACE/tau, 8e6/notch); out["ends"].append((n, F, f, k)); p("  %-42s %.2f kN; two cleats 90 mm long, glue %.2f MPa, timber across the grain %.1f MPa: x%.1f; %d ends" % (n, F/1e3, tau/1e6, notch/1e6, f, k))
    kg = sum(2*.045*.045*.09*k*500 for *_, k in R); out["cleat_kg"] = kg; p("  all cleats %.1f kg" % kg)


def feet(out):
    """Plates on both faces of each arch leg, down to the bottom frame or a block."""
    b = io.StringIO(); o = {}
    with contextlib.redirect_stdout(b): Q.arch(o)
    Mf = max(v["foot"][0] for v in o["arch"].values()); Nf = max(v["foot"][1] for v in o["arch"].values()); p("ARCH FEET: %.1f kNm and %.1f kN at the foot; timber of the leg itself x%.1f" % (Mf/1e3, Nf/1e3, .55*Q.FIR/(6*Mf/.11**2/.10+Nf/.11/.10) if Q.FIR > 6e7 else Q.FIR/(6*Mf/.11**2/.10+Nf/.11/.10))); out["feet"] = {}; out["foot_load"] = (Mf, Nf)
    for n, t, bb, h, lim, rho in (("plywood 18 mm, 150 wide (loop 32)", .018, .15, .45, Q.PLYT, 500), ("plywood 18 mm, 350 wide", .018, .35, .45, Q.PLYT, 500), ("aluminium 8 mm, 150 wide", .008, .15, .40, Q.ALU, 2700), ("aluminium 5 mm, 200 wide", .005, .20, .40, Q.ALU, 2700)):
        s = 6*Mf/(2*t*bb*bb)+Nf/(2*t*bb); g = Q.PLYR/Q.polar(Mf, Nf, bb, h); kg = 12*(2*h+.05)*bb*t*rho; out["feet"][n] = (lim/s, g, kg); p("  %-36s plate %.0f MPa x%.1f, glue x%.1f, twelve weigh %.0f kg" % (n, s/1e6, lim/s, g, kg))
    out["feet_kg"] = out["feet"]["aluminium 5 mm, 200 wide"][2]+6+12*8*.06


def posts(out):
    """The two posts under the windscreen beam: what they stand on."""
    F = V.P["deck"]*.74*1.72*1.1; led = V.PLY/(F*.85/4/(.60*.012**2/6)); p("POSTS under the windscreen beam: %.1f kN each. As drawn they stand on the 12 mm ledge beside the bed: x%.2f" % (F/1e3, led)); Zs = .060*.095**2/6*1.35; Ms = F/2*.55*.30/.85; Zb = .07*.12**2/6; Mb = F*.30/4; Pc = math.pi**2*9e9*.06**4/12/1.65**2
    a, b, c, d = V.FIR/(Ms/Zs), V.FIR/(Mb/Zb), 8e6/(F/(.07*.12)), Pc/F; p("  carried down to a block 70 x 120 mm across two bottom stringers: stringers x%.1f, block x%.1f; oak or steel cap 120 mm long on top: pressure on the beam x%.1f; post as a column x%.1f" % (a, b, c, d)); out["posts"] = (led, a, b, c, d); out["posts_kg"] = 2*(.30*.06*.06+.42*.07*.12)*500+3


def stern(out):
    P = V.P["bottom_aft"]; a, b = .80, .95; was = V.panel(P, a, b, .018, .0006); r = {}; p("BILGE STRIP behind the frame at 11.10 m, 0.80 x 0.95 m, no stringer: x%.1f" % was)
    now = V.panel(P, .80, .45, .018, .0006); st = V.beam(P, .475, .80, .045, .07, .018, 10); p("  stiffener 45 x 70 mm along the middle, from the frame to the transom: panel x%.1f, stiffener x%.1f; the rudder shaft crosses at 11.50 m, 1.70 m off the middle, so it stops at the bearing pad and starts again: spans 0.31 and 0.31 m, x%.1f" % (now, min(st[:2]), min(V.beam(P, .475, .40, .045, .07, .018, 10)[:2]))); across = V.panel(P, .95, .40, .018, .0006); c = V.beam(P, .40, .95, .045, .07, .018, 10); p("  instead one stiffener ACROSS the strip at the shaft's ring frame, 11.50 m: panel x%.1f" % across); out["stern"] = (was, now, min(st[:2]), across, min(c[:2])); out["stern_kg"] = 2*.80*.045*.07*500


def weights(out):
    e, _ = K.boat(); add = [("loads", "anchor gear as sized", 79., .7, 0, 1.2), ("systems", "two ServoProp 15 instead of 54 kg pods", 2*SP["kg"]+16.-108., 9.78, 0, .1), ("hull", "cleats", out["cleat_kg"], 5.5, 0, .9), ("cabin", "arch feet beyond the 12 kg allowed", max(0, out["feet_kg"]-12), 6.8, 0, .45), ("hull", "posts carried down", out["posts_kg"], 2.95, 0, 0.)]
    it, Z, W = L.boat(e+add); s = Z.show2("LOOP 37", it); out["m"] = s["m"]; p("  drives with engine beds 146 kg; ", [(k[1], round(k[2], 1)) for k in add])


def report():
    out = {}; turn(out); speed(out); ends(out); feet(out); posts(out); stern(out); weights(out); json.dump(out, open(os.path.join(HERE, "scow37_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
