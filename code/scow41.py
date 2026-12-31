"""Scow loop 41: transom panel that folds down into a swim platform; windscreen hinges and latches; lightning; pipes and cables through the watertight walls; weight held at 10,600 kg.
Design study, NOT for construction. [A] = assumed, [S] = published. x = strength divided by load."""
import contextlib, io, json, math, os
import numpy as np
import scow40 as F, scow39 as R, scow33 as V
HERE = os.path.dirname(os.path.abspath(__file__)); p = print; G, pi = 9.81, math.pi
LOW, W_, TH, SK = .50, 1.66, .055, .006          # lower edge of the panel above the waterline, its width, thickness, skin


def panel(b, out):
    """How high may the panel stand when shut, and what holds it when down."""
    out["panel"] = {}; b1 = b; p("TRANSOM PANEL, hinged at %.2f m, %.2f m wide. Shut, with the cockpit filled by a wave:" % (LOW, W_)); q0 = F.solve(b1, []); sea = q0["stern"]
    Mk = 20e6*SK*(TH-SK)                          # moment a metre of the two plywood skins takes
    for top in (.77, 1.10, 1.25, 1.40):
        r = {}
        for n in ("undamaged", "hole at the cockpit door"): q = F.solve(b1, F.CASES[n], 0., None, "full", (top, .8) if top < 1.4 else None); r[n] = (q["water"]/1e3, 1.40-q["stern"])
        h = top-.77; Mc = 28e3*h*h/2; Ms = 28e3*1.6**2/8; x = Mk/(1/(1/max(Mc, 1)+1/Ms)) if h else 99.; out["panel"][top] = dict(platform=top-LOW, water=r["undamaged"][0], rim=r["hole at the cockpit door"][1], x=x)
        p("  top at %.2f m: platform %.2f m deep; %.1f t stays aboard until the slots empty it; worst damage leaves the rim %.2f m above the sea; following sea 28 kPa on the shut panel x%.1f" % (top, top-LOW, r["undamaged"][0], r["hole at the cockpit door"][1], x))
    top = 1.25; d = top-LOW; P = 2*100*G*1.5; edge = P*W_/4; s = .30*Mk+V.FIR*(.07*(TH-2*SK)**2/6*(TH-2*SK)/TH); up = 1.40-LOW; ang = math.atan(up/d); T = P/math.sin(ang); hz = P/math.tan(ang)
    p("  chosen: top %.2f, platform %.2f x %.2f m, %.2f m above the sea at the stern. Two people on the outer edge, 3 kN with bounce [A]: outer edge x%.1f; ropes pull %.1f kN together, one alone, 6 mm Dyneema of 30 kN [A], x%.0f; hinge line pushed forward with %.1f kN, three hinges of two M8 bolts: plywood 12 + 18 mm pad x%.0f" % (top, W_, d, LOW-sea, s/edge, T/1e3, 30e3/T, hz/1e3, 25e6*.008*.030*6/hz))
    Fw = .5*1025*G*(top-.77)**2*1.6; p("  water inside pushes the shut panel out with %.1f kN; two latches at the top, M8, x%.0f" % (Fw/1e3, 2*.6*36.6*450/(Fw*.6))); out["platform"] = dict(depth=d, above=LOW-sea, edge=s/edge, rope=30e3/T)
    A = W_*d; kg = A*(2*SK*500*1.1+2*.6+1.0)+(2*(W_+d)+2*d)*.07*(TH-2*SK)*500; out["panel_kg"] = kg; p("  panel %.1f kg, hinges, ropes, latches 3, folding ladder 3 [A]" % kg)


def windscreen(out):
    A, a, h, m = .71*.92, .71, .92, .71*.92*.015*1190+3.0; q = lambda kn, c: .5*1.225*(kn*.5144)**2*c; p("WINDSCREEN PANES that tilt up: %.2f m2, %.1f kg with an aluminium frame 30 x 20 x 2 mm" % (A, m))
    Fi = 5e3*A; Fs = .4e3*2*(a+h); each = (Fi/2+Fs)/2; sh = .6*50.3*2/4*450; p("  boat upside down, 5 kPa outward [A], plus the seal squeezed with 0.4 N a mm [A]: %.1f + %.1f kN; two hinges above, two latches below, %.2f kN each if one side takes half as much again; M8 pin x%.0f, M6 screws in the frame, two each, x%.1f" % (Fi/1e3, Fs/1e3, 1.5*each/1e3, .6*50.3*450*2/(1.5*each), 2*.6*20.1*450/(1.5*each)))
    w = 5e3*h/2+400.; I = (.030*.020**3-.026*.016**3)/12; s = w*(a-.10)**2/8*.010/I; d = 5*w*(a-.10)**4/(384*70e9*I); d0 = 5*400.*(a-.10)**4/(384*70e9*I); I2 = (.040*.030**3-.036*.026**3)/12; s2 = w*(a-.10)**2/8*.015/I2; d2 = 5*400.*(a-.10)**4/(384*70e9*I2)
    p("  frame between latches 0.61 m apart: 30 x 20 mm x%.1f, bows %.2f mm under the seal alone; 40 x 30 mm x%.1f, bows %.2f mm" % (240e6/s, d0*1e3, 240e6/s2, d2*1e3)); out["wind"] = {}
    for kn in (15, 25, 35):
        Fw = q(kn, 1.2)*A; st = (Fw*h/2+m*G*h/2)/(.35); out["wind"][kn] = (Fw, st/2); p("  held open in %d kn: wind %.0f N on the pane, each of two struts %.0f N" % (kn, Fw, st/2))
    p("  wave on the shut pane, 20 kPa: %.1f kN goes into the rebate all round, %.1f kN a metre, not into the hinges; on a 15 mm wide seat %.2f MPa" % (20*A, 20*A/(2*(a+h)), 20e3*A/(2*(a+h)*.015)/1e6)); out["screen"] = dict(kg=m, pin=.6*50.3*450*2/(1.5*each), screw=2*.6*20.1*450/(1.5*each), frame=240e6/s2)


def lightning(out):
    """Conductor from the masthead to the sea."""
    p("LIGHTNING. Stroke energy per ohm 2.5 MJ (ordinary bad case) and 10 MJ (extreme) [A, IEC classes from memory]; the current rises 10 kA in a microsecond [A]"); rho, a, c, dn = 1.72e-8, .0039, 385., 8960.; out["wire"] = {}
    for n, A in (("4 AWG, 21 mm2", 21.2e-6), ("2 AWG, 34 mm2", 33.6e-6)): t = [(math.exp(W*rho*a/(A*A*dn*c))-1)/a for W in (2.5e6, 10e6)]; out["wire"][n] = t; p("  copper %s warms by %.0f and %.0f degrees; %.2f kg a metre" % (n, t[0], t[1], A*dn*1.12))
    Rm = 1/(2e4*pi*.272*.008); p("  the carbon tube itself, about %.1f mOhm a metre [A], would warm by %.1f degrees over its whole wall; the harm is done where the current enters and leaves, so both ends need metal" % (Rm*1e3, 2.5e6*Rm/(pi*.272*.008*1550*900)))
    p("  between saloon roof and sea, 2.9 m: 1 microhenry a metre x 10 kA a microsecond = %.0f kV" % 29.); L = 2.9
    s = .06*L; out["gap"] = {}; D_ = {"battery 1, port": (.38, "wood, air"), "water tank": (.37, "wood, air"), "helm console, inside wheel": (.55, "air"), "keel heads and rams": (1.4, "air"), "shroud fittings": (2.5, "air"), "drives": (4.8, "air")}
    p("  spark distance from the post by the building rule 0.06 x length: %.2f m in air, %.2f m through wood [A]; distances:" % (s, 2*s), ", ".join("%s %.2f m" % (k, v[0]) for k, v in D_.items())); out["gap"] = dict(air=s, wood=2*s, d={k: v[0] for k, v in D_.items()})
    kg = {"copper down the mast, 16.5 m of 4 AWG": 16.5*.213, "post foot to plate, 1.2 m of 2 AWG, sealed at the floor": .5, "ground strip 1.55 m x 60 x 5 mm copper": 1.55*.06*.005*8960, "bonds, 14 m of 6 AWG to chainplates, forestay, tank, keel heads": 14*.133, "tip, lugs, bolts, disconnect at the tabernacle": 1.5}; out["ltkg"] = kg; p("  parts:", {k: round(v, 1) for k, v in kg.items()}, "%.1f kg; strip area %.3f m2 (one square foot is 0.093)" % (sum(kg.values()), 1.55*.06))


def holes(out):
    """Pipes and cables through the watertight walls."""
    Q = lambda A, h: .6*A*math.sqrt(2*G*h)*3600; r = [("power cables 107 mm2, two, in a 60 mm hole, unsealed", pi/4*(.06**2-2*.021**2), .30), ("the same, sealing compound with a 1 mm gap", pi*.06*.001, .30), ("bilge hose 25 mm without a non-return valve", pi/4*.025**2, .30), ("8 mm limber hole left open", pi/4*.008**2, .30), ("wire bundle 20 mm in a 30 mm hole", pi/4*(.03**2-.02**2), .30)]
    p("THROUGH THE WALLS. Leak with 0.30 m of water on one side; the small pump in each space moves 2.3 m3/h"); out["holes"] = []
    for n, A, h in r: out["holes"].append((n, Q(A, h))); p("  %-58s %.1f m3/h" % (n, Q(A, h)))
    out["list"] = [("4.15 m, step", "bilge hose, lights and sensor wires, water to nothing forward", 2), ("6.03 m, middle", "port power cables, starboard cross-over, bilge hose, water pipes, keel oil lines", 5), ("8.29 m, cockpit door", "two pairs of power cables, steering oil lines, watermaker feed, engine cooling, bilge hose", 6), ("10.20 m, cockpit aft", "steering oil lines, bilge hose, stern light", 3)]; n = sum(k for *_, k in out["list"]); p("  %d passages in four walls; glands and compound %.1f kg" % (n, n*.12)); out["hkg"] = n*.12


def weight(b, out):
    it, Z, W = R.lists(); o = {}; s40 = json.load(open(os.path.join(HERE, "scow40_out.json")))
    with contextlib.redirect_stdout(io.StringIO()): ex = R.audit(R.model(), o)+R.cuts(o)
    wl = 2*1.95*.40*.012*550+2.; K = [("hull", "loop 40: walls beside the step to 0.95 m", wl, 4.15, 0, .75), ("hull", "loop 40: higher boards at step and cockpit door", s40["added"][1][1], 5.5, 0, .75), ("hull", "loop 40: transom opening, edge timbers", s40["added"][2][1]-3., 11.9, 0, .95)]
    N = [("hull", "loop 41: transom panel, hinges, ropes, ladder", out["panel_kg"]+6., 12.0, 0, .9), ("systems", "loop 41: lightning", sum(out["ltkg"].values()), 5., 0, 4.), ("systems", "loop 41: glands in the walls", out["hkg"], 7., 0, .3), ("cabin", "loop 41: windscreen frames, struts, beyond the 8 kg of hinges", 2*(3.0+.8)+2.-4., 3.3, 0, 1.95)]
    C = [("hull", "less: paint without yacht-quality filling", -50., 6., 0, .6), ("furniture", "less: no linings on roof and sides", -39., 6., 0, 1.8), ("rig", "less: Dyneema shrouds", -22., 5.5, 0, 9.2), ("systems", "less: plain shower", -16., 4.9, -1.2, .4), ("deck gear", "less: two sheet winches", -16., 10.6, 0, 1.5)]
    out["w"] = {}
    for n, l in [("LOOP 41, nothing taken out", K+N)]+[("  "+c[1], K+N+[c]) for c in C]+[("  shrouds, shower and winches", K+N+C[2:])]:
        f = io.StringIO()
        with contextlib.redirect_stdout(f): s = Z.show2(n, it+ex+l)
        out["w"][n.strip()] = float(s["m"]); p(f.getvalue().strip())
    p("  added:", {k[1]: round(k[2], 1) for k in K+N})


def report():
    out = {}; b = F.boat(); panel(b, out); windscreen(out); lightning(out); holes(out); weight(b, out); json.dump(out, open(os.path.join(HERE, "scow41_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
