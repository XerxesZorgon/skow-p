"""Scow loop 42: swim platform recessed flush in the transom, drainage channels with gratings round the cockpit, watertight seat lids over the drives, cutting plan v8g.
Design study, NOT for construction. [A] = assumed. x = strength divided by load."""
import contextlib, io, json, math, os
import numpy as np
from shapely.geometry import box, Polygon
import scow40 as F, scow41 as P41, scow39 as R, scow33 as V, scow31 as C, scow32 as Q
HERE = os.path.dirname(os.path.abspath(__file__)); p = print; G, pi = 9.81, math.pi
CH = dict(w=.102, d=.065); TR = dict(w=.19, d=.083, L=2.48); DUCT = (.456, .456, .192, .071)      # side channels, trench in front of the steering step, three ducts under the step and their height


def recess(b, out):
    q = F.solve(b, []); sea = q["stern"]; out["above"] = .555-sea; p("RECESSED PANEL: 1.66 x 0.745 m, 55 mm thick, lies flush between the transom and the aft wall of the steering step (15 mm), which becomes the back of the recess. Down: top %.2f m above the sea at the stern, reaches %.2f m behind the transom" % (.555-sea, .746))
    Pw = 28e3; h = .27; s = V.panel(Pw, 1.0, h, .015); p("  back of the recess, 0.27 m high, following sea 28 kPa: x%.1f" % s); L = Pw*.5*.42*.835*1.0; Z = .055*.07**2/6; m = Pw*.17*1.67**2/12; out["back"] = s
    I = 2*(.012*.27)*(.035**2); w = Pw*(.77-.35)/2; M = w*1.67**2/10; sg = M*.041/I; p("  lower stern between the panel and the slots, a box 70 mm deep and 0.27 m high on both sides: x%.1f" % (20e6/sg)); out["box"] = 20e6/sg


def drains(b, out):
    A0, Ad = F.SLOTS, sum(DUCT[:3])*DUCT[3]; p("DRAINS: slots above the floor %.3f m2, three ducts below it %.3f m2 (0.46, 0.46 and 0.19 m wide, 71 mm high)" % (A0, Ad)); lev = np.array([.02, .1, .2, .3, .42, .55, .7, .85]); T = [F.solve(b, [], 0., None, float(d), (1.25, .8)) for d in lev]; Vv = np.array([k["water"]/1025. for k in T]); hd = np.array([k["head"] for k in T]); out["drain"] = {}
    for n, a, d in (("slots only", A0, 0.), ("slots and ducts", A0, Ad), ("ducts only, slots blocked by rubbish", 0., Ad), ("one rope bag over half of everything", A0/2, Ad/2)):
        v, t, H = Vv[-1], 0., [(0., Vv[-1])]
        while v > .3 and t < 3000: h = max(float(np.interp(v, Vv, hd)), 0.); v -= max(.6*(a*math.sqrt(2*G*h)+d*math.sqrt(2*G*(h+.04))), 1e-5)*.25; t += .25; H.append((t, v))
        out["drain"][n] = (t, H[::max(1, len(H)//150)]); p("  %-40s from %.1f t to 0.3 t in %.0f s" % (n, Vv[-1]*1.025, t))
    yc = CH["d"]-.005; q = CH["w"]*math.sqrt(G*(yc*2/3)**3); tq = TR["L"]; p("  one side channel, %.0f x %.0f mm, carries %.1f l/s before it overflows on to the floor; rain of 100 mm an hour on the cockpit is %.2f l/s; a 100-litre splash is gone in about %.0f s" % (CH["w"]*1e3, CH["d"]*1e3, q*1e3, 11*.1/3.6, 100/(2*q*1e3))); out["channel"] = q*1e3
    p("  trench: grating %.2f m2, 60%% open [A], against %.3f m2 of ducts" % (TR["w"]*TR["L"], Ad)); p("WITH THE BOAT HEELED: sea at the lee ends of the outlets, m above their lower edge (minus = clear)"); out["heel"] = {}
    for a in (0, 5, 10, 15, 20):
        k = F.solve(b, [], a); h = math.radians(a); sea = k["stern"]; e = lambda y, z: z*math.cos(h)-y*math.sin(h)
        r = [sea-e(y, z) for y, z in ((.22, .267), (.72, .267), (1.075, .351), (1.24, .35))]; out["heel"][a] = r; p("  %2d deg: middle duct %+.2f, outer duct %+.2f, outer slot %+.2f, floor corner at the helm %+.2f" % (a, *r))


def lids(out):
    A, B = .62, .42; h = .65; Fd = 1025*G*h*A*B; s = V.panel(1025*G*h, A, B, .018); f = lambda g_: .6*2*(A+B)*g_*math.sqrt(2*G*h)*1e3; p("SEAT LIDS over the drives, opening %.2f x %.2f m, cockpit full, %.2f m of water over the seat: %.1f kN pushes the lid on to its seal; 18 mm plywood x%.0f; person on it, 1.5 kN: x%.1f" % (A, B, h, Fd/1e3, s, V.PLY/F_spot(1500.)))
    p("  water past the lid in the 30 s the cockpit takes to drain: no seal, 5 mm gap: %.0f l; worn seal, 0.5 mm: %.0f l" % (f(.005)*30, f(.0005)*30)); p("  the space under the seats must breathe: one 75 mm pipe a side to a cowl under the hardtop, above 1.6 m"); out["lid"] = (f(.005)*30, f(.0005)*30)


def F_spot(L): import scow38 as S; return S.spot(L, .05, .42, .018)


def strength(out):
    M = 7e3*.25*1.12**2/8; s = V.FIR/(M/(.045*.07**2/6)); nt = V.FLAP/(1.5*3100/(.045*.047)); L = 7e3*.55*1.4/2; fr = 20e6/(1.5e3*2/(.018*.045)); g_ = 1.5e3; p("STRUCTURE: new bearer 45 x 70 mm beside each channel x%.1f; bearers notched 23 mm at the door x%.1f; pedestal cross pieces moved below the channel, unchanged x2.4" % (s, nt))
    e = 1.5e3*.19/4; I6 = 6*.006*.025**2/6; p("  25 mm glass grating over the trench, 0.19 m span, heel of 1.5 kN on six bars 6 mm thick [A]: x%.0f of 150 MPa [A]" % (150e6/(e/I6))); out["str"] = (s, nt)


def weight(b, out):
    it, Z, W = R.lists(); o = {}
    with contextlib.redirect_stdout(io.StringIO()): ex = R.audit(R.model(), o)+R.cuts(o)
    s41 = json.load(open(os.path.join(HERE, "scow41_out.json"))); s40 = json.load(open(os.path.join(HERE, "scow40_out.json"))); K = [("hull", "walls beside the step", 2*1.95*.40*.012*550+2., 4.15, 0, .75), ("hull", "boards", s40["added"][1][1], 5.5, 0, .75), ("hull", "transom opening", s40["added"][2][1]-3., 11.9, 0, .95), ("hull", "panel, hinges, ladder", s41["panel_kg"]+6., 12., 0, .9), ("systems", "lightning", sum(s41["ltkg"].values()), 5., 0, 4.), ("systems", "glands", s41["hkg"], 7., 0, .3), ("cabin", "windscreen frames", 5.6, 3.3, 0, 1.95)]
    ga = 2*3.1*.12+TR["w"]*TR["L"]+.10*1.66; N = [("hull", "gratings %.1f m2 at 11 kg [A]" % ga, ga*11, 10.3, 0, .34), ("hull", "channels, trench, ducts, plywood", (2*3.1*(.102+.13)*.009+TR["L"]*(.19*.012+.08*.024)+1.1*.33*.012*3+.018*2.6*.36)*550*1.1, 10.8, 0, .28), ("hull", "bearers beside the channels", 2*3.09*.045*.07*500, 9.9, 0, .30), ("hull", "recess sides and ledge, less transom cut away", (2*.9*.07+1.67*.07)*.018*550-1.67*.27*.012*500-2., 11.9, 0, .7), ("hull", "seat lids, seals, latches, vent pipes", 2*(.68*.48*.018*550+.35+1.2+1.0), 9.8, 0, .85), ("hull", "less: floor cut away under the gratings", -ga*6.6, 10.3, 0, .34)]
    f = io.StringIO()
    with contextlib.redirect_stdout(f): s = Z.show2("LOOP 42", it+ex+K+N)
    p(f.getvalue().strip()); p("  added:", {k[1]: round(k[2], 1) for k in N}, "sum %.1f" % sum(k[2] for k in N)); out["m"] = float(s["m"]); out["added"] = [(k[1], k[2]) for k in N]


def cutting(out):
    """Cutting plan v8g: v8f with the plywood of loops 40 to 42."""
    B = lambda a, b: box(0, 0, a, b); N6, N9, N12, N18 = .006, .009, .012, .018; hs = Q.frame if hasattr(Q, "frame") else C.frame
    X = [("step", "wall beside the step", N12, Polygon([(0, 0), (1.95, 0), (1.95, .40), (0, .40)]), 2), ("step", "drop-in board, step", N18, B(.658, .20), 2), ("step", "drop-in board, cockpit door", N18, B(.758, .20), 2), ("step", "side of the step well", N18, B(.28, .40), 2),
         ("stern", "swim platform skin", N6, B(1.66, .745), 2), ("stern", "recess side", N18, B(.90, .07), 2), ("stern", "recess ledge", N18, B(1.67, .07), 1),
         ("drain", "side channel, bottom", N9, B(1.55, .12), 4), ("drain", "side channel, side", N9, B(1.55, .065), 8), ("drain", "door channel, bottom", N6, B(1.66, .10), 1), ("drain", "trench, bottom", N12, B(1.24, .19), 2), ("drain", "trench, end", N12, B(.19, .083), 2), ("drain", "duct, bottom, wide", N12, B(.456, .33), 2), ("drain", "duct, bottom, narrow", N12, B(.192, .33), 1), ("drain", "frame in front of the trench", N18, Polygon([(0, .33), (0, 0), (1.30, .28), (1.30, .33)]), 2), ("drain", "step front, below the floor", N18, Polygon([(0, .28), (0, 0), (1.20, .24), (1.20, .28)]), 2),
         ("lids", "seat lid over a drive", N18, B(.68, .48), 2), ("lids", "coaming strip, long", N12, B(.62, .05), 4), ("lids", "coaming strip, short", N12, B(.42, .05), 4)]
    src = open(os.path.join(HERE, "scow39.py")).read(); a = "    NEW = [(g, n, t, dbl if q is None else q, k) for g, n, t, q, k in NEW]"; assert src.count(a) == 1
    src = src.replace(a, a+"+EXTRA").replace("cutting_plan_v8f", "cutting_plan_v8g").replace("CUTTING PLAN v8f", "CUTTING PLAN v8g"); ns = {"__name__": "s39g", "__file__": os.path.join(HERE, "scow39.py"), "EXTRA": X}; exec(compile(src, "scow39g", "exec"), ns); o = {}; f = io.StringIO()
    with contextlib.redirect_stdout(f): ns["cutting"](o)
    p("\n".join(l for l in f.getvalue().splitlines() if "LAYOUT" in l or "v8g" in l or "used" in l)); p("  of these new since v8f: %d pieces, %.1f m2" % (sum(x[4] for x in X), sum(x[4]*x[3].area for x in X))); out["sheets"] = o["sheets"]; out["new"] = [(x[1], x[2]*1e3, x[4]) for x in X]


def report(cut=True):
    out = {}; b = F.boat(); recess(b, out); drains(b, out); lids(out); strength(out); weight(b, out)
    if cut: cutting(out)
    json.dump(out, open(os.path.join(HERE, "scow42_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
