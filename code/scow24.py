"""Scow loop 24: thickness, glue joints and frames of all windows; folding legs of the stern frame.
Own design, study only: NOT for construction. Run: python scow24.py. Needs panes.json (measured from the model) and scow22.py with the files it needs. SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sl
HERE = os.path.dirname(os.path.abspath(__file__)); G = 9.81
ACR = dict(E=3.2e9, nu=.35, s=70e6, hot=40e6, long=10.4e6, rho=1190, a=7.2e-5)         # cast acrylic: strength at 23 and at 70 degrees C, continuous load, expansion [S]
GLASS = dict(E=70e9, nu=.23, s=120e6, rho=2500)                                         # toughened glass [A]
GLUE, GLUE_OK = 2.0e6, .20e6                                                            # Sikaflex 295 UV breaks at 2 MPa [S]; allowed here a tenth of it [A]
PLY, WOODT = 8e-6, 530.                                                                 # expansion of plywood [A]; timber kg/m3
WAVE, BIG = 10e3, 20e3                                                                  # breaking wave on the cabin; boat thrown on its side [A]
HULL, HULLAV = 50e3, 25e3                                                               # wave slap on the topside: on one small area, and averaged along a whole window [A]


def plate(p, t, m, q=None, load=None, h=None, patch=.10):
    """Straight-edged plate of any outline resting on its edges, small sag theory: two Poisson problems. Pressure q or a force on a patch at the middle. Returns worst stress and sag."""
    p = np.array(p); lo, hi = p.min(0), p.max(0); h = h or min(hi-lo)/90; lo, hi = lo-2.5*h+1e-7, hi+3*h; X, Y = np.meshgrid(np.arange(lo[0], hi[0]+h, h), np.arange(lo[1], hi[1]+h, h), indexing="ij"); inn = np.zeros(X.shape, bool); n = len(p)
    for i in range(n):
        (x1, y1), (x2, y2) = p[i], p[(i+1) % n]
        if abs(y2-y1) > 1e-12: inn ^= ((y1 > Y) != (y2 > Y)) & (X < (x2-x1)*(Y-y1)/(y2-y1)+x1)
    idx = -np.ones(X.shape, int); idx[inn] = np.arange(inn.sum()); N = inn.sum(); r, c, v = [], [], []
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)): j = np.roll(idx, (-dx, -dy), (0, 1)); k = inn & (j >= 0); r += list(idx[k]); c += list(j[k]); v += [-1.]*k.sum()
    A = (sp.coo_matrix((v, (r, c)), (N, N))+sp.eye(N)*4).tocsc()/h**2; f = np.zeros(X.shape); D = m["E"]*t**3/12/(1-m["nu"]**2)
    if load: cx, cy = X[inn].mean(), Y[inn].mean(); b = inn & (abs(X-cx) < patch/2) & (abs(Y-cy) < patch/2); f[b] = load/b.sum()/h**2
    else: f[inn] = q
    lu = sl.splu(A); w = np.zeros(X.shape); w[inn] = lu.solve(lu.solve(f[inn])/D); d = lambda a, x: np.roll(a, -1, x)+np.roll(a, 1, x)-2*a
    a, b = d(w, 0)/h**2, d(w, 1)/h**2; e = (np.roll(np.roll(w, -1, 0), -1, 1)-np.roll(np.roll(w, -1, 0), 1, 1)-np.roll(np.roll(w, 1, 0), -1, 1)+np.roll(np.roll(w, 1, 0), 1, 1))/4/h**2; core = inn.copy()
    for x in (0, 1):
        for s in range(-5, 6): core &= np.roll(inn, s, x)               # a stepped edge makes false peaks, so the five cells next to it are left out
    mx, my, mxy = D*(a+m["nu"]*b), D*(b+m["nu"]*a), D*(1-m["nu"])*e; big = abs((mx+my)/2)+np.sqrt(((mx-my)/2)**2+mxy**2); return 6*big[core].max()/t**2, w.max()


def perim(p): p = np.array(p); return float(np.linalg.norm(np.roll(p, -1, 0)-p, axis=1).sum())


def report():
    p_ = print; P = json.load(open(os.path.join(HERE, "panes.json"))); out = []; sq = [[0, 0], [1, 0], [1, 1], [0, 1]]; s, w = plate(sq, .01, dict(E=1e9, nu=.3), 1e3, h=1/80); p_("CHECK against the exact square plate: stress %.3f, sag %.3f (1 = same)" % (s/(.2874*1e3/1e-4), w/(.0444*1e3/(1e9*1e-6)))); s, w = plate([[0, 0], [2, 0], [2, 1], [0, 1]], .01, dict(E=1e9, nu=.3), 1e3); p_("  and a plate twice as long as wide: stress %.3f, sag %.3f" % (s/(.6102*1e3/1e-4), w/(.1110*1e3/(1e9*1e-6)))); c_, s_ = math.cos(.2), math.sin(.2); s, w = plate([[c_*x-s_*y, s_*x+c_*y] for x, y in ([0, 0], [2, 0], [2, 1], [0, 1])], .01, dict(E=1e9, nu=.3), 1e3); p_("  the same plate turned so that its edges are stepped: stress %.3f, sag %.3f" % (s/(.6102*1e3/1e-4), w/(.1110*1e3/(1e9*1e-6))))
    p_("PANES. Strength of acrylic %.0f MPa cold, %.0f at 70 C; x = strength over stress" % (ACR["s"]/1e6, ACR["hot"]/1e6)); kg = 0
    for o in P:
        hull, roof = o["name"].startswith("hull"), o["name"].startswith("roof"); t = .015 if roof or o["name"] in ("side, front", "side, middle") else .012; half = o["name"].startswith("side, rear"); q = HULL if hull else WAVE; ex = None if hull else BIG
        full = plate(o["p"], .012, ACR, BIG)[1] if o["name"].startswith("side") else 0; o["p"] = [[x*.52, y] for x, y in o["p"]] if half else o["p"]; o["area"] *= .52 if half else 1; o["n"] = 4 if half else o["n"]; o["name"] = "side, rear, one sliding leaf" if half else o["name"]
        s, sag = plate(o["p"], t, ACR, q); s2 = plate(o["p"], t, ACR, ex)[0] if ex else s; k = plate(o["p"], t, ACR, load=150*G*(2 if roof else 1))[0]; L = np.ptp(np.array(o["p"]), axis=0).max(); per = perim(o["p"]); mv = (ACR["a"]-PLY)*30*L/2; line = q*o["area"]/per; o.update(t=t, s=s/1e6, sag=sag*1e3, big=ACR["s"]/s2, hot=ACR["hot"]/s, knee=k/1e6, L=L, move=mv*1e3, line=line, per=per, pull=2.67*(sag*(2 if ex else 1))**2/np.ptp(np.array(o["p"]), axis=0).min()/2*1e3, pull12=2.67*full**2/np.ptp(np.array(o["p"]), axis=0).min()/2*1e3); kg += o["area"]*o["n"]*t*ACR["rho"]; out.append(o)
        p_("  %-26s x%d %.2f m2, longest %.2f m, %2.0f mm: %4.1f MPa under %2.0f kPa, sag %4.1f mm | hot x%.1f | %s | person or foot %4.1f MPa (x%.1f) | ends move +-%.1f mm | edges drawn in by bowing at the worst load %.1f mm of a %.0f mm bite%s" % (o["name"], o["n"], o["area"], L, t*1e3, s/1e6, q/1e3, sag*1e3, ACR["hot"]/s, "20 kPa x%.1f" % (ACR["s"]/s2) if ex else "cold x%.1f" % (ACR["s"]/s), k/1e6, ACR["s"]/k, mv*1e3, o["pull"], 2e3*t, " (12 mm pane: %.0f of 24)" % o["pull12"] if full and not half else ""))
    ws = next(o for o in P if o["name"].startswith("windscreen")); sG = [plate(ws["p"], (2*x**3)**(1/3), GLASS, BIG) for x in (.005,)]; s5 = sG[0][0]*((2*.005**3)**(1/3))**2/((2*.005**3)/.005)
    p_("WINDSCREEN PANES in laminated toughened glass, 2 x 5 mm, layers taken as sliding on each other (safe side): %.0f MPa at 20 kPa (x%.1f), sag %.1f mm; %.0f kg each against %.0f in acrylic" % (s5/1e6, GLASS["s"]/s5, sG[0][1]*1e3, ws["area"]*25.8, ws["area"]*.012*1190))
    M = WAVE*.64*.70**2/8; Zs = (.045*.040**3-.039*.034**3)/12/.020; p_("SLIDING WINDOW: aluminium stile 45 x 40 x 3 mm where the leaves meet, %.0f MPa at 10 kPa, %.0f at 20 (yield 215)" % (M/Zs/1e6, 2*M/Zs/1e6))
    big = max(P, key=lambda o: o["L"]); mv = max(o["move"] for o in P); p_("GLUE. Bite twice the pane thickness, 24 to 30 mm, gap round the pane at least 8 mm, bead %d mm thick: greatest end movement %.1f mm = %.0f%% shear at 30 C change, %.0f%% at 50 C for dark panes" % (6, mv, 100*mv/6, 100*mv/6*50/30))
    for n, q in (("pushed OUT from inside, 5 kPa (water in the cabin, upside down) [A]", 5e3),): f = max(q*o["area"]/o["per"] for o in P); p_("  %s: %.1f N per mm of edge, %.2f MPa on a 24 mm bite; allowed %.2f, breaks at %.1f" % (n, f/1e3, f/.024/1e6, GLUE_OK/1e6, GLUE/1e6))
    p_("HULL WINDOWS, timber beam along the lower edge, load from half the window and 0.15 m of side, %.0f kPa on average" % (HULLAV/1e3)); fr = []
    for o in P:
        if o["name"].startswith("hull"):
            for np_ in (0, 1): L = o["L"]/(np_+1); M = HULLAV*(.29/2+.15)*L*L/8; Z = .045*.070**2/6; fr.append((o["name"], np_, M/Z/1e6)); p_("  %-12s %.2f m, %d inside post(s): beam 45 x 70 mm %.0f MPa (x%.1f)" % (o["name"], o["L"], np_, M/Z/1e6, 85/(M/Z/1e6)))
    p_("  curved panes: 12 mm bent cold to 5.6 m radius holds %.1f MPa for ever; allowed %.1f" % (ACR["E"]*.012/2/5.6/1e6, ACR["long"]/1e6))
    A = sum(o["area"]*o["n"] for o in P); cab = [o for o in P if not o["name"].startswith(("hull", "roof"))]; Lc, Lr, Lh = (sum(o["per"]*o["n"] for o in P if f(o["name"])) for f in (lambda n: not n.startswith(("hull", "roof")), lambda n: n.startswith("roof"), lambda n: n.startswith("hull")))
    rim, core, beams = 27.6e-3, .050*.018*(sum(o["per"]*o["n"] for o in cab if "leaf" not in o["name"])+2*4.2), 41.4e-3                       # m3: rims and beams measured in the model, solid timber in the wall round each opening
    fr_ = dict(cabin=(rim+core)*WOODT, roof=Lr*.045*.038*WOODT, hull=25.6e-3*650+beams*WOODT, tracks=2*7.0, hinges=8., seat=sum(o["per"]*o["n"]*2*o["t"]*(o["t"]*ACR["rho"]-9.) for o in P if "leaf" not in o["name"]), glue=(Lc+Lr+Lh)*.024*.006*1300+(Lc+Lr+Lh)*.010*.012*1300, trims=(Lc+Lr+Lh)*.10); p_("AREA %.1f m2, edges %.0f m; panes %.0f kg; frames:" % (A, Lc+Lr+Lh, kg), {k: round(v) for k, v in fr_.items()}, "together %.0f kg" % sum(fr_.values()))
    old = dict(cab=62., posts=14., hull=30.); glass = 2*(ws["area"]*25.8-ws["area"]*.012*1190); shut = 9.; blinds = 14.; thick = sum(o["area"]*o["n"]*.003*ACR["rho"] for o in P if o["name"] in ("side, front", "side, middle")); new = sum(fr_.values())+blinds+shut+glass+thick; p_("WEIGHT against the list: frames, hinges, shades, screens allowed %.0f kg; now %.0f (with blinds and screens %.0f, two spare covers %.0f, glass windscreen +%.0f, thicker side panes +%.0f): change %+.0f kg, %+.0f with growth" % (old["cab"]+old["hull"], new, blinds, shut, glass, thick, new-old["cab"]-old["hull"], 1.08*(new-old["cab"]-old["hull"])))
    sun = sum(o["area"]*o["n"]*(1. if o["name"].startswith("roof") else .35) for o in P); p_("SUN at noon, 900 W/m2 [A]: clear panes %.1f kW, dark panes (45%% let in) %.1f, dark with outside covers on the roof %.1f" % (.9*.85*sun, .9*.45*sun, .9*.45*(sun-sum(o["area"] for o in P if o["name"].startswith("roof")))))
    F = 3.9e3; L = 1.97; p_("STERN FRAME LEGS, folding at the head: leg %.2f m, pin 12 mm in double shear %.0f MPa, bearing on 3 mm wall with 6 mm cheeks %.0f MPa; folded bundle %.2f x 0.40 x 0.12 m, about 9 kg" % (L, F/2/(math.pi*.006**2)/1e6, F/(2*.012*.006)/1e6, L+.09)); json.dump(dict(p=out, fr=fr, dkg=1.08*(new-92)), open(os.path.join(HERE, "scow24_out.json"), "w"), default=float)


if __name__ == "__main__": report()
