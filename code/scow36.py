"""Scow loop 36: charging under sail decides the drives; anchor, chain, winch and strong points.
Own design, study only: NOT for construction. Run: python scow36.py (needs scow19.py, scow29.py, scow34.py, scow35.py). SI units; [A] = assumed, [S] = published."""
import contextlib, io, json, math, os
import numpy as np
import scow19 as M, scow34 as L, scow35 as F
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, KN, LB = 9.81, 1025., .514444, 4.448; p = print
D16 = .406; ETA = .55                                                            # 16 inch propeller; share of the pull on the boat that becomes electricity [A]
GEN = {"folding propeller, plan": 500/343., "folding propeller, low": 200/216., "variable pitch, ServoProp 15": 500/216.}        # watts per knot cubed for one drive: 500 W at 7 kn [S, owners]; 200 W at 6 kn [S, Oceanvolt SD]; 500 W at 6 kn [S, Oceanvolt ServoProp]
CDA = 14*.9+4.                                                                    # wind area from ahead, as in loop 34 [A]


def boat():
    """Loop 35 list again, to change."""
    o = {}
    with contextlib.redirect_stdout(io.StringIO()): F.cables(o); F.mount(o); F.solar(o)
    keep = {}
    old = L.boat
    def grab(e): keep["e"] = e; return old(e)
    L.boat = grab
    try:
        with contextlib.redirect_stdout(io.StringIO()): Z, s = F.weights(o)
    finally: L.boat = old
    return keep["e"], s


def charge(out, s):
    it, Z, W = L.boat([]); w = dict(Z.W.Q_["w"], m=s["m"], me=s["me"], ke=s["ke"], xg=s["xg"], xe=s["xe"]); v = np.arange(2, 10, .02); R = np.array([M.motor(w, q)*1e3*.5/(q*KN) for q in v]); A = math.pi/4*D16**2
    lim = lambda k: .5*RHO*A*(k*KN)**3*16/27*.8; p("MOST a 406 mm propeller can take from the water, with 80% generator: " + ", ".join("%d kn %.0f W" % (k, lim(k)) for k in (5, 6, 7, 8)), "| Searine claims up to 1500 W at 7 kn, which is that limit"); r = {}
    for n, c in GEN.items():
        row = []
        for k in (5, 6, 7, 8):
            P = 2*c*k**3; T = P/ETA/(k*KN); R0 = np.interp(k, v, R); i = np.nonzero(R+2*c*v**3/ETA/(v*KN) <= R0)[0]; vn = float(v[i[-1]]); Pn = 2*c*vn**3; row.append((k, P, T, k-vn, Pn))
        r[n] = row; p("  two drives, %-30s " % n+"; ".join("%d kn: %.0f W, drag %.0f N, slows %.2f kn, then %.0f W" % q for q in row))
    c = GEN["folding propeller, plan"]; day = {(h, k): 2*c*k**3*h/1e3 for h, k in ((6, 6), (6, 7), (24, 6), (24, 7))}; p("  kWh from two folding propellers: " + ", ".join("%d h at %d kn %.1f" % (*k, q) for k, q in day.items()), "| sun 6.1 a day, house 4.5")
    out["charge"] = r; out["limit"] = [lim(k) for k in (5, 6, 7, 8)]; out["day"] = {"%dh %dkn" % k: q for k, q in day.items()}


def load(k): return .5*1.225*(k*KN)**2*CDA


def anchor(out):
    ab = lambda k: 1200*LB*(k/30)**2; f = {}
    p("PULL ON THE ANCHOR: straight into the wind, and swinging (x2, side of the boat shown [A]); table for 40 ft boats [S, ABYC as printed by West Marine and Mantus]")
    for k in (20, 25, 30, 35, 42, 50): f[k] = (load(k), 2*load(k), ab(k)); p("  %d kn: %.1f / %.1f kN; table %.1f kN" % (k, *[q/1e3 for q in f[k]]))
    H = {"steel scoop anchor 20 kg, soft mud": (200, 320), "steel scoop anchor 33 kg, soft mud, scaled": (200*(33/20)**.67, 320*(33/20)**.67), "Fortress FX-37, 10 kg, soft mud, flukes at 45": (845, 845), "Fortress FX-37, flukes at 32": (450, 450)}; out["hold"] = {}
    for n, (a, b) in H.items():
        w = [math.sqrt(q*G/(2*load(1))) for q in (a, b)]; out["hold"][n] = (a*G, b*G, *w); p("  %-48s holds %.1f to %.1f kN: up to %.0f to %.0f kn of wind while swinging" % (n, a*G/1e3, b*G/1e3, *w))
    out["pull"] = {str(k): q for k, q in f.items()}
    Fm = max(f[42][1], f[42][2]); p("CHAIN AND ROPE at 42 kn, %.1f kN" % (Fm/1e3)); ch = {"1/4 in G43": (2600*LB, 7750*LB, .75*1.488), "5/16 in G43": (3900*LB, 11600*LB, 1.10*1.488)}
    for n, (wl, br, kg) in ch.items(): p("  %s: working limit %.1f kN (x%.1f), breaks at %.1f (x%.1f), %.2f kg a metre, 30 m = %.0f kg" % (n, wl/1e3, wl/Fm, br/1e3, br/Fm, kg, 30*kg))
    rope = 37e3*.85; p("  nylon rope 14 mm: breaks at 37 kN [A], %.0f with splice, x%.1f" % (rope/1e3, rope/Fm)); out["chain"] = {n: (q[0]/Fm, q[1]/Fm, 30*q[2]) for n, q in ch.items()}; out["rope"] = rope/Fm
    h = 5+1.6; wc = 1.64*.87*G
    for Ln in (33, 46): p("  water 5 m deep, %d m out (%.0f times): at 35 kn swinging the rode pulls the anchor up at %.0f degrees" % (Ln, Ln/h, math.degrees(math.asin(min(1, h/Ln)))-math.degrees(wc*min(30, Ln)/2/(2*load(35)))))
    m = 10300*1.3; E = .5*m*.5**2
    for n, k in (("chain only, tight", 400e3), ("bridle, two 14 mm nylon legs of 8 m", 2*100e3/8), ("40 m of 14 mm nylon rode", 100e3/40)): p("  boat drifting back at 0.5 m/s [A], 25 kn of wind, %-38s jerk %.1f kN" % (n, math.sqrt(load(25)**2+2*E*k/2)/1e3)); out.setdefault("jerk", {})[n] = math.sqrt(load(25)**2+E*k)
    Z_ = .09**3/6; Mb = Fm*.10; q = Fm/4/(.010*.027); p("STRONG POINTS at %.1f kN: oak post 90 x 90 mm, pulled 0.10 m above the deck: %.0f MPa (x%.1f); each bridle cleat alone, four M10 through 9 mm deck and 18 mm pad: %.0f MPa on the plywood (x%.1f of 30 [A])" % (Fm/1e3, Mb/Z_/1e6, 50/(Mb/Z_/1e6), q/1e6, 30e6/q)); out["strong"] = (50e6/(Mb/Z_), 30e6/q)
    up = (33*.87+10*1.64*.87)*G; p("WINCH: lifting anchor and 10 m of chain %.2f kN; pulling the boat up against 25 kn %.1f kN; it can do 3.1 (loop 27)" % (up/1e3, (up+load(25))/1e3)); out["winch"] = (up, up+load(25)); return ch["5/16 in G43"][2]


def weights(out, e, kgm):
    new = {"scoop anchor 33 kg": 33., "FX-37 and 6 m of chain": 10+6*kgm, "chain 30 m": 30*kgm, "two nylon ropes 14 mm, 60 m": 16., "post, cleats, pads, roller, bridle": 16., "winch": 37.}; have = 120.-40.+12.; d = sum(new.values())-have; p("ANCHOR GEAR: ", {k: round(q) for k, q in new.items()}, "= %.0f kg against %.0f in the list" % (d+have, have))
    e2 = e+[("loads", "anchor gear as sized", d, .7, 0, 1.2), ("systems", "two 90 kg steerable saildrives instead of 54 kg pods", 72., 9.78, 0, .1)]; it, Z, W = L.boat(e2); s = Z.show2("LOOP 36", it); out["m"] = s["m"]; out["gear"] = d+have; return s


def report():
    out = {}; e, s = boat(); p("(loop 35 boat: %.0f kg)" % s["m"]); charge(out, s); k = anchor(out); weights(out, e, k); json.dump(out, open(os.path.join(HERE, "scow36_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
