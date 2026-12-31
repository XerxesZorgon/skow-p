"""Scow loop 12: flush foredeck, windscreen moved forward, long windows in the hull sides, all lines led to the cockpit. Hull v8 unchanged.
Own design, study only, NOT for construction. SI units, [A] = assumed. Needs scow11.py and the files it needs. Run: python scow12.py"""
import math, numpy as np, scow11 as Q, scow10 as T, scow3 as T3, scow5 as E, scow6 as S, scow2 as D
G, RHO, L = 9.81, 1025., 11.95
deck = Q.deck
FRONT = (np.array([2.95, 3.75, 4.35, 8.30]), np.array([1.562, 2.33, 2.40, 2.40]))      # roof, side view: foot of the windscreen, its top, roof
PLY, FLOOR, OLD = .04, -.12, (Q.RX, Q.RZ)                                              # deck and beam depth; owner's cabin floor; roof of loop 11
PANES = ((1.90, 3.35), (3.90, 5.40), (5.80, 6.90), (7.02, 8.10))                       # hull windows, fore and aft, each side; solid side left at the shrouds (5.6 m)
WIN = dict(top=.17, h=.29, clear=.25, t=.012)                                          # below the deck edge; height; free height between the frames; cast acrylic


def headroom(x, roof=None): z = deck(x) if roof is None else np.where((x < roof[0][0]), deck(x), np.interp(x, *roof)); return z-PLY-FLOOR


class Hull12(Q.Hull8):
    def cabin(self, *a, **k):
        X, Z = FRONT; x = np.unique(np.r_[np.linspace(X[0], X[-1], 60), X]); z, d, w = np.maximum(np.interp(x, X, Z), deck(x)+.003), deck(x), self.base(x); t = w-.24*(z-d); return x, np.stack([np.stack([w, d], 1), np.stack([t, z], 1), np.stack([-t, z], 1), np.stack([-w, d], 1)], 1)[:, ::-1][:, ::-1]


def skin(b):
    x, p = b.cabin(); return np.trapezoid([np.linalg.norm(np.diff(q, axis=0), axis=1).sum() for q in p], x)-np.trapezoid(2*b.base(x), x)+.5*(2*b.base(x[0]))*0


def windows(b):
    """Area, weight against the plywood it replaces, stress, heel at which the lower edge meets the water."""
    A = 2*sum(c-a for a, c in PANES)*WIN["h"]; r, l = Q.N9.radii(b, 2); e = b.e[3]; out = []; kg = A*(WIN["t"]*1190-9.0)+2*sum(2*(c-a)+2*.3 for a, c in PANES)*1.3
    for a, c in PANES:
        i = int(np.abs(e[:, 0]-a).argmin()); R_ = float(r[min(i, len(r)-1)]); y = b.half_deck(a); z = deck(a)-WIN["top"]-WIN["h"]; bend = 3.2e9*WIN["t"]/(2*R_); p = 50e3; out.append(dict(x=a, radius=R_, r_over_t=R_/WIN["t"], bend=bend/1e6, press=.75*p*WIN["clear"]**2/WIN["t"]**2/1e6, low=float(z), dry_to=math.degrees(math.atan2(z, y))))
    return A, kg, out


def lines(V=21.):
    """Working loads in kilograms from Harken's published formulas, at apparent wind V (kn)."""
    r = T3.RIG; E_, P = r["E"], r["P"]; X = .25; s = T3.sails(); return dict(jib_sheet=s["jib"]*V*V*.02104, mainsheet=E_**2*P**2*.02104*V*V/(math.hypot(P, E_)*(E_-X)), main=s["main"], jib=s["jib"], E=E_, P=P)


def reefs(d=2.2):
    """Share of the working sail left after each slab reef of depth d (roach share kept)."""
    s = T3.sails(); r = T3.RIG; f = lambda q: ((r["P"]-q)/r["P"]) ; w = lambda q: r["E"]*(1-.35*q/r["P"]); out = [1.]; m = s["main"]
    for _ in range(3): i = len(out)-1; m -= d*w((i+.5)*d); out.append((m+s["jib"])/s["area"])
    return out


if __name__ == "__main__":
    p = print; b8, w, A, b7, w7 = Q.boat(); b = Hull12.__new__(Hull12); b.__dict__ = b8.__dict__
    for x in (2.65, 3.06, 3.2, 3.4, 3.6, 3.88): p("x %.2f  headroom: wedge roof %.2f | flat foredeck, windscreen where it was %.2f | flat, windscreen forward %.2f" % (x, headroom(x, OLD), headroom(x) if x < 3.7 else headroom(x, (np.array([3.7, 4.35, 8.3]), np.array([deck(3.7), 2.4, 2.4]))), headroom(x, FRONT)))
    for x in (1.3, 1.6, 2.0): p("sitting height over the bed at x %.1f: wedge roof %.2f, flat %.2f, flat with bed 0.15 m lower %.2f" % (x, np.interp(x, *OLD)-PLY-.78, deck(x)-PLY-.78, deck(x)-PLY-.63))
    a_, kg, o = windows(b); p("hull windows: %.1f m2 both sides, %.0f kg more than plywood" % (a_, kg)); [p("  ", {k: round(v, 2) for k, v in q.items()}) for q in o]
    ds = (skin(b)-skin(b8))*Q.SKIN; add = ds+kg+45; p("roof skin change %.0f kg, winches and rope gear 45 kg [A], total added %.0f kg" % (ds, add)); me = w["me"]+add; ke = (w["me"]*w["ke"]+add*1.7)/me; m = w["m"]+add; p("full weight %.0f kg, %.0f mm deeper" % (m, add/(w["awp"]*RHO)*1e3))
    gz = {d: b.gz(d, me, ke)*me*G/1e3 for d in (18, 30, 45, 60, 75, 90, 100, 110, 120, 130)}; p("righting moment", {k: round(float(v), 1) for k, v in gz.items()}, "zero %.0f" % T.zero(gz))
    l = lines(); p({k: round(v, 1) for k, v in l.items()}); R_ = reefs(); p("sail left after reefs", [round(q, 2) for q in R_])
    d = np.arange(0, 46, 3); t = [b.gz(q, me, ke)*me*G/1e3 for q in d]; gg = lambda q: float(np.interp(q, d, t)); w2 = dict(w, m=m, me=me, ke=ke)
    def sp(k, tws, twa):
        area = 83.1*k; E.KEELS["now"] = dict(E.KEELS["twin"], draft=-w2["tip"], zc=.5*w2["tip"], wet=S.KEEL["wet"]); E.FOILS["now"] = dict(S=1.43, span=2.2, y=2., z=.1, th=15.); o = D.hull_drag; D._drag = getattr(D, "_drag", o); D.hull_drag = lambda V, m_, b_, lw, lc: D._drag(V, m_, b_, lw, lc, beta=math.degrees(w2["beta"]))
        try: v = E.speed(w2, gg(18), "now", "none", tws, twa, area)
        finally: D.hull_drag = o
        W, a = tws*.514444, math.radians(twa); V = v*.514444; ax, ay = W*math.cos(a)+V, W*math.sin(a); Va, aw = math.hypot(ax, ay), math.atan2(ay, ax); cl = 1.1; cd = .06+cl*cl/(math.pi*1.1*15.6**2/area); M = .5*1.225*Va*Va*area*(cl*math.cos(aw)+cd*math.sin(aw))*(9.0-2.2*(1-k))/1e3; return float(v), T.heel(w2, gg, V, M)[0]
    for tws in (12, 15, 18, 22, 26): p("wind %d kn at 50 deg, main and jib: " % tws, "  ".join("%s %.1f deg %.1f kn" % (n, *sp(k, tws, 50)[::-1]) for n, k in zip(("full", "reef 1", "reef 2", "reef 3"), R_)))
