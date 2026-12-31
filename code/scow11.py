"""Scow loop 11: hull v8. No foils (tech council), one straight deck line from bow to stern, long low wedge roof, floated at the new weight.
Own design, study only, NOT for construction. SI units, [A] = assumed. Needs scow10.py and the files it needs. Run: python scow11.py"""
import math, numpy as np, scow10 as T, scow7 as R, scow6 as S, scow9 as N9, hull_lines_v6 as H
from scipy.optimize import fsolve
G, RHO, L = 9.81, 1025., 11.95
deck = lambda x: 1.60-.16*np.asarray(x)/L                                              # height of the deck: one flat plane, 1.60 m at the bow, 1.44 m at the stern
RX, RZ = np.array([1.0, 2.5, 3.7, 4.35, 8.30]), np.array([1.605, 1.87, 1.96, 2.40, 2.40])
SIDE, SKIN = .50, 13.                                                                 # width of the side deck; 12 mm plywood with beams, glass and paint, kg/m2 [A]


class Hull8(R.Round):
    """Hull v7 with its side strip carried straight up to the new deck line: same slope, so still one bend only and no new seam."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k); e2, e3 = self.e[2], self.e[3]; g = (e3-e2)/(e3-e2)[:, 2:3]; self.old = e3.copy(); z = np.full(len(e3), 1.5)
        for _ in range(6): z = deck(e2[:, 0]+g[:, 0]*(z-e2[:, 2]))
        self.e[3] = e2+g*(z-e2[:, 2])[:, None]; self.shift = -float(self.e[3][0, 0]); self.sections(); self.rows()
    def half_deck(self, x): return np.interp(x, self.e[3][:, 0], self.e[3][:, 1])
    def base(self, x): return np.minimum(self.half_deck(x)-SIDE, 1.65)                 # half width of the roof at the deck
    def cabin(self, *a, **k):
        x = np.unique(np.r_[np.linspace(1.0, 8.30, 60), RX]); z, d, w = np.interp(x, RX, RZ), deck(x), self.base(x); t = w-.24*(z-d); return x, np.stack([np.stack([w, d], 1), np.stack([t, z], 1), np.stack([-t, z], 1), np.stack([-w, d], 1)], 1)[:, ::-1][:, ::-1]


def boat():
    b7, w, a = T.base(); foil = a["foils, hinges, struts, guards"]; kf = foil[0]*1.08; W, old = N9.weights(a); d9 = sum(v[0] for v in W.values())-old[0]; me0 = w["me"]-d9; xe = (me0*w["xe"]+d9*w["xk"]-kf*foil[1])/(w["me"]-kf); mz = w["me"]*w["ke"]-kf*foil[2]; me = w["me"]-kf; dk = 0.
    for _ in range(4):
        m = me+dk; x = (me*xe+dk*3.2)/m; b = Hull8(*fsolve(lambda p: [(lambda h: [h[0]*RHO/m-1, (h[1]-x)*10/L])(Hull8(*p).hydro()[:2])][0], [.57, -.05], epsfcn=1e-4)); A = areas(b, b7); dk = (A["new"]-A["old"])*SKIN+25
    wl = S.waterline(b); drop = wl["T"]-S.waterline(b7)["T"]; ke = (mz+dk*1.75-2400*drop)/m; v = dict(w, **wl, m=w["m"]-kf+dk, me=m, ke=ke, xe=x, pz=w["pz"]-drop, tip=w["tip"]-drop, dk=dk, foils=kf); return b, v, A, b7, w


def areas(b, b7):
    """Skin above the old deck line, m2: new topside and roof against the old box and deckhouse. Deck area lost and gained under the roofs is counted too."""
    lo, hi = b.old, b.e[3]; s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(lo, axis=0), axis=1))]; strip = 2*np.trapezoid(np.linalg.norm(hi-lo, axis=1), s); x, p = b.cabin(); per = lambda q: np.linalg.norm(np.diff(q, axis=0), axis=1).sum()
    roof = np.trapezoid([per(q) for q in p], x)-np.trapezoid(2*b.base(x), x); oldh = 2*(8.3-3.875)*1.07+(8.3-4.25)*2.9+1.3*3.1-(8.3-3.5)*3.3; n = T.deck_numbers(b7, None); return dict(strip=strip, roof=roof, new=strip+roof, old=oldh+n["skin"])


if __name__ == "__main__":
    b, w, A, b7, w7 = boat(); p = print; p({k: round(float(v), 3) for k, v in w.items() if not isinstance(v, str)}); p("skin m2", {k: round(float(v), 1) for k, v in A.items()})
    p("length %.3f, overhang forward of the old bow %.3f, beam %.3f, deck edge radius and panels" % (L+b.shift, b.shift, 2*b.e[3][:, 1].max()), [(round(float(q), 2), round(float(r), 2)) for q, r in b.panels()[0]]); g = np.linalg.norm(b.e[3]-b.e[2], axis=1); p("side strip width max %.3f, bilge %.3f" % (g.max(), np.linalg.norm(b.e[2]-b.e[1], axis=1).max()))
    f = [R.flat(b)[j]["gap"] for j in range(3)]; p("flattening error mm", [round(1e3*float(np.max(q)), 3) for q in f])
    V, x, _, _ = b.hydro(); p("FREE!ship should show: volume %.3f m3, draft %.3f, LCB %.3f from transom, waterplane %.2f, KM %.3f" % (V, w["T"], L-x, w["awp"], w["T"]+(b.gz(2, w["me"], 0)/math.sin(math.radians(2)))))
    gz = {d: b.gz(d, w["me"], w["ke"])*w["me"]*G/1e3 for d in (10, 18, 30, 45, 60, 75, 90, 100, 110, 120, 130, 140, 150)}; p("righting moment", {k: round(float(v), 1) for k, v in gz.items()}, "zero at %.0f" % T.zero(gz))
    d = np.arange(0, 46, 3); t = [b.gz(q, w["me"], w["ke"])*w["me"]*G/1e3 for q in d]; gg = lambda q: float(np.interp(q, d, t))
    for c in ((15, 50), (15, 95), (18, 50), (18, 95)): v, M = T.drive(w, gg(18), *c); p("heel, full sail", c, "%.1f at %.1f kn" % (T.heel(w, gg, v, M)[0], v/T.KN))
    for x in (1.5, 2.65, 3.4, 3.88): z = float(np.interp(x, RX, RZ)); p("x %.2f: headroom under the roof over the owner's cabin floor %.2f m; roof half width %.2f, hull half width at the deck %.2f" % (x, z-.04+.12, float(b.base(x)-.24*(z-deck(x))), float(b.half_deck(x))))
    R.D.write_fef(b, "scow_39ft_ply_v8.fef"); t_ = open("scow_39ft_ply_v8.fef", newline="").read(); t_ = t_.replace("Plywood scow loop 2", "Plywood scow hull v8", 1).replace("scow2.py", "scow11.py", 1).replace("11.9500 4.7000", "%.4f %.4f" % (L+b.shift, 2*b.e[3][:, 1].max()), 1); open("scow_39ft_ply_v8.fef", "w", newline="").write(t_); N9.grain_dxf(b, "scow_39ft_panels_v8.dxf")
    import json; r = b.pick; n = len(b.e[0]); i = sorted(set(np.r_[np.linspace(0, b.n-1, 45).astype(int), np.linspace(b.n, n-1, 28).astype(int)])); json.dump([[[round(1e3*float(v), 1) for v in e[k]] for k in i] for e in b.e], open("lines_v8.json", "w"))
