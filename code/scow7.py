"""Scow loop 8: round scow bow wrapped in plywood strips (hull v7), twin swing keels, low outside foils for a level ride. Own design, study only, NOT for construction.
SI units, [A] = assumed. Needs scow6.py and the files it needs.
Idea of the bow: a strip that keeps one slope all the way round a curved edge can be unrolled flat exactly. The side (83 degrees) and the bilge strip (46 degrees) wrap round the bow like that.
The bottom keeps one V angle from bow to transom, so it bends one way only."""
import math, numpy as np, scow6 as S, scow4 as F, scow5 as E, scow2 as D, scow3 as T, hull_lines_v6 as H
from scipy.optimize import fsolve
G, RHO, KN, L, B, DECK = 9.81, 1025., .514444, 11.95, 4.70, 1.35
P0 = dict(beta=12., p=4., zt=.30, bt=.62, bm=.95, q=3., xm=6.6)      # bottom V amidships (deg), roundness of the bow, height of the bottom at the bow, strip width at the bow and amidships, rocker power, widest place
S2, S3 = math.radians(46), math.radians(83)


def outward(c, slope):
    """Direction square to the edge c (n, 3) in plan, tilted so that the strip really has the given slope although the edge rises and falls."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c[:, :2], axis=0), axis=1))]; d = np.gradient(c, s, axis=0, edge_order=2); n = np.hypot(d[:, 0], d[:, 1]); t = d[:, :2]/n[:, None]; a = np.clip(d[:, 2]/n/math.tan(slope), -.95, .95); a[0] = 0; t[0] = (0, 1); return a[:, None]*t+np.sqrt(1-a*a)[:, None]*np.c_[-t[:, 1], t[:, 0]]


class Round(D.Ply):
    def __init__(self, T0=.55, za=-.05, **k):
        self.L, self.B = L, B; self.p = p = dict(P0, **k); xm, be = p["xm"], math.radians(p["beta"]); self.ang = np.array([be, S2, S3]); w = lambda x: np.clip((xm-x)/(xm-self.xt), 0, 1)
        self.xt = .5; zk = lambda x: np.where(x < xm, -T0+(p["zt"]+T0)*w(x)**p["q"], -T0+(za+T0)*np.clip((x-xm)/(L-xm), 0, 1)**2.25); bv = lambda x: be+0*x; bw = lambda x: p["bm"]-(p["bm"]-p["bt"])*w(x)**2.
        dk = lambda x: .5*B*(1-.10*np.clip((x-xm)/(L-xm), 0, 1)**2.4)
        def y1aft(x): z = zk(x); t = math.tan(be); b = p["bm"]; return ((dk(x)-b*math.cos(S2)-(DECK-z-b*math.sin(S2))/math.tan(S3))/(1-t/math.tan(S3)))
        Y = float(y1aft(np.array(xm))); ph = np.linspace(0, math.pi/2, 1500)
        for _ in range(12):
            ww = np.cos(ph)**(2/p["p"]); x = xm-(xm-self.xt)*ww; y = Y*np.sin(ph); s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]; u = np.linspace(0, s[-1], 500); x, y = np.interp(u, s, x), np.interp(u, s, y); x[0], y[0] = self.xt, 0
            c1 = np.c_[x, y, zk(x)+y*np.tan(bv(x))]; m = outward(c1, S2); c2 = c1+bw(x)[:, None]*np.c_[math.cos(S2)*m, np.full(len(x), math.sin(S2))]; m3 = outward(c2, S3); h = (DECK-c2[:, 2])/math.sin(S3); c3 = c2+h[:, None]*np.c_[math.cos(S3)*m3, np.full(len(x), math.sin(S3))]
            if abs(c3[0, 0]) < 1e-6: break
            self.xt -= c3[0, 0]
        X = np.linspace(xm, L, 260)[1:]; ya = y1aft(X); za_ = zk(X); a1 = np.c_[X, ya, za_+ya*math.tan(be)]; a2 = a1+p["bm"]*np.array([0, math.cos(S2), math.sin(S2)]); hh = (DECK-a2[:, 2]); a3 = a2+np.c_[0*X, hh/math.tan(S3), hh]
        self.e = [np.vstack([np.c_[x, 0*x, zk(x)], np.c_[X, 0*X, za_]]), np.vstack([c1, a1]), np.vstack([c2, a2]), np.vstack([c3, a3])]      # keel line, lower corner, upper corner, deck edge; same row = same straight line in the plywood
        self.n = len(x); self.sections(); self.rows()
    def sections(self):
        """Cut the surface at constant x, for the hydrostatics. Where a line has not started yet, its point sits on the bow profile on the centreline."""
        e = self.e; v = np.linspace(0, 1, 15); ln = [(e[j]*(1-t)+e[j+1]*t) for j in range(3) for t in v]; tx = np.array([l[0, 0] for l in ln[15:]]); tz = np.array([l[0, 2] for l in ln[15:]]); o = np.argsort(tx, kind="stable"); xs = np.r_[np.linspace(0, .8, 50), np.linspace(.8, L, 170)[1:]]; self.xs = xs; prof = np.interp(xs, tx[o], tz[o]); s = np.zeros((len(xs), 45, 3))
        for i, l in enumerate(ln):
            on = xs >= l[0, 0]-1e-9; s[:, i, 0] = xs; s[:, i, 1] = np.where(on, np.interp(xs, l[:, 0], l[:, 1]), 0); s[:, i, 2] = np.where(on, np.interp(xs, l[:, 0], l[:, 2]), prof)
        self.s = s; self.lines = s[:, [0, 14, 29, 44]]; self.h = [H.closed(s)]
    def rows(self, nf=(0, .035, .08, .14, .21, .30, .42, .57, .77, 1.), na=(.17, .36, .56, .78, 1.)):
        n = self.n; i = [int(round(f*(n-1))) for f in nf]+[n-1+int(round(f*(len(self.e[0])-n))) for f in na]; self.P = np.stack([e[i] for e in self.e], 1); self.net = H.control(self.P); self.net[0, :, 1] = 0; self.net[:, 0, 1] = 0; self.pick = i
    def panels(self):
        r = []
        for j in range(3):
            a, c = self.e[j], self.e[j+1]; A = .5*(np.linalg.norm(np.cross(a[1:]-a[:-1], c[:-1]-a[:-1]), axis=1).sum()+np.linalg.norm(np.cross(c[1:]-a[1:], c[1:]-c[:-1]), axis=1).sum()); g = (c-a); w = np.linalg.norm(g, axis=1); ok = w > .02; g = g/np.maximum(w, 1e-9)[:, None]; R = []
            for q in (a, c):
                t = np.gradient(q, axis=0); pr = t-(t*g).sum(1)[:, None]*g; l = np.linalg.norm(pr, axis=1); N = np.cross(g, pr/np.maximum(l, 1e-9)[:, None]); k = np.linalg.norm(np.gradient(N, axis=0), axis=1)/np.maximum(l, 1e-9); R.append(k[ok][4:-4].max())
            r.append((2*A, 1/max(R)))
        z, x = self.e[0][:, 2], np.linspace(self.xt, L, 400); z = np.interp(x, self.e[0][:, 0], z); z = np.convolve(z, np.ones(9)/9, "valid"); k = np.gradient(np.gradient(z, x[4:-4]), x[4:-4])*math.cos(self.ang[0]); r[0] = (r[0][0], 1/np.abs(k[4:-4]).max())
        q = self.s[-1]; return r, 0., 2*abs(np.trapezoid(q[:, 1], q[:, 2]))
    def half_at(self, x, z): i = np.abs(self.xs-x).argmin(); return float(np.interp(z, self.s[i, :, 2], self.s[i, :, 1]))


def fit(me, xe, **k):
    def eq(p): v, x = Round(*p, **k).hydro()[:2]; return [v*RHO/me-1, (x-xe)*10/L]
    return Round(*fsolve(eq, [.55, -.05], epsfcn=1e-4), **k)


def slam(b, V=2., pitch=5., x1=5., xc=6.3):
    """scow4.slam_force with the true curved sections."""
    i = b.s[:, 0, 0] <= x1; q = b.s[i]; x = q[:, 0, 0]; tp = math.tan(math.radians(pitch)); lo = (q[:, 0, 2]+tp*x).min(); d = np.arange(-.05, 1.3, .01); Ma = [np.trapezoid(RHO*math.pi/2*np.array([np.interp(h+lo-tp*xx, a[:, 2], a[:, 1], left=0) for xx, a in zip(x, q)])**2*((xc-x)/(xc-1.5))**2, x) for h in d]
    f = V*V*np.gradient(np.array(Ma), d); return np.convolve(f, np.ones(5)/5, "same").max()/1e3


# New foils for a level ride: hinged low on the bilge panel, so they are in the water before the boat heels, and fold back flat under the overhang of the topside.
FOIL = dict(S=1.43, span=2.2, chord=.65, th=15., x=4.6, y=1.90, z=.10, out=.10, kg=260., xg=5.0, zg=.15, slope=2.2, arm=3.1)      # weight of two foils, hinges, struts; slope = lift per radian, cut for the nearby surface and for unsteady flow [A]
OLD = dict(S.FOIL)


class using:
    """Run the scow6 formulas with another set of foils and with this hull."""
    def __init__(self, foil, hull=True): self.f, self.h = foil, hull
    def __enter__(self): self.o = dict(S.FOIL), S.fit; S.FOIL.clear(); S.FOIL.update(self.f); S.fit = fit if self.h else S.fit
    def __exit__(self, *a): S.FOIL.clear(); S.FOIL.update(self.o[0]); S.fit = self.o[1]


def boat(foil=None, **k):
    with using(foil or FOIL): return S.boat(**dict(P0, **k))


def anchor(b, w, foils, Hs=.5, Tp=4., cd=1.5):
    """Rolling at anchor in waves from the side: only drag of hull, keels and foils damps it. The drag grows with the square of the roll speed, so the damping is found by repeating. foils = (area, arm) of each foil. Returns rms roll (degrees) and natural period (s)."""
    GM = S.E.gz(b, w, 3)*1e3/(w["me"]*G*math.sin(math.radians(3))); I = 1.25*w["me"]*(.38*B)**2+sum(RHO*math.pi/4*FOIL["chord"]*a*r*r for a, r in foils); Cr = w["me"]*G*GM; wp = 2*math.pi/Tp; om = np.linspace(.55*wp, 4*wp, 500); Sp = 5/16*Hs**2*wp**4/om**5*np.exp(-1.25*(wp/om)**4); k = om**2/G; sl = k*np.sinc(k*w["bwl"]/2/math.pi); c3 = .5*RHO*cd*(sum(a*r**3 for a, r in foils)+3.3*1.55**3); sd = .1
    for _ in range(200): Bq = 2*.06*math.sqrt(I*Cr)+math.sqrt(8/math.pi)*sd*c3; d = 1j*om*Bq; H_ = (Cr+d)/(Cr-om**2*I+d); rel = np.sqrt(np.trapezoid(Sp*np.abs(sl*(H_-1)*om)**2, om)); sd = .5*sd+.5*rel
    return math.degrees(math.sqrt(np.trapezoid(Sp*np.abs(sl*H_)**2, om))), 2*math.pi*math.sqrt(I/Cr)


def flat(b):
    """Unroll the three panels of one side, triangle by triangle. gap = largest error (m) in the second diagonal of each small piece: zero for a surface that unrolls exactly."""
    out = []
    for j in range(3):
        A, C_ = b.e[j], b.e[j+1]; i0 = int(np.argmax(np.linalg.norm(C_-A, axis=1) > .02)); A, C_ = A[i0:], C_[i0:]; d = lambda p, q: float(np.linalg.norm(p-q)); a, c = np.zeros((len(A), 2)), np.zeros((len(A), 2)); c[0] = (0, d(A[0], C_[0])); g = [0.]
        def third(p, q, rp, rq, side):                          # point at distance rp from p and rq from q, on the right-hand side of p->q
            v = q-p; l = np.hypot(*v); t = (rp*rp-rq*rq+l*l)/(2*l); h = math.sqrt(max(rp*rp-t*t, 0)); return p+v/l*t+side*h*np.array([v[1], -v[0]])/l
        for i in range(len(A)-1):
            a[i+1] = third(a[i], c[i], d(A[i], A[i+1]), d(C_[i], A[i+1]), 1) if d(A[i], A[i+1]) > 1e-9 else a[i]; c[i+1] = third(a[i+1], c[i], d(A[i+1], C_[i+1]), d(C_[i], C_[i+1]), 1); g.append(abs(np.hypot(*(c[i+1]-a[i]))-d(C_[i+1], A[i])))
        out.append(dict(a=a, c=c, gap=max(g), i0=i0, x=A[:, 0]))
    return out


def pieces(f, sheet=(2.44, 1.22), lap=.10):
    """Longest straight-sided pieces that each fit one sheet with 100 mm left for the scarf joint. Returns the ruling numbers of the joints and each piece's size."""
    a, c = f["a"], f["c"]; r = [0]; size = []
    def box(i, k):
        P = np.vstack([a[i:k+1], c[i:k+1]]); best = None
        for t in np.linspace(-math.pi/2, math.pi/2, 181):
            q = P@np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]]); w = np.ptp(q, axis=0)
            if w[0]+lap <= sheet[0] and w[1] <= sheet[1] and (best is None or w[1] < best[1]): best = w
        return best
    while r[-1] < len(a)-1:
        i = r[-1]; k = i+1
        while k < len(a)-1 and box(i, min(k+4, len(a)-1)) is not None: k = min(k+4, len(a)-1)
        if box(i, k) is None: return None, None
        size.append(box(i, k)); r.append(k)
    return r, size


def dxf(b, path):
    """Flat patterns in millimetres for one side: outline, sheet joints (layer SHEETS) and marks at each metre from the bow (layer MARKS). The side and bilge strips run round the bow: mirror them at the line CENTRE."""
    e = ["0", "SECTION", "2", "ENTITIES"]; y0 = 0.
    def line(p, q, lay): e.extend(["0", "LINE", "8", lay, "10", "%.1f" % p[0], "20", "%.1f" % p[1], "11", "%.1f" % q[0], "21", "%.1f" % q[1]])
    def text(p, t, h=90): e.extend(["0", "TEXT", "8", "TEXT", "10", "%.1f" % p[0], "20", "%.1f" % p[1], "40", str(h), "1", t])
    for f, n in zip(flat(b), ("BOTTOM, cut 2, mirror 1", "BILGE STRIP, half, mirror at the bow", "SIDE STRIP, half, mirror at the bow")):
        P = np.vstack([f["a"], f["c"]]); o = P.min(0); a, c = [1e3*(q-o)+[0, y0] for q in (f["a"], f["c"])]
        for q in (a, c): [line(u, v, "CUT") for u, v in zip(q[:-1:3], list(q[3::3])+[q[-1]])]
        line(a[0], c[0], "CENTRE"); line(a[-1], c[-1], "CUT"); r, _ = pieces(f); [line(a[i], c[i], "SHEETS") for i in (r or [])[1:-1]]
        for k in range(1, 12): i = np.abs(f["x"]-k).argmin(); line(a[i], c[i], "MARKS"); text((a[i]+c[i])/2, "%d m" % k, 60)
        text((100, y0-150), n); y0 += 1e3*np.ptp(P[:, 1])+500
    q = b.s[-1]; z = q[:, 2].min(); T_ = [(3000+1e3*v[1], y0+1e3*(v[2]-z)) for v in q]; T_ += [(6000-u, v) for u, v in T_[::-1]]; [line(u, v, "CUT") for u, v in zip(T_, T_[1:]+T_[:1])]; text((300, y0+300), "TRANSOM, cut 1"); open(path, "w").write("\n".join(e+["0", "ENDSEC", "0", "EOF", ""]))
