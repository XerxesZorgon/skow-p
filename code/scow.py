"""Scow loop 1: hull lines, weight, stability and drag of a 30-35 ft foil-assisted-type scow cruiser. Own shape, study only, NOT for construction.
Metres, kg, N. x aft from bow, y starboard, z up from the design waterline. [A] = assumed. Needs numpy, scipy, hull_lines_v6.py, weight_estimate.py, hydro.json."""
import math, csv, numpy as np, hull_lines_v6 as H, weight_estimate as W
from scipy.optimize import fsolve, brentq
G, RHO = 9.81, 1025.
S = np.array([0, .012, .035, .075, .14, .23, .35, .48, .62, .76, .88, .95, 1.])
DECK, BILGE, N_SE = 1.35, 0.80, 2.2                  # deck height; height of the curved bottom; squareness of the bottom curve
B_L = .40                                           # beam / length
KEEL = np.interp                                    # keel profile below: height of the hull bottom, for scale 1
KS, KZ = [0, .035, .075, .14, .23, .35, .48, .62, .76, .88, 1.], [.78, .50, .28, .02, -.22, -.40, -.47, -.45, -.34, -.18, .02]
from scipy.interpolate import CubicSpline
_k = CubicSpline(KS, KZ)
def plan(s): u = np.clip(1-s/.46, 0, 1); f = (1-u**2.5)**(1/2.5); return f*(1-.10*max(0, (s-.55)/.45)**2)


class Scow:
    def __init__(self, L, scale=1., warp=0.):
        self.L, self.B, self.scale, self.warp = L, B_L*L, scale, warp; P = np.zeros((len(S), 9, 3)); th = np.radians([0, 22, 45, 68, 90])
        for i, s in enumerate(S):
            zk = float(_k(s)); zk = zk*scale if zk < 0 else zk; zk += warp*(s-.5); y = .5*self.B*plan(s); h = min(BILGE, .72*(DECK-zk)); P[i, :, 0] = L*s
            P[i, :5, 1] = 0.96*y*np.sin(th)**(2/N_SE); P[i, :5, 2] = zk+h*(1-np.cos(th)**(2/N_SE))
            for j, t in ((5, 0.25), (6, 0.5), (7, 0.75), (8, 1.0)): P[i, j, 1:] = y*(1-0.04*(1-t)**1), zk+h+(DECK-zk-h)*t
        P[0, :, 1] = 0; self.net = H.control(np.swapaxes(H.control(np.swapaxes(P, 0, 1)), 0, 1)); self.net[0, :, 1] = 0; self.s = H.surface(self.net); self.h = [H.closed(self.s)]
    def cabin(self, x0=.30, x1=.74, hw=.335, zt=2.35):
        x = np.linspace(x0*self.L, x1*self.L, 30); w = hw*self.B; z0 = DECK
        p = np.array([(-w, z0), (-w*.88, zt), (w*.88, zt), (w, z0)][::-1]); return (x, np.repeat(p[None], 30, 0))
    def hydro(self, h=0., phi=0., cabin=False):
        V = Mx = My = Mz = 0.
        for x, p in self.h+([self.cabin()] if cabin else []):
            A, my, mz = H.clip(p, h, phi); V += np.trapezoid(A, x); Mx += np.trapezoid(A*x, x); My += np.trapezoid(my, x); Mz += np.trapezoid(mz, x)
        return V, Mx/max(V, 1e-9), My/max(V, 1e-9), Mz/max(V, 1e-9)
    def gz(self, deg, m, kg, cabin=True):
        f = math.radians(deg); h = brentq(lambda q: self.hydro(q, f, cabin)[0]-m/RHO, -5, 5, xtol=1e-5); return self.hydro(h, f, cabin)[2]-kg*math.sin(f)
    def wetted(self):
        s = self.s; n = np.linalg.norm(np.cross(s[1:, :-1]-s[:-1, :-1], s[:-1, 1:]-s[:-1, :-1]), axis=-1); z = (s[1:, 1:, 2]+s[:-1, :-1, 2])/2; return 2*(n*(z < 0)).sum(), 2*n.sum()
    def half(self, x, z): return float(np.interp(x, self.s[:, 0, 0], [np.interp(z, q[:, 2], q[:, 1], left=0) for q in self.s]))


def design(L, m, lcb=.535):
    return Scow(L, *fsolve(lambda p: [Scow(L, *p).hydro()[0]*RHO/m-1, (Scow(L, *p).hydro()[1]/L-lcb)*10], [1., 0.], epsfcn=1e-4))


def weights(L, ballast, draft, shell=None, foils=False, diesel_drive=False):
    """(name, kg, x, z). Glass and foam hull at the same kg/m2 as the trimaran; same household systems and stores."""
    B = B_L*L; sh = shell or 1.72*L*B; r = L/10.67; X = lambda f: f*L
    a = [("hull shell", 9.75*sh, X(.52), .35), ("deck, saloon floor, cockpit", 7.25*1.20*L*B*.86, X(.52), 1.05), ("saloon roof and walls", 7.25*(.44*L*.67*B+2*1.0*(.44*L+.6*B)), X(.52), 1.95), ("windows", 60*r, X(.48), 1.8), ("hardtop", 6*.2*L*.8*B, X(.86), 2.55),
         ("bulkheads and floors", 6.25*40*r*r, X(.5), .4), ("keel frame and lifting case", 140*r, X(.47), .0), ("fin, hinge and lifting ram", 260*r, X(.47), -.75*draft+.3), ("two rudders and steering", 95*r, X(.97), .1),
         ("mast, boom, rigging, furlers, sails", 296*r, X(.42), 6.5*r), ("tabernacle, chainplates", 55, X(.40), 1.6), ("interior joinery", 260*r, X(.45), .55), ("fairing, paint, bonding", 150*r, X(.5), .6), ("deck gear, hatches, rails, winches", 175, X(.5), 1.7)]
    if foils: a.append(("two foils and cases", 220*r, X(.42), .8))
    y = [(i[0], (i[1]+i[2])/2, X(.55), min(i[4], .9) if "solar" not in i[0] else 2.6) for i in W.SYSTEMS]; l = [(i[0], ((i[1]+i[2])/2)*(.5 if "water, 200" in i[0] else 1), X({"anchors, chain, windlass": .08, "dinghy and motor": 1.0}.get(i[0], .55)), min(i[4], 1.2)) for i in W.LOADS]
    e = sum(i[1] for i in a+y)*1.08; full = e+ballast+sum(i[1] for i in l); zb = -draft+.22
    z = (sum(i[1]*i[3] for i in a+y)*1.08+sum(i[1]*i[3] for i in l)+ballast*zb)/full
    x = (sum(i[1]*i[2] for i in a+y)*1.08+sum(i[1]*i[2] for i in l)+ballast*X(.47))/full
    return dict(empty=e+ballast, full=full, kg=z, x=x, loads=sum(i[1] for i in l), structure=sum(i[1] for i in a)*1.08, systems=sum(i[1] for i in y)*1.08, ballast=ballast), a+y+l


def drag(b, m, kn, keel=5.0):
    U = kn*.514444; s = b.wetted()[0]; cf = lambda L: .075/(math.log10(U*L/H.NU)-2)**2+4e-4; fr = .5*RHO*U*U*(s*cf(.9*b.L)*1.12+(keel+2.)*cf(.9)*1.15); return fr, H.michell(b.s, U)      # thin-ship wave drag is a poor guide for so wide a hull: upper figure


def foil_moment(kn, S=1.1, CL=.40, arm=None, B=4.27): V = kn*.514444; F = .5*RHO*V*V*S*CL; return F, F*(arm or .52*B)


def write_fef(b, path):
    """FREE!ship / DELFTship file of the bare hull: x forward from the transom, z up from the lowest point."""
    n = b.net; m, k = n.shape[:2]; zb = -b.s[..., 2].min(); pts, edges, faces = [], {}, []
    def P(p, t=0): pts.append((b.L-p[0], max(p[1], 0), p[2]+zb, t)); return len(pts)-1
    def E(a, c, cr=0):
        if a != c: q = (min(a, c), max(a, c)); edges[q] = max(edges.get(q, 0), cr)
    def F(q):
        q = [a for i, a in enumerate(q) if a not in q[:i]]; faces.append((q, 0)); [E(a, c) for a, c in zip(q, q[1:]+q[:1])]
    cn = lambda i, j: 3 if i in (0, m-1) and j in (0, k-1) else int(i in (0, m-1) or j in (0, k-1))
    I = [[P(n[i, j], cn(i, j)) for j in range(k)] for i in range(m)]
    for i in range(m-1):
        for j in range(k-1): F([I[i][j], I[i+1][j], I[i+1][j+1], I[i][j+1]])
        E(I[i][0], I[i+1][0], 1); E(I[i][-1], I[i+1][-1], 1)
    for j in range(k-1): E(I[0][j], I[0][j+1], 1)
    C = [I[-1][0]]+[P((n[-1, j, 0], 0, n[-1, j, 2]), 3) for j in range(1, k)]
    for j in range(k-1): F([I[-1][j], I[-1][j+1], C[j+1], C[j]]); E(I[-1][j], I[-1][j+1], 1)
    fs = H.orient(faces, pts); seen = {}
    for q, _ in fs:
        for a, c in zip(q, q[1:]+q[:1]): seen[(min(a, c), max(a, c))] = seen.get((min(a, c), max(a, c)), 0)+1
    for e, c in seen.items():
        if c == 1: edges[e] = 1
    with open(path, "w", newline="\r\n") as f:
        f.write("Scow cruiser loop 1\nJohn Peach / Claude\nscow.py\nStudy lines, not for construction\n%.4f %.4f %.4f %.5f 1.00000 0 1 2\n1\n" % (b.L, b.B, zb, RHO/1000))
        f.write("Hull\n1 14737632 1 0 1 1 1 1 0.00000000 0.00000000\n%d\n" % len(pts)+"".join("%.5f %.5f %.5f %d 0\n" % p for p in pts))
        f.write("%d\n" % len(edges)+"".join("%d %d %d 0\n" % (a, c, r) for (a, c), r in edges.items())+"%d\n" % len(fs)+"".join("%d %s %d 0\n" % (len(q), " ".join(map(str, q)), l) for q, l in fs))
    return zb
