"""Scow loop 2: plywood hull of flat panels, longer boat, foils, and a simple speed prediction. Own shape, study only, NOT for construction.
Every panel is bent in one direction only: across the boat it is a straight line at a fixed angle. Needs scow.py and hull_lines_v6.py. [A] = assumed. SI units."""
import math, numpy as np, scow as C, hull_lines_v6 as H, weight_estimate as W
from scipy.interpolate import CubicSpline
from scipy.optimize import fsolve, brentq
G, RHO, KN, DECK = 9.81, 1025., .514444, 1.35
ANG = np.radians([8, 46, 83])                       # bottom, bilge and side panel, degrees from level
S = np.array([0, .04, .09, .16, .25, .36, .48, .60, .72, .83, .92, 1.])
_k = CubicSpline([0, .05, .12, .22, .35, .48, .62, .76, .88, 1.], [.62, .40, .12, -.17, -.37, -.45, -.43, -.33, -.18, .0])


def outline(s): u = np.clip(1-s/.42, 0, 1); return (.40+.60*(1-u**2.1)**(1/1.5))*(1-.09*max(0, (s-.5)/.5)**2)      # deck half-width share; the bow is a flat plate


class Ply(C.Scow):
    def __init__(self, L, B, scale=1., warp=0., bilge=.95):
        self.L, self.B = L, B; P = np.zeros((len(S), 4, 3)); t8, (cb, sb), (cs, ss) = math.tan(ANG[0]), (math.cos(ANG[1]), math.sin(ANG[1])), (math.cos(ANG[2]), math.sin(ANG[2]))
        for i, s in enumerate(S):
            zk = float(_k(s)); zk = (zk*scale if zk < 0 else zk)+warp*(s-.5); y = .5*B*outline(s); b = bilge*(.45+.55*min(1, s/.30)); u, y2 = np.linalg.solve([[ss, t8], [cs, 1.]], [DECK-zk-b*sb, y-b*cb])
            P[i] = [(L*s, 0, zk), (L*s, y2, zk+y2*t8), (L*s, y2+b*cb, zk+y2*t8+b*sb), (L*s, y, DECK)]
        self.net = H.control(P); f = H.spline(self.net, np.linspace(0, len(S)-1, 121)); w = np.linspace(0, 1, 15); self.lines = f
        self.s = np.concatenate([f[:, j, None]*(1-w[None, :, None])+f[:, j+1, None]*w[None, :, None] for j in range(3)], 1); self.h = [H.closed(self.s)]
    def panels(self):
        """Area of each panel, both sides, and its tightest bend radius."""
        r = []
        for j in range(3):
            a = self.s[:, 15*j:15*j+15]; A = 2*np.linalg.norm(np.cross(np.diff(a, axis=0)[:, :-1], np.diff(a, axis=1)[:-1]), axis=-1).sum(); c = self.lines[:, j]; n = np.array([0, -math.sin(ANG[j]), math.cos(ANG[j])]); h = c@n; x = c[:, 0]
            k = np.gradient(np.gradient(h, x), x)/(1+np.gradient(h, x)**2)**1.5; r.append((A, 1/np.abs(k[4:-4]).max()))
        q = self.s[0]; bow = 2*abs(np.trapezoid(q[:, 1], q[:, 2])); q = self.s[-1]; return r, bow, 2*abs(np.trapezoid(q[:, 1], q[:, 2]))


def design(L, B, m, lcb):
    return Ply(L, B, *fsolve(lambda p: [Ply(L, B, *p).hydro()[0]*RHO/m-1, (Ply(L, B, *p).hydro()[1]/L-lcb)*10], [1., 0.], epsfcn=1e-4))


# kg/m2 including stringers or bonding. Okoume 18 mm = 9.1 and 12 mm = 6.0 kg/m2 bare (27 and 18 kg a sheet, supplier figures); rest [A]
SKIN = dict(foam=(9.75, 9.75, 9.75, 7.25), ply=(9.1+1.8+3.5, 9.1+1.8+2.0, 6.0+1.5+2.0, 8.6))       # bottom, bilge, side, decks
LIGHT = {"washer/dryer": 0, "diesel generator": 0, "battery, 20 kWh": .5, "inverter, chargers, wiring": .7, "solar, 2.7 kWp": .5, "refrigerator and freezer": .6, "stove and microwave": .6, "electronics, Starlink, TV, autopilot": .8, "diesel, 60 L": .0,
         "clothing, bedding, galley kit": .7, "food, 14 days": .8, "dinghy and motor": .6, "tools and spares": .7}


def weigh(L, B, ballast, draft, mat="ply", light=False, foils=False, mass=7000., lcb=.5):
    for _ in range(4):
        b = design(L, B, mass, lcb); pn, bow, tr = b.panels(); sk = SKIN[mat]; w, it = C.weights(L, ballast, draft, shell=1., foils=foils); a = {}
        for n, kg, x, z in it:
            f = LIGHT.get(n, 1) if light else 1
            if n == "hull shell": kg = sum(A*q for (A, _), q in zip(pn, sk))+(bow+tr)*sk[2]
            elif n.startswith(("deck,", "saloon roof")): kg *= sk[3]/7.25*B/(C.B_L*L)
            elif n == "interior joinery" and light: f = .65
            elif n == "hardtop" and light: f = .5
            a[n] = (kg*f, x, z)
        lo = [i[0] for i in W.LOADS]; g = lambda n: 1. if n in lo else 1.08; m = sum(k*g(n) for n, (k, _, _) in a.items())+ballast; zb = -draft+.22
        kg = (sum(k*g(n)*z for n, (k, x, z) in a.items())+ballast*zb)/m; xg = (sum(k*g(n)*x for n, (k, x, z) in a.items())+ballast*.47*L)/m; mass, lcb = m, xg/L
    return b, dict(full=m, kg=kg, x=xg, hull=a["hull shell"][0]), a


# ---- speed: planing-hull drag (Savitsky 1964) for the hull, simple sail and foil theory for the rest ----
WAVE = ([0, .15, .20, .25, .30, .35, .40, .45, .50, .60, .8], [0, .0002, .0008, .0022, .0050, .0115, .026, .045, .060, .078, .10])   # wave drag / weight against speed/length number, typical displacement yacht [A]


def savitsky(V, m, b, lwl, lcg, beta=8.):
    q = .5*RHO*V*V; Cv = V/math.sqrt(G*b); CLb = m*G/(q*b*b); CL0 = brentq(lambda c: c-.0065*beta*c**.6-CLb, CLb*.5, CLb*3+1)
    tau = lambda lam: (CL0/(.0120*lam**.5+.0055*lam**2.5/Cv**2))**(1/1.1); lcp = lambda lam: lam*b*(.75-1/(5.21*Cv*Cv/lam**2+2.39)); lm = lwl/b
    lam = min(brentq(lambda l: lcp(l)-lcg, .3, 12) if lcp(12) > lcg else lm, lm); t = math.radians(tau(lam)); cf = .075/(math.log10(V*lam*b/H.NU)-2)**2+4e-4
    return m*G*math.tan(t)+q*lam*b*b*cf/math.cos(math.radians(beta))/math.cos(t), math.degrees(t)


def hull_drag(V, m, b, lwl, lcg, beta=8.):
    """N. m = mass carried by the hull, b = waterline beam, lcg = weight ahead of the transom.
    The lower of two estimates: displacement sailing (friction plus typical wave drag) and planing (Savitsky)."""
    f = .5*RHO*V*V*lwl*b*.85*(.075/(math.log10(V*lwl/H.NU)-2)**2+4e-4)*1.1; d = f+m*G*float(np.interp(V/math.sqrt(G*lwl), *WAVE))
    return min(d, savitsky(V, m, b, lwl, lcg, beta)[0]) if V > .62*math.sqrt(G*b) else d


def speed(bt, tws, twa, k=1.):
    """Highest steady speed in knots. bt: m, b, lwl, lcg, rm (kNm at the allowed heel), draft, area, height, arm, foil area, foil arm."""
    W_, a = tws*KN, math.radians(twa)
    def surplus(V, full=False):
        ax, ay = W_*math.cos(a)+V, W_*math.sin(a); Va, aw = math.hypot(ax, ay), math.atan2(ay, ax); q = .5*1.225*Va*Va*bt["area"]; qw = .5*RHO*V*V; best = -9e9
        for cl in np.linspace(.1, 1.45, 28):
            cd = .06+cl*cl/(math.pi*1.1*bt["height"]**2/bt["area"]); dr = q*(cl*math.sin(aw)-cd*math.cos(aw)); sd = q*(cl*math.cos(aw)+cd*math.sin(aw))
            for cf in ((0,) if not bt.get("foil") else (0, .1, .2, .3, .4)):
                F = qw*bt.get("foil", 0)*cf
                if sd*bt["arm"] > bt["rm"]*1e3+F*bt.get("farm", 0) or F > .5*bt["m"]*G: continue
                Df = qw*bt.get("foil", 0)*((.012 if bt.get("foil") else 0)+cf*cf/(math.pi*2.2))
                if "slender" in bt: R = bt["slender"](V/KN)
                else: R = hull_drag(V, bt["m"]-F/G, bt["b"], bt["lwl"], bt["lcg"])
                R = k*R+qw*7.*.0045+sd**2/(qw*math.pi*(.9*bt["draft"])**2)+Df
                if dr-R > best: best, sol = dr-R, (R, cl, F/G, sd*bt["arm"]/1e3)
        return (best, sol) if full else best
    v = np.arange(2.0, 25, .25); d = np.array([surplus(x*KN) for x in v]); i = np.where((d[:-1] > 0) & (d[1:] <= 0))[0][-1:]
    return (float(v[i[0]]+.25*d[i[0]]/(d[i[0]]-d[i[0]+1])) if len(i) else float("nan"))


def write_fef(b, path):
    """FREE!ship / DELFTship file: four long edges (keel, two chines, deck edge) kept sharp, flat bow plate and transom."""
    n = b.net; m, k = n.shape[:2]; zb = -b.s[..., 2].min(); pts, edges, faces = [], {}, []
    seen_ = {}
    def P(p, t):
        q = (b.L-p[0], max(p[1], 0), p[2]+zb); key = tuple(round(v, 5) for v in q)
        if key not in seen_: seen_[key] = len(pts); pts.append((*q, t))
        return seen_[key]
    def E(a, c, cr=0):
        if a != c: q = (min(a, c), max(a, c)); edges[q] = max(edges.get(q, 0), cr)
    def F(q): q = [a for i, a in enumerate(q) if a not in q[:i]]; faces.append((q, 0)); [E(a, c) for a, c in zip(q, q[1:]+q[:1])]
    I = [[P(n[i, j], 3 if i in (0, m-1) else 1) for j in range(k)] for i in range(m)]
    for i in range(m-1):
        for j in range(k): E(I[i][j], I[i+1][j], 1)
        for j in range(k-1): F([I[i][j], I[i+1][j], I[i+1][j+1], I[i][j+1]])
    for i in (0, m-1):
        c = [I[i][0]]+[P((n[i, j, 0], 0, n[i, j, 2]), 3) for j in range(1, k)]
        for j in range(k-1):
            if len({I[i][j], I[i][j+1], c[j+1], c[j]}) > 2: F([I[i][j], I[i][j+1], c[j+1], c[j]])
            E(I[i][j], I[i][j+1], 1)
    fs = H.orient(faces, pts); seen = {}
    for q, _ in fs:
        for a, c in zip(q, q[1:]+q[:1]): seen[(min(a, c), max(a, c))] = seen.get((min(a, c), max(a, c)), 0)+1
    for e, c in seen.items():
        if c == 1: edges[e] = 1
    with open(path, "w", newline="\r\n") as f:
        f.write("Plywood scow loop 2\nJohn Peach / Claude\nscow2.py\nStudy lines, not for construction\n%.4f %.4f %.4f %.5f 1.00000 0 1 2\n1\n" % (b.L, b.B, zb, RHO/1000))
        f.write("Hull\n1 14737632 1 1 1 1 1 1 0.00000000 0.00000000\n%d\n" % len(pts)+"".join("%.5f %.5f %.5f %d 0\n" % p for p in pts))
        f.write("%d\n" % len(edges)+"".join("%d %d %d 0\n" % (a, c, r) for (a, c), r in edges.items())+"%d\n" % len(fs)+"".join("%d %s %d 0\n" % (len(q), " ".join(map(str, q)), l) for q, l in fs))
