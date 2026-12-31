"""Scow loop 4: pointed "arrow" bow, sideways-sliding foil, flooded keel slot, motion in waves and Brewer's comfort ratio.
Own design, study only, NOT for construction. SI units. [A] = assumed. Needs scow3.py, scow2.py, scow.py, hull_lines_v6.py, weight_estimate.py, hydro.json."""
import math, numpy as np, scow as C, scow2 as D, scow3 as T, hull_lines_v6 as H
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.optimize import fsolve, brentq
G, RHO, KN = 9.81, 1025., .514444; L, B, DECK = 11.95, 4.70, 1.35
SA = np.array([0, .025, .055, .09, .13, .18, .25, .36, .48, .60, .72, .83, .92, 1.])
_ka = CubicSpline([0, .05, .12, .22, .35, .48, .62, .76, .88, 1.], [.30, .15, -.04, -.22, -.37, -.45, -.43, -.33, -.18, .0])    # deeper forefoot than the flat bow
VEE, VX = .40, 1.6                                  # extra width of the 46 degree panel ahead of the bed, and where: a longer, sharper V
HALF_ANGLE = 45.                                    # half of the point's angle, seen from above
SLOT_B, SLOT = .26, (-.47, 2.62)                    # keel slot: width, ends fore and aft of the pivot
FOIL = dict(S=1.1, span=2.0, chord=.55, x=5.50, z=.02, kg=237.)       # one straight foil slid out to leeward under the floor; weight as in loop 2 [A]


class Arrow(D.Ply):
    """Same three panel angles as v3, so every panel still bends one way only. The two chines run together at the stem."""
    def __init__(self, L, B, scale=1., warp=0.):
        self.L, self.B = L, B; P = np.zeros((len(SA), 4, 3)); a = D.ANG; t8, cb, sb, cs, ss = math.tan(a[0]), math.cos(a[1]), math.sin(a[1]), math.cos(a[2]), math.sin(a[2])
        for i, s in enumerate(SA):
            x = L*s; zk = float(_ka(s)); zk = (zk*scale if zk < 0 else zk)+warp*(s-.5); wide = .5*B*float(D.outline(s)); y0 = (DECK-zk)*cs/ss; k = 4.
            y = -math.log(math.exp(-k*(y0+math.tan(math.radians(HALF_ANGLE))*x))+math.exp(-k*wide))/k+(math.log(1+math.exp(-k*(.5*B*float(D.outline(0.))-y0)))/k if i == 0 else 0); b = .95*(1-math.exp(-x/.60))+VEE*(x/VX)*math.exp(-.5*((x-VX)/.9)**2)
            u, y2 = np.linalg.solve([[ss, t8], [cs, 1.]], [DECK-zk-b*sb, y-b*cb]); y2 = 0. if i == 0 else y2
            P[i] = [(x, 0, zk), (x, y2, zk+y2*t8), (x, y2+b*cb, zk+y2*t8+b*sb), (x, y2+b*cb+(DECK-zk-y2*t8-b*sb)*cs/ss, DECK)]
        self.P = P; self.net = H.control(P); self.net[0, 1:3, 1] = 0; f = H.spline(self.net, np.linspace(0, len(SA)-1, 161)); w = np.linspace(0, 1, 15); self.lines = f
        self.s = np.concatenate([f[:, j, None]*(1-w[None, :, None])+f[:, j+1, None]*w[None, :, None] for j in range(3)], 1); self.h = [H.closed(self.s)]


def boat(arrow=True, foils=True):
    """Hull, weight, keel place and slot solved together. m = weight; me = weight plus the water in the slot."""
    cls = Arrow if arrow else D.Ply; s = T.sails(); xk = 6.32; mass, xg, Vs = 8300., 6.2, .38
    old = D.SKIN["ply"]; nl = [i[0] for i in C.W.LOADS]; g = lambda n: 1. if n in nl else 1.08
    for _ in range(7):
        xs = xk+sum(SLOT)/2; me = mass+RHO*Vs; xe = (mass*xg+RHO*Vs*xs)/me
        def eq(p): v, x = cls(L, B, *p).hydro()[:2]; return [v*RHO/me-1, (x-xe)*10/L]
        b = cls(L, B, *fsolve(eq, [1., 0.], epsfcn=1e-4)); pn, bow, tr = b.panels(); _, it = C.weights(L, T.BALLAST, T.DRAFT, shell=1.); a = {}
        for n, kg, x, z in it:
            if n == "hull shell": kg = sum(q*k for (q, _), k in zip(pn, T.SKIN))+(25 if arrow else bow*18)+tr*T.SKIN[2]          # 25 kg solid wood stem [A]
            elif n.startswith(("deck,", "saloon roof")): kg *= old[3]/7.25*B/(C.B_L*L)
            elif n.startswith("mast"): kg, z = kg*1.22, 7.6
            elif n.startswith(("keel frame", "fin, hinge")): x = xk
            a[n] = (float(kg), float(x), float(z))
        if foils: a["foil, bearings and cross case"] = (FOIL["kg"]/1.08*1.12, FOIL["x"], FOIL["z"])
        m = sum(k*g(n) for n, (k, _, _) in a.items())+T.BALLAST; kg = (sum(k*g(n)*z for n, (k, x, z) in a.items())+T.BALLAST*(-T.DRAFT+.48))/m; xg = (sum(k*g(n)*x for n, (k, x, z) in a.items())+T.BALLAST*(xk+.10))/m; mass = m
        bot = b.lines[:, 0]; X = np.linspace(xk+SLOT[0], xk+SLOT[1], 40); d = -np.interp(X, bot[:, 0], bot[:, 2]); Vs = SLOT_B*np.trapezoid(np.maximum(d, 0), X); zs = -.5*np.mean(np.maximum(d, 0))
        wl = np.array([np.interp(0, q[:, 2], q[:, 1]) if q[0, 2] < 0 else 0 for q in b.s]); xw = b.s[:, 0, 0]; on = wl > .01; lwl = np.ptp(xw[on]); xk = s["ce"][0]+T.LEAD*lwl
    me = m+RHO*Vs; ke = (m*kg+RHO*Vs*zs)/me; loads = sum(k for n, (k, _, _) in a.items() if n in nl)
    return b, dict(m=m, light=m-loads, me=me, kg=kg, ke=ke, x=xg, xe=(m*xg+RHO*Vs*(xk+sum(SLOT)/2))/me, lwl=lwl, bwl=2*wl.max(), xwl=xw[on][0], awp=2*np.trapezoid(wl, xw), slot=Vs, xk=xk, T=-bot[:, 2].min()), a


def righting(b, w, deg): return b.gz(deg, w["me"], w["ke"])*w["me"]*G/1e3


def polar(w, rm, foil, area, height=15.6, arm=9.0):
    lift_arm = B/2*.79+FOIL["span"]/2                                       # hull half-width where the foil comes out (1.86 m) plus half the span
    return dict(m=w["me"], b=w["bwl"], lwl=w["lwl"], lcg=L-w["xe"], rm=rm, draft=T.DRAFT, area=area, height=height, arm=arm, foil=FOIL["S"] if foil else 0, farm=lift_arm)


def speed(bt, tws, twa, k=1.33, wave=None, vmax=25., out=0):
    """Highest steady speed, knots. As scow2.speed, plus the foil's sideways pull at 18 degrees of heel and an optional added drag in waves (N, function of knots)."""
    W_, a = tws*KN, math.radians(twa); phi = math.radians(18)
    def surplus(V):
        ax, ay = W_*math.cos(a)+V, W_*math.sin(a); Va, aw = math.hypot(ax, ay), math.atan2(ay, ax); q = .5*1.225*Va*Va*bt["area"]; qw = .5*RHO*V*V; best = -9e9, None; rw = wave(V/KN) if wave else 0
        for cl in np.linspace(.1, 1.45, 28):
            cd = .06+cl*cl/(math.pi*1.1*bt["height"]**2/bt["area"]); dr = q*(cl*math.sin(aw)-cd*math.cos(aw)); sd = q*(cl*math.cos(aw)+cd*math.sin(aw))
            for cf in ((0,) if not bt["foil"] else (0, .1, .2, .3, .4)):
                F = qw*bt["foil"]*cf
                if sd*bt["arm"] > bt["rm"]*1e3+F*bt["farm"] or F > .5*bt["m"]*G: continue
                Df = qw*bt["foil"]*((.012 if bt["foil"] else 0)+cf*cf/(math.pi*2.2)); S = sd+F*math.sin(phi)
                R = k*D.hull_drag(V, bt["m"]-F*math.cos(phi)/G, bt["b"], bt["lwl"], bt["lcg"])+qw*7.*.0045+S**2/(qw*math.pi*(.9*bt["draft"])**2)+Df+rw
                if dr-R > best[0]: best = dr-R, (F, cf, sd*bt["arm"]/1e3)
        return best
    v = np.arange(2., vmax, .25); d = np.array([surplus(x*KN)[0] for x in v]); i = np.where((d[:-1] > 0) & (d[1:] <= 0))[0][-1:]
    r = float(v[i[0]]+.25*d[i[0]]/(d[i[0]]-d[i[0]+1])) if len(i) else float("nan"); return (r, surplus(r*KN)[1]) if out else r


# ---- motion in waves: strip theory (Korvin-Kroukovsky form) for heave and pitch, upright hull, small waves ----
class Motion:
    def __init__(self, b, w, foil=False, gyr=.25):
        n = 81; x = np.linspace(b.s[0, 0, 0], b.s[-1, 0, 0], n); wl = np.array([np.interp(0, q[:, 2], q[:, 1]) if q[0, 2] < 0 else 0 for q in b.s]); dp = np.maximum(-b.lines[:, 0, 2], 0)
        ar = np.array([2*np.trapezoid(np.interp(np.linspace(q[0, 2], 0, 40), q[:, 2], q[:, 1]), np.linspace(q[0, 2], 0, 40)) if q[0, 2] < 0 else 0 for q in b.s]); xx = b.s[:, 0, 0]
        self.X = w["xe"]-x; self.x = x; self.B = 2*np.interp(x, xx, wl); self.T = np.interp(x, xx, dp); self.A = np.interp(x, xx, ar); self.m = w["me"]; self.I = w["me"]*(gyr*L)**2; self.foil = foil
    def solve(self, om, U, mu=135.):
        """Wave from mu degrees (180 = dead ahead). Returns encounter frequency, heave and pitch per metre of wave height amplitude, relative velocity along the hull, added drag."""
        k = om*om/G; ke = k*math.cos(math.radians(180-mu)); we = om+ke*U; X, B, Tm = self.X, self.B, self.T
        a = RHO*math.pi/8*B*B; amp = 2*np.sin(np.minimum(we*we*B/(2*G), math.pi/2))*np.exp(-we*we*Tm/G); c = RHO*G*G*amp**2/we**3; Ts = np.where(B > .02, self.A/np.maximum(B, .02), 0); eta = np.exp(1j*ke*X)*np.exp(-k*Ts)
        g = 1j*we                                                                              # time factor exp(i we t); X forward, wave runs aft
        z = np.array([np.ones_like(X), -X]); u = np.array([g*z[0], -g*X+U])                   # section rise and velocity from heave and from pitch (bow down positive)
        dw = 1j*om*eta                                                                         # vertical water speed met by the section
        def force(ur, disp):                                                                   # upward force per metre on the hull for section velocity ur and displacement disp relative to the water
            ma = a*ur; return -(g*ma-U*np.gradient(ma, X))-c*ur-RHO*G*B*disp
        J = lambda f: complex(np.trapezoid(f, -X))
        M = np.zeros((2, 2), complex); Fv = np.zeros(2, complex)
        for j in range(2):
            f = force(u[j], z[j]); M[0, j] = -J(f); M[1, j] = -J(f*-X)
        f = force(-dw, -eta); Fv[0] = J(f); Fv[1] = J(f*-X); M[0, 0] += self.m*g*g; M[1, 1] += self.I*g*g
        for Sf, xf, zf_, sl in ([(FOIL["S"], FOIL["x"], .9, 3.0)] if self.foil is True else self.foil or []):          # (area, place from the bow, depth, lift slope) of each foil in the water
            q = .5*RHO*U*Sf*sl; Xf = X[0]-xf; uf = np.array([g, -g*Xf+U]); zf = np.array([1., -Xf]); wf = 1j*om*np.exp(1j*ke*Xf)*math.exp(-k*zf_)
            M += q*np.outer(zf, uf); Fv += q*zf*wf
        r = np.linalg.solve(M, Fv); rel = u[0]*r[0]+u[1]*r[1]-dw; ce = c-U*np.gradient(a, X)
        Raw = k*math.cos(math.radians(180-mu))/(2*we)*np.trapezoid(ce*np.abs(rel)**2, -X); return we, r, rel, Raw
    def sea(self, Hs, Tp, kn, mu=135., at=(2.0, 4.85)):
        """Root-mean-square upward acceleration (in g) at places along the boat, relative speed at the bow, mean added drag (N)."""
        wp = 2*math.pi/Tp; om = np.linspace(.55*wp, 3.2*wp, 90); S = 5/16*Hs**2*wp**4/om**5*np.exp(-1.25*(wp/om)**4); q = [self.solve(o, kn*KN, mu) for o in om]; o = {}
        for p in at: Xp = self.X[0]+self.x[0]-p; o[p] = math.sqrt(np.trapezoid(S*np.array([abs(e*e*(r[0]-Xp*r[1]))**2 for e, r, _, _ in q]), om))/G
        i = np.abs(self.x-1.5).argmin(); o["rel"] = math.sqrt(np.trapezoid(S*np.array([abs(v[i])**2 for _, _, v, _ in q]), om)); o["drag"] = 2*np.trapezoid(S*np.array([R for *_, R in q]), om); return o


def slam_force(b, V=2., pitch=5., x1=5.0, xc=6.3):
    """Greatest upward force (kN) as the front x1 metres turn bow-down onto flat water, V at 1.5 m from the bow and less towards the centre xc. Von Karman: force = V^2 x growth rate of the added water mass."""
    x = np.linspace(.02, x1, 200); ln = [np.array([np.interp(x, b.lines[:, j, 0], b.lines[:, j, k]) for k in (1, 2)]) for j in range(4)]; tp = math.tan(math.radians(pitch)); d = np.arange(-.2, 1.6, .005); Ma = []
    off = ln[0][1]+tp*x                                    # height of the keel line after turning the bow down
    for h in d+off.min():
        c = [np.interp(h-tp*xx, [q[1, i] for q in ln], [q[0, i] for q in ln], left=0) for i, xx in enumerate(x)]; Ma.append(np.trapezoid(RHO*math.pi/2*np.array(c)**2*((xc-x)/(xc-1.5))**2, x))
    f = V*V*np.gradient(np.array(Ma), d); return np.convolve(f, np.ones(10)/10, "same").max()/1e3


def comfort(kg, loa, lwl, beam): return kg*2.204623/(.65*(.7*lwl+.3*loa)/.3048*(beam/.3048)**1.33)      # Brewer, as printed in Cruising World, September 1990
