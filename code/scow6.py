"""Scow loop 6: hull v5 with a steeper bottom and a sharper entry; twin swing keels, folding outside foils, standing on the keels. Own design, study only, NOT for construction.
SI units, [A] = assumed. Needs scow5.py, scow4.py, scow3.py, scow2.py, scow.py, hull_lines_v6.py, weight_estimate.py, hydro.json."""
import math, numpy as np, scow as C, scow2 as D, scow3 as T, scow4 as F, scow5 as E, hull_lines_v6 as H
from scipy.interpolate import CubicSpline
from scipy.optimize import fsolve
G, RHO, KN, L, B, DECK = 9.81, 1025., .514444, 11.95, 4.70, 1.35
SA = F.SA
V5 = dict(beta=12., half=38., stem=0., vee=.55, vx=1.8, vw=.9, ramp=.60, fair=0)
P0 = dict(beta=12., half=36., stem=0., vee=.20, vx=2.8, vw=1.7, ramp=.90, fair=1.8)        # hull v6: lower, longer rise of the upper corner and a fair keel line; V5 keeps the hull before it       # bottom angle, half angle of the point on deck, height of the stem foot, extra V panel width, where, how long


class Hull(D.Ply):
    """Three flat-section panels a side at fixed angles (bottom beta, 46, 83 degrees), so each bends one way only."""
    def __init__(self, scale=1., warp=0., **k):
        self.L, self.B = L, B; self.p = p = dict(P0, **k); self.ang = a = np.radians([p["beta"], 46, 83]); t8, cb, sb, cs, ss = math.tan(a[0]), math.cos(a[1]), math.sin(a[1]), math.cos(a[2]), math.sin(a[2])
        z0 = p["stem"]; ka = CubicSpline([0, .05, .12, .22, .35, .48, .62, .76, .88, 1.], [z0, z0-.13, z0-.28, -.30, -.40, -.45, -.43, -.33, -.18, .0] if not p.get("fair") else [z0]+[z0+(-.45-z0)*(1-(1-min(1, u/.52))**p["fair"]) for u in (.05, .12, .22, .35)]+[-.45, -.43, -.33, -.18, .0]); P = np.zeros((len(SA), 4, 3))
        for i, s in enumerate(SA):
            x = L*s; zk = float(ka(s)); zk = (zk*scale if zk < 0 else zk)+warp*(s-.5); wide = .5*B*float(D.outline(s)); y0 = (DECK-zk)*cs/ss; q = 4.
            y = y0 if i == 0 else -math.log(math.exp(-q*(y0+math.tan(math.radians(p["half"]))*x))+math.exp(-q*wide))/q; b = .95*(1-math.exp(-x/p.get("ramp", .60)))+p["vee"]*(x/p["vx"])*math.exp(-.5*((x-p["vx"])/p["vw"])**2)
            for _ in range(20):                                       # near the stem the bottom panel runs out to nothing: shorten the V panel rather than cross the centreline
                u, y2 = np.linalg.solve([[ss, t8], [cs, 1.]], [DECK-zk-b*sb, y-b*cb])
                if y2 >= -1e-9 or i == 0: break
                b *= .93
            if i == 0: b = y2 = 0.
            zc = zk+y2*t8+b*sb; P[i] = [(x, 0, zk), (x, y2, zk+y2*t8), (x, y2+b*cb, zc), (x, y2+b*cb+(DECK-zc)*cs/ss, DECK)]
        self.P = P; self.net = H.control(P); self.net[0, 1:3, 1] = 0; f = H.spline(self.net, np.linspace(0, len(SA)-1, 161)); w = np.linspace(0, 1, 15); self.lines = f
        self.s = np.concatenate([f[:, j, None]*(1-w[None, :, None])+f[:, j+1, None]*w[None, :, None] for j in range(3)], 1); self.h = [H.closed(self.s)]
    def panels(self):
        r = []
        for j in range(3):
            a = self.s[:, 15*j:15*j+15]; A = 2*np.linalg.norm(np.cross(np.diff(a, axis=0)[:, :-1], np.diff(a, axis=1)[:-1]), axis=-1).sum(); c = self.lines[:, j]; n = np.array([0, -math.sin(self.ang[j]), math.cos(self.ang[j])]); h, x = c@n, c[:, 0]
            k = np.gradient(np.gradient(h, x), x)/(1+np.gradient(h, x)**2)**1.5; r.append((A, 1/np.abs(k[4:-4]).max()))
        q = self.s[0]; bow = 2*abs(np.trapezoid(q[:, 1], q[:, 2])); q = self.s[-1]; return r, bow, 2*abs(np.trapezoid(q[:, 1], q[:, 2]))
    def half_at(self, x, z): return float(np.interp(z, *[[np.interp(x, self.lines[:, j, 0], self.lines[:, j, k]) for j in range(4)] for k in (2, 1)]))


def fit(me, xe, **k):
    def eq(p): v, x = Hull(*p, **k).hydro()[:2]; return [v*RHO/me-1, (x-xe)*10/L]
    return Hull(*fsolve(eq, [1., 0.], epsfcn=1e-4), **k)


def waterline(b):
    wl = np.array([np.interp(0, q[:, 2], q[:, 1]) if q[0, 2] < 0 else 0 for q in b.s]); x = b.s[:, 0, 0]; X = np.linspace(0, L, 1200); w = np.interp(X, x, wl); on = w > .01; x0 = X[on][0]
    return dict(x0=x0, lwl=float(np.ptp(X[on])), bwl=2*wl.max(), awp=2*np.trapezoid(w, X), entry=math.degrees(math.atan(np.interp(x0+.5, X, w)/.5)), entry1=math.degrees(math.atan(np.interp(x0+1., X, w)/1.)), T=-b.lines[:, 0, 2].min())


KEEL = dict(y=1.20, up=.20, tip=2.47, lead=1.99, wet=9.7, extra=130., slot=.20)        # each keel: off centre at the skin, pivot above the skin, pivot to tip, pivot to centre of lead
FOIL = dict(S=1.1, span=2., th=25., x=6.4, z=.76, out=.095, kg=230.)                   # hinge height, angle below level when out; weight of two foils, skew hinges, struts and guard strakes [A]


def boat(**k):
    """Weights, trim and stability of the whole boat on a hull with the given shape."""
    s = T.sails(); xk, mass, xg, Vs, xs = 6.38, 8650., 6.30, .36, 7.4; nl = [i[0] for i in C.W.LOADS]; g = lambda n: 1. if n in nl else 1.08; o3 = D.SKIN["ply"][3]; beta = math.radians(k.get("beta", P0["beta"])); q = KEEL
    for _ in range(6):
        me = mass+RHO*Vs; xe = (mass*xg+RHO*Vs*xs)/me; b = fit(me, xe, **k); wl = waterline(b); pn, bow, tr = b.panels(); _, it = C.weights(L, 2000., 2.8, shell=1.); a = {}; pz = -wl["T"]+q["y"]*math.tan(beta)+q["up"]
        for n, kg, x, z in it:
            if n == "hull shell": kg = sum(p*u for (p, _), u in zip(pn, T.SKIN))+25+tr*T.SKIN[2]
            elif n.startswith(("deck,", "saloon roof")): kg *= o3/7.25*B/(C.B_L*L)
            elif n.startswith("mast"): kg, z = kg*1.22, 7.6
            elif n.startswith("keel frame"): kg, x = kg+q["extra"]*.6, xk
            elif n.startswith("fin, hinge"): kg, x = kg+q["extra"]*.4, xk
            a[n] = (float(kg), float(x), float(z))
        a["foils, hinges, struts, guards"] = (FOIL["kg"]*1.12/1.08, FOIL.get("xg", 7.0), FOIL.get("zg", .75)); a["tabernacle cheeks, pin, crutches"] = (35., 5.5, 2.6); a["kick-up rudder heads"] = (30., 11.4, 0.)
        zl = pz-q["lead"]*math.cos(beta); m = sum(p*g(n) for n, (p, _, _) in a.items())+2000.; kg = (sum(p*g(n)*z for n, (p, x, z) in a.items())+2000.*zl)/m; xg = (sum(p*g(n)*x for n, (p, x, z) in a.items())+2000.*(xk+.04))/m; mass = m
        X = np.linspace(xk-.45, xk+2.62, 40); d = np.maximum(-np.interp(X, b.lines[:, 0, 0], b.lines[:, 0, 2])-q["y"]*math.tan(beta), 0); Vs = 2*q["slot"]*np.trapezoid(d, X); xs = float((X*d).sum()/max(d.sum(), 1e-6)); xk = s["ce"][0]+T.LEAD*wl["lwl"]
    me = m+RHO*Vs; w = dict(wl, m=m, light=m-sum(p for n, (p, _, _) in a.items() if n in nl), me=me, kg=kg, ke=(m*kg-RHO*Vs*.5*d.mean())/me, xg=xg, xe=(m*xg+RHO*Vs*xs)/me, slot=Vs, xk=xk, pz=pz, tip=pz-q["tip"]*math.cos(beta), ytip=q["y"]+(q["tip"]+q["up"])*math.sin(beta), beta=beta); return b, w, a


def speed(w, rm, foil, tws, twa, k=1.33, out=0):
    """scow5.speed with this hull's bottom angle, keels and foils."""
    E.KEELS["now"] = dict(E.KEELS["twin"], draft=-w["tip"], zc=.5*w["tip"], wet=KEEL["wet"]); ch = FOIL.get("y", 2.28)+FOIL["out"]; E.FOILS["now"] = dict(S=FOIL["S"], span=FOIL["span"], y=ch, z=FOIL["z"], th=FOIL["th"]); old = D.hull_drag
    if not hasattr(D, "_drag"): D._drag = old
    D.hull_drag = lambda V, m, b, lwl, lcg: D._drag(V, m, b, lwl, lcg, beta=math.degrees(w["beta"]))
    try: r = E.speed(w, rm, "now", "now" if foil else "none", tws, twa, 83.1 if twa < 60 else 141.9, k=k, out=out)
    finally: D.hull_drag = old
    return r


def stand(w, area, width, phi=32., gam=10.):
    """Standing on both keels on level sand: pressure (kPa) and the depth each foot sinks before the sand carries it (m). Bearing capacity after Meyerhof, friction angle phi [A], gam = weight of the sand in water, kN/m3."""
    Q = w["m"]*G/2/1e3; p = Q/area; f = math.radians(phi); Lf = area/width; Nq = math.exp(math.pi*math.tan(f))*math.tan(math.pi/4+f/2)**2; Ng = (Nq-1)*math.tan(1.4*f); Kp = math.tan(math.pi/4+f/2)**2; s = 1+.1*Kp*width/Lf
    for d in np.arange(0, 3, .01):
        if .5*gam*width*Ng*s+gam*d*Nq*s*(1+.1*math.sqrt(Kp)*d/width) >= p: return p, float(d)
    return p, 3.


def heel(b, w, tws, twa, foil, cf=.35):
    """Heel (degrees) with full sail and the boat speed from speed(). The foil only works over the part of its length that is under water at that heel. cf = foil lift coefficient [A]."""
    rm18 = E.gz(b, w, 18); V = speed(w, rm18, 1 if foil else 0, tws, twa)*KN; W_, a = tws*KN, math.radians(twa); ax, ay = W_*math.cos(a)+V, W_*math.sin(a); Va, aw = math.hypot(ax, ay), math.atan2(ay, ax)
    A = 83.1 if twa < 60 else 141.9; cl = 1.1; cd = .06+cl*cl/(math.pi*1.1*15.6**2/A); M = .5*1.225*Va*Va*A*(cl*math.cos(aw)+cd*math.sin(aw))*9.0/1e3; th = math.radians(FOIL["th"]); s = np.linspace(.1, FOIL["span"]+.1, 60); y, z = FOIL.get("y", 2.28)+FOIL["out"]+s*math.cos(th), FOIL["z"]-s*math.sin(th); zc = .5*w["tip"]; out = 180., 0.
    for d in np.arange(0, 40, .1):
        p = math.radians(d); wet = (z*math.cos(p)-y*math.sin(p)) < -.05; N = .5*RHO*V*V*FOIL["S"]*cf*wet.mean() if foil else 0.; lev = float((y[wet]*math.cos(th)-(z[wet]-zc)*math.sin(th)).mean()) if wet.any() else 0.
        if E.gz(b, w, d)*(1-N*math.cos(th+p)/(w["me"]*G))+N*lev/1e3 >= M*math.cos(p)**2: return float(d), V/KN, N/G
    return 40., V/KN, 0.


def roll(b, w, kn, Hs=1., Tp=5., foil=0, sails=True):
    """Roll in long waves from the side. Hull, keels and foil are carried by the water, so they push the boat to follow the wave slope; the sails hold it against the air.
    Returns root-mean-square roll angle (degrees) and sideways-rocking acceleration 2 m off the centreline (g)."""
    GM = E.gz(b, w, 3)*1e3/(w["me"]*G*math.sin(math.radians(3))); I = 1.25*w["me"]*(.38*B)**2; Cr = w["me"]*G*GM; U = kn*KN; Bh = 2*.06*math.sqrt(I*Cr)+.5*RHO*U*3.3*3.5*1.55**2; Bf = foil*.5*RHO*U*FOIL["S"]*FOIL.get("slope", 3.0)*FOIL.get("arm", 3.2)**2; Ba = .5*1.225*8.*83.*3.5*9.**2/2 if sails else 0
    wp = 2*math.pi/Tp; om = np.linspace(.55*wp, 4*wp, 400); Sp = 5/16*Hs**2*wp**4/om**5*np.exp(-1.25*(wp/om)**4); k = om**2/G; sl = k*np.sinc(k*w["bwl"]/2/math.pi); H_ = (Cr+1j*om*(Bh+Bf))/(Cr-om**2*I+1j*om*(Bh+Bf+Ba)); q = Sp*np.abs(sl*H_)**2
    return math.degrees(math.sqrt(np.trapezoid(q, om))), math.sqrt(np.trapezoid(q*om**4, om))*2/G, 2*math.pi*math.sqrt(I/Cr)
