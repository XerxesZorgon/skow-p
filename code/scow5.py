"""Scow loop 5: twin swing keels, foils hinged on the outside of the hull, mast on a tabernacle. Own design, study only, NOT for construction. SI units.
[A] = assumed. Hull is v4 (scow4.py) refloated. Needs scow4.py, scow3.py, scow2.py, scow.py, hull_lines_v6.py, weight_estimate.py, hydro.json."""
import math, numpy as np, scow as C, scow2 as D, scow3 as T, scow4 as F
from scipy.optimize import fsolve, brentq
G, RHO, KN, L, B = 9.81, 1025., .514444, 11.95, 4.70
CANT = math.radians(8)                                       # twin keels stand square to the 8 degree bottom, tips outward
# z = height of the lead; wet = wetted area of keels and rudders; ind = induced drag against one keel of the same draft; y = place off the centreline
KEELS = dict(single=dict(n=1, y=0., lead=2000., z=-2.32, zup=-.68, wet=7.0, ind=1., slot=.26, extra=0., draft=2.80, zc=-1.45),
             twin=dict(n=2, y=1.45, lead=2000., z=-2.11, zup=-.48, wet=9.7, ind=.75, slot=.20, extra=130., draft=2.61, zc=-1.35),
             boards=dict(n=2, y=1.45, lead=2000., z=-.42, zup=-.42, wet=8.6, ind=.75, slot=.10, extra=0., draft=2.61, zc=-1.35))
FOILS = dict(none=None, inside=dict(S=1.1, span=2., y=1.86, z=.02, th=0., kg=237., zkg=.02, x=5.5), outside=dict(S=1.1, span=2., y=2.23, z=.37, th=15., kg=180., zkg=.75, x=6.4))


def boat(keel="twin", foil="outside", mastgear=35.):
    k, f = KEELS[keel], FOILS[foil]; s = T.sails(); xk = 6.38; mass, xg, Vs, xs = 8500., 6.29, .39, 7.4; nl = [i[0] for i in C.W.LOADS]; g = lambda n: 1. if n in nl else 1.08; o3 = D.SKIN["ply"][3]
    for _ in range(7):
        me = mass+RHO*Vs; xe = (mass*xg+RHO*Vs*xs)/me
        def eq(p): v, x = F.Arrow(L, B, *p).hydro()[:2]; return [v*RHO/me-1, (x-xe)*10/L]
        b = F.Arrow(L, B, *fsolve(eq, [1., 0.], epsfcn=1e-4)); pn, bow, tr = b.panels(); _, it = C.weights(L, 2000., 2.8, shell=1.); a = {}
        for n, kg, x, z in it:
            if n == "hull shell": kg = sum(q*u for (q, _), u in zip(pn, T.SKIN))+25+tr*T.SKIN[2]
            elif n.startswith(("deck,", "saloon roof")): kg *= o3/7.25*B/(C.B_L*L)
            elif n.startswith("mast"): kg, z = kg*1.22, 7.6
            elif n.startswith("keel frame"): kg, x = kg+k["extra"]*.6, xk
            elif n.startswith("fin, hinge"): kg, x = (kg+k["extra"]*.4)*(1. if keel != "boards" else .5), xk
            a[n] = (float(kg), float(x), float(z))
        if f: a["foils, hinges, struts"] = (f["kg"]*1.12/1.08, f["x"], f["zkg"])
        a["tabernacle cheeks, pin, crutches"] = (mastgear, 5.5, 2.6)
        m = sum(q*g(n) for n, (q, _, _) in a.items())+k["lead"]; mom = lambda zl: (sum(q*g(n)*z for n, (q, x, z) in a.items())+k["lead"]*zl)/m; kg = mom(k["z"]); xg = (sum(q*g(n)*x for n, (q, x, z) in a.items())+k["lead"]*(xk+.10))/m; mass = m
        bot, ch = b.lines[:, 0], b.lines[:, 1]; X = np.linspace(xk-.47, xk+2.62, 40); d = np.maximum(-np.interp(X, bot[:, 0], bot[:, 2])-k["y"]*math.tan(CANT), 0); Vs = k["n"]*k["slot"]*np.trapezoid(d, X); xs = float((X*d).sum()/d.sum()); zs = -.5*d.mean()
        wl = np.array([np.interp(0, q[:, 2], q[:, 1]) if q[0, 2] < 0 else 0 for q in b.s]); xw = b.s[:, 0, 0]; on = wl > .01; lwl = np.ptp(xw[on]); xk = s["ce"][0]+T.LEAD*lwl
    me = m+RHO*Vs; e = lambda z: (m*z+RHO*Vs*zs)/me
    return b, dict(m=m, light=m-sum(q for n, (q, _, _) in a.items() if n in nl), me=me, kg=kg, ke=e(kg), keup=e(mom(k["zup"])), xe=(m*xg+RHO*Vs*xs)/me, lwl=lwl, bwl=2*wl.max(), slot=Vs, xk=xk, T=-bot[:, 2].min(), awp=2*np.trapezoid(wl, xw)), a


def gz(b, w, deg, up=False): return b.gz(deg, w["me"], w["keup" if up else "ke"])*w["me"]*G/1e3


def speed(w, rm, keel, foil, tws, twa, area, k=1.33, height=15.6, arm=9.0, out=0, vmax=25.):
    """Highest steady speed at 18 degrees of heel, knots. The foil's lever is taken about the keel's side-force centre, and the hull rights less when the foil carries part of the weight."""
    K, f = KEELS[keel], FOILS[foil]; W_, a, phi = tws*KN, math.radians(twa), math.radians(18); Sf = f["S"] if f else 0
    if f: th = math.radians(f["th"]); yc, zc = f["y"]+f["span"]/2*math.cos(th), f["z"]-f["span"]/2*math.sin(th); lev = yc*math.cos(th)-(zc-K["zc"])*math.sin(th); up, side = math.cos(th+phi), math.sin(th+phi); AR = f["span"]**2/Sf
    def surplus(V):
        ax, ay = W_*math.cos(a)+V, W_*math.sin(a); Va, aw = math.hypot(ax, ay), math.atan2(ay, ax); q = .5*1.225*Va*Va*area; qw = .5*RHO*V*V; best = -9e9, None
        for cl in np.linspace(.1, 1.45, 28):
            cd = .06+cl*cl/(math.pi*1.1*height**2/area); dr = q*(cl*math.sin(aw)-cd*math.cos(aw)); sd = q*(cl*math.cos(aw)+cd*math.sin(aw))
            for cf in ((0,) if not f else (0, .1, .2, .3, .4)):
                N = qw*Sf*cf; hold = rm*1e3*(1-(N*up/(w["me"]*G) if N else 0))+(N*lev if N else 0)
                if sd*arm > hold or (N and N*up > .5*w["me"]*G): continue
                S = sd+(N*side if N else 0); Df = qw*Sf*(.012+cf*cf/(math.pi*.6*AR)) if f else 0
                R = k*D.hull_drag(V, w["me"]-(N*up/G if N else 0), w["bwl"], w["lwl"], L-w["xe"])+qw*K["wet"]*.0045+K["ind"]*S**2/(qw*math.pi*(.9*K["draft"])**2)+Df
                if dr-R > best[0]: best = dr-R, (N, S, cf)
        return best
    v = np.arange(2., vmax, .25); d = np.array([surplus(x*KN)[0] for x in v]); i = np.where((d[:-1] > 0) & (d[1:] <= 0))[0][-1:]
    r = float(v[i[0]]+.25*d[i[0]]/(d[i[0]]-d[i[0]+1])) if len(i) else float("nan"); return (r, surplus(r*KN)[1]) if out else r


def mast(length=16.2, pin=(5.05, 2.80), gin=5.5, bow=(.15, 1.75), parts=((100., 8.0), (70., 7.5), (40., 6.5))):
    """Lowering the mast aft on its pin with the boom as a forward prop. parts = (kg, m from pin): mast tube, wires, furled sails [A]. Returns moment kNm and pull in the bow line kN by mast angle."""
    M = sum(kg*d for kg, d in parts)*G/1e3; r = []
    for deg in (0, 15, 30, 45, 60, 75):
        t = math.radians(deg); tip = np.array([pin[0]-gin*math.sin(t+0.)*0-gin*math.cos(math.radians(90-deg))*0, 0]); p = np.array(pin); e = p+gin*np.array([-math.sin(t), math.cos(t)]); l = np.array(bow)-e; ln = np.hypot(*l); lv = abs((e-p)[0]*l[1]-(e-p)[1]*l[0])/ln; r.append((deg, M*math.cos(t), M*math.cos(t)/lv, ln))
    return M, r
