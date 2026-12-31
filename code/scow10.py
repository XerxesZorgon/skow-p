"""Scow loop 10: foils canted up or down, and the raised foredeck. Hull v7 with the loop 9 weights and 2,000 kg of lead.
Own design, study only, NOT for construction. SI units, [A] = assumed. Needs scow9.py and the files it needs."""
import math, numpy as np, scow7 as R, scow9 as N9, scow6 as S, scow5 as E, scow2 as D, hull_lines_v6 as H
G, RHO, KN, DECK, L = 9.81, 1025., .514444, 1.35, 11.95
rad = math.radians


def base():
    """Hull v7 loaded with the loop 9 keel gear and all the lead: floats a little deeper, hull shape unchanged."""
    b, w, a = R.boat(); W, old = N9.weights(a); dm = sum(v[0] for v in W.values())-old[0]; mom = w["me"]*w["ke"]-old[0]*old[1]+sum(v[0]*v[1] for v in W.values()); w = dict(w, m=w["m"]+dm, me=w["me"]+dm, sink=dm/(w["awp"]*RHO)); w["ke"] = mom/w["me"]; return b, w, a


# ------------------------------------------------------------ FOILS. cant > 0: tip higher than root
ROOT = dict(now=(1.951, .031), low=(1.76, -.17))                                      # hinge point (off centre, height): as in loop 9; 0.2 m further down the bilge strip


def foil_state(w, cant, root, phi, V, side, cf0=.35, leeway=4., slope=2.2):
    """One foil on the leeward (side=1) or windward (-1) side at heel phi (rad). Returns lift square to the foil, its righting moment about the keel's side-force centre, its sideways push to leeward, its upward push, share under water.
    Shallow water over a strip cuts its lift by (16 h^2+1)/(16 h^2+2), h = depth in chords (standard high-speed free-surface image result). Leeway raises the angle of attack of a foil that slopes up to leeward and lowers it on one that slopes down [A: 4 degrees]."""
    f = R.FOIL; c = rad(cant); s = np.linspace(.11, .11+f["span"], 80); y, z = root[0]+s*math.cos(c), root[1]-w["sink"]+s*math.sin(c); zc = .5*w["tip"]; dep = -(z*math.cos(phi)-side*y*math.sin(phi)); wet = dep > .03; h = np.maximum(dep, 0)/f["chord"]
    e = c-side*phi; cf = max(cf0+slope*rad(leeway)*side*math.sin(e), 0); k = np.where(wet, (16*h*h+1)/(16*h*h+2), 0)*cf; q = .5*RHO*V*V*f["S"]; Nn = q*k.mean(); lev = y*math.cos(c)+(z-zc)*math.sin(c); lev = y*math.cos(c)+(z-zc)*math.sin(c)
    return dict(N=Nn, M=side*q*(k*lev).mean(), lee=-side*Nn*math.sin(e), up=Nn*math.cos(e), wet=float(wet.mean()), cf=cf)


def drive(w, rm18, tws, twa):
    """Boat speed (m/s) and the sails' heeling moment upright (kNm) from loop 8's method, without foils."""
    V = S.speed(w, rm18, 0, tws, twa)*KN; W_, a = tws*KN, rad(twa); ax, ay = W_*math.cos(a)+V, W_*math.sin(a); Va, aw = math.hypot(ax, ay), math.atan2(ay, ax); A = 83.1 if twa < 60 else 141.9; cl = 1.1; cd = .06+cl*cl/(math.pi*1.1*15.6**2/A); return V, .5*1.225*Va*Va*A*(cl*math.cos(aw)+cd*math.sin(aw))*9.0/1e3


def heel(w, gz, V, M, cant=None, root=None, both=False):
    """First heel angle at which hull and foils balance the sails."""
    for d in np.arange(0, 45, .1):
        p = rad(d); f = [foil_state(w, cant, root, p, V, s) for s in ((1, -1) if both else (1,))] if cant is not None else []; lift = sum(q["up"] for q in f)
        if gz(d)*(1-lift/(w["me"]*G))+sum(q["M"] for q in f)/1e3 >= M*math.cos(p)**2: return float(d), f
    return 45., f


def anchor(b, w, cant=None, root=None):
    """Roll at anchor (rms degrees, 0.5 m 4 s waves from the side) with both foils out: only the part under water when upright damps."""
    fo = []
    if cant is not None:
        s = np.linspace(.11, .11+R.FOIL["span"], 80); z = root[1]-w["sink"]+s*math.sin(rad(cant)); wet = z < -.05; y = root[0]+s*math.cos(rad(cant))
        if wet.any(): A = R.FOIL["S"]*wet.mean(); fo = [(A, float((y[wet]**3).mean()**(1/3)))]*2
    return R.anchor(b, w, fo)[0]


# ------------------------------------------------------------ FOREDECK
LEAN = rad(100)                                                                       # the added strip leans 10 degrees inward, so beam and length stay
CABIN = dict(x0=3.58, x1=8.84, hw=1.5745)                                             # deckhouse block used in the stability sums (scow.cabin)
DECKS = dict(now=None, foredeck=[(0, 1.65), (2.6, 1.80), (3.9, 1.80), (3.9001, 1.35), (L, 1.35)], sloped=[(0, 1.65), (2.6, 1.80), (3.9, 1.80), (6.2, 1.35), (L, 1.35)], full=[(0, 1.65), (2.6, 1.80), (8.3, 1.80), (8.3001, 1.35), (L, 1.35)])
BOX = [(1.0, 1.37), (1.33, 1.80), (3.56, 1.81)]


def strip(b, prof):
    """Points of the added strip: deck edge (lower) and new deck edge (upper), one straight line of plywood per row."""
    e = b.e[3]; m = R.outward(e, rad(83)); z = np.interp(e[:, 0], *zip(*prof)); h = np.maximum(z-DECK, 0)/math.sin(LEAN); return e, e+h[:, None]*np.c_[math.cos(LEAN)*m, np.full(len(e), math.sin(LEAN))]


def blocks(b, prof):
    """Extra watertight volume above the old deck, as section polygons for the stability sums."""
    if prof is None:
        x = np.linspace(1.0, 3.56, 40); w = np.minimum(np.interp(x, b.e[3][:, 0], b.e[3][:, 1])-.33, 1.5); z = np.interp(x, *zip(*BOX)); return [(x, np.stack([np.c_[[-u, -u*.94, u*.94, u], [DECK, t, t, DECK]][::-1] for u, t in zip(w, z)]))]
    lo, up = strip(b, prof); x = np.unique(np.r_[np.linspace(.02, 8.4, 240), 3.5799, 3.5801]); y0, y1, z = [np.interp(x, q[:, 0], q[:, k]) for q, k in ((lo, 1), (up, 1), (up, 2))]; i = x < CABIN["x0"]; r = [(x[i], np.stack([np.c_[[-p, -q, q, p], [DECK, t, t, DECK]][::-1] for p, q, t in zip(y0[i], y1[i], z[i])]))]; c = CABIN["hw"]
    for s in (1, -1): r.append((x[~i], np.stack([np.c_[[s*c, s*max(q, c), s*max(p, c)][::1]+[s*c], [DECK if False else t, t, DECK, DECK]][::(-1 if s > 0 else 1)] for p, q, t in zip(y0[~i], y1[~i], z[~i])])))
    return r


def gz_with(b, w, extra, kg_add=0., z_add=0.):
    me = w["me"]+kg_add; ke = (w["me"]*w["ke"]+kg_add*z_add)/me; keep = b.h; b.h = keep+extra
    try: return {d: b.gz(d, me, ke)*me*G/1e3 for d in (18, 30, 45, 60, 75, 90, 100, 110, 120, 130, 140, 150)}
    finally: b.h = keep


def zero(g):
    k = sorted(g); return next((a+(c-a)*g[a]/(g[a]-g[c]) for a, c in zip(k, k[1:]) if g[a] > 0 >= g[c]), 150.)


def deck_numbers(b, prof):
    """Weight, side area, volume of a foredeck option. Skin 12 mm ply with beams, glass and paint: 13 kg/m2 [A]."""
    x = np.linspace(0, 8.4, 2000); half = np.interp(x, b.e[3][:, 0], b.e[3][:, 1]); ub = np.minimum(half-.33, 1.5); zb = np.interp(x, *zip(*BOX), left=DECK, right=DECK); on = (x > 1) & (x < 3.56); box_side = 2*np.trapezoid(np.where(on, zb-DECK, 0), x)+2*ub[on][0]*.45
    if prof is None: return dict(side=float(np.trapezoid(np.where(on, zb-DECK, 0), x)), skin=box_side, vol=float(np.trapezoid(np.where(on, 2*.97*ub*(zb-DECK), 0), x)))
    lo, up = strip(b, prof); g = np.linalg.norm(up-lo, axis=1); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(lo, axis=0), axis=1))]; z = np.interp(x, up[:, 0], up[:, 2]); cab = np.where(x > CABIN["x0"], CABIN["hw"], 0); return dict(side=float(np.trapezoid(np.where(x < CABIN["x0"], z-DECK, 0), x)), skin=2*float(np.trapezoid(g, s)), vol=float(np.trapezoid(2*np.maximum(half-.04-cab, 0)*(z-DECK), x)))


def strip_radius(b, prof):
    lo, up = strip(b, prof); g = up-lo; w = np.linalg.norm(g, axis=1); i = w > .05; r = []
    m = R.outward(lo, rad(83)); g = np.c_[math.cos(LEAN)*m, np.full(len(lo), math.sin(LEAN))][i]
    for q in (lo[i], up[i]): t = np.gradient(q, axis=0); p = t-(t*g).sum(1)[:, None]*g; l = np.linalg.norm(p, axis=1); n = np.cross(g, p/l[:, None]); r.append((l/np.linalg.norm(np.gradient(n, axis=0), axis=1))[4:200].min())
    return min(r)
