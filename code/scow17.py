"""Scow loop 17: arched frames and fore-and-aft strakes inside the cabin instead of ribs on the roof; opening side windows, scoop hatch, insect screens.
Own design, study only: NOT for construction. Run: python scow17.py. Needs scow16.py beside it. SI units. [A] = assumed."""
import math
import numpy as np
import scow16 as R
FRAMES, WIDE = (5.39, 6.79, 8.19), .10                                    # middle of each arch, m from the bow; width fore and aft
MID, CORNER, LEG = .090, .24, .11                                         # depth of the arch, roof included: middle, corner; depth of its legs
STRAKES, SW, SD = (.3525, .9025), .045, .075                              # distance of the strakes from the middle; width; depth, roof included
E, S = R.TIMBER["E"], R.TIMBER["s"]


def depth(y):
    """Depth of an arch at distance y from the middle: level, then curving down into the side."""
    y = abs(y); return MID if y < .75 else MID+(CORNER-MID)*(1-math.sqrt(max(0, 1-((min(y, 1.40)-.75)/.65)**2)))


def beam(p, q, h, b=WIDE):
    d = np.subtract(q, p); L = math.hypot(*d); c, s = d/L; A, I = b*h, b*h**3/12; a, k = E*A/L, E*I/L**3; K = np.array([[a, 0, 0, -a, 0, 0], [0, 12*k, 6*k*L, 0, -12*k, 6*k*L], [0, 6*k*L, 4*k*L*L, 0, -6*k*L, 2*k*L*L]]); K = np.vstack([K, -K[0], -K[1], [0, 6*k*L, 2*k*L*L, 0, -6*k*L, 4*k*L*L]])
    T = np.zeros((6, 6)); r = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]); T[:3, :3] = r; T[3:, 3:] = r; return K, T


def arch():
    """Middle line of half an arch, from the foot on the hull to the middle of the roof, with depths: hull side, knee under the side deck, leg, roof."""
    side = lambda z: 1.62-.24*(z-1.561)-LEG/2; p = [(2.10, .62, .10), (2.18, 1.0, .10), (2.25, 1.43, .13), (1.95, 1.45, .13), (side(1.47), 1.47, .13)]+[(side(z), z, LEG) for z in np.linspace(1.6, 2.1, 6)]
    c = [(1.33, 2.20, .16), (1.25, 2.27, .20)]; return p+c+[(y, 2.40-depth(y)/2, depth(y)) for y in np.linspace(1.15, 0, 13)]


def solve(load, half_only=False):
    """load(y, z, y2, z2) gives the force per metre (across, up) on a piece. Returns bending, axial force and stress along the arch."""
    a = arch(); n = a+[(-y, z, h) for y, z, h in a[-2::-1]]; N = len(n); K = np.zeros((3*N, 3*N)); F = np.zeros(3*N); el = []
    for i in range(N-1):
        p, q, h = n[i][:2], n[i+1][:2], (n[i][2]+n[i+1][2])/2; k, T = beam(p, q, h); d = np.arange(3*i, 3*i+6); K[np.ix_(d, d)] += T.T@k@T; L = math.dist(p, q); f = np.array(load(*p, *q))*L/2; F[d[[0, 1]]] += f; F[d[[3, 4]]] += f; el.append((d, k, T, h, p))
    free = np.arange(3, 3*N-3); u = np.zeros(3*N); u[free] = np.linalg.solve(K[np.ix_(free, free)], F[free]); r = []
    for d, k, T, h, p in el: f = k@(T@u[d]); M = max(abs(f[2]), abs(f[5])); r.append((M, abs(f[0]), (6*M/h**2+abs(f[0])/h)/WIDE, p, h))
    return r, u.reshape(-1, 3), n


def grip():
    """Moment the leg gives back per unit of turning at the end of the roof beam: leg clamped at its foot, both ends pushed the same way."""
    a = [p for p in arch() if p[0] >= 1.25-1e-9]; N = len(a); K = np.zeros((3*N, 3*N))
    for i in range(N-1): k, T = beam(a[i][:2], a[i+1][:2], (a[i][2]+a[i+1][2])/2); d = np.arange(3*i, 3*i+6); K[np.ix_(d, d)] += T.T@k@T
    f = np.r_[np.arange(3, 3*N-3), 3*N-2, 3*N-1]; F = np.zeros(3*N); F[-1] = 1; u = np.linalg.solve(K[np.ix_(f, f)], F[f]); return 1/u[-1]


def roof(kind="arches"):
    core, front, ac = R.sandwich(.006, .038), R.timber(.095, "y"), R.acrylic(); edge = R.timber(.095, "x"); flush = R.timber(.05, "y"); deep = R.timber(MID, "y"); cache = {}; D = R.PLY["E"]*.05**3/12; sh = 5/6*R.PLY["G"]*.05; block = dict(Dx=D, Dy=D, D1=.1*D, Dxy=R.PLY["G"]*.05**3/12, Sx=sh, Sy=sh, zx=6/.05**2, zy=6/.05**2, d=.05, mat="beams")
    def mixed(hx=None, hy=None):
        k = (hx, hy)
        if k not in cache:
            p = dict(core); p["mat"] = "timber"; p["zx"] = p["zy"] = 0
            if hx: p.update(Dx=E*hx**3/12, zx=6/hx**2, Sx=5/6*R.TIMBER["G"]*hx)
            if hy: p.update(Dy=E*hy**3/12, zy=6/hy**2, Sy=5/6*R.TIMBER["G"]*hy)
            cache[k] = p
        return cache[k]
    def prop(x, y):
        a = abs(y)
        if a > .85+(x-3.72)*(1.47-.85)/.36: return R.GONE
        f = any(abs(x-c) < WIDE/2 for c in FRAMES)
        if f: return mixed(None, round(depth(y), 3))
        if a > 1.39: return edge
        if x < 3.81 or x > 8.25: return front
        if a < R.HALF and any(p < x < q for p, q in R.PANES): return ac
        s = any(abs(a-c) < SW/2 for c in STRAKES)
        if any(p < x < q for p, q in R.RIBS[:2]): return mixed(SD if s else None, MID)
        if 4.72 < x < 5.34 and a < .375: return block                      # solid plywood in place of foam under the mast
        if s: return mixed(SD, None)
        if any(p < x < q for p, q in (R.RIBS[3], R.RIBS[5])): return flush
        return core
    posts = [(3.75, 0), (3.75, .85), (3.75, -.85)]+[(4.08, s*1.42) for s in (1, -1)]+[(c, s*1.42) for c in FRAMES for s in (1, -1)]+[(8.28, s*y) for y in (.45, 1.15, 1.42) for s in (1, -1)]+[(4.95, 0)]
    X = R.lines(3.75, 3.81, 8.25, 8.28, 8.30, 4.95, 4.08, *[c+d for c in FRAMES for d in (-WIDE/2, 0, WIDE/2)], *[v for p in R.PANES+R.RIBS for v in p]); Y = R.lines(*[s*v for v in (0, .30, .45, .85, 1.15, 1.39, 1.42, 1.45, *[c+d for c in STRAKES for d in (-SW/2, SW/2)]) for s in (1, -1)])
    near = {(int(abs(X-x).argmin()), int(abs(Y-y).argmin())) for x, y in posts}; iX = {round(v, 6): i for i, v in enumerate(X)}; iY = {round(v, 6): i for i, v in enumerate(Y)}
    q = R.Plate(X, Y, prop, lambda x, y: (iX[round(x, 6)], iY[round(y, 6)]) in near); k = grip()
    rows = [3*q.node(c, s*1.42)+2 for c in FRAMES[:2] for s in (1, -1)]; q.K = q.K+R.sp.csc_matrix((np.full(len(rows), k), (rows, rows)), q.K.shape); q.lu = R.splu(q.K[q.free][:, q.free]); return q


def air():
    v = 2.57; cd = .6; t = lambda c: 1/math.sqrt(1+(cd/c)**2); print("FINE INSECT MESH: flow coefficients 0.207 and 0.325 measured at 0.25 m/s (porosity 35 and 36%%; Lopez et al. 2016) in line with an opening of 0.6 leave %.0f and %.0f%% of the flow" % (100*t(.207), 100*t(.325))); A = dict(front=.68, hatch=.70*2*.70*math.sin(math.radians(22.5)), side=.58*.55, door=.76*1.90)
    print("OPENINGS m2:", {k: round(x, 2) for k, x in A.items()}, "(front windows both, scoop hatch at 45 deg, one side window, saloon door)")
    flow = lambda i, o, dp, m=1.: cd*m*v*math.sqrt(dp)/math.sqrt(1/i**2+1/o**2)
    for n, i, o, dp in (("wind ahead, front windows only", A["front"], A["door"], .9), ("wind ahead, scoop hatch only", A["hatch"], A["door"], .9), ("wind ahead, front windows and hatch", A["front"]+A["hatch"], A["door"]+2*A["side"], .9), ("wind from the side, side windows only", A["side"], A["side"], .9), ("wind from the side, side windows and door", A["side"], A["side"]+A["door"], .9)):
        q = [flow(i, o, dp, m) for m in (1, .75, .4)]; print("  5 kn, %-42s %.2f m3/s; 45 m3 of air [A] changed every %3.0f s; through ordinary mesh (flow cut to 75%% [A]) / fine mesh (40%%) %3.0f / %3.0f s" % (n, q[0], *[45/x for x in q]))


def report():
    p, q, h = (0, 0), (1, 0), .1; k, T = beam(p, q, h); u = np.linalg.solve(k[3:, 3:], [0, 1e3, 0]); print("ARCH MODEL against a plain cantilever: %.3f (1 = same)" % (u[1]/(1e3/(3*E*WIDE*h**3/12))))
    bay = 1.4
    cases = [("boat upside down, 7 kPa on the roof", lambda y, z, y2, z2: (0, -7e3*bay*abs(y2-y)/math.hypot(y2-y, z2-z)) if min(z, z2) > 2.15 else (0, 0)), ("wave on the side, 10 kPa [A]", lambda y, z, y2, z2: (-10e3*bay*abs(z2-z)/math.hypot(y2-y, z2-z), 0) if min(y, y2) > 0 and min(z, z2) > 1.46 else (0, 0))]
    print("ONE ARCH, laminated Douglas fir %.0f mm wide, %.0f mm deep in the middle, %.0f at the corner, legs %.0f; carries %.1f m of cabin alone" % (1e3*WIDE, 1e3*MID, 1e3*CORNER, 1e3*LEG, bay))
    for n, f in cases:
        r, u, nd = solve(f); part = lambda t: max((x for x in r if t(x[3])), key=lambda x: x[2]); g = lambda t: "%.0f MPa (x%.1f)" % (part(t)[2]/1e6, S/part(t)[2]); print("  %s: roof %s, corner %s, legs %s, knee and hull side %s; largest move %.0f mm" % (n, g(lambda p: abs(p[0]) < 1.1), g(lambda p: abs(p[0]) >= 1.1 and p[1] > 2.12), g(lambda p: 1.5 < p[1] <= 2.12), g(lambda p: p[1] <= 1.5), 1e3*np.hypot(u[:, 0], u[:, 1]).max()))
        M = max(x[0] for x in r if abs(x[3][0]) >= 1.1 and x[3][1] > 2.12); print("     splitting pull across the curved corner %.2f MPa" % (1.5*M/(.45*WIDE*.18)/1e6))
    q = roof(); print("ROOF PLATE with arches, strakes %.0f x %.0f mm (roof included); legs hold the arch ends with %.0f kNm per radian" % (1e3*SW, 1e3*SD, grip()/1e3))
    for c, a in R.CASES: print("  %s: %s" % (c, R.line(q.solve(**a))))
    V = 3*WIDE*(2.2*(MID-.05)+2*.55*.09+2*.6*LEG+2*(.7*.13+.8*.10))+2*2.8*.12*(MID-.05)+4*4.3*SW*(SD-.05); m = V*530*1.1; print("WEIGHT: arches, strakes and front beams %.0f kg, middle about 1.9 m up; the ribs they replace 75 kg, side posts 7 kg" % m)
    print("HEADROOM saloon: %.2f m between the arches, %.2f under an arch in the middle, %.2f under the strakes; arch bottom at 0.75 / 1.0 / 1.2 m off the middle: %.2f / %.2f / %.2f m" % ((2.35-.35, 2.40-MID-.35, 2.40-SD-.35)+tuple(2.40-depth(y)-.35 for y in (.75, 1.0, 1.2))))
    air()


if __name__ == "__main__": report()
