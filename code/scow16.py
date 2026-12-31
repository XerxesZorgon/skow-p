"""Scow loop 16: strength of the roof with its windows, of the side posts and of the hardtop. Own design, study only: NOT for construction.
Run: python scow16.py. SI units; x aft from the bow, y to starboard. Thick-plate finite elements (four-node, MITC shear). [A] = assumed."""
import math
import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import splu
PANES, HALF = [(3.95, 4.60), (5.45, 6.03), (6.15, 6.73), (6.85, 7.43), (7.55, 8.13)], .30
TIMBER = dict(E=11e9, G=.7e9, s=85e6)           # clear Douglas fir: bending strength 82-90 MPa, stiffness 10.3-13.4 GPa (published)
PLY = dict(E=5e9, G=.6e9, s=28e6)               # low end of the supplier range used in loop 3
FOAM = dict(G=27e6, tau=1.15e6)                 # 80 kg/m3 PVC foam, maker's nominal values
ACRYL = dict(E=3.2e9, t=.015, s=70e6)           # [A]


def sandwich(tf, c): d = c+tf; D = PLY["E"]*tf*d*d/2; return dict(Dx=D, Dy=D, D1=.1*D, Dxy=PLY["G"]*tf*d*d/2, Sx=FOAM["G"]*d*d/c, Sy=FOAM["G"]*d*d/c, zx=1/(tf*d), zy=1/(tf*d), d=d, mat="skin")
def timber(h, along, w=1.): a, b = TIMBER["E"]*h**3/12*w, TIMBER["E"]*h**3/12/18; s = 5/6*TIMBER["G"]*h; x = along == "x"; return dict(Dx=a if x else b, Dy=b if x else a, D1=.02*a, Dxy=TIMBER["G"]*h**3/12*w, Sx=s, Sy=s, zx=6/h**2 if x else 0, zy=0 if x else 6/h**2, d=h, mat="timber")
def beamed(gap=.35, b=.045, h=.038, t=.012):
    """12 mm plywood with small timber beams across the boat, smeared."""
    A1, A2 = t*gap*PLY["E"], b*h*TIMBER["E"]; y = (A1*(h+t/2)+A2*h/2)/(A1+A2); EI = PLY["E"]*gap*t**3/12+A1*(h+t/2-y)**2+TIMBER["E"]*b*h**3/12+A2*(y-h/2)**2; D = PLY["E"]*t**3/12
    return dict(Dx=D, Dy=EI/gap, D1=.1*D, Dxy=PLY["G"]*t**3/6, Sx=5/6*PLY["G"]*t, Sy=5/6*PLY["G"]*t, zx=6/t**2, zy=TIMBER["E"]*max(y, 0)/(EI/gap), d=t, mat="beams")
def acrylic(): t = ACRYL["t"]; D = ACRYL["E"]*t**3/12/(1-.37**2); return dict(Dx=D, Dy=D, D1=.37*D, Dxy=.315*D, Sx=1e9*t, Sy=1e9*t, zx=6/t**2, zy=6/t**2, d=t, mat="window")
GONE = dict(Dx=1., Dy=1., D1=0., Dxy=1., Sx=1e3, Sy=1e3, zx=0, zy=0, d=1, mat="none")


def ke(a, b, p):
    """Stiffness of one a x b element; three unknowns a corner: sag w, slopes tx and ty (rotation of the section along x and along y)."""
    K = np.zeros((12, 12)); xi = np.array([-1, 1, 1, -1]); et = np.array([-1, -1, 1, 1]); g = 1/math.sqrt(3); D = np.array([[p["Dx"], p["D1"], 0], [p["D1"], p["Dy"], 0], [0, 0, p["Dxy"]]]); S = np.diag([p["Sx"], p["Sy"]])
    for r in (-g, g):
        for s in (-g, g):
            nx, ny = xi*(1+et*s)/4*2/a, et*(1+xi*r)/4*2/b; B = np.zeros((3, 12)); B[0, 1::3] = nx; B[1, 2::3] = ny; B[2, 1::3] = ny; B[2, 2::3] = nx; Q = np.zeros((2, 12))
            for e, (i, j), w in ((0, (0, 1), (1-s)/2), (0, (3, 2), (1+s)/2)): Q[0, 3*j] += w/a; Q[0, 3*i] -= w/a; Q[0, 3*i+1] += w/2; Q[0, 3*j+1] += w/2
            for e, (i, j), w in ((1, (0, 3), (1-r)/2), (1, (1, 2), (1+r)/2)): Q[1, 3*j] += w/b; Q[1, 3*i] -= w/b; Q[1, 3*i+2] += w/2; Q[1, 3*j+2] += w/2
            K += (B.T@D@B+Q.T@S@Q)*a*b/4
    return K


def lines(*fix, step=.05):
    q = sorted(set(round(f, 4) for f in fix)); r = [q[0]]
    for a, b in zip(q, q[1:]): n = max(1, math.ceil((b-a)/step-1e-9)); r += [a+(b-a)*(i+1)/n for i in range(n)]
    return np.array(r)


class Plate:
    def __init__(s, X, Y, prop, held):
        s.X, s.Y, nx, ny = X, Y, len(X), len(Y); s.xc, s.yc = (X[1:]+X[:-1])/2, (Y[1:]+Y[:-1])/2; s.P = [[prop(x, y) for y in s.yc] for x in s.xc]; s.id = np.arange(nx*ny).reshape(nx, ny); I, J, V, c = [], [], [], {}; s.dof = {}
        for i in range(nx-1):
            for j in range(ny-1):
                p, a, b = s.P[i][j], X[i+1]-X[i], Y[j+1]-Y[j]; k = (id(p), round(a, 6), round(b, 6))
                if k not in c: c[k] = ke(a, b, p)
                n = [s.id[i, j], s.id[i+1, j], s.id[i+1, j+1], s.id[i, j+1]]; d = np.array([3*m+q for m in n for q in range(3)]); s.dof[i, j] = d; I.append(np.repeat(d, 12)); J.append(np.tile(d, 12)); V.append(c[k].ravel())
        N = 3*nx*ny; K = sp.csc_matrix((np.concatenate(V), (np.concatenate(I), np.concatenate(J))), (N, N)); h = np.array([[held(x, y) for y in Y] for x in X]); s.fix = 3*s.id[h]; s.free = np.setdiff1d(np.arange(N), s.fix); s.K = K; s.lu = splu(K[s.free][:, s.free]); s.N = N; s.h = h

    def node(s, x, y): return s.id[abs(s.X-x).argmin(), abs(s.Y-y).argmin()]

    def solve(s, press=0., spots=(), couple=()):
        """press = pressure; spots = (x, y, force, side of the square it acts on)."""
        F = np.zeros(s.N)
        for i, x in enumerate(s.xc):
            for j, y in enumerate(s.yc):
                if s.P[i][j]["mat"] == "none": continue
                a = (s.X[i+1]-s.X[i])*(s.Y[j+1]-s.Y[j]); F[s.dof[i, j][::3]] += press*a/4
        for x, y, f, w in spots:
            q = [(i, j) for i, u in enumerate(s.xc) for j, v in enumerate(s.yc) if abs(u-x) <= w/2 and abs(v-y) <= w/2]; A = sum((s.X[i+1]-s.X[i])*(s.Y[j+1]-s.Y[j]) for i, j in q)
            for i, j in q: F[s.dof[i, j][::3]] += f*(s.X[i+1]-s.X[i])*(s.Y[j+1]-s.Y[j])/A/4
        u = np.zeros(s.N); u[s.free] = s.lu.solve(F[s.free]); s.w = u[::3].reshape(len(s.X), len(s.Y)); s.R = (s.K@u-F)[s.fix]; M = {}; s.sig = np.zeros((len(s.xc), len(s.yc))); s.shear = s.sig.copy()
        for (i, j), d in s.dof.items():
            p, a, b, q = s.P[i][j], s.X[i+1]-s.X[i], s.Y[j+1]-s.Y[j], u[d]; w, tx, ty = q[::3], q[1::3], q[2::3]; kx, ky = (tx[1]+tx[2]-tx[0]-tx[3])/2/a, (ty[2]+ty[3]-ty[0]-ty[1])/2/b
            mx, my = p["Dx"]*kx+p["D1"]*ky, p["D1"]*kx+p["Dy"]*ky; s.sig[i, j] = max(abs(mx)*p["zx"], abs(my)*p["zy"]) if p["mat"] != "beams" else max(abs(mx)*p["zx"], abs(ky)*p["zy"]*p["Dy"])
            if p["mat"] == "skin": qx = p["Sx"]*((w[1]+w[2]-w[0]-w[3])/2/a+tx.mean()); qy = p["Sy"]*((w[2]+w[3]-w[0]-w[1])/2/b+ty.mean()); s.shear[i, j] = math.hypot(qx, qy)/p["d"]
        return s

    def worst(s, mat, keep=lambda x, y: True):
        b = (0, 0, 0)
        for i, x in enumerate(s.xc):
            for j, y in enumerate(s.yc):
                if s.P[i][j]["mat"] == mat and keep(x, y) and s.sig[i, j] > b[0]: b = (s.sig[i, j], x, y)
        return b


def test():
    """Simply supported square steel-like plate against the exact answer 0.00406 q a^4 / D."""
    t = .02; D = 200e9*t**3/12/(1-.09); p = dict(Dx=D, Dy=D, D1=.3*D, Dxy=.35*D, Sx=1e12*t, Sy=1e12*t, zx=6/t**2, zy=6/t**2, d=t, mat="skin"); L = lines(0, 1); q = Plate(L, L, lambda x, y: p, lambda x, y: min(x, y, 1-x, 1-y) < 1e-6).solve(1e4)
    return abs(q.w).max()/(.00406*1e4/D), q.sig.max()/(6*.0479*1e4/t**2)


RIBS = [(3.83, 3.95), (4.60, 4.72), (5.33, 5.45), (6.03, 6.15), (6.73, 6.85), (7.43, 7.55), (8.13, 8.25)]     # where a rib can cross the whole roof, clear of every window
SIDE = (4.08, 5.035, 6.535, 8.28)                                                                      # posts between the side windows


def roof(kind):
    core, edge, front, ac = dict(drawn=beamed(), sandwich=sandwich(.006, .038), ribs=sandwich(.006, .038))[kind], timber(.095, "x"), timber(.095, "y"), acrylic(); rib = timber(dict(drawn=.05, sandwich=.05, ribs=.11)[kind], "y")
    def prop(x, y):
        a = abs(y)
        if a > .85+(x-3.72)*(1.47-.85)/.36: return GONE
        if a > 1.39: return edge
        if x < 3.81 or x > 8.25: return front
        if a < HALF and any(p < x < q for p, q in PANES): return ac
        return rib if any(p < x < q for p, q in RIBS) else core
    posts = [(3.75, 0), (3.75, .85), (3.75, -.85)]+[(x, s*1.42) for x in SIDE for s in (1, -1)]+[(8.28, s*y) for y in (.45, 1.15) for s in (1, -1)]+[(4.95, 0)]
    X = lines(3.75, 3.81, 8.25, 8.28, 8.30, 4.95, 4.35, 5.575, *SIDE, *[v for p in PANES+RIBS for v in p]); Y = lines(*[s*v for v in (0, .30, .45, .635, .85, 1.15, 1.39, 1.42, 1.45) for s in (1, -1)]); near = {(int(abs(X-x).argmin()), int(abs(Y-y).argmin())) for x, y in posts}; iX = {round(v, 6): i for i, v in enumerate(X)}; iY = {round(v, 6): i for i, v in enumerate(Y)}
    wall = lambda x, y: kind == "ribs" and ((abs(x-5.575) < 1e-6 and -1.43 < y < -.60) or (abs(y+.635) < 1e-6 and 4.34 < x < 5.58))
    return Plate(X, Y, prop, lambda x, y: (iX[round(x, 6)], iY[round(y, 6)]) in near or wall(x, y))


CASES = [("upside down, floating on the roof, 7 kPa", dict(press=7e3)), ("two people, 150 kg each with a hard step [A]", dict(spots=[(6.79, 0, 1500, .2), (7.14, .7, 1500, .2)])),
         ("raising the mast, 2.2 kNm at the tabernacle", dict(spots=[(4.80, 0, 6e3, .2), (5.16, 0, -6e3, .2)])), ("jib sheet track, 5.7 kN up", dict(spots=[(4.66, .8, -5700, .12)]))]


def hardtop(kind):
    b = .06; e, c = sandwich(.005, .038), timber(.048, "y"); post = 11.05 if kind == "drawn" else 10.45
    def prop(x, y): return timber_x if abs(y) > 1.44 else c if x < 8.37 or x > 11.09 or abs(x-10.45) < .06 else e
    timber_x = timber(.048, "x"); X = lines(8.31, 8.37, 10.39, 10.45, 10.51, 11.05, 11.09, 11.15); Y = lines(*[s*v for v in (0, 1.2, 1.42, 1.44, 1.5) for s in (1, -1)])
    return Plate(X, Y, prop, lambda x, y: abs(x-8.31) < 1e-6 or (abs(x-post) < 1e-6 and abs(abs(y)-1.42) < 1e-6))


def line(q, extra=""):
    r = []
    for m, n, lim in (("beams", "plywood and small beams", PLY["s"]), ("skin", "plywood skin", PLY["s"]), ("timber", "timber", TIMBER["s"]), ("window", "windows", ACRYL["s"])):
        v = q.worst(m)
        if v[0]: r.append("%s %.0f MPa (x%.1f, at %.2f, %.2f)" % (n, v[0]/1e6, lim/v[0], v[1], v[2]))
    if q.shear.max(): r.append("foam %.2f MPa (x%.1f)" % (q.shear.max()/1e6, FOAM["tau"]/q.shear.max()))
    return "sag %.0f mm; " % (1e3*abs(q.w).max())+"; ".join(r)+extra


def report():
    print("PLATE MODEL against the exact square plate: sag %.3f, stress %.3f (1 = same)" % test()); print("Float upside down: %.1f kPa if the whole boat, 8,963 kg, rests on 13.2 m2 of roof" % (8963*9.81/13.2/1e3))
    print("(x2.5 = breaks at 2.5 times this load)")
    for k, n in (("drawn", "ROOF AS DRAWN: 12 mm plywood, beams 38 mm deep"), ("sandwich", "ROOF 50 mm SANDWICH: 6 mm plywood, 38 mm foam, 6 mm plywood; flush beams between windows"), ("ribs", "SANDWICH WITH RIBS 60 mm above the roof between windows, toilet walls carried up to the roof")):
        r = roof(k); print(n)
        for c, a in CASES: print("  %s: %s" % (c, line(r.solve(**a))))
    print("HARDTOP, mainsheet 760 kg taken twice (15 kN up)")
    for k, n, sp_ in (("drawn", "as drawn: posts 11.05 m, one block in the middle", [(10.45, 0, -15e3, .12)]), ("moved", "posts moved to 10.45 m under a cross beam, one block in the middle", [(10.45, 0, -15e3, .12)]), ("moved", "posts at 10.45 m, two blocks 1.2 m off the middle", [(10.45, 1.2, -7.5e3, .12), (10.45, -1.2, -7.5e3, .12)])): print("  %s: %s" % (n, line(hardtop(k).solve(spots=sp_))))
    posts()


def tube(b, h, t): return (b*h**3-(b-2*t)*(h-2*t)**3)/12/(h/2)


def posts():
    print("SIDE POSTS: a breaking wave on the side, 10 kPa [A] on windows 1.45 m wide and 0.75 m high")
    M = 10e3*1.45*.75**2/8; print("  bending in one post %.2f kNm" % (M/1e3))
    for n, Z, lim in (("timber 70 wide x 30 mm deep, as drawn", .07*.03**2/6, 85e6), ("timber 70 x 80 mm", .07*.08**2/6, 85e6), ("aluminium box 70 x 50 x 5 mm", tube(.07, .05, .005), 215e6)): print("  %-40s %.0f MPa (x%.1f)" % (n, M/Z/1e6, lim*Z/M))
    C = 104e3/2.30+40e3; A = math.pi/4*(.11**2-.098**2); I = math.pi/64*(.11**4-.098**4); print("MAST POST: aluminium tube 110 x 6 mm, 2.0 m: load %.0f kN [104 kNm over 2.30 m plus 40 kN of forestay and halyards A]; %.0f MPa; buckles at %.1f times" % (C/1e3, C/A/1e6, math.pi**2*70e9*I/4/C))



def extras():
    L, w, z = .86, .76, 1-2*0; print("FRONT WINDOWS, two, hinged at the top, opening outward")
    out, cd = .76*1.90, .6
    for deg in (15, 30): gap = 2*L*math.sin(math.radians(deg/2)); A = 2*w*gap; e = 1/math.sqrt(1/A**2+1/out**2); print("  %d deg: lower edge %.2f m out, opening %.2f m2; air through the cabin with the saloon door open, wind 5 kn and pressure share 0.9 [A]: %.2f m3/s, a 45 m3 cabin [A] changed every %.0f s" % (deg, gap, A, cd*e*2.57*math.sqrt(.9), 45/(cd*e*2.57*math.sqrt(.9))))
    print("  water at 10 kPa [A] pushes each window shut with %.1f kN; upside down it is held shut the same way" % (10*L*w))
    kg = dict(ribs=7*2.8*.12*.06*530, posts=10*.07*.05*.9*530, walls=.1*2.2*12, hardtop=12, hinges=8); m = sum(kg.values()); print("ADDED WEIGHT %.0f kg" % m, {k: round(v) for k, v in kg.items()}); d = m*(2.45-.34)*9.81/1e3
    print("  righting moment lost %.1f kNm at 45 deg (of 104) and %.1f at 90 (of 48); full weight about %.0f kg" % (d*math.sin(math.pi/4), d, 8963+m))
    I0, h = .12*.11**3/12, .02; print("  rib with five 20 mm rope holes 15 mm above its middle keeps %.0f%% of its stiffness" % (100*(1-.12*(h**3/12+h*.015**2)/I0)))


if __name__ == "__main__": report(); extras()
