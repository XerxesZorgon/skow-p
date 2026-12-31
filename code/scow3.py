"""Scow loop 3: 39 ft plywood scow, tall rig, full equipment list. Hull v3 for the full weight, bottom panels against slamming, flat patterns, rig and keel position.
Own design, study only, NOT for construction. SI units. [A] = assumed. Needs scow2.py, scow.py, hull_lines_v6.py, weight_estimate.py, hydro.json."""
import math, numpy as np, scow as C, scow2 as D, hull_lines_v6 as H
G, RHO = 9.81, 1025.; L, B, BALLAST, DRAFT = 11.95, 4.70, 2000., 2.80
SKIN = (18.0, 15.0, 9.8)                               # kg/m2 bottom, bilge, side with glass and stringers: see panel()
RIG = dict(mast_x=4.95, boom_z=3.15, P=15.1, E=5.5, roach=.25, tack=(.15, 1.75), head=16.6, clew=(4.65, 2.75), air=18.95)
LEAD = .07                                             # sail centre ahead of the keel's side-force centre, share of waterline length [A]


def sails(r=RIG):
    """Working sails: area and centre (x, z)."""
    f = np.array([r["mast_x"]+.12, r["boom_z"]]); h = f+[0, r["P"]]; c = f+[r["E"], 0]; tri = .5*r["P"]*r["E"]; ro = tri*r["roach"]; mc = ((f+h+c)/3*tri+((h+c)/2+[.3, 0])*ro)/(tri+ro)
    t, k = np.array(r["tack"]), np.array(r["clew"]); jh = np.array([r["mast_x"]-(r["air"]-r["head"])*.12-.1, r["head"]]); a, b = k-t, jh-t; j = .5*abs(a[0]*b[1]-a[1]*b[0]); A = tri+ro+j
    return dict(main=tri+ro, jib=j, area=A, ce=(mc*(tri+ro)+(t+k+jh)/3*j)/A, pts=(f, h, c, t, k, jh))


def boat():
    """Hull, weight and keel position solved together. Returns hull, weights, item list, keel x."""
    old = D.SKIN["ply"]; D.SKIN["ply"] = (*SKIN, old[3]); w0 = C.weights; s = sails(); xk = .50*L; mass, lcb = 8300., .5
    try:
        for _ in range(6):
            b = D.design(L, B, mass, lcb); pn, bow, tr = b.panels(); _, it = w0(L, BALLAST, DRAFT, shell=1.); a = {}
            for n, kg, x, z in it:
                if n == "hull shell": kg = sum(q*k for (q, _), k in zip(pn, SKIN))+bow*18+tr*SKIN[2]
                elif n.startswith(("deck,", "saloon roof")): kg *= old[3]/7.25*B/(C.B_L*L)
                elif n.startswith("mast"): kg, z = kg*1.22, 7.6                                   # taller rig
                elif n.startswith(("keel frame", "fin, hinge")): x = xk
                a[n] = (float(kg), float(x), float(z))
            lo = [i[0] for i in C.W.LOADS]; g = lambda n: 1. if n in lo else 1.08; m = sum(k*g(n) for n, (k, _, _) in a.items())+BALLAST
            kg = (sum(k*g(n)*z for n, (k, x, z) in a.items())+BALLAST*(-DRAFT+.48))/m; xg = (sum(k*g(n)*x for n, (k, x, z) in a.items())+BALLAST*(xk+.10))/m; mass, lcb = m, xg/L
            wl = np.array([np.interp(0, q[:, 2], q[:, 1]) if q[0, 2] < 0 else 0 for q in b.s]); xs = b.s[:, 0, 0][wl > .01]; lwl = np.ptp(xs); xk = s["ce"][0]+LEAD*lwl
    finally: D.SKIN["ply"] = old
    return b, dict(full=m, kg=kg, x=xg, hull=a["hull shell"][0], lwl=lwl, bwl=2*wl.max(), xwl=xs[0]), a, xk


def slam(V, beta): return math.pi**2/4*RHO*V*V/math.tan(math.radians(beta))            # mean pressure on a wedge entering flat water (added-mass theory)


def panel(p, b, ply, glass=.0012, Ew=5.0e9, Eg=14e9):
    """Plywood strip of span b between stringers, glass on both faces, built-in edges. Returns wood and glass stress (MPa) and sag (mm)."""
    t = ply; EI = Ew*t**3/12+2*Eg*glass*((t+glass)/2)**2; M = p*b*b/12; return M*(t/2)*Ew/EI/1e6, M*(t/2+glass)*Eg/EI/1e6, p*b**4/(384*EI)*1e3


def stringer(p, b, span, w, h, ply, E=10e9, Ew=5e9):
    """Stringer glued to the skin, spanning between frames; skin works with it over the spacing."""
    be = min(b, 15*ply); A1, A2 = w*h, be*ply*Ew/E; y1, y2 = h/2+ply, ply/2; y = (A1*y1+A2*y2)/(A1+A2); I = w*h**3/12+A1*(y1-y)**2+be*ply**3/12*Ew/E+A2*(y2-y)**2; M = p*b*span**2/12; return M*(h+ply-y)/I/1e6, 1.5*p*b*span/2/(w*h)/1e6


def flat(b):
    """Exact flat patterns. Each panel is a cylinder with straight lines across the boat, so distance along the bend is a true length."""
    x = np.linspace(0, b.L, 241); ln = [np.array([np.interp(x, b.lines[:, j, 0], b.lines[:, j, k]) for k in range(3)]).T for j in range(4)]; out = []
    for j in range(3):
        d, n = np.array([0, math.cos(D.ANG[j]), math.sin(D.ANG[j])]), np.array([0, -math.sin(D.ANG[j]), math.cos(D.ANG[j])]); h = ln[j]@n; s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(h)))]
        out.append(dict(x=x, s=s, lo=ln[j]@d, hi=ln[j+1]@d, gap=np.abs(ln[j+1]@n-h).max(), len3=[np.linalg.norm(np.diff(ln[k], axis=0), axis=1).sum() for k in (j, j+1)]))
    return out


def dxf(b, path):
    """Flat patterns in millimetres: outline, stitching marks every metre along the boat, 1.22 m sheet lines."""
    e = ["0", "SECTION", "2", "ENTITIES"]; y0 = 0
    def line(p, q, lay): e.extend(["0", "LINE", "8", lay, "10", "%.1f" % p[0], "20", "%.1f" % p[1], "11", "%.1f" % q[0], "21", "%.1f" % q[1]])
    def text(p, t, h=90): e.extend(["0", "TEXT", "8", "TEXT", "10", "%.1f" % p[0], "20", "%.1f" % p[1], "40", str(h), "1", t])
    def poly(P, lay):
        for p, q in zip(P, P[1:]+P[:1]): line(p, q, lay)
    for f, n in zip(flat(b), ("BOTTOM, cut 2, mirror 1", "BILGE, cut 2, mirror 1", "SIDE, cut 2, mirror 1")):
        m = f["lo"].min(); lo = [(s*1e3, (v-m)*1e3+y0) for s, v in zip(f["s"], f["lo"])]; hi = [(s*1e3, (v-m)*1e3+y0) for s, v in zip(f["s"], f["hi"])]; poly(lo+hi[::-1], "CUT"); w = (max(f["hi"].max(), f["lo"].max())-m)*1e3
        for k in range(1, 12): i = np.abs(f["x"]-k).argmin(); line(lo[i], hi[i], "MARKS"); text((lo[i][0]+20, (lo[i][1]+hi[i][1])/2), "%d m" % k, 60)
        for r in range(1, int(w//1220)+1): line((0, y0+1220*r), (f["s"][-1]*1e3, y0+1220*r), "SHEETS")
        text((100, y0-150), n); y0 += w+500
    for q, n in ((b.s[0], "BOW PLATE, cut 1"), (b.s[-1], "TRANSOM, cut 1")):
        z = q[:, 2].min(); P = [(3000+1e3*v[1], y0+1e3*(v[2]-z)) for v in q]; P = P+[(6000-a, c) for a, c in P[::-1]]; poly(P, "CUT"); text((300, y0+300), n); y0 += 1e3*(q[:, 2].max()-z)+500
    open(path, "w").write("\n".join(e+["0", "ENDSEC", "0", "EOF", ""]))
