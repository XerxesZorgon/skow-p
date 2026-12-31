"""Scow loop 32: joint of the arches at deck level, their feet, bottom frames and stringers, bracing for turning the hull over; cutting plan with the changed frames.
Own design, study only: NOT for construction. Run: python scow32.py (needs scow17.py, scow31.py and their files). SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
import scow17 as AR, scow31 as C
from shapely.geometry import Polygon, box
from shapely.affinity import scale
from shapely.ops import unary_union
HERE = os.path.dirname(os.path.abspath(__file__)); G, pi = 9.81, math.pi
FIR, FLAP, ALU = 85e6, 7e6, 240e6                                                 # clear fir in bending; fir in shear along the grain [A]; aluminium 6082-T6 yield [A]
PLYT, PLYV, PLYR = 20e6, 6e6, 1.9e6                                               # plywood in its plane: tension, shear; rolling shear between its layers: middle of the ranges 10-28, 4.1-7.6, 1.7-2.1 [S: US Forest Products Laboratory]
P_OVER = 9984*G/13.2; BAY = 1.4; JZ = 1.47                                        # boat resting on its roof; cabin length carried by one arch; height of the joint
P_BOT = 20e3; P_SLAM = 162e3; KL = lambda x: 1. if x < 5.5 else max(.5, 1-.5*(x-5.5)/6.4)                                                      # pressure over a whole bottom frame [A]; on one stringer, 3 m/s slam (loop 3); less towards the stern [A]
FRAMES = (2.40, 3.25, 5.02, 5.39, 7.73, 9.41, 11.10); TOPZ = {2.40: (.12, .30), 3.25: (.12, .148), 5.02: (.30, .30), 5.39: (.10, .30), 7.73: (.30, .30), 9.41: (.30, .30), 11.10: (.30, .32)}; WEB, FL = .018, (.045, .070); WEBS = {2.40: .036, 3.25: .048, 5.02: .024, 5.39: .024, 7.73: .024, 9.41: .036, 11.10: .036}; STRH = lambda x: .070 if x > 10.2 else .095          # level top edge of each frame: under the bed or floor in the middle, further out


def polar(M, F, b, h, n=2):
    """Greatest shear in n glued rectangles b x h that carry a moment and a force."""
    J = n*b*h*(b*b+h*h)/12; return M*math.hypot(b, h)/2/J+F/(n*b*h)


def arch(out):
    p = print; L = {"upside down, %.1f kPa" % (P_OVER/1e3): lambda y, z, y2, z2: (0, -P_OVER*BAY*abs(y2-y)/math.hypot(y2-y, z2-z)) if min(z, z2) > 2.15 else (0, 0), "wave on the side, 10 kPa [A]": lambda y, z, y2, z2: (-10e3*BAY*abs(z2-z)/math.hypot(y2-y, z2-z), 0) if min(y, y2) > 0 and min(z, z2) > 1.46 else (0, 0)}; w = {}
    for n, f in L.items():
        r, u, nd = AR.solve(f); leg = [q for q in r if 1.47 < abs(q[3][0]) < 1.70 and 1.46 < q[3][1] < 1.95]; knee = [q for q in r if 1.6 < abs(q[3][0]) < 2.24 and 1.40 < q[3][1] < 1.46]; foot = [r[0], r[-1]]
        g = lambda S: (max(q[0] for q in S), max(q[1] for q in S)); w[n] = dict(leg=g(leg), knee=g(knee), foot=g(foot)); p("ARCH, %s: moment and push at the leg %.1f kNm %.1f kN | knee %.1f, %.1f | foot %.1f, %.1f" % (n, *[k/1e3 for q in w[n].values() for k in q]))
    M = max(v["leg"][0] for v in w.values()); N = max(v["leg"][1] for v in w.values()); out["arch"] = w; H = .11; p("JOINT at %.2f m: %.1f kNm and %.1f kN; timber of the leg itself x%.1f" % (JZ, M/1e3, N/1e3, FIR/(6*M/H**2/.10+N/H/.10))); out["joint"] = {}
    for n, t, s in (("plywood plates 12 mm", .012, PLYT), ("plywood plates 18 mm", .018, PLYT), ("aluminium plates 6 mm", .006, ALU), ("aluminium plates 8 mm", .008, ALU)):
        S = 6*M/(2*t*H*H)+N/(2*t*H); tau = polar(M, N, H, .40); lim = PLYR if "ply" in n else FLAP*.4; kg = 6*2*(.40+.48)*.11*t*(500 if "ply" in n else 2700); out["joint"][n] = (s/S, lim/tau); p("  %-24s both faces: %.0f MPa in the plate, x%.1f; glue on 110 x 400 mm %.2f MPa, x%.1f; six joints %.0f kg" % (n, S/1e6, s/S, tau/1e6, lim/tau, kg))
    r = [(sx*.03, sy*.15) for sx in (1, -1) for sy in (1, 0, -1)]; J = sum(a*a+b*b for a, b in r); f = max(math.hypot(M*b/J+N/6, M*a/J) for a, b in r); p("  bolts alone, glue ignored: 6 x M10 in each arm, %.1f kN each; bolt shear x%.1f, pressure on the timber %.0f MPa of 20 [A] (x%.1f)" % (f/1e3, 2*58e-6*300e6/f, f/(.010*.10)/1e6, 20/(f/(.010*.10)/1e6))); out["bolt"] = (f, 20/(f/(.010*.10)/1e6))
    Mf, Nf = [max(v["foot"][i] for v in w.values()) for i in (0, 1)]
    for n, b, h in (("as in loop 19", .10, .35), ("now", .15, .45)): t = polar(Mf, Nf, b, h); out["foot "+n] = PLYR/t; p("  FOOT %s, plywood gussets glued %.0f x %.0f mm on both faces: %.1f MPa, x%.1f on rolling shear" % (n, b*1e3, h*1e3, t/1e6, PLYR/t))


def shape(x):
    """Bottom frame with a level top edge, higher outside |y| = 0.85 m; up the bilge strips, 0.20 m deep there, 0.11 at the upper end."""
    q = C.section(x); e = q[2]; c = q[1]; ti, to = TOPZ[x]; k = min(1., max(0., (to-c[1])/(e[1]-c[1]))); yin = max(c[0]+(e[0]-c[0])*k-.28, .95); a = [(0, q[0][1]+.018), (c[0]-.01, c[1]+.022), (e[0]-.03, e[1])]; i = [(e[0]-.14, e[1])]+([(yin, to)] if e[1] > to+.02 else [(e[0]-.28, to)])+[(.90, to), (.80, ti), (0, ti)]; P = Polygon(a+i).buffer(0); return unary_union([P, scale(P, -1, 1, origin=(0, 0))]).buffer(0)


def frame(x):
    P = shape(x)
    for y in C.STR: P = P.difference(box(y-.024, -2, y+.024, C.zskin(x, y)+.021+STRH(x)))
    return max(C.polys(P), key=lambda q: q.area)


def fem(x, s, depth, flange, web, help_=False, notch=.095, prop=None, bilge=0.):
    """Half of the hull ring at x: V bottom, bilge strip, side up to the deck; held at the chines by the hull strips in their own plane and at the top by the deck. Even pressure on bottom and bilge strip. Returns the least strength over stress in flange and web shear."""
    q = C.section(x); P = [tuple(np.array(a)+(np.array(b)-a)*k) for a, b, n in ((q[0], q[1], 14), (q[1], q[2], 6), (q[2], q[3], 5)) for k in np.linspace(0, 1, n, endpoint=False)]+[q[3]]; N = len(P); K = np.zeros((3*N, 3*N)); F = np.zeros(3*N); el = []
    for i in range(N-1):
        a, b = np.array(P[i]), np.array(P[i+1]); m = (a+b)/2; h = depth(m, i); hp = .27*.018; A1, A2, A3 = flange[0]*flange[1], web*h, hp; ys = (h-flange[0]/2, h/2, -.009); A = A1+A2+A3; y0 = (A1*ys[0]+A2*ys[1]+A3*ys[2])/A; I = A1*(ys[0]-y0)**2+A2*(ys[1]-y0)**2+web*h**3/12+A3*(ys[2]-y0)**2
        d = b-a; L = math.hypot(*d); c, sn = d/L; E = 9e9; k = E*A/L; f = E*I/L**3; k6 = np.array([[k, 0, 0, -k, 0, 0], [0, 12*f, 6*f*L, 0, -12*f, 6*f*L], [0, 6*f*L, 4*f*L*L, 0, -6*f*L, 2*f*L*L]]); k6 = np.vstack([k6, -k6[0], -k6[1], [0, 6*f*L, 2*f*L*L, 0, -6*f*L, 4*f*L*L]]); T = np.zeros((6, 6)); R = np.array([[c, sn, 0], [-sn, c, 0], [0, 0, 1]]); T[:3, :3] = R; T[3:, 3:] = R
        D = np.arange(3*i, 3*i+6); K[np.ix_(D, D)] += T.T@k6@T; pr = P_BOT*s*L/2 if i < 20 else 0.
        for j in (i, i+1): F[3*j] += -sn*pr; F[3*j+1] += c*pr
        el.append((D, k6, T, h, I, y0, A, m, i))
    for j, a, b_ in () if not help_ else ((14, q[1], q[2]), (20, q[2], q[3])): d = np.subtract(b_, a); d = d/np.hypot(*d); K[np.ix_([3*j, 3*j+1], [3*j, 3*j+1])] += 2e8*np.outer(d, d)          # the strips of the hull hold the frame along their own plane, not square to it
    if prop: j = int(np.argmin([abs(k[0]-prop) for k in P[:14]])); K[3*j+1, 3*j+1] += 2e8          # held up or down by a lengthwise web (loop 33)
    fix = [0, 2, 3*(N-1), 3*(N-1)+1]; fr = np.setdiff1d(np.arange(3*N), fix); u = np.zeros(3*N); u[fr] = np.linalg.solve(K[np.ix_(fr, fr)], F[fr]); w = dict(fl=9e9, sh=9e9, M=0, V=0)
    for D, k6, T, h, I, y0, A, m, i in el:
        if i >= 20: continue
        f = k6@(T@u[D]); M, V, N_ = max(abs(f[2]), abs(f[5])), abs(f[1]), abs(f[0]); st = M*max(h-y0, y0+.018)/I+N_/A; hn = h-(notch+.003 if i < 14 else bilge if i in (16, 17) else 0); tau = 1.3*V/(web*hn); w["fl"] = min(w["fl"], .55*FIR/st); w["sh"] = min(w["sh"], PLYV/tau); w["M"] = max(w["M"], M); w["V"] = max(w["V"], V)
    return w


def frames(out):
    p = print; p("BOTTOM FRAMES, %.0f kPa over the whole frame forward, half of it at the stern [A]; timber limit %.0f MPa (55%% of clear fir), plywood edge shear %.0f" % (P_BOT/1e3, .55*FIR/1e6, PLYV/1e6)); W = sorted(set(FRAMES) | {1.505, 4.146, 6.034, 6.78, 8.285, 10.2, 11.95}); out["frames"] = {}
    for x in FRAMES:
        i = W.index(x); s = (W[i+1]-W[i-1])/2*KL(x); ti, to = TOPZ[x]; old = lambda m, i: .20-.018 if i < 14 else .12; top = lambda y: ti if y < .85 else to; new = lambda m, i: max(.11, min(top(m[0])-m[1], .60)) if i < 14 else min(.45, max(.20-.09*max(0., (m[1]-to)/max(.05, C.section(x)[2][1]-to)), 1.44*(to-m[1]))); w = WEBS[x]; k = STRH(x); a, a2 = [fem(x, s, old, (.001, .001), WEB, q) for q in (False, True)]; b, b2 = [fem(x, s, new, FL, w, q, k) for q in (False, True)]; out["frames"][x] = (s, a["fl"], a["sh"], b["fl"], b["sh"], b["M"], b["V"], w, a2["fl"], a2["sh"], b2["fl"], b2["sh"]); p("  %.2f m, factors without / with help from the hull strips: loop 31, 200 mm deep: bending x%.1f / %.1f, shear x%.1f / %.1f | now web %.0f mm, level top, timber edge 45 x 70: bending x%.1f / %.1f, shear x%.1f / %.1f" % (x, a["fl"], a2["fl"], a["sh"], a2["sh"], w*1e3, b["fl"], b2["fl"], b["sh"], b2["sh"]))
    import scow3 as S3; out["str"] = []
    for a, b in zip(W[:-1], W[1:]):
        k = STRH((a+b)/2)
        P = P_SLAM*KL((a+b)/2); L = b-a; q = []
        for wd in (.045, .060): st = S3.stringer(P, .30, L, wd, k, .018); q += [.55*FIR/1e6/st[0], FLAP/1e6/(st[1]*max(.3, 1-2*.113/L))]
        out["str"].append((a, b, *q)); p("  STRINGERS %5.2f to %5.2f m, %3.0f kPa: %.0f mm high: 45 wide bending x%.1f, shear x%.1f | 60 wide bending x%.1f, shear x%.1f" % (a, b, P/1e3, k*1e3, *q))
    R = P_SLAM*.30*.90/2; p("  STRINGER END in a frame notch: bears on 45 x 18 mm, %.0f MPa (too much for fir across the grain, about 8 [A]); with a cleat 45 x 95 mm glued to the frame each side, %.1f MPa in the glue" % (R/(.045*.018)/1e6, R/(2*.095*.095)/1e6))


def turning(out, kg=2095.):
    p = print; k = 1.5; W = kg*G*k; B, H, Lh = 4.4, 1.75, 8.285-4.146; T = W/4*4.0; A = 4.4*1.45; q = T/(2*A); V = q*4.4; p("TURNING, %.0f kg, x%.1f for jerks: two belly slings at the walls 4.15 and 8.29 m, %.0f kN each; one corner hanging back twists the hull with %.0f kNm" % (kg, k, W/2/1e3, T/1e3)); bay = 2.07; d = math.hypot(4.4, bay); D = V*d/4.4; p("  open top: shear round the hull %.1f kN/m, %.1f kN across the opening; crossed straps in bays of %.1f m: %.1f kN in a strap" % (q/1e3, V/1e3, bay, D/1e3))
    C_ = V+W/2*.5; I = lambda a, b: a*b**3/12; Pc = lambda a, b, L: pi**2*10e9*I(a, b)/L**2; p("  cross beams between the deck edges: %.1f kN with half the sling pull squeezing; 95 x 95 mm, 4.4 m long, buckles at %.0f kN (x%.1f); 45 x 95 flat at %.0f kN" % (C_/1e3, Pc(.095, .095, 4.4)/1e3, Pc(.095, .095, 4.4)/C_, Pc(.095, .045, 4.4)/1e3)); out["turn"] = (W/2, T, D, C_, Pc(.095, .095, 4.4)/C_)
    m = kg/12*G*k; M = m*3.9**2/2; p("  ends beyond the slings: %.0f kNm in the hull, under 2 MPa in the shell" % (M/1e3)); p("  jig 1.0 m higher instead, arches whole: hull bottom %.1f m above the floor instead of %.1f; about 100 kg more to turn" % (1.6+.585+1.0, 1.6+.585))


KG = [("aluminium plates and bolts at six arch joints", 6*2*.88*.11*.008*2700+6*12*.09), ("larger gussets at the arch feet, solid filling in the arch legs", 12.), ("stringers 60 mm wide forward of 4.15 m", 10*2.5*.015*.095*500), ("bottom frames, more than the 136 kg allowed", None)]


def cutting(out):
    p = print; it, b, P0 = C.boat(); C.FRAMES = FRAMES; C.frame = frame; P, J = C.parts(b); keep = [q for q in P if q[1] != "arch side, pieces"]; r = C.part("arch 1"); x0, y0, x1, y1 = r.bounds; mid = (x0+x1)/2; foot_low = not r.intersects(box(mid-.05, y0, mid+.05, y0+.05)); z = JZ-.354; ys = y0+z if foot_low else y1-z; lo = box(x0-1, y0-1, x1+1, ys) if foot_low else box(x0-1, ys, x1+1, y1+1); up = r.difference(lo); R = [q for q in C.polys(r.intersection(lo).intersection(box(x0-1, -9, mid, 9)))]+[q for a, c in ((x0-1, x0+1.55), (x0+1.45, mid+.05)) for q in C.polys(up.intersection(box(a, -9, c, 9)))]; P = [k for q in keep for k in ([q] if not q[1].startswith('bottom frame') else [(*q[:2], .012, q[3], q[4]*int(round(out['frames'][float(q[1].split()[3])][7]/.012)))] if out['frames'][float(q[1].split()[3])][7] > .018 else [q])]+[("frames", "arch side, pieces", .012, C.turn(q, 90) if q.bounds[3]-q.bounds[1] > 1.21 else q, 12) for q in R]
    N = C.plan(P, 1); n = {("%g" % (t*1e3)): len(S) for t, S in N.items()}; out["sheets"] = n; f = [q for q in P if q[1].startswith("bottom frame")]; a = sum(q[3].area*q[4] for q in f); kg = sum(q[3].area*q[4]*q[2] for q in f)*500+sum(C.halves(frame(x), .018)[k].area for x in FRAMES for k in (0, 1))+len(FRAMES)*2.9*FL[0]*FL[1]*500+len(FRAMES)*20*.095*.045*.06*500; out["fkg"] = kg; p("CUTTING PLAN again: %d pieces, sheets %s = %d (loop 31: 142); bottom frames %.1f m2 of plywood in all layers, %.0f kg with their timber edges and cleats (136 allowed)" % (sum(q[4] for q in P), n, sum(n.values()), a, kg)); C.check(P, N); C.dxf(N, os.path.join(HERE, "scow_39ft_cutting_plan_v8b.dxf")); return P, N, it


def report():
    p = print; out = {}; arch(out); frames(out); turning(out); P, N, it = cutting(out); import scow30 as Q; _, Z, W = Q.boat(); add = KG[0][1]+KG[1][1]+KG[2][1]+max(0, out["fkg"]-136); i2 = [((*k[:5], k[5]+.12) if k[1].startswith(("battery", "fresh water")) else k) for k in it]+[("systems", "loop 30 items, sills as measured", 102., 6.2, 0, .1), ("cabin", "loop 32: arch joints, feet, frames", add, 6.2, 0, .6)]; p("ADDED %.0f kg before growth:" % add, {a: round(b if b else out["fkg"]-136, 1) for a, b in KG}); s = Z.show2("LOOP 32", i2); out["weight"] = s["m"]; json.dump(out, open(os.path.join(HERE, "scow32_out.json"), "w"), default=float); return out, P, N


if __name__ == "__main__": report()
