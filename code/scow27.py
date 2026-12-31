"""Scow loop 27: carbon mast without spreaders, shrouds, forestay, chainplates, mast foot.
Own design, study only: NOT for construction. Run: python scow27.py (needs scow26.py, scow22.py, scow23.py and their files). SI units; [A] = assumed, [S] = published.
Mast model: 3D beam with the squeezing effect of the load (second order), stays that only pull, tension set at the dock. Axes: x aft, y starboard, z up."""
import json, math, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); G, KN, pi = 9.81, .514444, math.pi
HEEL, PIN, HOUND, TOP, MX = 2.52, 2.90, 16.74, 18.64, 4.95
TACK = np.array([.15, 0, 1.75]); BOOM, LUFF, FOOT = 3.19, 15.1, 5.35; MAIN, JIB = 51.9, 31.2
E, LIM, RHO = 90e9, 350e6, 1600.            # stiffness of usual carbon mast laminate, 13 msi [S]; stress allowed in compression at failure [A]; density
WIRE = {10: (77.2, .495), 12: (104., .713), 14: (131., .971), 16: (176., 1.27)}; EW = 127e9; FILL = .76       # 1x19 stainless: least breaking load kN, kg/m; stiffness; share of metal [S]
MID = (5.5, 14.0)                                                                       # the wall is thicker between these heights
PAR = dict(d=.28, t=.008, mid=.010, shroud=14, fore=12, cx=6.09, pre=.15)


def area(mm): return FILL*pi/4*(mm/1e3)**2


class Mast:
    def __init__(s, d=.28, t=.008, mid=None, shroud=14, fore=12, cx=6.09, pre=.15, back=False, n=40, clamp=False):
        s.fix = [0, 2, 4, 6] if clamp else [0, 2]          # clamp: heel and pin both tight; otherwise the heel rocks on its block and the pin sits in a slot
        s.d, s.t = d, t; s.z = np.unique(np.r_[HEEL, PIN, np.linspace(PIN, HOUND, n), np.linspace(HOUND, TOP, 6)]); zm = (s.z[1:]+s.z[:-1])/2; w_ = np.where((zm > MID[0]) & (zm < MID[1]), mid or t, t); s.I = pi/64*(d**4-(d-2*w_)**4); s.A = pi/4*(d*d-(d-2*w_)**2); s.kg = float((s.A*np.diff(s.z)).sum()*RHO); s.n = len(s.z); s.h = int(np.argmin(abs(s.z-HOUND)))
        c = lambda y: np.array([cx, y, 1.51]); tp = np.array([MX, 0, HOUND]); s.st = [("shroud port", c(-2.27), area(shroud)*EW), ("shroud starboard", c(2.27), area(shroud)*EW), ("forestay", TACK, area(fore)*EW)]
        s.u = [(a-tp)/np.linalg.norm(a-tp) for _, a, _ in s.st]; s.L = [np.linalg.norm(a-tp) for _, a, _ in s.st]; T0 = pre*WIRE[shroud][0]*1e3; s.T0 = [T0, T0, -2*T0*s.u[0][0]/s.u[2][0]]
        if back: a = np.array([11.6, 0, 1.5]); q = np.array([MX, 0, TOP]); s.back = ((a-q)/np.linalg.norm(a-q), back)
        else: s.back = None

    def solve(s, F, down, its=60):
        """F: side loads (n, 3) on the nodes; down: extra squeeze at each node (halyards inside the mast). Returns shift, stress, stay tensions or None when it runs away."""
        n = s.n; EIe, l = E*s.I, np.diff(s.z); T = list(s.T0); u = np.zeros((n, 4)); on = [True]*3; base = -sum(t*k[2] for t, k in zip(s.T0, s.u))
        for it in range(its):
            P = np.zeros(n-1); v = -F[:, 2]+down; v = v.copy(); v[s.h] += -sum(t*k[2] for t, k in zip(T, s.u))
            if s.back: v[-1] += -s.back[1]*s.back[0][2]
            P = np.cumsum(v[::-1])[::-1][1:]; r = []; ok = True
            K = np.zeros((4*n, 4*n)); f = np.zeros(4*n)
            for e in range(n-1):
                L = l[e]; EI = EIe[e]; k = EI/L**3*np.array([[12, 6*L, -12, 6*L], [6*L, 4*L*L, -6*L, 2*L*L], [-12, -6*L, 12, -6*L], [6*L, 2*L*L, -6*L, 4*L*L]]); g = -P[e]/30/L*np.array([[36, 3*L, -36, 3*L], [3*L, 4*L*L, -3*L, -L*L], [-36, -3*L, 36, -3*L], [3*L, -L*L, -3*L, 4*L*L]])
                for q in (0, 1): ix = [4*e+2*q, 4*e+2*q+1, 4*e+4+2*q, 4*e+5+2*q]; K[np.ix_(ix, ix)] += k+g
            for q in (0, 1): f[2*q::4] += F[:, q]
            for (nm, a, EA), k, L, T0 in zip(s.st, s.u, s.L, s.T0):
                i = s.st.index((nm, a, EA)); act = on[i]; ih = [4*s.h, 4*s.h+2]; kk = k[:2]
                if act: K[np.ix_(ih, ih)] += EA/L*np.outer(kk, kk)+T[i]/L*(np.eye(2)-np.outer(kk, kk)); f[ih] += T0*kk
            if s.back: it_ = [4*(n-1), 4*(n-1)+2]; f[it_] += s.back[1]*s.back[0][:2]
            fix = s.fix; free = np.setdiff1d(np.arange(4*n), fix); w = np.linalg.eigvalsh(K[np.ix_(free, free)])[0]
            if w <= 0: return None
            x = np.zeros(4*n); x[free] = np.linalg.solve(K[np.ix_(free, free)], f[free]); u = x.reshape(n, 4); d = u[s.h][[0, 2]]; new = [max(0., T0+EA/L*(-(k[:2]@d))) for (_, _, EA), k, L, T0 in zip(s.st, s.u, s.L, s.T0)]
            now = [t > 0 for t in new]
            if now == on and max(abs(a-b) for a, b in zip(new, T)) < 5: T = new; break
            on = now if it < 40 else on                 # a slack stay is left out altogether
            T = [.5*a+.5*b for a, b in zip(new, T)]
        M = np.zeros((n, 2))
        for e in range(n-1):
            L = l[e]; EI = EIe[e]
            for q in (0, 1): a = u[e, 2*q:2*q+2]; b = u[e+1, 2*q:2*q+2]; m1 = EI/L**2*(-6*a[0]-4*L*a[1]+6*b[0]-2*L*b[1]); m2 = EI/L**2*(6*a[0]+2*L*a[1]-6*b[0]+4*L*b[1]); M[e, q] = max(M[e, q], abs(m1)); M[e+1, q] = max(M[e+1, q], abs(m2))
        Mr = np.hypot(*M.T); sA, sI = np.minimum(np.r_[s.A, s.A[-1]], np.r_[s.A[0], s.A]), np.minimum(np.r_[s.I, s.I[-1]], np.r_[s.I[0], s.I]); sig = np.r_[P, P[-1]]/sA+Mr*s.d/2/sI; R = K@u.reshape(-1)-f; return dict(u=u, sig=sig, max=sig.max(), at=s.z[sig.argmax()], T=T, P=P[0], bend=np.hypot(u[:, 0], u[:, 2]).max(), M=Mr.max(), pinx=R[4], piny=R[6], heelx=R[0], heely=R[2])


def case(m, n):
    """Loads of the sails on the mast. Sail push set so that it heels the boat with the moment given."""
    z = m.z; F = np.zeros((m.n, 3)); dn = np.zeros(m.n); w = np.gradient(z)
    def main(side, luff, leech, halyard, back=2.0):
        hd = BOOM+luff; i = int(np.argmin(abs(z-hd))); c = np.clip(1-(z-BOOM)/luff*.75, 0, 1)*(z >= BOOM)*(z <= hd); c = c*w; c /= c.sum(); F[:, 1] += .6*side*c; F[:, 0] += .6*side*c*back; a = math.atan(FOOT*.97/luff); F[i, 1] += .2*side; F[i, 0] += leech*math.sin(a); F[i, 2] -= halyard; dn[i] += halyard; j = int(np.argmin(abs(z-BOOM))); F[j, 1] += .1*side; F[j, 0] -= .5*leech*math.sin(a)+.6*side*back*.3
    def jib(side, halyard, share=1.): F[m.h, 1] += .38*side; F[m.h, 2] -= halyard; dn[m.h] += halyard
    if n in ("full sail, 18 deg", "full sail, knocked flat by a gust"): S = {"f": 68e3, "k": 109e3}["f" if "18" in n else "k"]/9.4; main(.64*S, LUFF, 7.5e3*S/7.2e3, 11e3*max(1, S/9e3)); jib(.36*S, 6e3)
    elif n == "third reef, 35 kn, gust": S = 93e3/7.0; main(.70*S, LUFF-6.6, 9e3, 12e3); jib(.30*S, 6e3)
    elif n == "jib alone, wind behind": F[m.h] += np.array([-5.0e3, 1.0e3, 0]); jib(0, 6e3)
    elif n == "running, mainsail only": main(0, LUFF, 5e3, 9e3); c = np.clip(1-(z-BOOM)/LUFF*.75, 0, 1)*(z >= BOOM)*(z <= BOOM+LUFF)*w; F[:, 0] -= 5.5e3*c/c.sum()
    elif n == "no sails, rolling 25 deg each way": th = math.radians(25); om = 2*pi/3.5; g = np.interp(z, (z[1:]+z[:-1])/2, m.A)*RHO+4.; F[:, 1] += g*w*(G*math.sin(th)+om*om*th*z); F[:, 2] -= g*w*G
    return F, dn


CASES = ("full sail, 18 deg", "full sail, knocked flat by a gust", "third reef, 35 kn, gust", "jib alone, wind behind", "running, mainsail only", "no sails, rolling 25 deg each way")


def fail(m, n):
    """How many times the sail load before the mast bends away, passes its stress limit or a stay breaks."""
    F, dn = case(m, n); lo, hi = 0., 8.; why = ""
    for _ in range(14):
        k = (lo+hi)/2; r = m.solve(F*k, dn*k)
        bad = "bends away" if r is None or r["bend"] > 1.5 else "wall crushes" if r["max"] > LIM else "stay breaks" if any(t > 1e3*WIRE[q][0] for t, q in zip(r["T"], (m.sh, m.sh, m.fo))) else ""
        if bad: hi, why = k, bad
        else: lo = k
    return lo, why


def mk(**k): q = dict(PAR, **k); m = Mast(**q); m.sh, m.fo = q["shroud"], q["fore"]; return m


def check():
    """Straight pinned column against Euler's formula."""
    m = mk(); L = HOUND-PIN; return pi**2*E*m.I[0]/L**2


def rest(out):
    """Loads of the chosen rig, stays, chainplates, foot; lowering gear with the heavier mast; weight and stability."""
    p = print; m = mk(); p("CHOSEN: carbon tube 280 mm, wall 8 mm, 10 mm from %.1f to %.1f m above water: %.0f kg bare" % (*MID, m.kg)); worst = [0, 0, 0]; row = {}
    for n in CASES:
        r = m.solve(*case(m, n)); T = [t/1e3 for t in r["T"]]; row[n] = dict(P=r["P"]/1e3, T=T, bend=r["bend"], sig=r["max"]/1e6, fwd=r["u"][m.h][0], side=r["u"][m.h][2]); worst = [max(worst[0], r["P"]/1e3), max(worst[1], *T[:2]), max(worst[2], T[2])]
        p("  %-36s foot %4.0f kN | shrouds %4.1f / %4.1f, forestay %4.1f kN | bends %3.0f mm, at the shrouds %+4.0f mm fore-aft, %+4.0f sideways | %3.0f MPa" % (n, r["P"]/1e3, *T, 1e3*r["bend"], 1e3*r["u"][m.h][0], 1e3*r["u"][m.h][2], r["max"]/1e6))
    P, Ts, Tf = worst; out["row"] = row; out["worst"] = worst; p("STAYS: shroud 14 mm wire breaks at 131 kN: x%.1f; forestay 12 mm at 104: x%.1f" % (131/Ts, 104/Tf))
    a = .06*.010-.021*.010; p("CHAINPLATE at %.0f kN: strap 60 x 10 mm stainless, M20 pin: %.0f MPa of 520 at break (x%.1f); eight M12 bolts through the 45 mm frame: %.1f MPa along the grain of about 35 [A] (x%.1f); pull into the hull side below the windows, 12 + 12 mm plywood: %.1f MPa in shear of 8 [A] (x%.1f)" % (Ts, Ts*1e3/a/1e6, 520/(Ts*1e3/a/1e6), Ts*1e3/(8*.012*.045)/1e6, 35/(Ts*1e3/(8*.012*.045)/1e6), Ts*1e3/(2*.6*.024)/1e6, 8/(Ts*1e3/(2*.6*.024)/1e6)))
    Ap = pi/4*(.110**2-.098**2); Ip = pi/64*(.110**4-.098**4); p("MAST FOOT at %.0f kN: post in the saloon 110 x 6 mm aluminium %.0f MPa, buckles at %.0f kN (x%.1f); plywood under the foot plate, 0.30 x 0.30 m, %.1f MPa" % (P, P*1e3/Ap/1e6, pi**2*70e9*Ip/4/1e3, pi**2*70e9*Ip/4/1e3/P, P*1e3/.09/1e6))
    r = [fail(mk(), CASES[k]) for k in (1, 2)]; h = []
    for k in (1, 2): m2 = mk(); F, dn = case(m2, CASES[k]); lo, hi = 0, 8.; h.append(lockfail(m2, F))
    p("  with locks at the masthead that take the halyard pull off the tube: x%.1f knocked flat, x%.1f third reef (without: x%.1f, x%.1f)" % (*h, r[0][0], r[1][0])); out["lock"] = h
    fit = 25.; mast = m.kg+fit; import scow22 as S, scow23 as R; old = S.lift(0)
    S.PIN = np.array([5.09, 2.90]); S.PARTS = [("mast tube and fittings", mast, 7.6), S.PARTS[1], S.PARTS[2]]; q = S.lift(0); p("RAISING: moment %.1f kNm (was %.1f), tackle %.1f kN (%.1f), rope at the winch %.2f kN steady, %.2f in a wake; winch works at 3.1; pin %.1f kN" % (q["M"]/1e3, old["M"]/1e3, q["F"]/1e3, old["F"]/1e3, old_w(q["F"]), old_w(q["F"])*1.5, q["pin"]/1e3)); out["lift"] = (q["M"]/1e3, q["F"]/1e3)
    g = q["pin"]*1.5; b = 1.5*q["pin"]/2*.44/(.48*.022**2/6)/50; p("  cheeks 22 mm: pin bearing %.0f MPa" % (g/2/(.040*.022)/1e6))
    R.PINX = 5.09
    for j in (True, False): mm, x = R.balance(j); a, f = R.loads(11.75, 0, j); p("ROLLERS, %s: %.0f kg, balance %.2f m from the bow; stern rollers %.0f kg, heel lifts with %.0f kg" % ("jib on" if j else "jib off", mm, x, a, -f)); out["roll%d" % j] = (mm, x, a, -f)
    # ---- weight
    import scow26 as Z, scow18 as W, scow14; W.Q_["wp"] = scow14.waterplane(); W.setup(); it = Z.boat(); add = [k for k in Z.ADDS if "carbon mast" not in k[0] and "corner pane" not in k[0] and "chainplates" not in k[0]]
    add += [("carbon mast instead of 160 kg", "rig", mast-160, 5., 0, 10.5), ("chainplates, straps and pads", "rig", 17., 6.09, 0, .9), ("wider rollers and mast foot", "deck gear", 5., 7., 0, 2.6)]; cut = [k for k in Z.CUTS if k[0] != "no watermaker"]
    new = [((*k[:4], 1.8, k[5]) if "tools" in k[1] else k) for k in it+[(g, n, m_, x, y, z) for n, g, m_, x, y, z in add]+[(g, "less: "+n, -m_, x, y, z) for n, g, m_, x, y, z, _ in cut]]; s = Z.show2("LOOP 27", new); W.show("  keels raised", W.float_(*Z.raised(new))); out["weight"] = s["m"]; out["gz"] = {str(k): v for k, v in s["gz"].items()}; out["zero"] = s["zero"]; p("  added:", {k[0]: round(k[2]) for k in add}, "| taken out:", {k[0]: k[2] for k in cut})
    json.dump(out, open(os.path.join(HERE, "scow27_out.json"), "w"), default=float)


def old_w(F):
    import scow22 as S; return F/1e3/S.FALL*1.22


def lockfail(m, F):
    lo, hi = 0., 8.
    for _ in range(12):
        k = (lo+hi)/2; r = m.solve(F*k, np.zeros(m.n))
        if r is None or r["bend"] > 1.5 or r["max"] > LIM: hi = k
        else: lo = k
    return lo


def report():
    p = print; out = {}; p("WHICH TUBE: times the load before failure, by case; bare tube weight for 16.2 m")
    for d, t, mid in ((.20, .008, None), (.25, .008, None), (.28, .008, None), (.28, .008, .010), (.28, .010, None), (.30, .008, None)):
        m = mk(d=d, t=t, mid=mid); r = [fail(m, n) for n in CASES]; p("  %.0f x %.0f mm%s %4.0f kg: " % (d*1e3, t*1e3, ", %.0f in the middle" % (mid*1e3) if mid else "", m.kg)+" | ".join("%.1f %s" % q for q in r)); out["%d/%d/%d" % (d*1e3, t*1e3, (mid or 0)*1e3)] = r
    p("WHERE THE SHROUDS STAND (chosen tube)")
    for cx in (5.60, 6.09, 6.79): r = [fail(mk(cx=cx), n) for n in CASES]; p("  %.2f m: " % cx+" | ".join("%.1f %s" % q for q in r)); out["cx%.2f" % cx] = r
    p("HOW TIGHT AT THE DOCK, share of breaking load")
    for pre in (.10, .15, .20, .25): r = [fail(mk(pre=pre), n) for n in CASES]; q = [mk(pre=pre).solve(*case(mk(pre=pre), n)) for n in CASES]; p("  %.0f%% = %.1f kN: " % (100*pre, pre*131)+" | ".join("%.1f %s" % k for k in r)+" | forestay at the dock %.1f, upwind %.1f kN; slack-side shroud at 18 deg %.1f kN" % (mk(pre=pre).T0[2]/1e3, q[0]["T"][2]/1e3, min(q[0]["T"][:2])/1e3))
    r = [fail(mk(cx=6.09, back=6e3), n) for n in CASES]; p("WITH A LOOSE BACKSTAY at 6 kN to the stern: "+" | ".join("%.1f %s" % q for q in r)); out["back"] = r
    json.dump(out, open(os.path.join(HERE, "scow27_mast.json"), "w")); return out


if __name__ == "__main__": rest(report())
