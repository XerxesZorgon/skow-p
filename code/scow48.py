"""Scow loop 48: second whole-boat check. Every load that follows the boat's weight or stability redone at today's weight; loads never checked before (lifting out, gybe, hull bending by the rig, guard rails); keels raised.
Own design, study only: NOT for construction. Run: python scow48.py. Needs scow47.py, scow27.py, scow20.py, scow26.py and the files they need. SI units; [A] = assumed, [S] = published."""
import contextlib, inspect, io, json, math, os
import numpy as np
import scow47 as S47, scow27 as M27, scow26 as Z26, scow20 as J20, scow19 as L19, scow18 as W, scow9 as K9
HERE = os.path.dirname(os.path.abspath(__file__)); G, KN, pi = 9.81, .514444, math.pi
MORE = [("deck gear", "guard rails: 14 posts, bow rails, two wires a side, pads", 51., 4.6, 0, 1.85), ("systems", "three fire extinguishers, fire blanket", 10., 6.5, 0, .9), ("deck gear", "harness lines and eyes", 4., 5., 0, 1.6)]
def p(*a): print(*a, flush=True)


def state(out):
    """Item list of loop 47, caught on its way through scow18; then this loop's parts."""
    old, seen = W.total, []
    W.total = lambda r, grow=1.08: (seen.append(list(r)), old(r, grow))[1]
    with contextlib.redirect_stdout(io.StringIO()): S47.report() if False else S47.weight(dict(lap=json.load(open(os.path.join(HERE, "scow47_out.json")))["lap"], rigd=json.load(open(os.path.join(HERE, "scow47_out.json")))["rigd"], cabd=json.load(open(os.path.join(HERE, "scow47_out.json")))["cabd"]))
    W.total = old; m47 = json.load(open(os.path.join(HERE, "scow47_out.json")))["res"]["LOOP 47"]; c = [q for q in seen if abs(old(q)[0]-m47) < .01]; assert c, [old(q)[0] for q in seen]
    it = c[0]; new = it+MORE; r = {}
    for n, l, up in (("LOOP 47", it, 0), ("LOOP 48, with rails and extinguishers", new, 0), ("LOOP 48, keels raised", new, 1)): r[n] = W.float_(*(Z26.raised(l) if up else W.total(l))); W.show(n, r[n])
    out["state"] = {n: dict(m=s["m"], bow=s["bow"], stern=s["stern"], xg=s["xg"], zg=s["zg"], zero=s["zero"], gz={str(k): v for k, v in s["gz"].items()}) for n, s in r.items()}; return list(r.values()), new


def keel(s, out):
    w = dict(W.Q_["w"], m=s["m"], me=s["me"], ke=s["ke"], xg=s["xg"], xe=s["xe"]); b = W.Q_["b"]; q, rm = K9.keel_cases(b, w); P = {n: K9.keel_check(c) for n, c in q.items()}; c = P["tip stuck, boat pushed sideways"]; side = q["tip stuck, boat pushed sideways"][0]; f = c["top"]/145e3; out["keel_f"] = f
    p("KEELS at %.0f kg, greatest righting moment %.0f kNm: tip stuck %.1f kN, %.1f kNm at the skin, pads %.0f and %.0f kN (loop 20: 36, 81, 145, 180), so x%.2f on every part they load" % (s["m"], rm/1e3, side/1e3, c["M"]/1e3, c["top"]/1e3, c["low"]/1e3, f)); r = []; wd, d, t, tw = K9.K["box"]; bb = wd-2*tw
    for n, tt, mm in (("fin box face at the skin, buckling", t, c["M"]), ("fin box face beyond the step, buckling", J20.FACE, side*(K9.K["end"]-J20.STEP))): r.append((n, J20.buckle(tt, bb)[1]/(mm/K9.box_section(wd, d, tt, tw)[0]), "once"))
    r += [("fin steel, yield", 460e6/c["fin"], "once"), ("steel rail behind the top pads, yield", 460e6/K9.rail(c["top"])[0], "once"), ("slot edge, crushing", 20/(c["low"]/(.33*.054)/1e6), ""), ("strap to frame, glue", 4/(c["top"]/2/(.4*.09)/1e6), ""), ("frame web beside the case", 8/(c["top"]/2/(.6*.036)/1e6), ""), ("doubler, shear behind the pad", 8/(c["low"]/2/(2*.35*.054)/1e6), ""), ("strap 4 mm, tension", 460/(c["top"]/2/(.12*.004)/1e6), "")]
    g = P["grounding, keel swings back"]; dr = P["dropped on one tip, x1.5"]; r += [("shaft when the keel swings back, yield", 460e6/g["shaft"], "once"), ("shaft, boat dropped on one keel", 460e6/dr["shaft"], "once"), ("bearing block glue, dropped on one keel", 4/(dr["pin"]/2/.06/1e6), "once")]
    for n, x, k in r: p("  %-46s x%.1f%s" % (n, x, "  rare case, needs 1" if k else ""))
    out["keel"] = r; o = {}; Z26.stuck(s["m"], o); out["stuck"] = o; h = K9.grounding(w, 7); out["ground"] = h; p("  running aground at 7 kn on one keel: %.0f kJ, the folding keel takes %.0f kJ and stops the boat from %.1f kn; the rest hits at %.1f kn" % (h["energy"]/1e3, h["taken"]/1e3, h["vstop"], math.sqrt(max(0, 7**2-h["vstop"]**2))))


def rig(s, out):
    k = max(s["gz"].values()), s["gz"][18], s["gz"][30]; src = inspect.getsource(M27.case); a = [("68e3", "%fe3" % k[1]), ("109e3", "%fe3" % k[0]), ("93e3", "%fe3" % k[2])]
    for x, y in a: assert src.count(x) == 1; src = src.replace(x, y)
    L = S47.PROFILES["8, 10, then 7 above 14.0 m, 5 above the shrouds"]; si = inspect.getsource(M27.Mast.__init__); si = "\n".join(l[4:] if l.startswith("    ") else l for l in si.replace("np.where((zm > MID[0]) & (zm < MID[1]), mid or t, t)", "PROF(zm)").split("\n")); d = dict(vars(M27), PROF=lambda z: np.select([z < b for b, _ in L[:-1]], [t for _, t in L[:-1]], L[-1][1])); exec(si, d); exec(src, d); T = type("T", (M27.Mast,), dict(__init__=d["__init__"])); m = T(**M27.PAR); m.sh, m.fo = 14, 12; M27.case, keep = d["case"], M27.case; r = {}; p("RIG, righting moment %.0f / %.0f / %.0f kNm at 18, 30 deg and the most (loop 27: 68, 93, 109)" % (k[1], k[2], k[0]))
    for n in M27.CASES: q = m.solve(*M27.case(m, n)); f = M27.fail(m, n); r[n] = dict(P=q["P"]/1e3, sh=max(q["T"][:2])/1e3, fo=q["T"][2]/1e3, x=f[0], why=f[1], side=math.hypot(q["heelx"], q["heely"])/1e3); p("  %-36s x%.2f %-13s foot %4.0f kN, sideways %.1f | shroud %4.1f | forestay %4.1f kN" % (n, f[0], f[1], r[n]["P"], r[n]["side"], r[n]["sh"], r[n]["fo"]))
    M27.case = keep; P, sh, fo, sd = [max(v[a] for v in r.values()) for a in ("P", "sh", "fo", "side")]; out["rig"] = r; c = [("shroud wire", 131/sh), ("forestay wire", 104/fo), ("chainplate strap", 4.9*41.5/sh), ("chainplate bolts in the frame", 3.6*41.5/sh), ("post in the saloon, buckling", 3.9*118/P), ("step beam and frame at 5.02 m", 2.0*118/P), ("aluminium foot of the post", 3.0*118/P), ("forestay webs in the bow", 2.1*38.8/fo), ("foot block and cheeks 0.10 m above the roof, sideways", 240e6/(sd*1e3*.10/2/(.48*.014**2/6)))]; out["rigp"] = c; [p("  %-44s x%.1f" % q) for q in c]; out["max"] = (P, sh, fo, sd)
    # hull as a beam between forestay, mast foot and shrouds
    A = [(3.0*.018, -.30, 0), (2*.9*.018, .0, .6), (2*1.1*.012, .95, 1.1), (2*.55*.012, 1.5, 0)]; a = sum(q[0] for q in A); z = sum(q[0]*q[1] for q in A)/a; I = sum(q[0]*((q[1]-z)**2+q[2]**2/12) for q in A); M = fo*1e3*4.8; so, su = M*(1.51-z)/I, M*(z+.31)/I; out["girder"] = 15e6/so; p("HULL AS A BEAM, forestay %.0f kN pulls the bow up 4.8 m ahead of the mast: %.0f kNm (water and weight left out); side decks squeezed with %.1f MPa of 15 [A], bottom pulled with %.1f: x%.1f; cabin and foredeck left out" % (fo, M/1e3, so/1e6, su/1e6, 15e6/so))
    # raising with the mast of loop 47
    import scow22 as S; b = json.load(open(os.path.join(HERE, "scow47_out.json")))["mast"]["8, 10, then 7 above 14.0 m, 5 above the shrouds"]; pin0, par0 = S.PIN, S.PARTS; S.PIN = np.array([5.09, 2.90]); S.PARTS = [("mast tube and fittings", b[0]+25, (b[0]*(b[1]-2.9)+25*7.6)/(b[0]+25)), par0[1], par0[2]]; q = S.lift(0); S.PIN, S.PARTS = pin0, par0; h = M27.old_w(q["F"]); out["raise"] = (q["M"]/1e3, h, 1.5*h); p("RAISING the mast: moment %.1f kNm, rope at the winch %.2f kN, %.2f in a wake; the winch works at 3.1 (x%.1f)" % (q["M"]/1e3, h, 1.5*h, 3.1/1.5/h))


def gybe(out):
    """Boom swings right across with no preventer and is stopped by the shroud."""
    top, bot = np.array([4.95, 0, 16.74]), np.array([6.09, 2.27, 1.51]); f = (3.19-1.51)/(top[2]-bot[2]); c = bot+f*(top-bot); r = math.hypot(c[0]-4.95, c[1]); L = 5.35; mb = 46/L; I = mb*L**3/3+40*(.45*L)**2; ls = np.linalg.norm(top-bot); a, b = f*ls, (1-f)*ls; EA = M27.area(14)*M27.EW; Zb = 110e-6
    p("GYBE without a preventer: boom meets the shroud %.2f m from the mast; boom and sail turn with %.0f kg m2" % (r, I)); out["gybe"] = []
    for w in (1., 1.5, 1.9):
        E = .5*I*w*w; x = np.linspace(0, 1, 4001); T = 40e3+EA*(np.sqrt(a*a+x*x)+np.sqrt(b*b+x*x)-ls)/ls; F = T*(x/np.sqrt(a*a+x*x)+x/np.sqrt(b*b+x*x)); U = np.r_[0, np.cumsum((F[1:]+F[:-1])/2)*(x[1]-x[0])]-2e3*x; i = int(np.argmax(U > E)); al = F[i]*r/I; M = mb*al*((L**3-r**3)/3-r*(L*L-r*r)/2)+40*al*.45*L*max(0, .45*L-r); out["gybe"].append((w*L, E, T[i], F[i], M, 131e3/T[i], 240e6/(M/Zb))); p("  boom end at %4.1f m/s: %.1f kJ, shroud bends %.0f mm and pulls %.0f kN (x%.1f), blow %.0f kN, boom bent by %.1f kNm (x%.1f, section 110 cm3 [A])" % (w*L, E/1e3, x[i]*1e3, T[i]/1e3, 131e3/T[i], F[i]/1e3, M/1e3, 240e6/(M/Zb)))


def lift(s, out):
    """Two slings of a travel lift."""
    m = s["m"]-160; W_ = m*G; p("LIFTING OUT in two slings, %.0f kg without crew; 25%% for jerks [A]" % m); out["lift"] = []
    for x1, x2 in ((4.15, 9.41), (5.02, 9.41), (4.15, 8.29)): a = (x2-s["xg"])/(x2-x1); T = [1.25*W_*k/2 for k in (a, 1-a)]; Am = .55*.012+.45*(.018); out["lift"].append((x1, x2, T, 8e6/(max(T)/Am))); p("  slings at %.2f and %.2f m: %.0f and %.0f kN in each leg; topside below the windows and bilge strip sheared with %.1f MPa: x%.1f" % (x1, x2, T[0]/1e3, T[1]/1e3, max(T)/Am/1e6, 8e6/(max(T)/Am)))
    T = max(out["lift"][0][2]); R = 2*T*math.sin(math.radians(22.5)); Zp = .30*.018**2/6; out["corner"] = R; M = R*.9/8; p("  the sling presses each corner with %.0f kN; on a frame: %.1f MPa over 24 x 300 mm of plywood edge (x%.1f of 20); between frames 0.9 m apart the 18 mm skin alone would see %.0f MPa of about 40 (x%.1f)" % (R/1e3, R/(.024*.3)/1e6, 20/(R/(.024*.3)/1e6), M/Zp/1e6, 40/(M/Zp/1e6)))
    F = .75*W_/2; q = [("block in the top of the case, 0.25 x 0.30 m", 8/(F/.075/1e6)), ("glass tape at the foot of the case, 1 m each side", 1.9/(F/(2*2*.075*1.)/1e6))]; out["stop"] = q; p("  aground on the raised keels, three quarters of the weight on them [A], %.0f kN each: ram gives way at %.1f kN at the tip; needs a solid stop in the case: " % (F/1e3, 24/2.47)+"; ".join("%s x%.1f" % k for k in q))
    n = 6; p("  standing ashore on %d blocks of 300 x 300 mm under frames: %.0f kN each, %.2f MPa" % (n, W_/n/1e3, W_/n/.09/1e6))


def rails(out):
    """Posts and wires; a load at one post or between two is shared through the wires. Aluminium tube 48 x 4 mm, 5 mm stainless wire."""
    h, sp, d, t = .75, 2.1, .048, .004; I = pi/64*(d**4-(d-2*t)**4); Z = I/(d/2); k = 3*70e9*I/h**3; EA = .55*pi/4*.005**2*127e9; T0 = 500.; n = 7
    def solve(F, at_post):
        x = np.r_[0, np.arange(1, n)*sp, n*sp]; load = np.zeros(len(x)); j = 3
        if at_post: load[j] = F; kk = np.r_[1e9, np.full(n-1, k), 1e9]
        else: x = np.insert(x, j+1, x[j]+sp/2); load = np.zeros(len(x)); load[j+1] = F; kk = np.r_[1e9, np.full(n-1, k), 1e9]; kk = np.insert(kk, j+1, 0.)
        u = np.zeros(len(x)); T = T0; l = np.diff(x)
        for _ in range(3000):
            K = np.diag(kk).astype(float)
            for i, q in enumerate(l): g = T/q; K[i, i] += g; K[i+1, i+1] += g; K[i, i+1] -= g; K[i+1, i] -= g
            u = np.linalg.solve(K, load); Tn = T0+EA*(np.sqrt(l*l+np.diff(u)**2).sum()-x[-1])/x[-1]
            if abs(Tn-T) < .1: break
            T = .9*T+.1*Tn
        f = kk*u; f[[0, -1]] = 0; return max(abs(f)), T, max(abs(u))
    out["rails"] = []; p("GUARD RAILS: none drawn, listed or calculated before. Posts %.2f m high, %.1f m apart, aluminium tube 48 x 4 mm" % (h, sp))
    for F, n_ in ((890., "200 lb"), (1780., "400 lb")):
        for a in (True, False): f, T, u = solve(F, a); s = f*h/Z; out["rails"].append((n_, a, f, T, u, 240e6/s)); p("  %s %-18s post carries %4.0f N, %3.0f MPa (yields at 240: x%.1f), wire %.1f kN, moves %3.0f mm" % (n_, "on a post" if a else "between two posts", f, s/1e6, 240e6/s, T/1e3, u*1e3))
    M = max(q[2] for q in out["rails"])*h; p("  foot, %.2f kNm: bolts 120 mm apart pull %.1f kN; pad 200 x 200 x 18 mm under the deck over a half beam, washers 40 mm: plywood 30 mm sheared with %.1f MPa of 6 (x%.1f)" % (M/1e3, M/.12/1e3, M/.12/2/(pi*.04*.030)/1e6, 6/(M/.12/2/(pi*.04*.030)/1e6)))


def other(s, up, new, out):
    f = s["m"]/10166.; q = [("arch joint, boat on its roof", 2.2/f, 0), ("roof, boat on its roof", 1.9/f, 1), ("arch feet plates", 2.5/f, 0), ("arch leg timber at the foot", 1.5/f, 1)]; out["roof"] = q; p("BOAT ON ITS ROOF, load x%.3f since loop 32:" % f, "; ".join("%s x%.2f" % k[:2] for k in q))
    w = dict(W.Q_["w"], m=s["m"], me=s["me"], ke=s["ke"], xg=s["xg"], xe=s["xe"]); out["motor"] = {}
    for n, wind, wave in (("calm", 0, 1.), ("15 kn head wind", 15, 1.1), ("20 kn head wind, chop", 20, 1.4)): r = {v: float(J20.power(w, v, wind, wave)) for v in (3, 4, 5, 6)}; out["motor"][n] = r; p("MOTORING %-22s" % n, " | ".join("%d kn %.1f kW, %.0f nm" % (v, x, 33/x*v) for v, x in r.items()))
    p("SAILING:", W.sail(s)); g = up["gz"]; mx = max(g.values()); p("KEELS RAISED, wind on the side, mast up, no sails (27 m2 of hull and cabin at 1.0 m, 9 m2 of mast and wires at 9 m [A]):", "; ".join("%d kn: %.0f kNm of %.0f" % (v, .5*1.225*(v*KN)**2*1.1*(27*1.3+9*9.3)/1e3, mx) for v in (30, 45, 60))); out["up"] = mx
    a = .5*1.225*1.1; out["upsail"] = [(v, a*(v*KN)**2*(83.1*7.2+27*1.3)/1e3) for v in (15, 20, 25, 30)]; p("  the same with full sail set, squall from the side:", "; ".join("%d kn: %.0f kNm" % q for q in out["upsail"]))


def report():
    out = {}; (s7, s, up), new = state(out); keel(s, out); rig(s, out); gybe(out); lift(s, out); rails(out); other(s, up, new, out); json.dump(out, open(os.path.join(HERE, "scow48_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
