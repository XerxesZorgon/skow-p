"""Scow loop 40: the flooded boat in waves, and a cockpit filled by a breaking wave.
Design study, NOT for construction. [A] = assumed. Level-water part: scow29's lost-buoyancy method with waves added; motions: closed formulas for heave and pitch of a box-shaped hull
(Jensen, Mansour and Olsen 2004), roll as one damped spring, water inside a cabin as the first sloshing wave of a rectangular tank."""
import contextlib, io, json, math, os
import numpy as np
import scow29 as D, scow39 as R
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, pi, p = 9.81, 1025., math.pi, print
DAMP = 1.; FL, SILL = .35, .55; WELL = (8.33, 11.93, 1.5); FOAMV = (.577, .726)


def boat():
    it, Z, W = R.lists(); o = {}
    with contextlib.redirect_stdout(io.StringIO()): ex = R.audit(R.model(), o)+R.cuts(o); s = Z.show2("", it+ex)
    slot = float(RHO*W.Q_["w"]["slot"]); M = float(s["m"]); me = M+slot; return dict(M=M, me=me, xe=(M*float(s["xg"])+slot*7.35)/me, ze=(M*float(s["zg"])-slot*.15)/me)


NY = 72; YY = (np.arange(NY)+.5)/NY*2-1; XX, ZZ = np.meshgrid(D.X, D.ZG, indexing="ij"); Y = D.HW[:, :, None]*YY; CELL = np.repeat((D.HW*2/NY*D.DX*D.DZ)[:, :, None], NY, 2)
INW = ((XX > WELL[0]) & (XX < WELL[1]) & (ZZ > FL))[:, :, None] & (abs(Y) < WELL[2]); WX = np.linspace(8.4, 11.86, 24); WYs = np.linspace(-1.46, 1.46, 40); WZ = np.linspace(.36, 1.46, 45)


def solve(b, flood=(), heel=0., wave=None, cock=None, gate=None):
    """Balance of the damaged boat in still water or on a frozen wave (a function of x and y); cock = depth of water in the cockpit, or 'full' to the lowest rim; gate = (height of the lower edge, half width) of an opening in the transom."""
    h = math.radians(heel); k = np.ones_like(XX)
    for a, c, top, pm in flood: k = np.where((XX >= a) & (XX < c) & (ZZ < top), 1-pm, k)
    dv = CELL*k[:, :, None]*(1. if cock is not None else ~INW); S = t = 0.;          # an open cockpit is part of the sea; a filled one keeps its hull and carries the water as weight
    zv = wave(XX[:, :, None], Y*math.cos(h)) if wave else 0.; ch, sh = math.cos(h), math.sin(h); wx, wy, wz = np.meshgrid(WX, WYs, WZ, indexing="ij"); wc = 3.6*3.0*1.10/wx.size
    for n in range(250):
        lev = S+t*(XX-D.WL)[:, :, None]+zv; w = ZZ[:, :, None]*ch-Y*sh < lev; v = dv*w; V = v.sum(); mw = mx = my = mz = 0.; top = None
        if cock is not None:
            e = lambda x, y, z: z*ch-y*sh-t*(x-D.WL); top = min([e(x, y, 1.40 if x > 11 else 1.44) for x in (WELL[0], WELL[1]) for y in (-1.5, 1.5)]+([e(11.93, y, gate[0]) for y in (-gate[1], gate[1])] if gate else [])); q = e(wx, wy, wz)
            if cock != "full": s = np.sort(q.ravel()); top = min(top, s[min(len(s)-1, int(cock*3.6*3.0/wc))])
            f = q < top; mw = RHO*wc*f.sum(); mx, my, mz = [float((a*f).sum()/max(f.sum(), 1)) for a in (wx, wy, wz)]
        m = b["me"]+mw; xg, yg, zg = (b["me"]*b["xe"]+mw*mx)/m, mw*my/m, (b["me"]*b["ze"]+mw*mz)/m; xb, yb, zb = (v*XX[:, :, None]).sum()/V, (v*Y).sum()/V, (v*ZZ[:, :, None]).sum()/V; e1, e2 = m/RHO-V, xg-xb; S += np.clip(e1/36., -.06, .06); t += np.clip(e2*V/260., -.015, .015)
        if abs(e1) < .006 and abs(e2) < .006: break
        if S > 1.6 or abs(t) > .30: return None
    gz = ((yb-yg)*ch+(zb-zg)*sh)*m*G/1e3; z = lambda x: S+t*(x-D.WL); return dict(S=S, t=t, rm=gz, step=z(4.15), door=z(8.29), bow=z(0), stern=z(11.95), water=mw, V=V, head=(top-S) if top is not None else None, inside=(top+t*(11.95-D.WL)) if top is not None else None)


XV = lambda a, c, top: (2*D.HW*D.DX*D.DZ)[(XX >= a) & (XX < c) & (ZZ < top)].sum()
F1, F2 = .9-FOAMV[0]/XV(4.15, 6.03, FL), .9-FOAMV[1]/XV(6.03, 8.29, FL)
CASES = {"undamaged": [], "hole at the step": [(1.5, 4.15, 9., .9), (4.15, 6.03, FL, F1)], "hole in the middle of the saloon": [(4.15, 6.03, FL, F1), (6.03, 8.29, FL, F2)], "hole at the cockpit door": [(6.03, 8.29, FL, F2), (8.29, 10.2, FL, .9)]}


def still(b, out):
    p("LEVEL WATER at today's weight, %.0f kg:" % b["M"]); r = {}
    for n, f in CASES.items():
        q = solve(b, f); g_ = [solve(b, f, a) for a in (10, 20, 30, 40)]; r[n] = dict(step=q["step"], door=q["door"], bow=q["bow"], stern=q["stern"], S=q["S"], t=q["t"], rm=[k["rm"] if k else None for k in g_]); p("  %-34s water %.2f m at the step, %.2f at the cockpit door (floor 0.35, boards to 0.55); bow %.2f, stern %.2f of 1.40 to 1.55 m; righting moment 10/20/30/40: %s kNm" % (n, q["step"], q["door"], q["bow"], q["stern"], " / ".join("%.0f" % k if k else "sinks" for k in r[n]["rm"])))
    out["still"] = r; return r


def crest(b, out):
    p("ON A STEEP WAVE as long as the boat (11.5 m long, 1.2 m high, crest at the middle [A]), righting moment at 10/20/30 deg, kNm:"); out["crest"] = {}
    for n, f in CASES.items():
        o = []
        for nm, wv in (("still", None), ("crest amidships", lambda x, y: .6*np.cos(2*pi*(x-6.4)/11.5)), ("trough amidships", lambda x, y: -.6*np.cos(2*pi*(x-6.4)/11.5))): q = [solve(b, f, a, wv) for a in (10, 20, 30)]; o.append([k["rm"] if k else None for k in q])
        out["crest"][n] = o; p("  %-34s" % n, " | ".join(a+" "+" / ".join("%.0f" % k if k else "sinks" for k in v) for a, v in zip(("still", "crest", "trough"), o)))


GATE = (.77, .80); SLOTS = 4*.50*.088            # opening in the transom above the steering step, 1.6 m wide; four slots at floor level through step and transom


def swamped(b, out):
    """Breaking wave fills the cockpit: transom closed, as drawn until now, and opened."""
    out["swamp"] = {}; p("COCKPIT FILLED by a breaking wave. No drain was ever designed or drawn")
    for g, nm in ((None, "transom closed, as drawn"), (GATE, "opening 1.6 m wide from 0.77 m up")):
        for n, f in CASES.items():
            q = solve(b, f, 0., None, "full", g); g_ = [solve(b, f, a, None, "full", g) for a in (10, 20, 30)]; k = nm[:12]+" | "+n
            if q is None: p("  %-36s %-34s goes down by the stern" % (nm, n)); out["swamp"][k] = None; continue
            free = 1.40-q["stern"]; out["swamp"][k] = dict(water=q["water"], bow=q["bow"], stern=q["stern"], door=q["door"], rm=[v["rm"] if v else None for v in g_], free=free); p("  %-36s %-34s %.1f t of water stays; sea at the stern %.2f m, rim 1.40: %s; righting moment 10/20/30: %s kNm" % (nm, n, q["water"]/1e3, q["stern"], "%.2f m left" % free if free > 0 else "UNDER WATER, it fills and sinks", " / ".join("%.0f" % v["rm"] if v else "sinks" for v in g_)))
    lev = np.array([.02, .1, .2, .3, .42, .55, .7, .8]); T = [solve(b, [], 0., None, float(d)) for d in lev]; V = np.array([q["water"]/RHO for q in T]); hd = np.array([q["head"] for q in T]); ins = np.array([q["inside"] for q in T]); p("  level inside above the sea at the stern, by water aboard:", ", ".join("%.1f m3: %.2f m" % k for k in zip(V, hd)))
    out["drain"] = {}; p("DRAINING from full, boat rising as it empties:")
    for nm, A, w in (("two pipes of 50 mm", 2*pi/4*.05**2, 0.), ("four pipes of 75 mm", 4*pi/4*.075**2, 0.), ("four slots 500 x 88 mm at floor level", SLOTS, 0.), ("the slots and the opening above 0.77 m", SLOTS, 1.6)):
        v, T_, dt = V[-1], 0., .5; hist = [(0., v)]
        while v > .5 and T_ < 7200: h = max(float(np.interp(v, V, hd)), 0.); z = float(np.interp(v, V, ins)); q = .6*A*math.sqrt(2*G*h)+w*float(weir(min(z-GATE[0], h) if z > GATE[0] else 0.)); v -= max(q, 1e-5)*dt; T_ += dt; hist.append((T_, v))
        half = next((a for a, c in hist if c < V[-1]/2), None); out["drain"][nm] = (A, half, T_, hist[::max(1, len(hist)//200)]); p("  %-42s %.3f m2: half gone in %s, down to 0.5 m3 in %s" % (nm, A, "%.0f s" % half if half else "-", "%.0f s" % T_ if T_ < 7200 else "over 2 hours"))
    q = solve(b, []); p("  floor at the transom stands %.2f m above the sea when the boat is whole" % (FL-q["stern"])); out["outlet"] = FL-q["stern"]


# ---------------------------------------------------------------- motions
def rao(w, beta, B=3.9, Lw=11.3, T=.245, Tr=3.2, zr=.15):
    """Heave, pitch, roll and the sea at each frequency; beta 180 = waves from ahead, 90 = from the side. Per metre of wave height above the mean."""
    k = w*w/G; ke = np.maximum(abs(k*math.cos(beta)), 1e-4); A = 2*np.sin(np.minimum(k*B/2, pi/2))*np.exp(-k*T); kp = np.exp(-ke*T); c = A*A/(k*B); f = np.sqrt((1-k*T)**2+c*c); q = ke*Lw/2; F = kp*f*np.sin(q)/q; Gm = kp*f*24/((2*q)**2*Lw)*(np.sin(q)-q*np.cos(q)); d = 1-2*k*T+1j*c; H = F/d; P = Gm/d
    wn = 2*pi/Tr; s = k*abs(math.sin(beta))*np.exp(-k*T)*np.sinc(k*abs(math.sin(beta))*B/2/pi); Ro = s*wn**2/(wn**2-w*w+2j*zr*wn*w); return k, H, P, Ro, s


def sea(Hs, Tp, w): wp = 2*pi/Tp; s = np.where(w <= wp, .07, .09); S = w**-5.*np.exp(-1.25*(wp/w)**4)*3.3**np.exp(-(w-wp)**2/(2*s*s*wp*wp)); return S*Hs*Hs/16/np.trapezoid(S, w)


def signals(Hs, beta, seed, hours=.5, dt=.05):
    rng = np.random.default_rng(seed); n = 320; dw = 6./n; w = .7+dw*(np.arange(n)+rng.uniform(0, 1, n)); a = np.sqrt(2*sea(Hs, 4.2*math.sqrt(Hs), w)*dw); ph = rng.uniform(0, 2*pi, n); t = np.arange(0, hours*3600, dt); k, H, P, Ro, s = rao(w, beta); cb, sb = math.cos(beta), math.sin(beta); E = np.exp(1j*(np.outer(t, w)+ph)); syn = lambda c: (E@(c*a)).real; sg = -1. if cb < 0 else 1.
    rel = lambda xf: syn(np.exp(-1j*k*xf*cb)-(H-1j*sg*P*xf)); return t, rel, syn(-1j*sg*P), syn(-1j*k*cb*np.exp(-k*.245)*np.sinc(k*cb*11.3/2/pi)), syn(-1j*s) if abs(sb) > .01 else 0*t


def slosh(gam, Lt, d, dt):
    """First sloshing wave: height at the wall for the apparent tilt gam(t). Damping grows with the height: 10% of critical when small, 25% at half the depth [A]; the trough cannot go below the cabin sole."""
    w = math.sqrt(G*pi/Lt*math.tanh(pi*d/Lt)); c = 8/pi**2*Lt/2; x = v = 0.; o = np.empty(len(gam))
    for i, g_ in enumerate(gam):
        z = DAMP*(.10+.30*abs(x)/d); v += (w*w*(c*g_-x)-2*z*w*v)*dt; x += v*dt
        if abs(x) > .95*d: x = math.copysign(.95*d, x); v = 0.
        o[i] = x
    return o, 2*pi/w


def rolling(slope, rm, dt, tank=None, Tr=3.2, zr=.15):
    """Roll on the true righting curve; with a flooded cabin (length, width, depth) the water moves separately and pushes back on the boat."""
    K0 = 44e3/math.radians(10); I = K0*(Tr/2/pi)**2; C = 2*zr*math.sqrt(K0*I); hx, hy = np.radians([0, 10, 20, 30, 40, 60]), np.array([0, *rm, rm[-1]*.97])*1e3; f = x = u = v = 0.; o = np.empty(len(slope)); q = np.zeros(len(slope)); Ks = 0.
    if tank: Lx, B, d = tank; Ks = RHO*G*Lx*8/pi**4*B**3; w = math.sqrt(G*pi/B*math.tanh(pi*d/B)); c = 8/pi**2*B/2; I += RHO*Lx*B*d*.6
    Tq = np.interp(np.linspace(0, 1.2, 601), hx, hy)
    for i, s in enumerate(slope):
        g_ = f-s; a = min(abs(g_), 1.19); M = math.copysign(Tq[int(a*500)], g_)+Ks*g_; u += (-M-C*u+(Ks/c*x if tank else 0.))/I*dt; f += u*dt; o[i] = f
        if tank:
            z = DAMP*(.10+.30*abs(x)/d); v += (w*w*(c*g_-x)-2*z*w*v)*dt; x += v*dt
            if abs(x) > .95*d: x = math.copysign(.95*d, x); v = 0.
            q[i] = x
    return o, q


def weir(h): return 1.7*np.maximum(h, 0)**1.5


TOPS = (.55, .75, .95, 1.15, 1.35)


def waves(b, st, out, seeds=(1, 2)):
    out["waves"] = {}; dt = .05; s0, s1, s2 = st["hole at the step"], st["hole in the middle of the saloon"], st["hole at the cockpit door"]; d0 = .70; Bc = 3.5; yy = np.linspace(-1, 1, 17)*1.75; mid = abs(yy) < .34
    p("IN WAVES, half an hour, two random seas each, boat stopped; peak period 4.2 x root of the height, steep coastal sea [A]. 'Middle' is the 0.66 m gap with the drop-in board, 'sides' the fixed edges")
    for Hs in (.5, 1., 1.5, 2.):
        for bn, be in (("from ahead", 180.), ("bow quarter", 135.), ("from the side", 90.)):
            A = {k: [] for k in ("roll", "roll dry", "pitch", "mid", "side", "door", "doorq", "head", "cock")}; qm, qs = [], []
            for sd in seeds:
                t, rel, pit, slo, sls = signals(Hs, math.radians(be), sd); eta, T1 = slosh(pit-slo, 2.65, d0, dt); f, x = rolling(sls, s0["rm"], dt, (2.65, Bc, d0)); f0, _ = rolling(sls, st["undamaged"]["rm"], dt); lv = s0["step"]+eta
                L = [lv+x*math.sin(pi*y/Bc) for y in yy]; A["mid"].append(max(l.max() for l, m in zip(L, mid) if m)); A["side"].append(max(l.max() for l, m in zip(L, mid) if not m)); qm.append([np.mean([weir(l-u).mean() for l, m in zip(L, mid) if m])*.66*3600 for u in TOPS]); qs.append([np.mean([weir(l-u).mean() for l, m in zip(L, mid) if not m])*2.9*3600 for u in TOPS])
                A["roll"].append(np.degrees(abs(f)).max()); A["roll dry"].append(np.degrees(abs(f0)).max()); A["pitch"].append(np.degrees(abs(pit)).max()); A["head"].append(max((s2["door"]+rel(-1.9)-FL).max(), (s1["step"]+rel(1.4)-FL).max()))
                ext = s2["stern"]+rel(-5.6); c = max(0, s2["stern"]-FL); lev = np.empty(len(t)); tilt = abs(pit-slo)*1.8
                for i in range(len(t)):
                    z = FL+c; dh = ext[i]-z; Q = .6*SLOTS*math.copysign(math.sqrt(2*G*abs(dh)), dh) if (c > 0 or dh > 0) else 0.; hi, lo = max(ext[i], z)-GATE[0], min(ext[i], z)-GATE[0]
                    if hi > 0: Q += math.copysign(1.7*1.6*hi**1.5*(1-max(lo, 0)/hi)**.4, dh)
                    c = max(0., c+Q*dt/10.8); lev[i] = c
                dd = FL+s2["door"]-s2["stern"]+lev+np.minimum(lev, tilt); A["door"].append(dd.max()); A["doorq"].append(weir(dd-SILL).mean()*.76*3600); A["cock"].append(lev.max())
            k = "%.1f m %s" % (Hs, bn); r = {n: float(np.mean(v)) if n == "doorq" else float(np.max(v)) for n, v in A.items()}; r["qm"], r["qs"] = [float(v) for v in np.mean(qm, 0)], [float(v) for v in np.mean(qs, 0)]; r["T"] = T1; out["waves"][k] = r
            p("  %-20s roll %2.0f deg (cabin dry %2.0f), pitch %2.0f | at the step up to %.2f m in the middle, %.2f at the sides | m3/h over tops at %s: middle %s; sides %s | cockpit door up to %.2f, %.1f m3/h over the sill if open | head under the saloon floor %.2f m" % (k, r["roll"], r["roll dry"], r["pitch"], r["mid"], r["side"], "/".join("%.2f" % u for u in TOPS), "/".join("%.1f" % u for u in r["qm"]), "/".join("%.0f" % u for u in r["qs"]), r["door"], r["doorq"], r["head"]))
    h = max(r["head"] for r in out["waves"].values()); out["head"] = h; p("SALOON FLOOR: greatest head %.2f m = %.1f kPa, sized for 7: 12 mm plywood x%.1f, bearers x%.1f, hatch lifted with %.1f kN, %.0f N on each of six catches" % (h, h*G*1.025, 9.2*7/(h*10.06), 7*7/(h*10.06), h*10.06*.36, h*10.06*.36e3/6))


def sense(b, st, out):
    """How much the answer hangs on the assumed damping of the sloshing and on the roll period."""
    global DAMP
    out["sense"] = {}; Bc = 3.5; yy = np.linspace(-1, 1, 17)*1.75; side = abs(yy) >= .34; p("SENSITIVITY, 1.5 m waves on the bow quarter: greatest height at the sides, and m3/h over the sides at 0.55 / 0.95 / 1.35 m")
    for nm, dm, Tr in (("as used", 1., 3.2), ("half the damping of the water", .5, 3.2), ("twice the damping", 2., 3.2), ("roll period 2.8 s", 1., 2.8), ("roll period 4.0 s", 1., 4.)):
        DAMP = dm; h, q = [], []
        for sd in (1, 2):
            t, rel, pit, slo, sls = signals(1.5, math.radians(135), sd); eta, _ = slosh(pit-slo, 2.65, .70, .05); f, x = rolling(sls, st["hole at the step"]["rm"], .05, (2.65, Bc, .70), Tr); L_ = [st["hole at the step"]["step"]+eta+x*math.sin(pi*y/Bc) for y, m in zip(yy, side) if m]; h.append(max(l.max() for l in L_)); q.append([np.mean([weir(l-u).mean() for l in L_])*2.9*3600 for u in (.55, .95, 1.35)])
        out["sense"][nm] = (max(h), list(np.mean(q, 0))); p("  %-32s %.2f m; %s" % (nm, max(h), " / ".join("%.1f" % v for v in np.mean(q, 0))))
    DAMP = 1.


def fixes(b, out):
    import scow33 as V
    q = solve(b, [(1.5, 4.15, 9., .9), (4.15, 8.29, 9., .85)]); p("IF THE WATER GETS PAST THE STEP into the whole saloon:", "sea at the bow %.2f m of 1.55, stern %.2f" % (q["bow"], q["stern"]) if q else "the hull alone cannot carry the boat, it sinks"); out["past"] = q and (q["bow"], q["stern"])
    P = 10e3; w = V.panel(P, .80, .50, .012); st = V.FIR/(P*.5*.8**2/8/(.045*.045**2/6*1.6)); bd = V.panel(P, .66, .40, .018)/1.5; p("  walls beside the step to 1.35 m, 12 mm with uprights 45 x 45 mm every 0.5 m, 10 kPa [A]: panel x%.1f, upright x%.1f; drop-in boards 18 mm x%.1f" % (w, st, bd)); Pt = 28e3; e = V.FIR/(Pt*.25*1.6**2/10/(.07*.07**2/6*1.5)); p("  lower edge of the transom opening, 70 x 70 mm timber, 1.6 m long, following sea 28 kPa: x%.1f" % e); out["strength"] = (w, st, bd, e)
    K = [("hull", "loop 40: walls beside the step to 1.35 m", 2*1.95*.80*.012*550+4., 4.15, 0, .95), ("hull", "loop 40: higher boards at step and cockpit door", (.66*.40+.76*.40+2*.28*.40)*.018*550, 5.5, 0, .75), ("hull", "loop 40: transom opening, edge timbers, gate line", -1.6*.63*.012*500+2.9*.07*.07*500+2+3, 11.9, 0, .95)]
    it, Z, W = R.lists(); o = {}
    with contextlib.redirect_stdout(io.StringIO()): ex = R.audit(R.model(), o)+R.cuts(o)
    f = io.StringIO()
    with contextlib.redirect_stdout(f): s = Z.show2("LOOP 40", it+ex+K)
    p(f.getvalue().strip()); p("  added:", {k[1]: round(k[2], 1) for k in K}); out["m"] = float(s["m"]); out["added"] = [(k[1], k[2]) for k in K]


def report():
    out = {}; b = boat(); out["boat"] = b; st = still(b, out); crest(b, out); swamped(b, out); waves(b, st, out); sense(b, st, out); fixes(b, out); json.dump(out, open(os.path.join(HERE, "scow40_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
