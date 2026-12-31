"""Scow loop 29: which electric drive steers the boat at low speed; watertight floor, compartments, bilge pumps.
Own design, study only: NOT for construction. Run: python scow29.py (needs lines29.json, scow28.py and their files). SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, KN, pi, LB = 9.81, 1025., .514444, math.pi, 4.448
WL = 6.35; DR = 9.78                                                   # keels' centre and the drives, m from the bow
POD, CR6, CR12 = 200*LB, 230*LB, 405*LB                               # static thrust: SeaDrive 7.5 kW, Torqeedo Cruise 6.0 and 12.0 [S]; SeaDrive 15 kW: 160 kg [S]


def eff(D, V, T): a = pi/4*D*D; return 2/(1+math.sqrt(1+T/(.5*RHO*a*V*V)))


def drives(out):
    p = print; wind = lambda k: .5*1.225*(k*KN)**2*27*.9; use = .7; r = []
    opts = [  # name, units, D, turning moment standing still at 70% thrust, kg, kW, drag area with propeller folded or lifted, note
        ("one fixed saildrive (now)", 1, .46, 0., 87.5, 15, .010), ("one fixed saildrive + fold-down bow thruster", 1, .46, .6e3*(WL-2.5), 127.5, 15, .010), ("two fixed saildrives", 2, .38, 2*.9e3*1.25, 132.5, 15, .016),
        ("one steerable pod 15 kW, middle", 1, .38, use*160*G*(DR-WL), 60, 15, .012), ("two steerable pods 7.5 kW, 1.25 m each side", 2, .35, 2*use*POD*(DR-WL), 90, 15, .018),
        ("one outboard 12 kW on the transom", 1, .32, use*CR12*math.sin(math.radians(40))*(12.2-WL), 75, 12, 0.), ("two outboards 6 kW on the transom", 2, .318, 2*use*CR6*math.sin(math.radians(40))*(12.2-WL), 58, 12, 0.)]
    p("DRIVES. Turning moment standing still at 70% of full thrust; power against today's 460 mm propeller; drag when sailing at 7 kn")
    for n, k, D, M, kg, kW, Cd in opts:
        V = 4*KN; T = 564.; e = eff(D, V, T/k)/eff(.46, V, T); q = .5*RHO*(7*KN)**2*Cd; w = math.sqrt(M/wind(1)); one = math.sqrt(M/k/wind(1)) if k == 2 else 0; r.append((n, w, 1/e, q, kg, one, kW)); p("  %-46s holds %2.0f kn of side wind (%2.0f with one failed); power at 4 kn x%.2f; drag %3.0f N; %3.0f kg; %d kW" % (n, w, one, 1/e, q, kg, kW))
    out["drives"] = r
    p("OUTBOARDS ON THE TRANSOM: propeller middle 0.30 m deep [A], top of the blades %.2f m; 5.9 m behind the middle of the boat, so the stern rising by %.1f degrees of pitch brings them to the surface" % (.30-.159, math.degrees(math.atan((.30-.159)/5.9)))); out["pitch"] = math.degrees(math.atan((.30-.159)/5.9))
    for h in (5, 10, 15, 20): p("  pod 1.25 m off the middle, axis 0.45 m deep, heel %2d degrees: windward axis %.2f m deep, leeward %.2f" % (h, .45*math.cos(math.radians(h))-1.25*math.sin(math.radians(h)), .45*math.cos(math.radians(h))+1.25*math.sin(math.radians(h))))
    p("  lowest point of a pod: %.2f m at the side, %.2f m in the middle; raised keels 0.94" % (.13+.32+.175, .38+.32+.19)); p("  charging under sail with a pod turned round: 4 kW at 13.5 kn [S] becomes about %.1f kW at 7 kn" % (4*(7/13.5)**3))


# ---------------------------------------------------------------- FLOODING
LN = [np.array(l) for l in json.load(open(os.path.join(HERE, "lines29.json")))["lines"]]; X = np.linspace(.12, 11.93, 120); DX = X[1]-X[0]; ZG = np.linspace(-.75, 1.62, 160); DZ = ZG[1]-ZG[0]


def grid():
    """Half width of the hull at each x and height."""
    W = np.zeros((len(X), len(ZG)))
    for i, x in enumerate(X):
        P = [(np.interp(x, l[:, 0], l[:, 1]), np.interp(x, l[:, 0], l[:, 2])) for l in LN]; y = [q[0] for q in P]; z = [q[1] for q in P]; W[i] = np.interp(ZG, z, y, left=0, right=0)
    return W


HW = grid(); FLOOR, CAB = .35, -.25
COMP = {"bow locker and bow storage": (0, 1.50, 9.), "owner's cabin": (1.50, 4.15, 9.), "under the saloon floor, forward half": (4.15, 6.03, FLOOR), "under the saloon floor, aft half": (6.03, 8.29, FLOOR), "under the cockpit, forward half": (8.29, 10.20, FLOOR), "under the cockpit, aft half": (10.20, 12., FLOOR)}


def solve(m, xg, zg, flood, heel=0., perm=.9):
    """Sinkage and trim of the damaged boat (lost buoyancy), and righting lever at the angle of heel. flood = list of (x0, x1, top)."""
    ny = 60; h = math.radians(heel); best = None; S, t = 0., 0.; yy = np.linspace(-1, 1, ny)
    xx, zz = np.meshgrid(X, ZG, indexing="ij"); k = np.ones_like(xx)
    for a, b, top in flood: k = np.where((xx >= a) & (xx < b) & (zz < top), 1-perm, k)
    y = HW[:, :, None]*yy; well = ((xx > 8.33) & (zz > FLOOR))[:, :, None] & (abs(y) < 1.5); dv = (HW*2/ny*DX*DZ*k)[:, :, None]*~well          # the cockpit drains, so its well carries nothing
    def vol(S, t): w = zz[:, :, None]*math.cos(h)-y*math.sin(h) < S+t*(xx-WL)[:, :, None]; v = dv*w; V = v.sum(); return V, (v*xx[:, :, None]).sum()/V, (v*y).sum()/V, (v*zz[:, :, None]).sum()/V
    for _ in range(60):
        V, xb, yb, zb = vol(S, t); e1 = m/RHO-V; e2 = xg-xb; S += np.clip(e1/34., -.08, .08); t += np.clip(e2*V/230., -.02, .02)
        if abs(e1) < .004 and abs(e2) < .004: break
        if S > 1.5: return None
    gz = yb*math.cos(h)+zb*math.sin(h)-zg*math.sin(h); return dict(S=S, t=t, gz=gz, bow=S+t*(0-WL), step=S+t*(4.15-WL), aft=S+t*(8.29-WL), stern=S+t*(11.95-WL), V=V)


def flooding(out, M, xg, zg, slot):
    p = print; me = M+slot; xe = (M*xg+slot*7.35)/me; ze = (M*zg-slot*.15)/me; a = solve(me, xe, ze, []); p("FLOODING, %.0f kg. Check without damage: water line %+.3f m against the drawing, trim %+.1f mm over the length" % (M, a["S"], a["t"]*11.95e3)); out["intact"] = a; F = {}
    A = [("as it is now: a hole anywhere aft of the bow storage, nothing tight", [(1.50, 12., 9.)])]+[("only: "+n, [c]) for n, c in COMP.items()]+[("saloon floor tight but not divided", [(4.15, 8.29, FLOOR)]), ("both halves under the saloon", [COMP[k] for k in list(COMP)[2:4]]), ("cabin and forward half together", [COMP[k] for k in list(COMP)[1:3]]), ("aft half and forward cockpit together", [COMP[k] for k in list(COMP)[3:5]]), ("all under the cockpit, if not divided", [COMP[k] for k in list(COMP)[4:6]])]
    for n, f in A:
        r = solve(me, xe, ze, f)
        if r is None or max(r["bow"]-1.55, r["stern"]-1.40) > 0: F[n] = None; p("  %-72s SINKS" % n); continue
        g = [solve(me, xe, ze, f, h) for h in (10, 20, 30)]; q = [(k["gz"]*me*G/1e3 if k else float("nan")) for k in g]; F[n] = dict(bow=r["bow"]-a["bow"], stern=r["stern"]-a["stern"], step=r["step"], aft=r["aft"], rm=q); p("  %-72s bow %+4.0f, stern %+4.0f mm deeper; water %.2f m high at the step, %.2f at the cockpit door (floor 0.35); righting moment 10/20/30 deg %.0f / %.0f / %.0f kNm" % (n, 1e3*(r["bow"]-a["bow"]), 1e3*(r["stern"]-a["stern"]), r["step"], r["aft"], *q))
    q = [solve(me, xe, ze, [], h)["gz"]*me*G/1e3 for h in (10, 20, 30)]; p("  undamaged righting moment 10/20/30 deg %.0f / %.0f / %.0f kNm" % tuple(q)); out["F"] = F; out["rm0"] = q


def leaks(out):
    p = print; fl = lambda A, h: .6*A*math.sqrt(2*G*h)*3600; L = [("worn seal of a keel shaft, 1 mm all round", pi*.1*.001, .20), ("38 mm hose off its fitting", pi/4*.038**2, .40), ("50 mm hose off its fitting", pi/4*.05**2, .40), ("crack in a keel case 300 x 5 mm", .0015, .35), ("100 mm hole", pi/4*.1**2, .40)]; p("LEAKS, m3 an hour")
    for n, A, h in L: p("  %-44s %.1f" % (n, fl(A, h)))
    out["leaks"] = [(n, fl(A, h)) for n, A, h in L]; p("PUMPS: small 3.8 m3/h rated, 2.3 in service (60%% [A]); big 14 rated, 8.4 in service; hand pump about 4 [A]"); p("  big pump about 350 W [A]: runs %.0f hours on 33 kWh" % (33/.35))
    for n, a, b, top in [(k, *v) for k, v in COMP.items()]:
        w = (X >= a) & (X < b); z = (ZG < min(top, .35)); V = (HW[w][:, z]*2*DX*DZ).sum()*.9; p("  %-40s %.1f m3 up to the floor or 0.35 m: a 100 mm hole fills it in %.0f minutes, a 38 mm hose in %.0f" % (n, V, V/fl(pi/4*.01, .4)*60, V/fl(pi/4*.038**2, .4)*60)); out.setdefault("vol", {})[n] = V


def floor(out):
    p = print; P = 7e3; M = P*.40**2/8; b = P*.40*1.1**2/8; s1, s2 = 6*M/.018**2/1e6, b/(.045*.070**2/6)/1e6; p("SALOON FLOOR pushed up by 0.7 m of water in waves [A]: 18 mm plywood between bearers 0.40 m apart %.1f MPa (x%.0f), bearers 45 x 70 over 1.1 m %.1f MPa (x%.0f); a hatch 0.6 x 0.6 m lifts with %.1f kN: 6 catches, %.0f N each" % (s1, 28/s1, s2, 85/s2, P*.36/1e3, P*.36/6)); out["floor"] = (28/s1, 85/s2)


KG = [("floor made tight: gaskets, 7 hatch frames, catches", 16.), ("two walls under the floor, one each at the step and the cockpit door", 24.), ("middle walls: between the keel frames, and under the cockpit", 15.), ("six small pumps, big pump, hand pump, hoses, alarms", 24.)]


def report():
    p = print; out = {}; import scow28 as K, scow26 as Z, scow27 as Y, scow18 as W, scow14; W.Q_["wp"] = scow14.waterplane(); W.setup(); it = [((*q[:3], 7.38, *q[4:]) if q[1].startswith("battery, new") else q) for q in K.loop27(Z, Y)]+[("rudders", "rudders and steering, counted part by part", sum(k for _, k in K.KG)-165., 11.2, 0, .55)]; drives(out)
    m = sum(k for _, k in KG); s = Z.show2("LOOP 29, two steerable pods, tight floor, pumps", it+[("systems", "two pods instead of one drive", 2.5, 9.78, 0, -.1), ("systems", "tight floor, walls, pumps, less the 15 kg allowed", m-15., 6.6, 0, .05)]); out["weight"] = s["m"]; out["zero"] = s["zero"]; p("  added:", {n: k for n, k in KG})
    flooding(out, float(s["m"]), float(s["xg"]), float(s["zg"]), float(1025*W.Q_["w"]["slot"])); leaks(out); floor(out); json.dump(out, open(os.path.join(HERE, "scow29_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
