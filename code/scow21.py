"""Scow loop 21: the Great Loop river leg, Alton to Paducah, with the mast up and the sails helping.
Own design, study only. Run: python scow21.py. Needs scow20.py and the files it needs. SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
import scow20 as B, scow19 as L, scow18 as W, scow14 as M
KN, RHO, G = .514444, 1025., 9.81
DIR = np.arange(16)*22.5                                                             # wind blowing from
SPD = np.array([2., 5., 8.5, 13.5, 19., 24.])                                        # middle of each speed band, kn
COUNT = np.array([[29,165,277,179,12,0],[44,234,201,62,9,0],[70,225,169,43,2,0],[49,152,163,31,2,0],[47,274,237,29,1,0],[80,495,447,114,15,1],[86,572,825,365,25,6],[43,377,977,552,43,6],[49,355,960,503,54,1],[30,237,401,181,13,3],[51,302,448,179,4,1],[74,462,419,190,19,3],[119,442,453,259,54,21],[52,366,621,449,123,38],[36,301,562,428,69,14],[34,178,385,252,19,5]])   # hours, St Louis airport, Octobers 1961-1990, Illinois State Climatologist [S]
CALM = 1391
TOWNS = [("Alton", 38.885, -90.18), ("St Louis", 38.627, -90.18), ("Kimmswick", 38.366, -90.36), ("Chester", 37.90, -89.84), ("Grand Tower", 37.63, -89.51), ("Cape Girardeau", 37.305, -89.515), ("Thebes", 37.22, -89.46), ("Cairo", 36.98, -89.13), ("Olmsted", 37.18, -89.06), ("Metropolis", 37.145, -88.73), ("Paducah", 37.09, -88.59)]                # town positions, rounded [A]
MISS, OHIO = 202.5/1.15078, 46/1.15078
SHELTER, HOURS = .8, 8.                                                              # wind on the river against the airport (banks, trees) [A]; hours under way a day
RIGWIND, AREA_UP, AREA_DN, LEAST = 5.0, 83.1, 141.9, 55.                              # extra wind area with the mast up, m2 x drag factor [A]; sail areas of loop 10; closest wind angle used: no tacking in the barge channel


def legs():
    """Course and length of each stretch, and the current along it."""
    r = []
    for (n1, a1, o1), (n2, a2, o2) in zip(TOWNS, TOWNS[1:]): dx, dy = (o2-o1)*math.cos(math.radians(37.8)), a2-a1; r.append([n1+" to "+n2, math.degrees(math.atan2(dx, dy)) % 360, 60*math.hypot(dx, dy)])
    a = sum(q[2] for q in r[:7]); b = sum(q[2] for q in r[7:]); return [(n, c, d*(MISS/a if i < 7 else OHIO/b), i < 7) for i, (n, c, d) in enumerate(r)]


class Boat:
    def __init__(s, w, rm18): s.w, s.rm = w, rm18*1e3; v = np.arange(.5, 9.01, .25); s.v = v; s.f = np.array([L.motor(w, k)*.5e3/(k*KN)-.5*1.225*(k*KN)**2*14*.9 for k in v])    # water drag, N
    def state(s, kn, wind, off, sails):
        """Power from the battery (kW) at speed kn through the water with a wind (kn over the water) from an angle off the bow."""
        V, U, a = kn*KN, wind*KN, math.radians(off); ax, ay = U*math.cos(a)+V, U*math.sin(a); Va, aw = math.hypot(ax, ay), math.atan2(ay, ax); q = .5*1.225*Va*Va; hull = q*(14*.9+(RIGWIND if sails else 0))*math.cos(aw); T = 0.
        if sails and off >= LEAST:
            A = AREA_UP if off < 60 else AREA_DN if off <= 150 else .6*AREA_DN
            for cl in np.linspace(.2, 1.3, 12):
                cd = .06+cl*cl/(math.pi*1.1*15.6**2/A)
                if q*A*(cl*math.cos(aw)+cd*math.sin(aw))*9. <= s.rm*.7: T = max(T, q*A*(cl*math.sin(aw)-cd*math.cos(aw)))
            if off > 150: T = max(T, q*A*1.0*max(0, math.cos(math.pi-aw)))
        return max(0., np.interp(kn, s.v, s.f)+hull-T)*V/.5/1e3
    def go(s, target, wind, off, sails, top=5.5):
        """Speed and battery power: the target speed, or faster if the sails alone manage it."""
        p = s.state(target, wind, off, sails); k = target
        if sails and p == 0:
            while k < top and s.state(k+.25, wind, off, sails) == 0: k += .25
        return k, p


def table(boat, target, sails, cur, shelter):
    """For each stretch, wind direction and band: speed over the ground, kW. Last entry of the band axis is calm."""
    o = np.zeros((10, 16, 7, 2))
    for i, (n, c, d, down) in enumerate(legs()):
        k = cur[0] if down else cur[1]
        for j, wd in enumerate(DIR):
            for m, u in enumerate([*SPD*shelter, 0.]):
                e, nn = -u*math.sin(math.radians(wd))-k*math.sin(math.radians(c)), -u*math.cos(math.radians(wd))-k*math.cos(math.radians(c)); U = math.hypot(e, nn); fr = math.degrees(math.atan2(-e, -nn)); off = abs((fr-c+180) % 360-180); s, p = boat.go(target, U, off, sails); o[i, j, m] = (s+k, p)
    return o


def trips(t, cap, sun, house=4.5, n=2000, seed=4, bend=1, limit=99.):
    """Whole passages: one wind for each half day; battery kept above 20% of what may be used; after running low, wait at anchor until half full. limit: stay at anchor for the half day if the motor would need more than this, kW (waiting for a fair wind)."""
    rng = np.random.default_rng(seed); P = np.append(COUNT.ravel(), CALM).astype(float); P /= P.sum(); dist = np.array([l[2] for l in legs()]); edge = np.cumsum(dist); full = cap*L.USE; days, used, sailed, wait = [], [], [], []
    for _ in range(n):
        x, b, d, E, S, H, Wt, hold = 0., full, 0., 0., 0., 0., 0, False
        while x < edge[-1]-1e-6 and d < 120:
            gain = sun*max(.2, min(1.2, rng.normal(1, .35)))-house
            if hold or b < .3*full:
                hold = b+gain < .5*full; b = min(full, b+gain); d += 1; Wt += 1; continue
            for half in range(2):
                z = rng.choice(97, p=P); j, m = (0, 6) if z == 96 else divmod(z, 6); h = HOURS/2; b = min(full, b+gain/2)
                if x < edge[-1]-1e-6 and t[int(np.searchsorted(edge, x+1e-9)), j, m, 1] > limit: Wt += .5; continue
                while h > 1e-6 and x < edge[-1]-1e-6 and b > .2*full:
                    i = int(np.searchsorted(edge, x+1e-9)); jj = (j+rng.integers(-bend, bend+1)) % 16; v, p = t[i, jj, m]; dt = min(h, .5, (edge[i]-x)/v); x += v*dt; h -= dt; b -= p*dt; E += p*dt; H += dt; S += dt*(p == 0)
            d += 1
        days.append(d); used.append(E); sailed.append(S/H); wait.append(Wt)
    return dict(days=np.percentile(days, [10, 50, 90]).tolist(), kwh=float(np.mean(used)), sailed=float(np.mean(sailed)), wait=float(np.mean(wait)))


def mean(t):
    """Average battery use for the whole leg and by river, weighting winds by their share of the time."""
    P = np.append(COUNT.ravel(), CALM).astype(float); P /= P.sum(); r = []
    for i, l in enumerate(legs()):
        v = np.append(t[i, :, :6, 0].ravel(), t[i, 0, 6, 0]); p = np.append(t[i, :, :6, 1].ravel(), t[i, 0, 6, 1]); h = l[2]/(P@v); r.append((l[0], l[1], l[2], h, h*(P@p), P@(p == 0)))
    return r


def report():
    W.Q_["wp"] = M.waterplane(); W.setup(); q = json.load(open(os.path.join(W.HERE, "scow20_out.json"))); it = L.items({n: (0, v[2], z) for (n, v), z in zip(q["gear"].items(), [g[2] for g in L.keel(W.Q_["w"])[1].values()])}, 8); s = W.float_(*W.total(it)); w = dict(W.Q_["w"], m=s["m"], me=s["me"], ke=s["ke"], xe=s["xe"]); rm18 = W.Q_["b"].gz(18, s["me"], s["ke"])*s["me"]*G/1e3
    b = Boat(w, rm18); p = print; out = {}; p("boat %.0f kg, righting moment %.0f kNm at 18 degrees; mast top %.1f m = %.1f ft above water before aerials" % (s["m"], rm18, 18.99, 18.99/.3048))
    P = COUNT/(COUNT.sum()+CALM); p("WIND, St Louis in October: average %.1f kn, calm %.0f%%, from SE to SSW %.0f%%, from W to N %.0f%%" % ((P.sum(0)@SPD), 100*CALM/(COUNT.sum()+CALM), 100*P[6:10].sum(), 100*(P[12:].sum()+P[0].sum())))
    cases = {}; sun = .8*L.SUN; norm, ohio = (2.5, -1.5), (2.5, -2.5)
    for nme, sails, cur, sh, lim, house, sp in (("mast down", False, norm, SHELTER, 99., 4.5, (3., 3.5, 4.)), ("mast up", True, norm, SHELTER, 99., 4.5, (3., 3.5, 4.)), ("mast up, wait for fair wind", True, norm, SHELTER, .7, 4.5, (3., 3.5, 4.)), ("  same, half the airport's wind", True, norm, .5, .7, 4.5, (3.5,)), ("  same, Ohio current 2.5 kn", True, ohio, SHELTER, .7, 4.5, (3.5,)), ("mast down, 3 kWh a day aboard", False, norm, SHELTER, 99., 3., (3., 3.5)), ("mast up, fair wind, 3 kWh a day", True, norm, SHELTER, .7, 3., (3., 3.5, 4.))):
        for v in sp:
            t = table(b, v, sails, cur, sh); r = trips(t, 40.96, sun, house, limit=lim); m = mean(t); cases[nme.strip()+" %.1f" % v] = r; r["miss"], r["ohio"] = sum(x[4] for x in m[:7]), sum(x[4] for x in m[7:])
            p("  %-34s %.1f kn: battery used %.0f kWh | motor off %.0f%% of the hours | days: %.0f typical, %.0f in the best tenth, %.0f in the worst | %.1f at anchor" % (nme, v, r["kwh"], 100*r["sailed"], r["days"][1], r["days"][0], r["days"][2], r["wait"]))
    t = table(b, 3.5, True, (2.5, -1.5), SHELTER); p("BY STRETCH, mast up, 3.5 kn, any wind"); out["legs"] = mean(t)
    for x in out["legs"]: p("  %-28s course %3.0f, %3.0f nm, %4.1f h, %4.1f kWh, motor off %.0f%% of the time" % (*x[:5], 100*x[5]))
    out["cases"] = cases; json.dump(out, open(os.path.join(W.HERE, "scow21_out.json"), "w"), default=float)


if __name__ == "__main__": report()
