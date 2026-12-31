"""Scow loop 22: lowering and raising the mast with an electric winch; the river leg with the motor always turning.
Own design, study only: NOT for construction. Run: python scow22.py. Needs scow21.py and the files it needs. SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
import scow21 as R, scow20 as B, scow19 as L, scow18 as W, scow14 as M
G, KN, RHO = 9.81, .514444, 1025.
PIN = np.array([5.05, 2.90]); BOW = np.array([.35, 1.78]); TOP = 18.64-2.90            # tabernacle pin, foot block at the bow (x, z); mast top above the pin, m
PARTS = [("mast tube and fittings", 160., 7.6), ("shrouds, forestay, wiring", 60., 7.8), ("jib on its furler, half carried by the mast", 35., 14.8)]     # kg, centre from the pin [A]; together with boom 45, mainsail 60, ropes 44 = the 404 kg of the weight list
PROP, FALL = 4.5, 6                                                                     # boom used as a forward prop: bow tackle leaves it this far from the pin, m; parts in the tackle
WINCH = dict(work=313*G, pull=1250*G, speed=25/60)                                      # Lewmar V4: working load, most pull, rope speed [S]
MU, SHAKE = .22, 1.5                                                                    # rope friction per tackle [A]; factor for bouncing in a wake [A]


def lift(deg):
    """deg = mast above level. Pull of the bow tackle, halyard from boom to mast head, push in the boom, load on the pin, length of the tackle."""
    t = math.radians(deg); m = sum(k*r for _, k, r in PARTS)*G; W_ = sum(k for _, k, _ in PARTS)*G; e = PIN+PROP*np.array([-math.sin(t), math.cos(t)]); l = BOW-e; ln = np.hypot(*l); u = l/ln; arm = abs((e-PIN)[0]*u[1]-(e-PIN)[1]*u[0]); F = m*math.cos(t)/arm
    top = PIN+13.*np.array([math.cos(t), math.sin(t)]); h = top-e; h /= np.hypot(*h); b = (e-PIN)/PROP; s = np.linalg.solve(np.array([h, -b]).T, -F*u) if deg < 89.9 else np.zeros(2); return dict(F=F, halyard=s[0], boom=abs(s[1]), pin=np.hypot(F*u[0], F*u[1]-W_), len=ln, M=m*math.cos(t))


def side(roll=5., wind=15., guy=6., ring=1.95, deg=45.):
    """Load in the side guy: boat rolled, wind square to the mast, guy from 6 m up the mast to the top of a side post, which stands level with the pin so the guy keeps its length."""
    m = sum(k*r for _, k, r in PARTS)*G; q = .5*1.225*(wind*KN)**2*1.2*.16*TOP*TOP/2; Ms = m*math.sin(math.radians(roll))*SHAKE+q; return Ms, Ms/(guy*ring/math.hypot(guy, ring))


def lying():
    """Mast level on its pin, held by the crutch over the stern at 11.0 m: sag of the end and bending stress."""
    q = 220*G/16.1; o = PIN[0]+TOP-11.; EI = 70e9*1.6e-5; return o, PIN[0]+TOP-11.95, q*o**4/8/EI, q*o*o/2/(1.6e-5/.10)/1e6


# ---------------------------------------------------------------- RIVER, motor always turning
class Boat(R.Boat):
    idle = .3                                                                           # kW to keep the propeller turning and the rudders alive [A]
    def go(s, *a, **k): v, p = super().go(*a, **k); return v, max(p, s.idle)


def trips(t, cap, sun, house=4.5, n=2000, seed=4, low=.30, limit=99.):
    """As in loop 21, but the last 30% of the usable battery (10 kWh) is never used for ordinary travel."""
    rng = np.random.default_rng(seed); P = np.append(R.COUNT.ravel(), R.CALM).astype(float); P /= P.sum(); edge = np.cumsum([l[2] for l in R.legs()]); full = cap*L.USE; D, U, Q = [], [], []
    for _ in range(n):
        x, b, d, E, H, S, hold = 0., full, 0, 0., 0., 0., False
        while x < edge[-1]-1e-6 and d < 150:
            gain = sun*max(.2, min(1.2, rng.normal(1, .35)))-house
            if hold or b < (low+.1)*full: hold = b+gain < (low+.3)*full; b = min(full, b+gain); d += 1; continue
            for _h in range(2):
                z = rng.choice(97, p=P); j, m = (0, 6) if z == 96 else divmod(z, 6); h = R.HOURS/2; b = min(full, b+gain/2)
                if x < edge[-1]-1e-6 and t[int(np.searchsorted(edge, x+1e-9)), j, m, 1] > limit: continue
                while h > 1e-6 and x < edge[-1]-1e-6 and b > low*full:
                    i = int(np.searchsorted(edge, x+1e-9)); v, p = t[i, (j+rng.integers(-1, 2)) % 16, m]; dt = min(h, .5, (edge[i]-x)/v); x += v*dt; h -= dt; b -= p*dt; E += p*dt; H += dt; S += dt*(p <= Boat.idle+1e-9)
            d += 1
        D.append(d); U.append(E); Q.append(S/H)
    return dict(days=np.percentile(D, [10, 50, 90]).tolist(), kwh=float(np.mean(U)), light=float(np.mean(Q)))


def dodge(b, mass, v0, kw=15., wait=0., dist=60.):
    """Seconds to move 60 m sideways out of a tow's path from speed v0 (kn), motor at full power after a delay. Thrust: ideal propeller of 0.46 m, 60% of it; half the power at speed [A]."""
    v, x, t, dt = max(v0*KN, .01), 0., 0., .1; A = math.pi/4*.46**2
    while x < dist and t < 600: T = min(.6*(2*RHO*A*(kw*900)**2)**(1/3), kw*500/v) if t >= wait else 0.; v += (T-np.interp(v/KN, b.v, b.f, left=0))/(1.1*mass)*dt; v = max(v, 0); x += v*dt; t += dt
    return t, v/KN


def report():
    p = print; out = {}; p("MAST, swinging parts:", ", ".join("%s %.0f kg at %.1f m" % q for q in PARTS)); r = {}
    for d in (0, 15, 30, 45, 60, 75, 85): q = lift(d); r[d] = q; p("  mast %2d deg above level: moment %4.1f kNm | tackle %4.1f kN, rope at the winch %4.2f kN | halyard %4.1f, boom push %4.1f, pin %4.1f kN | tackle %.2f m long" % (d, q["M"]/1e3, q["F"]/1e3, q["F"]*(1+MU)/FALL/1e3, q["halyard"]/1e3, q["boom"]/1e3, q["pin"]/1e3, q["len"]))
    f = max(q["F"] for q in r.values()); rope = f*(1+MU)/FALL; run = abs(lift(0)["len"]-lift(88)["len"])*FALL; out["lift"] = {k: v for k, v in r.items()}
    p("  greatest pull %.1f kN; with a wake x%.1f %.1f kN; rope at the winch %.2f kN steady, %.2f in a wake; winch works at %.1f and stalls at %.1f kN" % (f/1e3, SHAKE, SHAKE*f/1e3, rope/1e3, SHAKE*rope/1e3, WINCH["work"]/1e3, WINCH["pull"]/1e3)); p("  rope to haul %.0f m, %.1f minutes at full speed, %.0f at a third of it; work %.0f Wh from the battery" % (run, run/WINCH["speed"]/60, 3*run/WINCH["speed"]/60, sum(k*x for _, k, x in PARTS)*G/3600/.3))
    p("  by hand, two-speed winch 40:1, 70%% efficient: %.0f N on the handle" % (rope/(40*.7)))
    for roll, wind in ((3, 10), (5, 15), (10, 15), (10, 20)): a, b_ = side(roll, wind); p("  boat rolled %d deg, %d kn of wind across: side moment %.1f kNm, guy %.1f kN" % (roll, wind, a/1e3, b_/1e3))
    o = lying(); p("  lying on pin and crutch: %.1f m past the crutch, %.1f m past the stern, end sags %.2f m, bending %.0f MPa" % o)
    I = math.pi/64*(.13**4-.122**4); p("  boom as prop, 130 x 4 mm tube: buckles at %.0f kN over %.1f m, push %.1f kN" % (math.pi**2*70e9*I/PROP**2/1e3, PROP, max(q["boom"] for q in r.values())/1e3))
    W.Q_["wp"] = M.waterplane(); W.setup(); g = json.load(open(os.path.join(W.HERE, "scow20_out.json"))); z = [k[2] for k in L.keel(W.Q_["w"])[1].values()]; it = L.items({n: (0, v[2], a) for (n, v), a in zip(g["gear"].items(), z)}, 8)
    it += [("rig", "mast raising gear: tackle, foot block, side posts, guys, clutch, remote", 28., 3.2, 0, 2.2), ("deck gear", "larger winch at the bow, difference", 12., .75, 0, 1.4)]; s = W.float_(*W.total(it)); W.show("LOOP 22", s); out["m"] = s["m"]
    w = dict(W.Q_["w"], m=s["m"], me=s["me"], ke=s["ke"], xe=s["xe"]); b = Boat(w, W.Q_["b"].gz(18, s["me"], s["ke"])*s["me"]*G/1e3)
    p("DODGING a tow: 60 m sideways"); out["dodge"] = {}
    for n, v0, wt in (("motor turning, 3.5 kn", 3.5, 0), ("motor turning, stopped", 0, 0), ("motor off and stowed, 20 s to start, stopped", 0, 20)): t, v = dodge(b, s["m"], v0, wait=wt); out["dodge"][n] = t; p("  %-46s %.0f s, %.1f kn by then; a tow closing at 10 kn covers %.0f m" % (n, t, v, t*10*KN))
    p("  ten minutes at 15 kW: %.1f kWh" % (15/6)); p("RIVER LEG, Alton to Paducah, motor never off (at least %.1f kW), 10 kWh always kept" % Boat.idle); out["river"] = {}
    for n, sail, lim in (("mast down, motor only", False, 99.), ("motor-sailing in any wind", True, 99.), ("motor-sailing, waiting for a fair wind", True, .7)):
        for v in (3., 3.5, 4.): t = R.table(b, v, sail, (2.5, -1.5), R.SHELTER); q = trips(t, 40.96, .8*L.SUN, limit=lim); out["river"]["%s|%.1f" % (n, v)] = q; p("  %-40s %.1f kn: %.0f kWh; propeller only idling %.0f%% of the hours; %.0f days typical (%.0f to %.0f)" % (n, v, q["kwh"], 100*q["light"], q["days"][1], q["days"][0], q["days"][2]))
    p("CURRENT, average battery use per nautical mile over the ground at 3.5 kn, any wind, motor-sailing"); t = R.table(b, 3.5, True, (2.5, -1.5), R.SHELTER)
    for nme, a in (("Mississippi, with the current", slice(0, 7)), ("Ohio, against it", slice(7, 10))): m = R.mean(t)[a]; p("  %-32s %.0f nm, %.1f kWh, %.0f hours, %.2f kWh a mile" % (nme, sum(x[2] for x in m), sum(x[4] for x in m), sum(x[3] for x in m), sum(x[4] for x in m)/sum(x[2] for x in m)))
    json.dump(out, open(os.path.join(W.HERE, "scow22_out.json"), "w"), default=float)


if __name__ == "__main__": report()
