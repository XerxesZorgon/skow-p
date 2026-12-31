"""Scow loop 35: two 15 kW steerable pods fitted; batteries, cables, pod mounting; real solar panels in real sizes; bottom and bilge strips back to 18 mm.
Own design, study only: NOT for construction. Run: python scow35.py (needs scow19.py, scow29.py, scow31.py to scow34.py). SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
from shapely.geometry import box
import scow19 as M, scow29 as D, scow31 as C, scow32 as Q, scow33 as V, scow34 as L
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, KN = 9.81, 1025., .514444; p = print
POD = dict(kw=16.3, amp=339., kg=54., d=.38, T0=160*G)                                       # Aquamot UF150e: 48 V, 16.3 kW in, 339 A, 54 kg [S]; propeller 380 mm and standing thrust 160 kg [A], as published for the SeaDrive 15 kW
BANK = dict(packs=4, ah=100., volt=51.2, lim=100., use=.8)                                    # four packs of 5.12 kWh in each of two banks; 100 A lasting discharge each [S]
KEEP = ("Foredeck", "Bow storage", "Cockpit floor", "Cabin walls")
SOLID = dict(n=3, w=400., kg=22., size=(1.722, 1.134)); BEND = dict(n=10, w=82., kg=1.1, size=(.546, .855))      # framed glass panels on the hardtop; Solbian SP24 on the roof [S]


def weights(out):
    o = {}
    import io, contextlib
    with contextlib.redirect_stdout(io.StringIO()): L.cuts(o)
    a = [("hull", "less: "+r[0], -r[2], r[3], 0, r[4]) for r in o["cuts"] if r[0].startswith(KEEP)]; sol = SOLID["n"]*SOLID["kg"]+8.+BEND["n"]*BEND["kg"]+4.; b = [("loads", "less: small life raft", -22., 10.6, 0, .8), ("loads", "less: clothes, bedding, galley kit", -30., 3.6, 0, .6), ("deck gear", "less: lighter deck gear", -23., 6.6, 0, 1.75)]
    e = [("systems", "two 15 kW pods instead of 7.5", 2*POD["kg"]-90., 9.78, 0, -.1), ("systems", "cables, fuses, switches for the pods", out["cable_kg"], 7.4, .2, .1), ("hull", "pads under the pods", out["pad_kg"], 9.78, 0, -.1), ("systems", "solar panels as chosen, against 90 kg", sol-90., 8., 0, 2.53)]
    it, Z, W = L.boat(a+b+e); s = Z.show2("LOOP 35", it); out["m"] = s["m"]; out["solar_kg"] = sol; p("  plywood cuts kept %.0f kg, three equipment cuts %.0f, pods %+.0f, cables %+.0f, pads %+.0f, solar panels %+.0f (before 8%% growth)" % (-sum(k[2] for k in a), -sum(k[2] for k in b), *[k[2] for k in e])); return Z, s


def cables(out):
    n = BANK; full = 2*POD["amp"]; per = POD["amp"]/n["packs"]; E = 2*n["packs"]*n["ah"]*n["volt"]/1e3*n["use"]; p("BATTERIES: each pod at full power draws %.0f A from its own bank of %d packs: %.0f A a pack, limit %.0f; with 3 kW for the house %.0f A; both pods full: %.0f kW, %.0f minutes from full" % (POD["amp"], n["packs"], per, n["lim"], per+3e3/48/n["packs"], 2*POD["kw"], 60*E/(2*POD["kw"])))
    p("  one bank lost: the other runs one pod at full power, or both at half"); kg = 0; r = []
    for name, one in (("port bank at 4.55 m, 7.0 m to its pod", 7.0), ("starboard bank at 7.38 m, 4.0 m to its pod", 4.0)):
        for a in (85., 107.):
            R = .0175*2*one/a; p("  %s, copper %.0f mm2: loses %.2f V (%.1f%%), %.0f W, %.0f W a metre of cable" % (name, a, R*POD["amp"], 100*R*POD["amp"]/48, R*POD["amp"]**2, .0175/a*POD["amp"]**2)); r.append((one, a, R*POD["amp"]/48))
        kg += 2*one*1.2
    out["cable_kg"] = kg+8.; out["amps"] = per; out["minutes"] = 60*E/(2*POD["kw"]); out["drop"] = r; p("  cable 107 mm2 at 1.2 kg a metre [A]: %.0f kg, with fuses, switches and cross-over switch %.0f" % (kg, kg+8))


def mount(out, F=10e3, arm=.55):
    M_ = F*arm; b, h, a = .045, .095, .79; Z_ = b*h*h/6*1.35; pull = M_/.60; along = M_/2/2/Z_; across = pull*a/4/Z_; t = .054; pad = M_/2/(.60*t*t/6); bolt = M_/(.22*2)/(58e-6)/1e6
    p("POD MOUNT: a log pushing with %.0f kN at the propeller [A] bends the mount with %.1f kNm. From ahead: two stringers %.0f MPa (x%.1f); from the side, if turned, on three stringers: %.0f MPa (x%.1f); plywood pad 36 mm on the 18 mm bottom, 0.85 x 0.60 m: %.0f MPa (x%.1f); four bolts M10: %.0f MPa of 450 (x%.1f)" % (F/1e3, M_/1e3, along/1e6, V.FIR/along, across/1e6, V.FIR/across, pad/1e6, V.PLY/pad, bolt, 450/bolt)); out["mount"] = (V.FIR/along, V.FIR/across, V.PLY/pad, 450/bolt); out["pad_kg"] = 2*.85*.60*.036*500*1.1


def solar(out):
    w = SOLID["n"]*SOLID["w"]; b = BEND["n"]*BEND["w"]; old = 13.7*.21*1e3; hot = .92; now = w+b*hot; d = M.SUN*now/old; a = SOLID["n"]*np.prod(SOLID["size"]), BEND["n"]*np.prod(BEND["size"])
    p("SOLAR: hardtop %d framed panels %.0f W, %.1f m2; roof %d bendable %.0f W, %.1f m2, %.0f%% lost to heat [A]; together %.0f W against %.0f assumed since loop 17: %.1f kWh a day against %.1f" % (SOLID["n"], w, a[0], BEND["n"], b, a[1], 100*(1-hot), now, old, d, M.SUN)); out["solar"] = (w, b, now, old, d, M.SUN)
    p("  all framed at the same size would weigh %.0f kg, not the 90 in the list" % (13.7*22/1.953+20))
    k = {(h, q): M.month(41., None, h, d*q)[0] for h in (4.5, 6.5) for q in (1, .65)}; k0 = {(h, q): M.month(41., None, h, M.SUN*q)[0] for h in (4.5, 6.5) for q in (1, .65)}; out['flat'] = [list(k.values()), list(k0.values())]; p('  battery flat at least once in a month at anchor, 4.5 / 6.5 kWh a day: average sun %.0f%% / %.0f%% (was %.0f / %.0f), winter %.0f%% / %.0f%% (was %.0f / %.0f)' % (k[4.5, 1], k[6.5, 1], k0[4.5, 1], k0[6.5, 1], k[4.5, .65], k[6.5, .65], k0[4.5, .65], k0[6.5, .65])); return d


def range_(out, Z, s, day):
    w = dict(Z.W.Q_["w"], m=s["m"], me=s["me"], ke=s["ke"], xg=s["xg"], xe=s["xe"]); r = {}; E = 41*.8
    for v in (3, 4, 5, 6):
        P0 = M.motor(w, v); T = P0*1e3*.5/(v*KN); e = lambda d, k: D.eff(d, v*KN, T/k); f = lambda d, k: P0*D.eff(.46, v*KN, T)/e(d, k); r[v] = [f(.38, 2), f(.38, 1), f(.212*math.sqrt(1.6), 2)]; p("  %d kn, calm: both pods %.1f kW, %.0f nm on 33 kWh, %.1f h; one pod alone %.1f kW; two rim drives %.1f kW" % (v, r[v][0], E/r[v][0]*v, E/r[v][0], r[v][1], r[v][2]))
    out["cruise"] = r; q = .5*RHO*(7*KN)**2; H = M.motor(w, 7)*1e3*.5/(7*KN); dr = dict(folding=q*.018, fixed=q*(.018+2*math.pi/4*.38**2*.5*1.1*.6), rim=q*2*(math.pi/4*.29**2*.8+.05*.09)); p("DRAG UNDER SAIL at 7 kn, pair of pods, of %.0f N for the hull: " % H+", ".join("%s %.0f N (%.0f%%)" % (k, v, 100*v/H) for k, v in dr.items())); out["drag"] = dict(dr, hull=H)
    L.PODS = {"two pods 15 kW": (2, POD["T0"], .38, 15e3), "one of them failed": (1, POD["T0"], .38, 15e3), "two pods 7.5 kW (before)": (2, 200*4.448, .35, 7.5e3), "one 7.5 kW": (1, 200*4.448, .35, 7.5e3)}; o = {}; L.motoring(o); out["motor"] = o["motor"]
    wind = lambda k: .5*1.225*(k*KN)**2*27*.9; Mm = [k*.7*POD["T0"]*(9.78-6.35) for k in (2, 1)]; out["turn"] = [math.sqrt(m/wind(1)) for m in Mm]; p("TURNING a stopped boat at 70%% thrust: holds against %.0f kn of side wind, %.0f with one failed" % tuple(out["turn"]))


def cutting(out):
    keep = {}; plan, dxf, chk = C.plan, C.dxf, C.check
    def mod(N):
        t = lambda q: .009 if q[1] in ("foredeck", "bow storage wall", "anchor locker wall") else .012 if q[1] == "saloon floor" else q[2]
        return [(q[0], q[1], t(q), q[3], q[4]) for q in N]+[("frames", "lengthwise web, bow", .018, q, 2) for q in (box(0, 0, 1.40, .52), box(0, 0, 1.40, .40))]+[("frames", "lengthwise web, stern", .018, box(0, 0, 1.75, .40), 2), ("frames", "pad under a pod", .018, box(0, 0, .85, .60), 4)]
    C.plan = lambda P_, t: keep.setdefault("N", plan(keep.setdefault("P", mod(P_)), 1)); C.check = lambda P_, N: chk(keep["P"], N); C.dxf = lambda N, path: dxf(N, os.path.join(HERE, "scow_39ft_cutting_plan_v8e.dxf")); Q.WEBS[2.40] = .048; o = {}; import io, contextlib
    try:
        with contextlib.redirect_stdout(io.StringIO()): Q.frames(o)
        Q.cutting(o)
    finally: C.plan, C.dxf, C.check = plan, dxf, chk
    n = o["sheets"]; buy = {k: math.ceil(1.1*v) for k, v in n.items()}; lo, hi = {"6": 99., "9": 135., "12": 165., "18": 215.}, {"6": 145.08, "9": 175.80, "12": 228.20, "18": 274.33}; p("   pieces %d, sheets %s = %d; to buy with 10%% spare: %s = %d; $%.0f to %.0f" % (sum(q[4] for q in keep["P"]), n, sum(n.values()), buy, sum(buy.values()), sum(lo[k]*v for k, v in buy.items()), sum(hi[k]*v for k, v in buy.items()))); out["sheets"] = n


def report():
    out = {}; cables(out); mount(out); d = solar(out); Z, s = weights(out); p("UNDER MOTOR"); range_(out, Z, s, d); cutting(out); json.dump(out, open(os.path.join(HERE, "scow35_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
