"""Scow loop 26: whole-boat review. Parts never checked before (mast, shrouds, chainplates, rudders, hardtop posts, stuck keel, flooding), stale numbers redone, weight that can come out.
Own design, study only: NOT for construction. Run: python scow26.py (needs scow25_out.json, scow24_out.json, scow20_out.json, q26.json and the earlier scow*.py). SI units; [A] = assumed."""
import json, math, os
import numpy as np
import scow18 as W, scow19 as L, scow14
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, KN = 9.81, 1025., .514444; pi = math.pi
J = lambda n: json.load(open(os.path.join(HERE, n)))
PIN, HEAD, MASTX, TACK, BOOM = 2.90, 16.74, 4.95, (.15, 1.75), 3.19      # heights above water; mast 0.20 m thick as drawn


def boat():
    q = J("scow20_out.json"); z = [k[2] for k in L.keel(W.Q_["w"])[1].values()]; it = L.items({n: (0, v[2], a) for (n, v), a in zip(q["gear"].items(), z)}, 8); o = J("scow25_out.json"); d = o["d"]
    return it+[("rig", "mast raising gear", 28., 3.2, 0, 2.2), ("deck gear", "larger winch", 12., .75, 0, 1.4), ("deck gear", "rollers, frame, braces", 15., 8.5, 0, 2.2), ("cabin", "windows and frames", J("scow24_out.json")["dkg"]/1.08, 5.4, 0, 1.75), ("cabin", "acrylic windscreen", d["windscreen"], 3.38, 0, 1.98), ("hull", "band of short windows", o["dkg"]-d["windscreen"], 5., 0, 1.)]


def tube(d, t): return pi/64*(d**4-(d-2*t)**4), pi/4*(d*d-(d-2*t)**2)


def raised(it):
    """Keels at 80 degrees: lead and fins swing up and aft, as in loop 19."""
    m, c = W.total(it); g = {r[1]: r[2] for r in it}; b = W.Q_["w"]["beta"]; f = 1.08*(g["steel boxes in the fins"]+g["fin fairings"]*1.09); a = math.radians(80); up = (W.LEAD*1.99*math.cos(b)+f*.90)*(1-math.cos(a)); aft = (W.LEAD*1.99+f*.92)*math.sin(a); return m, c+np.array([aft/m, 0, up/m])


def rig(rm, out):
    p = print; h = HEAD-1.51; b = 2.27; V = rm*1e3/b; P = V+40e3; T = V/math.cos(math.atan(b/h)); out["P"] = P; Lf = HEAD-PIN
    p("RIG at the greatest righting moment %.0f kNm: windward shroud %.0f kN (%.0f with a safety factor of 2.5), mast pushed down with %.0f kN (40 kN of it forestay and halyards [A])" % (rm, T/1e3, 2.5*T/1e3, P/1e3)); p("  the shroud meets the mast at %.1f degrees; mast free length %.1f m, no spreaders drawn" % (math.degrees(math.atan(b/h)), Lf)); r = {}
    for n, d, t, E, rho, l in (("as drawn: 200 mm aluminium tube, 6 mm wall [A], no spreaders", .20, .006, 70e9, 2700, Lf), ("same tube, one pair of spreaders and lower shrouds", .20, .006, 70e9, 2700, Lf/2), ("carbon tube 250 mm, 8 mm wall, no spreaders", .25, .008, 100e9, 1600, Lf), ("carbon tube 200 mm, 8 mm wall, no spreaders", .20, .008, 100e9, 1600, Lf)):
        I, A = tube(d, t); F = pi**2*E*I/l**2; r[n] = F/P; p("  %-62s buckles at %3.0f kN: x%.1f; bare tube %.0f kg" % (n, F/1e3, F/P, A*rho*16.2))
    out["mast"] = r; F = 22e3; hz = lambda T_, x: T_*x/math.hypot(h, b)
    for x in (.65, 1.14, 1.84): s = math.degrees(math.atan(x/b)); a = hz(T, x); k = (HEAD-BOOM)/h; ang = math.degrees(math.atan(b*k/(x*k))); p("  chainplates %.2f m behind the mast (%.2f m from the bow): swept %.0f degrees, hold the masthead back with %.1f kN; boom can swing out to %.0f degrees" % (x, MASTX+x, s, a/1e3, ang)); out["sweep%.2f" % x] = (s, a/1e3, ang)
    fa = math.atan((MASTX-TACK[0])/(HEAD-TACK[1])); p("  a forestay at 20 kN pulls the masthead forward with %.1f kN" % (20*math.sin(fa))); out["fore"] = 20*math.sin(fa)
    Td = 2.5*T; p("  chainplate, %.0f kN with factor: bonded plate 0.25 x 0.40 m each side of the hull side: glue %.2f MPa (4 allowed at break [A]); 8 bolts M12 alone: plywood %.0f MPa in 30 mm (crushes at about 30 [A])" % (Td/1e3, Td/(2*.25*.40)/1e6, Td/(8*.012*.030)/1e6)); out["chain"] = 4e6/(Td/(.2)); return r


def rudder(out):
    A = .42*1.1; p = print; p("RUDDERS, blade %.2f m2 each, 45 mm thick; when heeled one does all the work, lift coefficient 1.1 [A]" % A)
    for v in (7, 10, 14):
        F = .5*RHO*(v*KN)**2*A*1.1; Mb, Ms = F*.55, F*1.0; Z = .42*.045**2/6*.8; S = lambda d: pi*d**3/32; p("  %2d kn: %4.1f kN sideways; blade at the kick-up pin %.1f kNm = %.0f MPa in wood and glass (60 [A]); at the hull bearing %.1f kNm: solid steel stock 60 mm %.0f MPa, 80 mm %.0f MPa (yields at 460)" % (v, F/1e3, Mb/1e3, Mb/Z/1e6, Ms/1e3, Ms/S(.06)/1e6, Ms/S(.08)/1e6)); out["rud%d" % v] = (60e6/(Mb/Z), 460e6/(Ms/S(.06)), 460e6/(Ms/S(.08)))


def posts(out):
    F = 2*7.45e3*math.sin(math.radians(45)); I, _ = tube(.05, .004); M = F/2*1.0/2; s = M/(I/.025); p = print; out["post"] = 240e6/s; E = F*(10.45-8.30)/2.6; out["edge"] = E
    p("HARDTOP pushed sideways by the mainsheet, sheet at 45 degrees, 760 kg taken twice: %.1f kN; two posts 50 x 4 mm alone: %.0f MPa (x%.1f); if the hardtop is bolted to the back of the cabin roof it takes the push itself: %.1f kN at each side edge" % (F/1e3, s/1e6, 240e6/s, E/1e3))


def stuck(m, out):
    I = m*1.75**2*1.3; k_ = []; p = print
    for deg in (5, 10, 15):
        w = math.radians(deg)*2*pi/3.5; E = .5*I*w*w; Ib = 2*.350*.010*.040**2+2*.070**3*.010/12; K = 3*205e9*Ib/2.35**3; F = math.sqrt(2*K*E); k_.append((deg, F/1e3)); s = 311*F/36e3; p("STUCK KEEL while the boat rolls +-%d degrees every 3.5 s [A]: energy %.1f kJ, side force at the tip up to %.0f kN against 36 in the steady case; steel %.0f MPa (x%.1f)" % (deg, E/1e3, F/1e3, s, 460/s)); out["stuck%d" % deg] = 460/s


def flood(out):
    q = J("q26.json"); lost = q["under_floor_below_wl"]; aw = 30.5; hole = .6*pi/4*.10**2*math.sqrt(2*G*.4); sink = lost/(aw-4.*3.6); out["flood"] = sink; print("FLOODING: a 100 mm hole 0.4 m under water lets in %.0f litres a second, %.0f m3 an hour; a 3,700 gallon-an-hour pump moves 14" % (hole*1e3, hole*3600)); print("  space under the saloon floor below the waterline %.1f m3; if that floor and the step to the owner's cabin are watertight the boat settles about %.2f m and floats; if not, the water reaches %.1f m3 of hull below today's waterline and more as it sinks" % (lost, sink, lost+q["cabin_below_wl"]))


CUTS = [("hardtop with foam core, thinner skins", "cabin", 34., 9.75, 0, 2.5, "nothing seen; 34 kg of the highest weight"), ("aluminium anchor, 8 mm chain and rope", "loads", 40., .75, 0, .75, "anchors less well in weed or on rock"), ("no watermaker", "systems", 35., 8.9, .9, .5, "fill 100 L of water about every 5 days"), ("lighter inflatable and motor", "loads", 25., 11.9, 0, 1.3, "smaller dinghy"), ("7 days of food, not 14", "loads", 32., 6.8, -1.6, .8, "shop weekly"), ("fewer tools and spares", "loads", 25., 8.6, 0, .1, "more help from shore")]
ADDS = [("rudder stocks 80 mm", "rudders", 20., 11.3, 0, .3), ("fenders, mooring lines [not on the list before]", "loads", 35., 10.5, 0, .7), ("bilge pumps, watertight hatches in the floor", "systems", 15., 6.5, 0, .1), ("chainplates and their backing", "rig", 8., 6.09, 0, 1.1), ("carbon mast, bigger tube, over the present one", "rig", 15., 5.0, 0, 9.8), ("hardtop joint and stiffer posts", "cabin", 6., 9.4, 0, 2.2), ("glass corner pane, wiper, washer", "cabin", 12., 3.6, 1.2, 1.97)]


def show2(n, it):
    s = W.float_(*W.total(it)); W.show(n, s); return s


def report():
    W.Q_["wp"] = scow14.waterplane(); W.setup(); p = print; out = {}; it = boat(); s = show2("NOW, loop 25", it); w0 = W.Q_["w"]; W.show("  keels raised", W.float_(*raised(it))); out["now"] = s["m"]; up = W.float_(*raised(it)); out["up"] = (up["bow"], up["stern"], max(up["gz"].values()), up["zero"])
    w = dict(w0, m=s["m"], me=s["me"], ke=s["ke"], xg=s["xg"], xe=s["xe"]); r, _ = L.keel(w); p("KEEL LOADS again at %.0f kg:" % s["m"], {k: ([round(x) for x in v] if isinstance(v, list) else round(v)) for k, v in r.items() if "MPa" in k and "case" not in k and "web" not in k})
    p("SAILING:", W.sail(s)); mk = {k: round(L.motor(w, k), 2) for k in (3, 4, 5, 6)}; p("MOTORING, kW, calm:", mk)
    rm = max(s["gz"].values()); rig(rm, out); rudder(out); posts(out); stuck(s["m"], out); flood(out)
    my = sum(q[2]*(1 if q[0] == "loads" else 1.08)*q[4] for q in it); p("LIST TO PORT %.2f degrees = %.0f kg m" % (s["list"], -my))
    new = it+[(g, n, m, x, y, z) for n, g, m, x, y, z in ADDS]; p("MISSING OR NEEDED:"); [p("  %-52s %+.0f kg" % (q[0], q[2])) for q in ADDS]; a = show2("+ what is missing", new)
    cut = new+[(g, "less: "+n, -m, x, y, z) for n, g, m, x, y, z, _ in CUTS]; p("CAN COME OUT:"); [p("  %-52s %+.0f kg: %s" % (q[0], -q[2], q[-1])) for q in CUTS]; c = show2("- what can come out", cut); my2 = sum(q[2]*(1 if q[0] == "loads" else 1.08)*q[4] for q in cut); p("  port moment then %.0f kg m; moving the tools to starboard (1.8 m off the middle) gives %.0f" % (-my2, -(my2+40*1.8)))
    fix = [((*q[:4], 1.8, q[5]) if "tools" in q[1] else q) for q in cut]; e = show2("  and tools stowed to starboard", fix)
    p("  keels raised"); W.show("  keels raised", W.float_(*raised(fix))); wc = dict(w0, m=e["m"], me=e["me"], ke=e["ke"], xg=e["xg"], xe=e["xe"]); p("SAILING:", W.sail(e)); p("MOTORING, kW:", {k: round(L.motor(wc, k), 2) for k in (3, 4, 5, 6)})
    l = cut+[]; light = [q for q in cut]; m3 = W.total(light); from_ = W.float_(m3[0]-1000, m3[1]); wl = dict(w0, m=from_["m"], me=from_["me"], ke=from_["ke"], xg=from_["xg"], xe=from_["xe"]); p("WHAT 1,000 kg LESS WOULD BRING: calm motoring kW", {k: round(L.motor(wl, k), 2) for k in (3, 4, 5, 6)}, "| speed", W.sail(from_))
    out.update(add=a["m"], cut=c["m"], fin=e["m"], list=e["list"], gz={str(k): v for k, v in e["gz"].items()}, zero=e["zero"]); json.dump(out, open(os.path.join(HERE, "scow26_out.json"), "w"), default=float)


if __name__ == "__main__": report()
