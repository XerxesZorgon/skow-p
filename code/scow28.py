"""Scow loop 28: rudders and steering. Immersion, helm balance, blade, stock, bearings, kick-up fuse, wheels, links, inside helm, control at low speed.
Own design, study only: NOT for construction. Run: python scow28.py (needs scow27.py, scow26.py and their files). SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, KN, pi = 9.81, 1025., .514444, math.pi
# rudder: stock axis leans outward; heights above water on the axis
R = dict(x=11.50, y=1.70, z=.50, lean=8., tip=-1.35, top=-.02, pivot=-.094, root=.46, end=.36, thick=.062, bal=.18, up=1.42, sweep=35.)
OLD = dict(R, y=1.545, z=.31, root=.45, end=.30)
WL = 6.35                                                          # keel's centre, m from the bow


def chord(r, z): f = np.clip((r["top"]-z)/(r["top"]-r["tip"]), 0, 1); return r["root"]+(r["end"]-r["root"])*f


def wet(r, heel, side=1, sink=.034, zmin=None):
    """Blade area under water, and height of its middle, for the leeward (side = 1) or windward rudder with the boat heeled; level sea."""
    z = np.linspace(r["tip"], r["top"], 200); y = r["y"]+(r["z"]-z)*math.tan(math.radians(r["lean"])); h = math.radians(heel); d = z*math.cos(h)-side*y*math.sin(h)-sink; w = d < 0; c = chord(r, z); dz = (z[1]-z[0])/math.cos(math.radians(r["lean"])); A = (c*w).sum()*dz; return A, (z*c*w).sum()/max(1e-9, (c*w).sum())


def balance(out):
    """Rudder needed to hold a straight course when heeled: the sails pull to leeward of the hull's middle."""
    p = print; p("HOLDING A COURSE: the drive of the sails acts far out to leeward when heeled")
    for n, v, heel, drive in (("15 kn of wind, close to the wind", 7., 12, 1.9e3), ("18 kn, close to the wind", 7.2, 16, 2.2e3), ("fast reach", 9., 20, 4.0e3), ("gust, 30 degrees of heel", 9., 30, 4.8e3), ("gust, 35 degrees, about to round up", 8.5, 35, 5.2e3)):
        arm = 9.0*math.sin(math.radians(heel)); M = drive*arm*.9; q = .5*RHO*(v*KN)**2; r = []
        for k in (OLD, R): a, _ = wet(k, heel); b, _ = wet(k, heel, -1); F = M/(k["x"]-WL); r.append((a, b, F/(q*(a+.7*b))))
        p("  %-36s turning moment %4.1f kNm: old rudders %.2f + %.2f m2 under water, lift coefficient needed %.2f; new %.2f + %.2f m2, %.2f" % (n, M/1e3, *r[0], *r[1])); out["bal%d" % heel] = r
    p("  a clean blade stalls at about 1.0 to 1.1; near the surface it draws air earlier, so stay under about 0.7 [A]")


def loads(out):
    p = print; A, zc = wet(R, 25); S0 = math.cos(math.radians(R["lean"])); L1 = (R["z"]-zc)/S0; span = (R["up"]-R["z"])/S0; out["area"] = A; p("ONE RUDDER, fully under water: %.2f m2, middle %.2f m below the lower bearing; bearings %.2f m apart" % (A, L1, span)); res = {}
    for v in (7, 10, 14):
        F = .5*RHO*(v*KN)**2*A*1.1; Ms = F*L1; zb = np.linspace(R["tip"], R["pivot"], 200); c = chord(R, zb); Fb = F*c.sum()*(zb[1]-zb[0])/S0/A; Mb = Fb*((c*(R["pivot"]-zb)).sum()/c.sum())/S0; res[v] = dict(F=F, Ms=Ms, Mb=Mb, low=F*(span+L1)/span, up=F*L1/span, T=F*.060)
        p("  %2d kn, hard over (lift coefficient 1.1 [A]): %.1f kN; %.1f kNm in the stock at the lower bearing, %.1f in the blade at the kick-up bolt; bearings %.1f and %.1f kN; turning the rudder takes %.2f kNm" % (v, F/1e3, Ms/1e3, Mb/1e3, res[v]["low"]/1e3, res[v]["up"]/1e3, res[v]["T"]/1e3))
    m = res[14]; out["loads"] = res; p("STOCK at 14 kn"); st = {}
    for n, D, t, sy, rho in (("duplex steel, solid 60 mm", .06, .03, 460e6, 7800), ("duplex steel, solid 80 mm (loop 26)", .08, .04, 460e6, 7800), ("duplex steel, solid 90 mm", .09, .045, 460e6, 7800), ("aluminium 6082 tube 120 x 15 mm", .12, .015, 250e6, 2700), ("aluminium 6082 tube 130 x 18 mm", .13, .018, 250e6, 2700)):
        I = pi/64*(D**4-(D-2*t)**4); s = math.hypot(m["Ms"]/(I/(D/2)), math.sqrt(3)*m["T"]/(I/(D/2))/2); kg = pi/4*(D*D-(D-2*t)**2)*rho*1.10; st[n] = (sy/s, kg); p("  %-38s %3.0f MPa, x%.1f before it bends for good; %.0f kg each" % (n, s/1e6, sy/s, kg))
    out["stock"] = st; h = R["thick"]; w = .24
    for t in (.003, .004, .005): p("  blade, glass and epoxy straps %.0f mm thick, %.0f mm wide each side of a foam and wood core: %.0f MPa of about 450 [A], x%.1f" % (t*1e3, w*1e3, m["Mb"]/(w*t*(h-t))/1e6, 450e6/(m["Mb"]/(w*t*(h-t)))))
    out["blade"] = 450e6/(m["Mb"]/(w*.005*(h-.005)))
    t = .015; g = .066; H = .40; Ih = 2*(H*t**3/12+H*t*(g/2+t/2)**2); s = m["Ms"]*.75/(Ih/(g/2+t)); p("  head, two aluminium cheeks 15 x 400 mm joined into a box: %.0f MPa, x%.1f" % (s/1e6, 250e6/s*.6)+" with the weld loss of 40%"); out["head"] = 250e6*.6/s
    p("BEARINGS: lower %.0f kN on 120 x 120 mm: %.1f MPa; hull there 18 mm + 18 mm pad, on a ring frame at 11.50 m: plywood pressed with %.1f MPa of about 20 [A]; upper %.0f kN into 12 + 24 mm of deck: %.1f MPa" % (m["low"]/1e3, m["low"]/.0144/1e6, m["low"]/(.16*.036)/1e6, m["up"]/1e3, m["up"]/(.14*.036)/1e6)); out["press"] = (20e6/(m["low"]/(.16*.036)), 20e6/(m["up"]/(.14*.036)))
    return res


def fuse(out):
    p = print; q = .5*RHO*(14*KN)**2; A = wet(R, 25)[0]*.83; drag = q*A*.09; arm = .58; hold = drag*arm; d = .010; Fp = 2*pi/4*d*d*130e6; Mr = Fp*.15; tip = (R["pivot"]-R["tip"])/math.cos(math.radians(8)); p("KICK-UP: water at 14 kn, rudder at an angle, pushes the blade back with %.2f kNm; an aluminium pin 10 mm at 150 mm from the bolt lets go at %.1f kNm = %.1f kN at the tip; the stock then sees %.1f kNm of its %.0f" % (hold/1e3, Mr/1e3, Mr/tip/1e3, Mr/tip*(R["z"]-R["tip"])/1e3, 250e6*math.pi/32*(.13**4-.094**4)/.13/1e3)); out["fuse"] = (hold, Mr, Mr/tip)
    for up in (0, 35, 55, 70): z = R["pivot"]-tip*math.cos(math.radians(up)); xcp = .58*math.sin(math.radians(up)); a4 = .5*RHO*(4*KN)**2*A*.9*(xcp+.03); p("  blade swung back %2d degrees: %.2f m deep; steering effort at 4 kn %.2f kNm" % (up, -z, a4/1e3))
    p("  keels raised need 0.94 m")


def links(res, out):
    p = print; arm = .25; lat = 2*arm*math.sin(math.radians(R["sweep"])); spr = 9*.015875; turns = lat/spr
    p("WHEELS AND LINKS: arm %.2f m on each stock, one bar across the stern moves %.0f mm; chain wheel of 9 teeth, 5/8 inch: %.1f turns of the wheel from side to side" % (arm, lat*1e3, turns))
    for n, T in (("7 kn, normal steering", .25*res[7]["T"]), ("9 kn, gust", .6*res[7]["T"]*(9/7)**2), ("14 kn, hard over", res[14]["T"]*1.2)):
        F = T/arm; h = F*spr/2/pi/.33/.75; cyl = pi/4*(.040**2-.018**2); P = F/cyl; hp = P*40e-6/2/pi/.19/.8; out[n] = (F/1e3, h, P/1e5, hp); p("  %-24s bar %.2f kN; hand on a cockpit wheel %.0f N; inside wheel through oil: %.0f bar, %.0f N" % (n, F/1e3, h, P/1e5, hp))
    v = pi/4*(.040**2-.018**2)*lat; p("  cylinder 40/18 mm, stroke %.0f mm: %.0f cc, inside wheel %.1f turns with a pump of 40 cc a turn" % (lat*1e3, v*1e6, v/40e-6)); Fm = res[14]["T"]*1.2/arm; p("  autopilot pump: side to side in 12 s against %.1f kN: %.0f W at worst; %.0f W against a normal load" % (Fm/1e3, Fm*lat/12/.6, out["7 kn, normal steering"][0]*1e3*lat/12/.6))


def slow(out):
    """Turning forces at low speed: rudders without the propeller's stream, against the wind on the side."""
    p = print; A = wet(R, 0)[0]*2; p("SLOW SPEED: both rudders %.2f m2, 1.7 m off the middle, so the propeller's stream misses them" % A); out["slow"] = {}
    wind = lambda k: .5*1.225*(k*KN)**2*27*1.0*.9                         # side of boat, cabin, mast 27 m2; centre 0.9 m from the keels' [A]
    p("  wind trying to turn the boat: %s" % ", ".join("%d kn %.1f kNm" % (k, wind(k)/1e3) for k in (10, 15, 20, 25)))
    for v in (.5, 1, 1.5, 2, 3, 4): M = .5*RHO*(v*KN)**2*A*.9*(R["x"]-WL); k = math.sqrt(M/(wind(1))); out["slow"][v] = (M/1e3, k); p("  %.1f kn: rudders turn with %.2f kNm, enough against %.0f kn of side wind" % (v, M/1e3, k))
    for n, T, d in (("steerable drive, half thrust 0.95 kN at 60 degrees", .95e3*math.sin(math.radians(60)), 9.78-WL), ("bow thruster 0.6 kN, 2.5 m from the bow", .6e3, WL-2.5), ("two drives 1.25 m off the middle, one ahead and one astern, 0.9 kN each", 1.8e3, 1.25)): M = T*d; out[n] = (M/1e3, math.sqrt(M/wind(1))); p("  standing still, %s: %.1f kNm, enough against %.0f kn" % (n, M/1e3, math.sqrt(M/wind(1))))
    def eff(D, V, T): a = pi/4*D*D; return 2/(1+math.sqrt(1+T/(.5*RHO*a*V*V)))
    for v, P in ((3, .89), (4, 2.32), (5, 5.17)): V = v*KN; T = P*1e3*.5/V; e = [eff(D, V, T) for D in (.46, .30, .212)]+[eff(.38, V, T/2)]; out["eff%d" % v] = e; p("  %d kn, thrust %.0f N: best possible propeller 460 mm %.0f%%, 300 mm %.0f%%, 212 mm %.0f%%: power x%.2f and x%.2f; two of 380 mm sharing the work %.0f%%, x%.2f" % (v, T, *[100*k for k in e[:3]], e[0]/e[1], e[0]/e[2], 100*e[3], e[0]/e[3]))


KG = [("two blades", 28.), ("two heads with bolts and fuses", 34.), ("two stocks", 38.), ("bearings, four", 20.), ("ring frame, pads, bearing seats", 26.), ("arms and bar across the stern", 11.), ("two cockpit wheels, pedestals, chain, wires", 34.), ("cylinder, autopilot pump, hoses, oil", 17.), ("inside wheel pump", 5.), ("lifting lines, emergency tiller", 6.)]


def report():
    p = print; out = {}; p("BLADE AREA UNDER WATER, leeward + windward, m2, by heel"); [p("  %2d degrees: old %.2f + %.2f, new %.2f + %.2f" % (h, wet(OLD, h)[0], wet(OLD, h, -1)[0], wet(R, h)[0], wet(R, h, -1)[0])) for h in (0, 5, 10, 18, 25)]
    balance(out); res = loads(out); fuse(out); links(res, out); slow(out)
    m = sum(k for _, k in KG); p("WEIGHT:", {n: k for n, k in KG}, "together %.0f kg; the list had 165" % m); out["kg"] = m
    import scow26 as Z, scow27 as Y, scow18 as W, scow14; W.Q_["wp"] = scow14.waterplane(); W.setup(); it = loop27(Z, Y); a = Z.show2("LOOP 27 again", it); s = Z.show2("LOOP 28", it+[("rudders", "rudders and steering, counted part by part", m-165., 11.2, 0, .55)]); out["weight"] = s["m"]; out["zero"] = s["zero"]; json.dump(out, open(os.path.join(HERE, "scow28_out.json"), "w"), default=float); return out


def loop27(Z, Y):
    m = Y.mk().kg+25; it = Z.boat(); add = [k for k in Z.ADDS if "carbon mast" not in k[0] and "corner pane" not in k[0] and "chainplates" not in k[0]]+[("carbon mast instead of 160 kg", "rig", m-160, 5., 0, 10.5), ("chainplates, straps and pads", "rig", 17., 6.09, 0, .9), ("wider rollers and mast foot", "deck gear", 5., 7., 0, 2.6)]; cut = [k for k in Z.CUTS if k[0] != "no watermaker"]
    return [((*k[:4], 1.8, k[5]) if "tools" in k[1] else k) for k in it+[(g, n, m_, x, y, z) for n, g, m_, x, y, z in add]+[(g, "less: "+n, -m_, x, y, z) for n, g, m_, x, y, z, _ in cut]]


if __name__ == "__main__": report()
