"""Scow loop 30: could the keels be dropped to stay afloat? Foam instead; door sill and step coaming; hardtop joint; battery boxes and their vents.
Own design, study only: NOT for construction. Run: python scow30.py (needs scow29.py and its files). SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
import scow29 as D
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, pi = 9.81, 1025., math.pi; FOAM = 35.
DENS = dict(hull=750., cabin=450., deck=700., furniture=550., rudders=1500., loads=1000., systems=1900., rig=1e9)          # kg/m3 of what each group is made of, for its own lift under water [A]
DENS["deck gear"] = 2500.; PLY = ("keel case walls and tops", "floor frames")


def boat():
    import scow28 as K, scow26 as Z, scow27 as Y, scow18 as W, scow14; W.Q_["wp"] = scow14.waterplane(); W.setup(); m = sum(k for _, k in D.KG); it = [((*q[:3], 7.38, *q[4:]) if q[1].startswith("battery, new") else q) for q in K.loop27(Z, Y)]+[("rudders", "rudders and steering, counted part by part", sum(k for _, k in K.KG)-165., 11.2, 0, .55), ("systems", "two pods instead of one drive", 2.5, 9.78, 0, -.1), ("systems", "tight floor, walls, pumps, less the 15 kg allowed", m-15., 6.6, 0, .05)]
    return it, Z, W


def keels(it, W):
    """Weight, volume and centre of the two keels that would fall away: lead, fins, heads."""
    b = W.Q_["w"]; zl = b["pz"]-1.99*math.cos(b["beta"]); q = [(W.LEAD, 11340., 6.394, zl)]+[(1.08*k[2], 7850. if "fairings" not in k[1] else 900., k[3], k[5]) for k in it if k[1] in ("steel boxes in the fins", "fin fairings", "keel heads and tip brackets")]; m = np.array([k[0] for k in q]); v = m/[k[1] for k in q]; return m.sum(), v.sum(), (m*[k[2] for k in q]).sum()/m.sum(), (m*[k[3] for k in q]).sum()/m.sum(), (v*[k[2] for k in q]).sum()/v.sum(), (v*[k[3] for k in q]).sum()/v.sum()


def drop(out, it, W, s):
    p = print; mk, vk, xk, zk, xv, zv = keels(it, W); M = float(s["m"]); slot = float(RHO*W.Q_["w"]["slot"]); net = mk-RHO*vk; out["net"] = (mk, net); p("THE TWO KEELS: %.0f kg, %.2f m3; in water they pull down with %.0f kg, centre %.2f m below the waterline" % (mk, vk, net, -zk))
    me = M+slot; xe = (M*float(s["xg"])+slot*7.35)/me; ze = (M*float(s["zg"])-slot*.15)/me; m2 = me-net; x2 = (me*xe-mk*xk+RHO*vk*xv)/m2; z2 = (me*ze-mk*zk+RHO*vk*zv)/m2; p("  boat without them: %.0f kg, centre of gravity %.2f m above water (with: %.2f)" % (M-mk, (M*float(s["zg"])-mk*zk)/(M-mk), float(s["zg"]))); a0 = D.solve(me, xe, ze, []); a1 = D.solve(m2, x2, z2, []); p("  rises %.0f mm" % (1e3*(a0["S"]-a1["S"]))); out["rise"] = 1e3*(a0["S"]-a1["S"])
    b = W.Q_["b"]; r = {}
    for n, m, z in (("with keels", me, ze), ("keels dropped", m2, z2)): r[n] = {h: b.gz(h, m, z)*m*G/1e3 for h in (10, 20, 30, 45, 60, 75, 90, 100, 110, 120)}; z_ = list(r[n].items()); lim = next((x0+(x1-x0)*y0/(y0-y1) for (x0, y0), (x1, y1) in zip(z_[:-1], z_[1:]) if y0 > 0 >= y1), 0.); r[n]["limit"] = lim; p("  %-14s righting moment 10/20/30/45/60/90 deg: %s kNm; rights itself up to %.0f deg" % (n, " / ".join("%.0f" % r[n][h] for h in (10, 20, 30, 45, 60, 90)), lim))
    out["gz"] = {k: {str(i): float(j) for i, j in v.items()} for k, v in r.items()}
    one = net/2*1.61*G/1e3; h = np.linspace(0, 40, 81); g = np.array([b.gz(float(x), m2+net/2, (z2*m2+net/2*zk)/(m2+net/2))*(m2+net/2)*G/1e3-one*math.cos(math.radians(x)) for x in h]); i = int(np.argmax(g > 0)); out["one"] = float(h[i]); p("  if only one lets go: the other pulls the boat over to %.0f degrees" % h[i])
    fl = {}; T = [("owner's cabin and saloon, forward half (hole at the step)", [(1.5, 4.15, 9.), (4.15, 6.03, .35)]), ("saloon, both halves", [(4.15, 8.29, .35)]), ("everything behind the bow storage open", [(1.5, 12., 9.)])]
    for n, f in T:
        for k, m, x, z in (("with keels", me, xe, ze), ("keels dropped", m2, x2, z2)):
            q = D.solve(m, x, z, f); ok = q is not None and max(q["bow"]-1.55, q["stern"]-1.40) < 0; rm = [D.solve(m, x, z, f, hh)["gz"]*m*G/1e3 for hh in (10, 20, 30)] if ok else None; fl[n, k] = (q["step"], q["aft"], rm) if ok else None; p("  %-58s %-14s %s" % (n, k, "water %.2f m at the step, %.2f at the cockpit door; righting moment 10/20/30 %.0f / %.0f / %.0f kNm" % (q["step"], q["aft"], *rm) if ok else "hull shape alone cannot carry it"))
    out["fl"] = {" | ".join(k): v for k, v in fl.items()}
    L = 0.; w = 0.
    for g_, n, m, *_ in it:
        mm = m*(1 if g_ == "loads" else 1.08); d = DENS.get(g_, 7850.); d = 650. if n in PLY else 900. if n == "fin fairings" else d; L += mm/d*RHO
    L += W.LEAD/11340*RHO; p("FULL OF WATER, everything under water: the materials lift %.0f of %.0f kg [A]; missing %.0f kg = %.1f m3 of foam; with keels dropped missing %.0f = %.1f m3" % (L, M, M-L, (M-L)/(RHO-FOAM), M-L-net, (M-L-net)/(RHO-FOAM))); out["swamp"] = (L, M-L, (M-L)/(RHO-FOAM), M-L-net, (M-L-net)/(RHO-FOAM))
    v = net/(RHO-FOAM); p("  foam that gives the same lift as dropping the keels: %.1f m3, %.0f kg" % (v, v*FOAM)); out["foam"] = (v, v*FOAM); hole = .6*pi/4*.1**2*math.sqrt(2*G*.17)*3600; p("  each shaft hole left open, 100 mm at 0.17 m deep: %.0f m3 an hour, two to four of them" % hole); out["hole"] = hole; return me, xe, ze


def floors(out, it, W, me, xe, ze):
    """Holes at a wall flood two spaces. Foam along the sides under the saloon floor takes room from the water; or the keels go."""
    p = print; xx, zz = np.meshgrid(D.X, D.ZG, indexing="ij"); cell = 2*D.DX*D.DZ; v = lambda a, b: (D.HW*cell)[(xx >= a) & (xx < b) & (zz < .35)].sum(); w = lambda a, b: (np.maximum(D.HW-.03-1.5, 0)*cell)[(xx >= a) & (xx < b) & (zz >= -.6) & (zz < .30)].sum()
    f = (w(4.2, 6.0), w(6.07, 8.25)); out["foamv"] = f; p("FOAM along the sides under the saloon floor: %.2f + %.2f m3, %.0f kg" % (*f, sum(f)*FOAM)); mk, vk, xk, zk, xv, zv = keels(it, W); net = mk-RHO*vk; m2 = me-net; x2 = (me*xe-mk*xk+RHO*vk*xv)/m2; z2 = (me*ze-mk*zk+RHO*vk*zv)/m2; out["wall"] = {}
    for n, fl, tot, fo in (("hole at the step", [(1.5, 4.15, 9.), (4.15, 6.03, .35)], v(1.5, 6.03), f[0]), ("hole at the middle wall", [(4.15, 8.29, .35)], v(4.15, 8.29), sum(f)), ("hole at the cockpit door", [(6.03, 10.2, .35)], v(6.03, 10.2), f[1])):
        q = [D.solve(me, xe, ze, fl), D.solve(me, xe, ze, fl, 0., .9-fo/tot), D.solve(m2, x2, z2, fl)]; r = [(k["step"], k["aft"]) for k in q]; out["wall"][n] = r; p("  %-26s water at step / cockpit door, m: as it is %.2f / %.2f | foam %.2f / %.2f | keels dropped %.2f / %.2f   (floor 0.35, sill and boards to 0.55)" % (n, *[j for k in r for j in k]))


FOAMS = ((.45, 1.45, .55, 1.25, 0., "at the bow"), (8.45, 10.75, .45, 1.32, 1.56, "beside the cockpit"), (4.20, 8.25, -.60, .30, 1.50, "under the floor, along the sides"), (0., 1.50, -.75, 1.5, 0., "bow storage shut and dry"))          # x from-to, z from-to, outside this half width


def space():
    """Room for foam in the drawn places, m3 and centre."""
    xx, zz = np.meshgrid(D.X, D.ZG, indexing="ij"); r = []
    for a, b, c, e, y0, n in FOAMS: v = np.maximum(D.HW-.03-y0, 0)*2*D.DX*D.DZ*((xx >= a) & (xx < b) & (zz >= c) & (zz < e)); r.append((n, v.sum(), (v*xx).sum()/v.sum(), (v*zz).sum()/v.sum()))
    return r


def swamped(out, it, W, me, xe, ze, foam=(1., 1., 0., 0.), gone=False, heels=(0, 10, 20, 30, 45), scale=1.):
    """Whole boat open to the sea, bow to stern: only foam and what the boat is made of carry it. Skin at its place; the rest spread evenly below the deck [A]. Deck and cabin top count for nothing, as they are above water."""
    mk, vk, xk, zk, xv, zv = keels(it, W); vol = lambda g: scale*sum(1.08*k[2] for k in it if k[0] == g)/DENS[g]; skin = vol("hull"); rest = vol("furniture")+vol("systems")+vol("loads")/1.08+sum(1.08*k[2] for k in it if k[1] in PLY)/650.*scale
    net = mk-RHO*vk; m, x, z = me, xe, ze; x = (me*xe-mk*xk+RHO*vk*xv)/(me-net); z = (me*ze-mk*zk+RHO*vk*zv)/(me-net); m = me-net                                                   # boat without the keels...
    slot = RHO*W.Q_["w"]["slot"]; x = (m*x-slot*7.35)/(m-slot); z = (m*z+slot*.15)/(m-slot); m -= slot                                                                      # ...and without the water in the slots, which is outside now
    ny = 80; yy = (np.arange(ny)+.5)/ny*2-1; xx, zz = np.meshgrid(D.X, D.ZG, indexing="ij"); cell = (D.HW*2/ny*D.DX*D.DZ)[:, :, None]*np.ones(ny); y = D.HW[:, :, None]*yy; edge = np.zeros(ny); edge[[0, -1]] = 1; below = (zz < 1.45); a_ = (np.gradient(D.HW, D.DZ, axis=1)**2+1)**.5*(D.HW > 0)*below; dv = (a_/a_.sum()*skin/2)[:, :, None]*edge+cell*below[:, :, None]*rest/(cell*below[:, :, None]).sum()
    for f, (a, b, c, e, y0, n) in zip(foam, FOAMS): q = ((xx >= a) & (xx < b) & (zz >= c) & (zz < e))[:, :, None] & (abs(y) >= y0); dv = np.maximum(dv, cell*q*f*.95); mf = (cell*q*f*.95).sum()*(FOAM if b != 1.5 else 0.); xf, zf = (a+b)/2, (c+e)/2; x = (m*x+mf*xf)/(m+mf); z = (m*z+mf*zf)/(m+mf); m += mf
    r = []; S, t = .8, 0.; W_ = m if gone else m+net; X_ = x if gone else (m*x+net*xk)/W_; Z_ = z if gone else (m*z+net*zk)/W_
    for hd in heels:
        h = math.radians(hd); last = None
        for _ in range(400):
            w = zz[:, :, None]*math.cos(h)-y*math.sin(h) < S+t*(xx-D.WL)[:, :, None]; v = dv*w; V = v.sum(); xb = (v*xx[:, :, None]).sum()/max(V, 1e-6); e1, e2 = W_/RHO-V, X_-xb; S += np.clip(e1/12., -.05, .05); t += np.clip(e2/250., -.004, .004)
            if abs(e1) < .01 and abs(e2) < .02: break
            if S > 2.2 or abs(t) > .3: return None
        yb, zb = (v*y).sum()/V, (v*zz[:, :, None]).sum()/V; r.append((S+t*(0-D.WL), S+t*(8.29-D.WL), S+t*(11.95-D.WL), (yb*math.cos(h)+zb*math.sin(h)-Z_*math.sin(h))*W_*G/1e3))
    return r, dv.sum(), W_


def swamp(out, it, W, me, xe, ze):
    p = print; sp = space(); [p("ROOM FOR FOAM %s: %.2f m3, centre %.2f m from the bow, %.2f m above water" % k) for k in sp]; out["space"] = sp; p("WHOLE BOAT OPEN, bow to stern (deck edge at 1.55 m at the bow, 1.40 at the stern; no use of deck or roof):"); out["sw"] = {}
    C = (("bow dry, no foam, keels on", (0, 0, 0, 1), 0), ("bow dry, no foam, keels dropped", (0, 0, 0, 1), 1), ("bow dry, 3.9 m3 of foam, keels on", (0, 1, 1, 1), 0), ("bow dry, 3.9 m3 of foam, keels dropped", (0, 1, 1, 1), 1))
    for n, f, g in C:
        for sc in (1., .85):
            q = swamped(out, it, W, me, xe, ze, f, bool(g), scale=sc); out["sw"]["%s %.2f" % (n, sc)] = q
            p("  %-40s materials x%.2f: %s" % (n, sc, "sinks to the deck or below it" if q is None or max(q[0][0][0]-1.55, q[0][0][2]-1.40) > 0 else "water %.2f m at the bow, %.2f at the cockpit door, %.2f at the stern; righting moment 10/20/30/45: %s kNm" % (*q[0][0][:3], " / ".join("%.1f" % k[3] for k in q[0][1:])))+("" if q is None else "   [all lift %.0f kg for %.0f]" % (q[1]*RHO, q[2])))


def hardtop(out):
    F = 10.5e3; E = 8.7e3*1.5/.975; b = math.hypot(E/4, F/8); br = b/(.010*.060)/1e6; W_ = .25*.012**2/6; s = E*.045/W_/1e6; p = print; out["top"] = (30/br, 23e3/b, 240/s); p("HARDTOP JOINT: two aluminium angles 250 x 12 mm, 0.975 m off the middle (%.1f kN each up or down), four M10 bolts each: %.1f kN a bolt; timber %.1f MPa of 30 [A] (x%.0f), bolt x%.0f, angle %.0f MPa of 240 (x%.1f)" % (E/1e3, b/1e3, br, 30/br, 23e3/b, s, 240/s)); up = .5*1.225*(50*.514)**2*1.2*8.5; p("  wind of 50 kn lifting it: %.1f kN" % (up/1e3))


def battery(out):
    p = print; ah = 100.; p("BATTERY GAS, one cell of 100 Ah failing, 16 cells in a pack, 4 packs in a bank; gas 1.2 l per Ah typical when well charged, 3.1 the most, at a quarter charge [S]; burns from about 6% in air [A]")
    for n, l in (("typical", 1.2), ("most", 3.1)):
        for k, c in (("one cell", 1), ("one pack", 16)): v = l*ah*c; out["gas %s %s" % (n, k)] = v; p("  %-8s %-9s %5.0f l: %4.0f%% of the 5 m3 under half the saloon, %3.0f%% of the 45 m3 cabin" % (n, k, v, v/50., v/450.))
    q = 3.1*ah/60/1e3; d = .09; v = q/(pi/4*d*d); dp = .5*1.0*v*v*(1.5+4+.03*4/d); p("  vent 90 mm from a closed box: one cell in a minute, %.0f l/s, %.1f m/s, back pressure %.0f Pa; a whole pack in ten minutes %.0f l/s, %.0f Pa" % (q*1e3, v, dp, 3.1*ah*16/600, .5*(3.1*ah*16/600/1e3/(pi/4*d*d))**2*(5.5+.03*4/d))); out["vent"] = (q*1e3, v, dp)


KG = [("door sill, coaming and board at the step", 9.), ("two battery boxes, lined", 26.), ("vents, sensors, switches, water inlet", 10.), ("hardtop angles, bolts, pads", 5.), ("foam blocks under the saloon floor", 46.)]


def report():
    p = print; out = {}; it, Z, W = boat(); m = sum(k for _, k in KG); it = it+[("systems", "battery boxes, vents, sills", m, 6.2, 0, .1)]; s = Z.show2("LOOP 30", it); out["weight"] = s["m"]; out["zero"] = s["zero"]; p("  added:", dict(KG)); me, xe, ze = drop(out, it, W, s); floors(out, it, W, me, xe, ze); swamp(out, it, W, me, xe, ze); hardtop(out); battery(out); json.dump(out, open(os.path.join(HERE, "scow30_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
