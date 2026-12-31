"""Scow loop 19: the four lighter choices, no diesel generator but more battery, lighter keel gear, cap on the mast post, arch feet.
Own design, study only: NOT for construction. Run: python scow19.py. Needs scow18.py and the files it needs. SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
import scow18 as W, scow9 as K9, scow5 as E5, scow2 as D, scow16 as R, scow17 as AR
G, RHO, KN = 9.81, 1025., .514444
# ---------------------------------------------------------------- KEEL GEAR
NEW = dict(face2=.0065, step=.95, plate=.008, bore=.060, flange=(.060, .090), web=.024, rail=(.120, .060, .006))       # thinner box faces beyond 0.95 m from the pivot; head plates; hole through the shaft; floor frame flanges and web; steel rail


def keel(w):
    """Loads of loop 9 at today's weight, on the old and the lighter parts."""
    q, rm = K9.keel_cases(W.Q_["b"], w); k = K9.K; P = {n: K9.keel_check(c) for n, c in q.items()}; worst = P["tip stuck, boat pushed sideways"]; side = q["tip stuck, boat pushed sideways"][0]; r = {"most the hull can push back, kNm": rm/1e3}
    Z1, A1 = K9.box_section(*k["box"]); w_, d, t, tw = k["box"]; Z2, A2 = K9.box_section(w_, d, NEW["face2"], tw); r["fin steel at the skin MPa"] = worst["M"]/Z1/1e6; r["fin steel where it gets thinner MPa"] = side*(k["end"]-NEW["step"])/Z2/1e6
    r["head plates MPa, 12 -> 8 mm"] = [worst["M"]/(.66*t_*(.100-t_))/1e6 for t_ in (.012, NEW["plate"])]
    g = P["grounding, keel swings back"]["shaft"]/1e6; r["shaft in a grounding MPa, solid -> hollow"] = [g, g/(1-(NEW["bore"]/k["shaft"])**4)]; top = worst["top"]; b, h = NEW["flange"]; r["frame flange MPa, 60x120 -> 60x90"] = [top/2/(.06*.12)/1e6, top/2/(b*h)/1e6]; r["frame web shear MPa, 36 -> 24 mm"] = [top/2/(.6*t_)/1e6 for t_ in (.036, NEW["web"])]
    H, B_, T_ = NEW["rail"]; s, m = K9.rail(top, h=H, b_=B_, t=T_); r["steel rail MPa, 100x60x8 -> 120x60x6"] = [K9.rail(top)[0]/1e6, s/1e6]; p = 20e3*.5**2/8; r["case wall MPa at 20 kPa [A], 25 mm plywood -> 6+25+6 foam core"] = [6*p/.025**2/1e6, p/(.006*.031)/1e6]
    L1 = NEW["step"]-.20; L2 = k["fin"]-L1; old, _ = K9.weights(W.T.base()[2]); st = math.pi/4*(k["shaft"]**2-NEW["bore"]**2)*7800; area = 2*(2*3.10*.55+3.1*.25); z = lambda r_: -.129-r_*math.cos(k["cant"])
    n = {"steel boxes in the fins": (2*7800*(A1*L1+A2*L2), z(.90)), "keel heads and tip brackets": (2*(2*NEW["plate"]*.5*math.pi*k["head"]**2*1.35*7800+17), old["keel heads and tip brackets"][1]), "fin fairings": old["fin fairings"], "shafts, 100 mm": (2*st*.5, -.18), "cranks, rams, pump, hoses": (2*(11+24)+18, .10), "bearings, seals, pads": old["bearings, seals, pads"], "steel cradles at the pivots": (2*(2*.80*m+2*.30*.0012*7800+14), .15), "floor frames": (4*(2*b*h*2.1*500+.60*NEW["web"]*2.0*650), 0.), "keel case walls and tops": (area*(.3*16.25+.7*11.8)+24, 0.)}
    return r, {i: (old[i][0], n[i][0], n[i][1]) for i in old}


# ---------------------------------------------------------------- ENERGY
PACK, KGKWH, USE = 5.12, 8.5, .80                                                  # packs of 5.12 kWh weigh 37 to 44 kg [S]; with mounts and cables [A]; share used
SUN = 13.7*.21*8.4/2.7; GEN = dict(kg=105, fuel=50, kwh=60/.35, kw=3.2)             # average kWh a day, loop 17 yield per kW of panel
REGEN = ([4, 5, 6.5, 8, 10], [0, .10, .5, 1.0, 3.0])                                # kW from the propeller, measured on Antares catamarans, one hull [S]


def motor(w, kn):
    """Electric power from the battery to motor in flat calm, kW: hull drag of loop 5 with its calibration, keels, air; half of it lost in motor and propeller [A]."""
    V = kn*KN; wet = W.S_["KEEL"]["wet"] if hasattr(W, "S_") else 9.7; F = 1.33*D.hull_drag(V, w["me"], w["bwl"], w["lwl"], 11.95-w["xe"], beta=math.degrees(w["beta"]))+.5*RHO*V*V*wet*.0045+.5*1.225*V*V*14*.9; return F*V/.5/1e3


def month(cap, gen, house, sun, n=6000, days=30, seed=1):
    """Share of months at anchor in which the battery runs flat at least once; dull spells about 2.5 days, 30% of days [A]. Method of loop 17."""
    rng = np.random.default_rng(seed); u = cap*USE; b = np.full(n, u); flat = np.zeros(n, bool); dull = rng.random(n) < .3; fuel = np.full(n, GEN["kwh"] if gen else 0.); used = np.zeros(n)
    for _ in range(days):
        dull = np.where(dull, rng.random(n) < .6, rng.random(n) < .17); b = b+sun*np.where(dull, .20, 1.17)*rng.normal(1, .1, n)-house
        if gen: g = np.clip(np.minimum(u*.6-b, GEN["kw"]*6), 0, fuel)*(b < u*.25); b += g; fuel -= g; used += g
        flat |= b < 0; b = np.clip(b, 0, u)
    return 100*flat.mean(), used.mean()


def energy(w):
    p = {k: motor(w, k) for k in (3, 4, 5, 6)}; print("MOTORING in flat calm, kW from the battery:", {k: round(v, 1) for k, v in p.items()}, "| sun %.1f kWh a day on average from %.1f kW of panels" % (SUN, 13.7*.21)); out = []
    for n, packs, gen in (("20 kWh + diesel", 4, True), ("20 kWh", 4, False), ("36 kWh", 7, False), ("41 kWh", 8, False), ("51 kWh", 10, False)):
        cap = packs*PACK; u = cap*USE; kg = cap*KGKWH*1.08+(GEN["kg"]*1.08+GEN["fuel"] if gen else 0); r = dict(kg=kg, cap=cap, risk={(h, s): month(cap, gen, h, SUN*s)[0] for h in (4.5, 6.5) for s in (1, .65)}, dull={h: u/(h-.2*SUN) for h in (4.5, 6.5)}, nm={k: u/v*k for k, v in p.items()}, nmfuel={k: (u+(GEN["kwh"] if gen else 0))/v*k for k, v in p.items()}); out.append((n, r))
        print("  %-16s %4.0f kg | dull days it lasts: %.1f at 4.5 kWh a day, %.1f at 6.5 | flat within a month at anchor: summer %.1f%% / %.1f%%, winter sun %.0f%% / %.0f%% | calm range nm at 4 / 5 kn: %.0f / %.0f%s" % (n, kg, r["dull"][4.5], r["dull"][6.5], *[r["risk"][k] for k in ((4.5, 1), (6.5, 1), (4.5, .65), (6.5, .65))], r["nm"][4], r["nm"][5], ", with fuel %.0f / %.0f" % (r["nmfuel"][4], r["nmfuel"][5]) if gen else ""))
    print("  under sail, kWh a day from the propeller at an average 5 / 6 / 7 kn: %s; a night on 30 A shore power 26 kWh" % " / ".join("%.0f" % (24*np.interp(k, *REGEN)) for k in (5, 6, 7))); return p, out


# ---------------------------------------------------------------- WEIGHT
def items(gear, packs=8, diesel=False, lead_note=None):
    """Loop 18 list with John's four choices, the lighter keel gear and the energy choice."""
    r = []; a, b = W.items(), W.items(True)
    for p, q in zip(a, b):
        n = p[1]; u = q if p[0] == "furniture" or n in ("three arches", "washer/dryer", "fresh water") else p
        if n in gear: u = (*p[:2], gear[n][1], *p[3:5], gear[n][2])
        if n.startswith("battery"):
            r.append((*p[:1], "battery, port, 4 packs", 4*PACK*KGKWH, *p[3:]))
            if packs > 4: r.append(("systems", "battery, new, %d packs" % (packs-4), (packs-4)*PACK*KGKWH, 5.42, .36, -.21))
            continue
        if not diesel and n in ("diesel generator", "diesel, 60 L"): continue
        r.append(u)
    r += [("cabin", "cap on the mast post", 5., 4.95, 0, 2.33), ("cabin", "arch feet and gussets", 12., 6.8, 0, .45)]; return r


def lead(r, kg):
    """Total and centre with another weight of lead."""
    m, c = W.total(r); w = W.Q_["w"]; zl = w["pz"]-1.99*math.cos(w["beta"]); P = np.array([6.394, 0, zl]); d = kg-W.LEAD; return m+d, (m*c+d*P)/(m+d)


# ---------------------------------------------------------------- MAST POST CAP AND ARCH FEET
def cap(p=7.0e3):
    out = {}
    for n, s in (("bare post", 0.), ("cap 300 x 300 mm", .15)):
        q = AR.roof(); near = [q.id[i, j] for i, x in enumerate(q.X) for j, y in enumerate(q.Y) if abs(x-4.95) <= s+1e-6 and abs(y) <= s+1e-6]
        if s: q.fix = np.union1d(q.fix, 3*np.array(near)); q.free = np.setdiff1d(np.arange(q.N), q.fix); q.lu = R.splu(q.K[q.free][:, q.free])
        q.solve(press=p); f = dict(zip(q.fix, q.R)); P = sum(f[3*k] for k in near); out[n] = (R.line(q), abs(P)/1e3)
    P = out["cap 300 x 300 mm"][1]*1e3; M = P/4*.10; Z = .30*.012**2/6+2*(.008*.06**2/6); out["cap"] = "aluminium plate 300 x 300 x 12 mm with ribs 60 mm deep: %.0f MPa under %.0f kN" % (M/Z/1e6, P/1e3); return out


def feet(p):
    f = {"upside down": lambda y, z, y2, z2: (0, -p*1.4*abs(y2-y)/math.hypot(y2-y, z2-z)) if min(z, z2) > 2.15 else (0, 0), "wave on the side, 10 kPa": lambda y, z, y2, z2: (-10e3*1.4*abs(z2-z)/math.hypot(y2-y, z2-z), 0) if min(y, y2) > 0 and min(z, z2) > 1.46 else (0, 0)}; o = {}
    for n, l in f.items(): r, u, nd = AR.solve(l); M = max(r[0][0], r[-1][0]); N = max(r[0][1], r[-1][1]); b, h = .10, .35; J = b*h*(b*b+h*h)/12; o[n] = (M/1e3, N/1e3, (M*math.hypot(b, h)/2/(2*J)+N/(2*b*h))/1e6)
    return o


def report():
    import scow14 as N; W.Q_["wp"] = N.waterplane(); W.setup(); p = print; b, w = W.Q_["b"], W.Q_["w"]; s0 = W.float_(*W.total(W.items())); w2 = dict(w, m=s0["m"], me=s0["me"], ke=s0["ke"], xe=s0["xe"]); chk, gear = keel(w2)
    p("KEEL GEAR at %.0f kg" % s0["m"]); [p("  %s: %s" % (k, " -> ".join("%.1f" % x for x in v) if isinstance(v, list) else "%.1f" % v)) for k, v in chk.items()]
    for k, (o, n, z) in gear.items(): p("   %-32s %4.0f -> %4.0f kg" % (k, o, n))
    p("   together %.0f -> %.0f kg, saves %.0f (%.0f with the 8%% growth)" % (sum(v[0] for v in gear.values()), sum(v[1] for v in gear.values()), sum(v[0]-v[1] for v in gear.values()), 1.08*sum(v[0]-v[1] for v in gear.values())))
    old = {k: (v[0], v[0], K9.weights(W.T.base()[2])[0][k][1]) for k, v in gear.items()}; S = {}
    for n, r in (("LOOP 18", W.items()), ("FOUR CHOICES", items(old, 4, True)), ("+ LIGHTER KEEL GEAR", items(gear, 4, True)), ("+ NO DIESEL, 41 kWh", items(gear, 8)), ("  or no diesel, 36 kWh", items(gear, 7)), ("  or no diesel, 51 kWh", items(gear, 10))): S[n] = W.float_(*W.total(r)); W.show(n, S[n])
    r = items(gear, 8)
    for kg in (1750., 1500.): S["lead %.0f" % kg] = W.float_(*lead(r, kg)); W.show("  and lead %.0f kg" % kg, S["lead %.0f" % kg])
    m, c = W.total(r); sw = math.cos(math.radians(80)); up = W.LEAD*1.99*math.cos(w["beta"])*(1-sw)+1.08*(gear["steel boxes in the fins"][1]*.88+44*.98)*(1-sw); aft = W.LEAD*1.99*math.sin(math.radians(80))+1.08*(gear["steel boxes in the fins"][1]*.9+44)*.985; S["up"] = W.float_(m, c+np.array([aft/m, 0, up/m])); W.show("keels raised, no diesel, 41 kWh", S["up"])
    f = S["+ NO DIESEL, 41 kWh"]; p("SAILING:", W.sail(f)); p("ENERGY"); e = energy(dict(w, me=f["me"], xe=f["xe"])); pr = f["m"]*G/13.2; p("MAST POST, boat upside down, %.1f kPa" % (pr/1e3)); [p("  %s: %s" % (k, v if isinstance(v, str) else "%s | post carries %.0f kN" % v)) for k, v in cap(pr).items()]
    p("ARCH FEET, lapped 350 mm onto the floor frames, plywood gussets glued both sides"); [p("  %s: %.1f kNm and %.1f kN at the foot, glue shear %.1f MPa" % (k, *v)) for k, v in feet(pr).items()]
    json.dump(dict(items=[list(q) for q in r], old=[list(q) for q in W.items()], S=S, e=[(n, {k: (v if not isinstance(v, dict) else {str(i): j for i, j in v.items()}) for k, v in q.items()}) for n, q in e[1]], motor=e[0]), open(os.path.join(W.HERE, "scow19_out.json"), "w"), default=float)


if __name__ == "__main__": report()
