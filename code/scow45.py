"""Scow loop 45: a cable of its own for each wheel; a stern panel that can hang from its top edge as well as fold down; systems weights against real products; lighter keel gear.
Own design, study only: NOT for construction. Run: python scow45.py. Needs scow44.py, scow20.py and the files they need. SI units; [A] = assumed, [S] = published."""
import contextlib, io, inspect, json, math, os, itertools
import numpy as np
import scow44 as C, scow43 as K, scow20 as J20, scow9 as K9
G, RHO = 9.81, 1025.; HERE = C.HERE; H_, W_, PANEL = C.H_, C.W_, C.PANEL
def p(*a): print(*a, flush=True)


# ---------------------------------------------------------------- CABLES
def cable(out):
    J = json.load(open(os.path.join(HERE, "scow28_out.json")))["loads"]; T = J["14"]["T"]*1.2; R = .25; F0 = T/R; eff = lambda deg: .98**(deg/90)
    own = 180.+60+60+90+90; link = 180.+60+60; BL = 28.5e3                                       # degrees of turn: wheel to its own rudder, one run; rudder to rudder, after run
    L_own = (.59+.78+1.0+1.1)+(1.0+.5+.75+.78+.42); L_ln = 2*(.59+.78+1.55), 2*(.42+.78+.78+1.55); p("CABLES: each wheel drives its own rudder (%.1f m of wire a side); two more wires, %.1f and %.1f m, tie the rudders together" % (L_own, *L_ln))
    w = F0/eff(own); far = F0/eff(own)/eff(link); p("  one rudder doing all the work at 14 kn: %.1f kN at the rudder; %.1f kN in the wire at its own wheel (x%.1f), %.1f kN if turned from the far wheel (x%.1f)" % (F0/1e3, w/1e3, BL/w, far/1e3, BL/far)); p("  friction: %.0f%% to its own rudder, %.0f%% to the far one (loop 44: %.0f%%)" % (100*(1-eff(own)), 100*(1-eff(own)*eff(link)), 100*json.load(open(os.path.join(HERE, "scow44_out.json")))["cable"]["loss"]))
    parts = ["wire, starboard wheel", "wire, port wheel", "link wire 1", "link wire 2", "starboard rudder shaft", "port rudder shaft", "oil cylinder"]
    def reach(dead):                                                                             # what still steers: graph of what is tied to what; one link wire alone pulls one way only
        L = [k for k in ("link wire 1", "link wire 2") if k not in dead]; tie = len(L) == 2; r = {}
        for n, own_ in (("starboard wheel", "starboard"), ("port wheel", "port"), ("inside wheel", "port")):
            ok = ("oil cylinder" if n == "inside wheel" else "wire, "+n) not in dead; s = set()
            if ok: s.add(own_); s |= {"starboard", "port"} if tie else set()
            r[n] = sorted(k for k in s if k+" rudder shaft" not in dead)
        return r
    out["break"] = {}
    for d in [()]+[(k,) for k in parts]: r = reach(d); out["break"][d[0] if d else "nothing"] = r; p("  broken: %-24s" % (d[0] if d else "nothing"), "; ".join("%s -> %s" % (n, "both rudders" if len(v) == 2 else (v[0]+" rudder" if v else "nothing")) for n, v in r.items()))
    two = [c for c in itertools.combinations(parts, 2) if not any(reach(c).values())]; out["two"] = [len(two), 21]; p("  pairs of breaks that leave no wheel working: %d of 21 %s" % (len(two), two))
    old = json.load(open(os.path.join(HERE, "scow44_out.json")))["cable"]["kg"]; kg = {"wire": (2*L_own+sum(L_ln))*.17, "two quadrants, two grooves": 2*2.7, "10 double sheaves with brackets, 4 foot sheaves": 10*.62+4*.35, "tighteners, ends, guards": 3.0}; out["cable"] = dict(kg=sum(kg.values()), old=old, x=BL/w, xfar=BL/far, loss=1-eff(own), lossfar=1-eff(own)*eff(link)); p("  weight:", {k: round(v, 1) for k, v in kg.items()}, "%.1f kg, loop 44 %.1f" % (sum(kg.values()), old))


# ---------------------------------------------------------------- STERN PANEL
PIN = 1.22-.35                                                                                   # height of the top pins above the cockpit floor
def push(z, h):
    """Moment of the water about the top pins, panel shut: z = depth inside, h = level inside above the sea outside."""
    q = np.linspace(0, min(z, H_), 400); d = RHO*G*np.minimum(z-q, h); return float(np.trapezoid(d*W_*(PIN-q), q))


def flap(z, h):
    """Angle of the hanging panel, and effective opening as a share of the clear opening. Two openings in line: the hole in the transom and the gap under and beside the panel; the panel feels the pressure lost in the second [A]."""
    A1 = W_*min(z, H_); lo, hi = 1e-4, math.radians(85)
    def bal(t): g = 2*PIN*math.sin(t/2); s = min(z, H_); A2 = W_*g+2*s*math.sin(t)*(PIN-s/2); r = A1/A2; sh = r*r/(1+r*r); return push(z, h)*sh*math.cos(t)-PANEL*G*(PIN-H_/2)*math.sin(t), 1/math.sqrt(1+r*r)
    if bal(lo)[0] < 0: return 0., 0.
    for _ in range(50):
        m = (lo+hi)/2
        if bal(m)[0] > 0: lo = m
        else: hi = m
    return math.degrees(lo), bal(lo)[1]


def panel(out):
    F = C.F; b = F.boat(); lev = np.array([.02, .1, .2, .3, .42, .55, .7, .85]); T = [F.solve(b, [], 0., None, float(d), (1.25, .8)) for d in lev]; Vv = np.array([k["water"]/RHO for k in T]); hd = np.array([k["head"] for k in T]); ins = np.array([k["inside"] for k in T]); A0, Ad = .177, .078
    p("STERN PANEL HUNG FROM ITS TOP PINS, bottom edge free"); out["ang"] = []
    for z, h in ((.1, .1), (.2, .2), (.4, .3), (.7, .3), (.9, .3)): a, s = flap(z, h); out["ang"].append((z, h, a, s)); p("  water %.1f m deep, %.1f m above the sea: hangs open %.0f degrees, passes %.0f%% of the full opening" % (z, h, a, 100*s))
    out["drain"] = {}
    def run(mode, net=.85, trig=.25, slots=1.):
        v, t, op, H = Vv[-1], 0., None, [(0., Vv[-1])]
        while v > .3 and t < 600:
            h = max(float(np.interp(v, Vv, hd)), 0.); z = max(float(np.interp(v, Vv, ins))-.35, 0.); e, d = min(h, z), max(z-h, 0.); sl = .6*slots*(A0*math.sqrt(2*G*h)+Ad*math.sqrt(2*G*(h+.04)))
            if op is None and mode and z >= trig: op = t
            if op is not None and t >= op+1.: s = 1. if mode == "down" else flap(z, h)[1] if z > .01 else 0.; q = max(.6*net*W_*math.sqrt(2*G*e)*(d+2/3*e)*s+.6*Ad*math.sqrt(2*G*(h+.04)), sl)
            else: q = sl
            v -= max(q, 1e-5)*.05; t += .05; H.append((t, v))
        return t, next(a for a, c in H if c < Vv[-1]/2), H[::max(1, len(H)//150)]
    for n, a in (("panel stays shut, slots and outlets", (None,)), ("panel drops flat, net in front", ("down",)), ("panel hangs from the top, net in front", ("top",)), ("panel hangs, net half covered", ("top", .42))): r = run(*a); out["drain"][n] = r; p("  %-44s half gone in %4.1f s, down to 0.3 t in %4.1f s" % (n, r[1], r[0]))
    out["set"] = push(.25, .25)/PIN; p("  spring catches at the bottom edge let go at 0.25 m of water: %.0f N, so two of %.0f N; with 0.9 m of water and the panel stuck: %.1f kN on the bottom hooks" % (out["set"], out["set"]/2, push(.9, .9)/PIN/1e3))
    f = PANEL*G*(PIN-H_/2)/PIN; out["lift"] = [f*math.sin(math.radians(a)) for a in (30, 60)]; p("  as a barrier: a person sliding against the loose bottom edge moves it with only %.0f N at 30 degrees and %.0f N at 60: the panel alone does not hold anybody; the net does" % tuple(out["lift"]))
    for hw in (.3, .5, .7): q = 1.7*W_*hw**1.5*2.; out["wave %.1f" % hw] = q; p("  sea from astern standing %.1f m above the floor for 2 s: %.1f t comes in over a panel lying flat [A: weir]; a hanging panel is pushed shut" % (hw, q*RHO/1e3))
    P = 2*(3*85+PANEL)*G/2/2; A = math.pi/4*.016**2; sh = P/A/1e6; r = (170/math.sqrt(3))/sh; out["pin"] = r; p("  as a platform, three people at the inner edge, doubled for a jump, half on the ropes [A]: %.1f kN on each 16 mm bottom pin, %.0f MPa in shear, x%.1f to yield of 316 (170 MPa)" % (P/1e3, sh, r))
    out["pkg"] = {"two top pins, handles, cord": 1.4, "two bottom hooks and D-pins, instead of three hinges": .8, "local hard wood, screws": .9}; p("  extra weight:", out["pkg"], "%.1f kg" % sum(out["pkg"].values()))


# ---------------------------------------------------------------- SYSTEMS
SYS = {  # name: (words that find it in the list, new kg, share that comes from published product weights, what)
 "battery": [("8 packs of 5.12 kWh, 97 lb each", 8*44.0, "S"), ("trays, straps", 8., "A")],
 "inverter, chargers, wiring": [("inverter and charger, 48 V, 5 kVA", 32., "S"), ("4 solar controllers", 5.2, "A"), ("2 converters to 12 V", 3., "A"), ("switches, breakers, boxes", 9., "A"), ("shore cord and inlet", 7., "A"), ("house wiring", 17., "A"), ("supports", 4., "A")],
 "plumbing, tanks, toilet": [("electric toilet", 15.5, "S"), ("20 L water heater", 10.5, "S"), ("water in heater and pipes", 23., "A"), ("water and waste tanks, empty", 14., "A"), ("pumps", 4., "A"), ("hoses", 17., "A"), ("through-hulls and valves", 9., "A"), ("sinks and taps", 7., "A")],
 "refrigerator and freezer": [("130 L refrigerator", 29.0, "S"), ("65 L freezer, as a 65 L refrigerator", 19.1, "S")],
 "watermaker": [("30 L/h unit", 21., "S"), ("filters, pump, hoses", 5., "A")],
 "electronics, Starlink, TV, autopilot": [("Starlink dish", 2.9, "S"), ("radar", 5.6, "S"), ("16 inch display", 5.9, "S"), ("two outside displays", 6., "A"), ("radar bracket and cable", 5., "A"), ("autopilot computer, compass", 2., "A"), ("VHF, AIS", 2.5, "A"), ("wind, speed, depth", 3., "A"), ("TV", 5., "A"), ("cables", 8., "A")]}


def systems(out, base):
    d = []; out["sys"] = {}; tot = [0., 0., 0.]; p("SYSTEMS, list against products (kg, before the 8% growth)")
    for n, L in SYS.items():
        f = [k for k in base if k[0] == "systems" and (k[1].startswith(n))]; assert f, n; o = sum(k[2] for k in f)+(-13. if n == "watermaker" and sum(k[2] for k in f) > 30 else 0.); new = sum(k[1] for k in L); s = sum(k[1] for k in L if k[2] == "S"); out["sys"][n] = (o, new, s); tot = [tot[0]+o, tot[1]+new, tot[2]+s]; f0 = f[0]; d.append(("systems", n+", from products", new-o, *f0[3:])); p("  %-40s list %6.1f, products %6.1f, of which published %5.1f" % (n, o, new, s))
    al = sum(k[2] for k in base if k[0] == "systems"); out["systot"] = (al, *tot); p("  together: list %.1f, products %.1f (%.0f%% of that published); these are %.0f of the %.0f kg on the systems list" % (tot[0], tot[1], 100*tot[2]/tot[1], tot[0], al)); e = {"8 packs of 5.12 kWh": (40.96, 352.), "3 packs of 16 kWh": (48.2, 3*119.), "2 packs of 16 kWh": (32.15, 2*119.)}; out["batt"] = e
    for n, (c, m) in e.items(): p("  %-22s %.0f kWh, %.0f kg, %.1f kg per kWh" % (n, c, m, m/c))
    return d


# ---------------------------------------------------------------- KEEL GEAR
def keelgear(out, base):
    k = K9.K; M, top, low, side = 81e3, 145e3, 180e3, 36e3; p("KEEL GEAR, worst loads of loop 20 (boat 9.5 t): moment at the skin 81 kNm, pads 145 and 180 kN"); m44 = json.load(open(os.path.join(HERE, "scow44_out.json")))["res"]["LOOP 44"]; f = 112/109.; p("  they grow with the greatest righting moment, 109 kNm then and 112 now: taken %.2f times larger (boat now %.0f kg)" % (f, m44)); M, top, low, side = [q*f for q in (M, top, low, side)]; c = []
    def add(n, item, kg, chk, why): c.append((n, item, kg, chk, why))
    A2 = lambda a, b_: a*b_; add("Plywood doublers round the slots cut to where the push goes", "keel case walls and tops", -2*((1.3*.9+.8*.6)-(1.0*.7+.6*.5))*.018*650, 8/(low/2/(2*.35*.054)/1e6), "shear behind the pad")
    p_ = 20e3*.5**2/8; area = 2*(2*3.10*.55+3.1*.25); add("Case walls: dry-side skin 4 mm, wet side stays 6 mm", "keel case walls and tops", -.7*area*.002*650, 25/(p_/(.004*.030)/1e6), "20 kPa inside")
    fr = top/2; add("Floor frames: web 18 mm more than 0.5 m from the case", "floor frames", -4*(2.0-1.0)*.6*.006*650, 8/(.6*fr/(.6*.018)/1e6), "shear, 60% of it left there [A]"); add("Floor frames: flanges 60 x 60 mm there", "floor frames", -4*2*(2.1-1.0)*.06*.03*500, 40/(.6*fr/(.06*.06)/1e6), "flange stress, 60% left [A]")
    add("Straps over the slots 4 mm, not 6", "steel cradles at the pivots", -2*2*1.05*.12*.002*7800, 460/(fr/(.12*.004)/1e6), "tension")
    s = M/(.66*.008*.092); add("Holes in the upper half of the keel heads, 20% of the plate", "keel heads and tip brackets", -.2*2*2*.008*.5*math.pi*k["head"]**2*1.35*7800, 460/(1.8*s/2/1e6), "half the moment there, x1.8 at a hole edge [A]")
    Z = K9.box_section(k["box"][0], k["box"][1], k["box"][2], .006)[0]; s = M/Z/1e6; bk = J20.buckle(.010, .350-.012)[1]/1e6; add("Side plates of the fin boxes 6 mm, not 8", "steel boxes in the fins", -2*k["fin"]*2*.07*.002*7800, min(460, bk)/s, "face buckling")
    old = K9.box_section(*k["box"])[0]; p("  fin box at the skin: %.0f MPa now, %.0f with 6 mm sides; buckles at %.0f" % (M/old/1e6, s, bk)); b9 = 2*14e3*(1.27-.20); D = J20.damage(2*b9/Z/1e6, 90, J20.N); D0 = J20.damage(2*b9/old/1e6, 90, J20.N); out["fat"] = (D0, D); p("  fatigue at the skin over the life: %.2f now, %.2f after (limit 0.5)" % (D0, D))
    q, _ = K9.keel_cases(J20.W.Q_["b"], J20.W.Q_["w"]) if J20.W.Q_.get("b") else (None, None); P = 24e3; Mt = P; tau = lambda bo: 16*Mt/(math.pi*.1**3*(1-(bo/.1)**4))/1e6; out["shaft"] = (tau(.06), tau(.075)); add("Keel shafts bored 75 mm, not 60", "shafts, 100 mm", -2*.5*math.pi/4*(.075**2-.060**2)*7800, None, "")
    # shaft: twist from the crank and bending between case bearing and head, grounding load of loop 9
    ram = P/(k["arm"]*math.cos(k["swing"]/2)); pin = ram+P/k["end"]; Mb = pin/2*(k["wall"]-k["hub"]/4); g = 1-(.75)**4; sb = 32*Mb/(math.pi*.1**3*g); st = 16*P/(math.pi*.1**3*g); vm = math.sqrt(sb*sb+3*st*st)/1e6; c[-1] = (*c[-1][:3], 460/vm, "grounding, bending and twist"); no = [k_ for k_ in c if k_[0].startswith(("Side plates", "Keel shafts"))]; c = [k_ for k_ in c if k_ not in no]; out["kg"] = [(a, b, round(m, 1), x, y) for a, b, m, x, y in c]
    for a, b, m, x, y in no: p("  NOT taken: %-51s %6.1f kg   x%.1f %s" % (a, m, x, y))
    for a, b, m, x, y in c: p("  %-62s %6.1f kg   x%.1f %s%s" % (a, m, x, y, "  <-- too weak" if x < 1.5 else ""))
    p("  together %.1f kg" % sum(k_[2] for k_ in c)); return c


# ---------------------------------------------------------------- WEIGHT
def weight(out):
    o43 = json.load(open(os.path.join(HERE, "scow43_out.json"))); src = inspect.getsource(C.weight); a = "    p(\"WEIGHT\")\n"; assert src.count(a) == 1; src = src.replace(a, "    KEEP.update(base=b+c+l+n, mv=keep[\"mv\"], Z=Z); return\n"+a); keep = {}; ns = dict(vars(C), KEEP=keep); exec(src, ns); o44 = json.load(open(os.path.join(HERE, "scow44_out.json")))
    with contextlib.redirect_stdout(io.StringIO()): ns["weight"](dict(cable=o44["cable"], line_kg=o44["line_kg"]))
    B, Z = keep["base"], keep["Z"]; d = systems(out, B); c = keelgear(out, B); where = {k[1]: k for k in B}; kg = []
    for n, item, m, x, y in c:
        it = where[item]; kg.append((it[0], n, m, *it[3:]))
    e = [("rudders", "second set of cables", out["cable"]["kg"]-out["cable"]["old"], 11.0, 0, .5), ("hull", "pins and hooks of the stern panel", sum(out["pkg"].values()), 11.95, 0, .8)]; out["res"] = {}; p("WEIGHT")
    for nm, q in (("LOOP 44", B), ("LOOP 45", B+d+kg+e), ("LOOP 45, stores moved forward", B+d+kg+e+keep["mv"])):
        f = io.StringIO()
        with contextlib.redirect_stdout(f): s = Z.show2(nm, q)
        p(f.getvalue().strip()); out["res"][nm] = float(s["m"])
    p("  systems %+.1f, keel gear %+.1f, cables %+.1f, panel %+.1f kg before growth" % (sum(k[2] for k in d), sum(k[2] for k in kg), e[0][2], e[1][2]))
    import collections; g = collections.Counter()
    for k in B+d+kg+e: g[k[0]] += k[2]*(1 if k[0] == "loads" else 1.08)
    out["groups"] = {k: round(v) for k, v in g.items()}; p("  groups with growth:", out["groups"])


def report():
    out = {}; cable(out); panel(out); weight(out); json.dump(out, open(os.path.join(HERE, "scow45_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
