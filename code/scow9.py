"""Scow loop 9: keel pivots, keel slots, foil hinges, and which way the plywood grain must run at the bow. Hull v7 (scow7.py).
Own design, study only, NOT for construction: first-principles loads, to be checked by a naval architect. SI units, [A] = assumed. Run: python scow9.py"""
import math, numpy as np, scow7 as R, scow5 as E, scow6 as S
G, RHO, KN = 9.81, 1025., .514444
rad = math.radians

# ------------------------------------------------------------ PLYWOOD
APA = {6: (.610, 1.524), 9: (.914, 2.438), 12: (1.829, 3.658), 18: (3.658, 6.096)}   # least dry bend radius, m: face grain across the bend, face grain along the bend. APA Form TT-003A, for 1/4, 3/8, 1/2, 3/4 inch panels


def radii(b, j):
    """Bend radius along strip j (1 bilge, 2 side), tighter of its two edges, and distance from the bow centreline along the longer edge."""
    A, C = b.e[j], b.e[j+1]; g = C-A; g = g/np.linalg.norm(g, axis=1)[:, None]; r, l = [], []
    for q in (A, C):
        t = np.gradient(q, axis=0); p = t-(t*g).sum(1)[:, None]*g; d = np.linalg.norm(p, axis=1); N = np.cross(g, p/d[:, None]); r.append(d/np.linalg.norm(np.gradient(N, axis=0), axis=1)); l.append(np.cumsum(d))
    return np.minimum(*r)[4:-4], np.maximum(*l)[4:-4]


def grain_dxf(b, path, reach=1.60):
    """The v7 cutting pattern with one more layer, GRAIN: from the bow centreline to this line the face grain runs across the strip (up and down on the boat)."""
    R.dxf(b, path); e = []; y0 = 0.
    for j, f in enumerate(R.flat(b)):
        P = np.vstack([f["a"], f["c"]]); o = P.min(0); a, c = [1e3*(q-o)+[0, y0] for q in (f["a"], f["c"])]
        if j:
            l = np.maximum(*[np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))] for q in (a, c)]); i = int(np.argmax(l >= 1e3*reach))
            for k in (i, i//2): e += ["0", "LINE", "8", "GRAIN", "10", "%.1f" % a[k][0], "20", "%.1f" % a[k][1], "11", "%.1f" % c[k][0], "21", "%.1f" % c[k][1]]
            e += ["0", "TEXT", "8", "GRAIN", "10", "%.1f" % (a[i][0]+60), "20", "%.1f" % (max(a[i][1], c[i][1])+60), "40", "60", "1", "bow to here: face grain ACROSS the strip"]
        y0 += 1e3*np.ptp(P[:, 1])+500
    t = open(path).read(); k = t.rindex("0\nENDSEC"); open(path, "w").write(t[:k]+"\n".join(e)+"\n"+t[k:])


# ------------------------------------------------------------ KEEL
K = dict(lead=1000., rl=1.99, end=2.47, skin=.20, head=.36, cant=rad(12), swing=rad(80),      # pivot to: centre of lead, tip end, hull skin; radius of the head above the pivot
         box=(.350, .090, .010, .008), fin=1.50, shaft=.100, wall=.140, hub=.100, brg=.060,    # steel box in the fin: width, depth, face plate, web; length of the box; shaft; case centre to bearing centre; hub width; bearing length
         arm=.38, bore=.080, rod=.050, relief=24e3)                                            # crank, ram; moment about the pivot at which the relief valve opens
DUPLEX = 460e6                                                                                 # yield, duplex stainless plate 1.4462 [A]


def box_section(w, d, t, tw):
    I = w*d**3/12-(w-2*tw)*(d-2*t)**3/12; return I/(d/2), 2*w*t+2*(d-2*t)*tw          # section modulus, metal area


def keel_mass():
    """Mass and first moment about the pivot of one keel: lead, steel box, head sector, fairing [A]."""
    A = box_section(*K["box"])[1]; p = [(K["lead"], K["rl"]), (A*7800*K["fin"], .20+K["fin"]/2), (2*.012*.5*math.pi*K["head"]**2*1.35*7800+20, -.08), (22., 1.0)]
    m = sum(a for a, _ in p); return m, sum(a*r for a, r in p), sum(a*r*r for a, r in p)+40., p


def keel_cases(b, w):
    """Side load square to the fin (N), where it acts from the pivot (m), load along the fin, moment about the pivot."""
    m, m1, I, _ = keel_mass(); rm = max(E.gz(b, w, d) for d in range(30, 70, 5))*1e3; c, s = math.cos(K["cant"]), math.sin(K["cant"]); y, h = w["ytip"], w["kg"]-w["tip"]
    side = rm/(h*c+y*s); vert = min(rm/(y*c-h*s), w["m"]*G)                             # the boat rolls over the keel before the force can grow further (steady force, roll inertia ignored)
    q = {"sailing, one keel takes all, x2": (2*14.0e3, 1.27, m*G, 0.), "knockdown to 90 deg, x2": (2*m*G, m1/m, 0., 0.), "tip stuck, boat pushed sideways": (side, K["end"], 0., 0.),
         "dropped on one tip, x1.5": (0., K["end"], 1.5*vert, 0.), "grounding, keel swings back": (0., K["end"], 0., K["relief"])}
    return q, rm


def keel_check(q):
    n, r, ax, tq = q; Z, A = box_section(*K["box"]); lev = K["head"]+K["skin"]; M = n*(r-K["skin"]); top = M/lev; low = n+top
    ram = max(tq, 0)/(K["arm"]*math.cos(K["swing"]/2)); P = math.hypot(ax, ram+tq/K["end"]); Mb = P/2*(K["wall"]-K["hub"]/4); d = K["shaft"]; sb, st = 32*Mb/(math.pi*d**3), 16*tq/(math.pi*d**3)
    return dict(M=M, fin=M/Z+ax/A, top=top, low=low, ram=ram, pin=P, shaft=math.sqrt(sb*sb+3*st*st), brg=P/2/(d*K["brg"]))


def grounding(w, kn):
    """Head-on grounding on one keel. Swinging: the ram relief gives a steady brake until the keel is folded. Sliding or fixed keel: the boat stops in the given distance [A]."""
    m, m1, I, _ = keel_mass(); E0 = .5*w["m"]*(kn*KN)**2; Ek = K["relief"]*K["swing"]+m1*G*(1-math.cos(K["swing"])); F = K["relief"]/K["end"]
    return dict(energy=E0, taken=Ek, vstop=math.sqrt(2*Ek/w["m"])/KN, tip=F, decel=F/w["m"]/G, stiff={d: E0/d for d in (.1, .2, .4)}, share=1-K["end"]*m1/I)


# ------------------------------------------------------------ FOIL
def foil_axis(b):
    """Skew hinge of the starboard foil, as in scow_model.foil: hinge point, axis, foil direction and square-to-foil direction when out, strut ends. x aft, y starboard, z up."""
    f = R.FOIL; d, a = rad(f["th"]), rad(46); o = lambda x: np.array([x, b.half_at(x, f["z"])+f["out"]*math.sin(a), f["z"]-f["out"]*math.cos(a)]); H = o(f["x"]); u = lambda v: v/np.linalg.norm(v)
    c0, s0 = np.array([1., 0, 0]), np.array([0, math.cos(d), -math.sin(d)]); n0 = np.cross(c0, s0); s1 = u(o(f["x"]+f["span"]+.11)-H); up = np.array([0, math.cos(a), math.sin(a)]); n1 = u(np.cross(s1, up)); c1 = -np.cross(n1, s1); n1 = np.cross(c1, s1)
    T = np.c_[c1, s1, n1]@np.c_[c0, s0, n0].T; ang = math.acos((np.trace(T)-1)/2); ax = np.array([T[2, 1]-T[1, 2], T[0, 2]-T[2, 0], T[1, 0]-T[0, 1]])/(2*math.sin(ang))
    P = H+s0*(.11+f["span"]/2)+n0*.045; Q = np.array([f["x"], b.half_at(f["x"], 1.35)+.02, 1.33]); return H, ax, math.degrees(ang), s0, n0, P, Q


STOCK = dict(d=.090, skin=.13, gap=.30, strut=(.070, .005))                                    # hinge stock (solid, duplex); hinge point to the bearing in the skin, and from there to the inner bearing, along the axis; strut tube


def foil_check(b, N, aft=0., r=None):
    """Load N square to the foil (upward positive) and a force straight aft, both at distance r from the hinge. The hinge turns freely, so the strut must balance the moment about its axis; the stock and its two bearings take the rest."""
    H, ax, ang, s, n, P, Q = foil_axis(b); r = r or .11+R.FOIL["span"]/2; F = n*N+np.array([aft, 0, 0]); M = np.cross(s*r, F); u = (Q-P)/np.linalg.norm(Q-P); q = P-H; lever = np.cross(q, u)@ax; T = -(M@ax)/lever          # T > 0: strut in tension
    Mr = M+T*np.cross(q, u); Fr = F+T*u; sq = lambda v: v-(v@ax)*ax; at = lambda t: np.linalg.norm(sq(Mr-np.cross(-ax*t, Fr))); g, k = STOCK["gap"], STOCK["skin"]      # the stock runs from the hinge point along -axis into the hull
    d = STOCK["d"]; Ms, Mi = at(k), at(k+g); return dict(strut=T, lever=lever, root=np.linalg.norm(sq(Mr)), stock=Ms, stress=32*Ms/math.pi/d**3, inner=Ms/g, skin=Mi/g, thrust=abs(Fr@ax))


def foil_loads():
    f = R.FOIL; q = lambda kn: .5*RHO*(kn*KN)**2*f["S"]
    return {"steady, 18 kn wind": (6.7e3, 0.), "10 kn, foil near stall (Cl 1.0)": (q(10)*1.0, q(10)*.10), "19 kn surf, Cl 0.5": (q(19)*.5, q(19)*.04), "slam flat on water at 3 m/s": (.5*RHO*5.0*9*f["S"], 0.), "pushed down, 10 kn, Cl -0.6": (-q(10)*.6, q(10)*.06)}


def tube(d, t, L_, Em=70e9): I = math.pi/64*(d**4-(d-2*t)**4); return math.pi**2*Em*I/L_**2, math.pi/4*(d*d-(d-2*t)**2)


def rail(P, span=.64, pad=.30, h=.100, b_=.060, t=.008): I = (b_*h**3-(b_-2*t)*(h-2*t)**3)/12; return P/8*(2*span-pad)/(I/(h/2)), (b_*h-(b_-2*t)*(h-2*t))*7800      # steel rail behind the top pads, spanning between the two floor frames


def weights(a):
    """New parts for both sides (kg, height above water) and what the old estimate allowed for the same things."""
    _, _, _, q = keel_mass(); c = math.cos(K["cant"]); z = lambda r: -.129-r*c; st = math.pi/4*K["shaft"]**2*7800; r = rail(1.)[1]
    W = {"steel boxes in the fins": (2*q[1][0], z(q[1][1])), "keel heads and tip brackets": (2*q[2][0], z(-.08)), "fin fairings": (2*q[3][0], z(1.0)), "shafts, 100 mm": (2*st*.50, -.18), "cranks, rams, pump, hoses": (2*(14+28+14), .10), "bearings, seals, pads": (2*18., -.05), "steel cradles at the pivots": (2*(2*.80*r+2*.30*.0012*7800+14), .15),
         "floor frames": (2*2*(2*.06*.12*2.1*500+.60*.036*2.0*650), .0), "keel case walls and tops": (2*(2*3.10*.55*.025*650+3.1*.25*.025*650+12), .0)}
    o = [a["keel frame and lifting case"], a["fin, hinge and lifting ram"]]; return W, (sum(v[0] for v in o)*1.08, sum(v[0]*v[2] for v in o)/sum(v[0] for v in o))


def sliding(w):
    """Same keel, same lean, sliding straight up until the lead shoe (its top 1.69 m below the pivot) meets the skin."""
    up = 1.69-K["skin"]; c, s = math.cos(K["cant"]), math.sin(K["cant"]); return dict(rise=round(up, 2), draft=round(-w["pz"]+(K["end"]-up)*c, 2), top_above_saloon_floor=round(w["pz"]+(K["head"]+up)*c-.35, 2), top_off_centre=round(1.2-(K["head"]+up)*s, 2), lift_kN=round(keel_mass()[0]*G/1e3, 1))


if __name__ == "__main__":
    b, w, a = R.boat(); p = lambda *s: print(*s)
    p("PLYWOOD, least dry bend radius (APA TT-003A) against the hull")
    for j, n, t in ((1, "bilge strip, 2 x 9 mm", 9), (2, "side strip, 2 x 6 mm", 6)):
        r, l = radii(b, j); cr, al = APA[t]; bad = l[r < al]; p("  %s: tightest %.2f m; grain across bend needs %.2f (margin %.1f), grain along needs %.2f (margin %.2f); too tight for grain along within %.2f m of the bow centreline" % (n, r.min(), cr, r.min()/cr, al, r.min()/al, bad.max() if len(bad) else 0))
        p("     one thick layer instead (%d mm): across %.2f, along %.2f" % (2*t, *APA[2*t]))
    r = b.panels()[0][0][1]; p("  bottom, 18 mm: tightest %.2f m; grain along the hull needs %.2f (margin %.2f)" % (r, APA[18][1], r/APA[18][1]))
    m, m1, I, parts = keel_mass(); Z, A = box_section(*K["box"]); p("\nKEEL one side: %.0f kg, centre %.2f m from pivot; steel box %.0f cm3, %.1f kg/m; parts" % (m, m1/m, Z*1e6, A*7800), [round(x) for x, _ in parts]); p("  moment to lift it near folded: %.1f kNm" % (m1*G*math.sin(K["swing"])/1e3))
    q, rm = keel_cases(b, w); p("  most the hull can push back with: %.1f kNm" % (rm/1e3))
    for n, c in q.items(): k = keel_check(c); p("  %-34s side %5.1f kN | moment at skin %5.1f kNm, fin %4.0f MPa (yield/%s) | pads top %4.0f, low %4.0f kN | pin %4.0f kN, shaft %4.0f MPa, bearing %4.1f MPa | ram %3.0f kN" % (n, c[0]/1e3, k["M"]/1e3, k["fin"]/1e6, "%.1f" % (DUPLEX/k["fin"]) if k["fin"] else "-", k["top"]/1e3, k["low"]/1e3, k["pin"]/1e3, k["shaft"]/1e6, k["brg"]/1e6, k["ram"]/1e3))
    g = grounding(w, 7); p("  grounding at 7 kn on one keel: energy %.0f kJ; swinging keel takes %.0f kJ, stops the boat from %.1f kn; tip force %.1f kN, %.2f g; share of a sharp tip knock felt at the pivot %.0f%%" % (g["energy"]/1e3, g["taken"]/1e3, g["vstop"], g["tip"]/1e3, g["decel"], 100*abs(g["share"]))); p("  sliding keel, stopping in 0.1/0.2/0.4 m: tip force kN", [round(v/1e3) for v in g["stiff"].values()])
    for deg in (90, 135, 180): p("  roll %d deg, bow 45 deg down: moment trying to fold the keel %.1f kNm" % (deg, m1*G*abs(math.cos(rad(deg)))*math.sin(rad(45))/1e3 if deg > 90 else 0))
    hold = math.pi/4*K["bore"]**2; back = math.pi/4*(K["bore"]**2-K["rod"]**2); lev = K["arm"]*math.cos(K["swing"]/2); p("  ram %.0f mm bore: lift at full fold %.0f bar, relief %.0f bar (on the rod side %.0f); stroke %.0f mm; oil %.1f L" % (K["bore"]*1e3, m1*G*math.sin(K["swing"])/lev/hold/1e5, K["relief"]/lev/hold/1e5, K["relief"]/lev/back/1e5, 2e3*K["arm"]*math.sin(K["swing"]/2), hold*2*K["arm"]*math.sin(K["swing"]/2)*1e3))
    lo, hi = 4e3*(1.27-.2), 7.9e3*(1.27-.2); p("  fatigue at the skin: waves +-50%% of 7.9 kN: range %.0f MPa; tack to tack %.0f MPa" % (hi/Z/1e6, 2*hi/Z/1e6))
    k = keel_check(q["tip stuck, boat pushed sideways"]); p("  floor frames (2 per keel): flange %.0f kN each, spruce 60 x 120 mm %.1f MPa; steel strap 120 x 10 %.0f MPa; steel rail 100 x 60 x 8 %.0f MPa; pads 330 x 100 mm %.1f MPa" % (k["top"]/2e3, k["top"]/2/(.06*.12)/1e6, k["top"]/2/(.12*.01)/1e6, rail(k["top"])[0]/1e6, k["low"]/(.33*.1)/1e6))
    H, ax, ang, s, n, P, Q = foil_axis(b); Ls = np.linalg.norm(Q-P); nrm = np.array([0, math.sin(rad(46)), -math.cos(rad(46))]); p("\nFOIL hinge at", H.round(3), "axis", ax.round(3), "turns %.0f deg; axis is %.0f deg from square to the skin; strut %.2f m" % (ang, math.degrees(math.acos(abs(ax@nrm))), Ls)); cr, As = tube(*STOCK["strut"], Ls); p("  inner bearing at", (H-ax*(STOCK["skin"]+STOCK["gap"])).round(3), "| strut buckles at %.0f kN" % (cr/1e3))
    for nme, (N, D, r) in dict({k: (*v, None) for k, v in foil_loads().items()}, **{"snagged, 5 kN aft at the tip": (0., 5e3, 2.31)}).items():
        c = foil_check(b, N, D, r); M = abs(N)/2/2*R.FOIL["span"]/2; p("  %-32s %6.1f kN | strut %6.1f kN | stock %4.1f kNm %4.0f MPa | bearings: skin %5.1f, inner %5.1f, end thrust %5.1f kN | foil bending %4.1f kNm" % (nme, N/1e3, c["strut"]/1e3, c["stock"]/1e3, c["stress"]/1e6, c["skin"]/1e3, c["inner"]/1e3, c["thrust"]/1e3, M/1e3))
    p("  strut lever about the hinge axis %.2f m; carbon caps 250 x 3 mm at 70 mm: %.0f MPa" % (foil_check(b, 1e3)["lever"], 9.6e3/(.25*.003*.07)/1e6))
    p("\nWEIGHT, both sides, kg"); W, old = weights(a); [p("  %-44s %5.0f" % (k, v[0])) for k, v in W.items()]; dm = sum(v[0] for v in W.values())-old[0]; p("  new %.0f, allowed before %.0f, extra %.0f; floats %.0f mm deeper" % (sum(v[0] for v in W.values()), old[0], dm, dm/(w["awp"]*RHO)*1e3))
    for cut in (0., dm):
        m2 = w["m"]+dm-cut; me2 = w["me"]+dm-cut; mom = w["me"]*w["ke"]-old[0]*old[1]+sum(v[0]*v[1] for v in W.values())-cut*(w["pz"]-K["rl"]*math.cos(K["cant"])); p("  lead %.0f kg: full weight %.0f kg, righting moment 18 deg %.1f, 45 deg %.1f, 90 deg %.1f, 120 deg %.1f kNm" % (2000-cut, m2, *[b.gz(d, me2, mom/me2)*me2*G/1e3 for d in (18, 45, 90, 120)]))
    p("\nSLIDING KEEL instead: ", sliding(w))
    grain_dxf(b, "scow_39ft_panels_v7b.dxf")
