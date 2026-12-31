"""Scow loop 47: glued corners of the webs at the keel cases; mast, rigging and sails item by item; cabin item by item; weight.
Own design, study only: NOT for construction. Run: python scow47.py. Needs scow46.py, scow27.py and the files they need. SI units; [A] = assumed, [S] = published."""
import contextlib, inspect, io, json, math, os
import numpy as np
import scow46 as X, scow27 as M27, scow32 as Q
HERE = os.path.dirname(os.path.abspath(__file__)); F = X.F; ROLL = Q.PLYR; TAPE = .075                       # shear between the layers of plywood, Pa; width of glass tape each side of a corner
def p(*a): print(*a, flush=True)


def joints(out):
    a, _, _ = X.grid(X.NEW, "water"); b, _, _ = X.grid(X.NEW, "keel"); g = lambda n: [max(max(v[i] for (m, _), v in d.items() if m.startswith(n)) for d in (a, b)) for i in (3, 4)]; r = []
    def add(n, M, V, f, how): r.append((n, M, V, f, how)); p("  %-58s %5.1f kNm %5.1f kN   x%-4.1f %s" % (n, M, V, f, how))
    p("GLUED JOINTS, limit %.1f MPa, shear between the layers of the plywood" % (ROLL/1e6)); d1, d2 = .62, .49
    M, V = g("web from the case to the frame, 5.63"); Mw = g("keel case wall, 5.88")[0]; add("front web to the frame at 5.39 m", abs(M-.49*V), V, ROLL/(V*1e3/(2*TAPE*d1)+6*abs(M-.49*V)*1e3/(2*TAPE*d1**2)), "glass tape 75 mm, both faces"); add("front web butted to the end of the case, taped", M, V, ROLL/(6*M*1e3/(2*TAPE*.57**2)+V*1e3/(2*TAPE*.57)), "as drawn in loop 46")
    for nm, parts in (("same, one 12 mm layer run on along the case, 0.125 m", [(.0625, .285, .125, .57)]), ("same, run on behind the frame at 6.03 m to 6.28 m", [(.0625, .285, .125, .57), (.2625, .215, .275, .43)]), ("same, on to 6.63 m round the shaft bearing, 250 mm hole", [(.0625, .285, .125, .57), (.23, .215, .21, .43), (.46, .0365, .25, .073), (.46, .3765, .25, .107), (.6675, .215, .165, .43)])):
        A = sum(q[2]*q[3] for q in parts); cx = sum(q[0]*q[2]*q[3] for q in parts)/A; cz = sum(q[1]*q[2]*q[3] for q in parts)/A; I = sum(q[2]*q[3]*((q[2]**2+q[3]**2)/12+(q[0]-cx)**2+(q[1]-cz)**2) for q in parts); c = max(math.hypot(x-cx, z-cz) for q in parts for x in (q[0]-q[2]/2, q[0]+q[2]/2) for z in (q[1]-q[3]/2, q[1]+q[3]/2)); add(nm, Mw, V, ROLL/(Mw*1e3*c/I+V*1e3/A), "glue %.2f m2" % A)
    M, V = g("web from the case to the frame, 9.21"); Mw = g("keel case wall, 8.65")[0]; add("after web to the frame at 9.41 m", abs(M-.41*V), V, ROLL/(V*1e3/(2*TAPE*d2)+6*abs(M-.41*V)*1e3/(2*TAPE*d2**2)), "glass tape 75 mm, both faces"); add("after web, its 12 mm layer on the case from 8.30 to 9.00 m", Mw, V, ROLL/Q.polar(Mw*1e3, V*1e3, .70, .50, 1), "glue 0.35 m2")
    for n, k, d in (("frame at 7.73 m to the case walls", "bottom frame 7.73", .5), ("wall at 8.29 m to the case walls", "wall at 8.29", .5), ("floor frames to the case walls", "floor frame", .57)): M, V = g(k); add(n, 0., V, ROLL/(V*1e3/(2*TAPE*d)), "glass tape 75 mm, both faces")
    EI, _, y0, _, _ = X.foot(0, .010, .57, (.03, .06), (.045, .07)); V = g("keel case wall, 6.67")[1]; V = max(V, g("keel case wall, 7.73")[1]); q = V*1e3*11e9*.045*.07*abs(y0-.035)/EI; add("timber along the foot of the case walls", 0., V, ROLL/(q/.07), "glue 70 mm high"); out["joints"] = r; out["lap"] = 2*(.125*.57+.21*.43+.25*.18+.165*.43)*.012*650; p("  weight of the longer layer %.1f kg" % out["lap"])


PROFILES = {"as in loop 27: 8, 10, 8 mm": ((5.5, .008), (14., .010), (99, .008)), "8, 10, then 7 above 14.0 m, 5 above the shrouds": ((5.5, .008), (14., .010), (16.9, .007), (99, .005)), "the same with 7 mm below 5.5 m and 6 above 14.0": ((5.5, .007), (14., .010), (16.9, .006), (99, .005))}


def mast(out):
    s = inspect.getsource(M27.Mast.__init__); a = "np.where((zm > MID[0]) & (zm < MID[1]), mid or t, t)"; assert s.count(a) == 1; s = "\n".join(l[4:] if l.startswith("    ") else l for l in s.replace(a, "PROF(zm)").split("\n")); out["mast"] = {}; p("MAST TUBE 280 mm, wall by height; x for the six load cases of loop 27: "+"; ".join(M27.CASES))
    for n, L in PROFILES.items():
        d = dict(vars(M27), PROF=lambda z: np.select([z < b for b, _ in L[:-1]], [t for _, t in L[:-1]], L[-1][1])); exec(s, d); T = type("T", (M27.Mast,), dict(__init__=d["__init__"])); m = T(**M27.PAR); m.sh, m.fo = 14, 12; r = [M27.fail(m, c)[0] for c in M27.CASES]; w = m.A*np.diff(m.z); z = float((w*(m.z[1:]+m.z[:-1])/2).sum()/w.sum()); out["mast"][n] = (m.kg, z, r); p("  %-52s %5.1f kg, centre %5.2f m high  " % (n, m.kg, z)+" ".join("x%.2f" % v for v in r))
    k = 109/112.; p("  with the thinner top the two gust cases grow with the boat's righting moment, 109 then and 112 kNm now: x%.2f and x%.2f" % tuple(k*v for v in out["mast"][list(PROFILES)[1]][2][1:3])); out["len"] = m.L


def rig(out):
    Lsh, Lf = out["len"][0], out["len"][2]; w = M27.WIRE; c = 1.25
    out["rig"] = R = [("two shrouds, 14 mm wire", 2*Lsh*w[14][1], 9.1, "S"), ("forestay, 12 mm wire", Lf*w[12][1], 9.2, "S"), ("turnbuckles, toggles, wire ends", 9., 3.5, "A"), ("jib furler for 12 mm wire", 26., 7., "A"), ("boom section, 6.73 kg/m", 6.73*M27.FOOT, 3.12, "S"), ("boom ends, sheaves, reef lines", 10., 3.12, "A"), ("vang", 9., 2.9, "A"), ("mainsail 51.9 m2, 450 g/m2 and 25% for seams and corners", M27.MAIN*.45*c, 8.2, "S"), ("battens, cars", 11., 8.2, "A"), ("jib 31.2 m2, same cloth", M27.JIB*.45*c, 6.9, "S"), ("sail bag, lazy jacks", 9., 3.6, "A"), ("track on the mast, 15 m", 13.6, 10.7, "A"), ("lights, aerials, cable", 5., 14., "A")]
    n = sum(k[1] for k in R); z = sum(k[1]*k[2] for k in R)/n; old = 404-160.; zo = (404*7.64-160*10.5)/old; p("BOOM, WIRES, SAILS: list %.0f kg, centre %.1f m high; item by item %.0f kg, %.1f m; published part %.0f%%" % (old, zo, n, z, 100*sum(k[1] for k in R if k[3] == "S")/n)); [p("  %-60s %5.1f %s" % k[:2]+(k[3],)) if False else p("  %-60s %5.1f  %s" % (k[0], k[1], k[3])) for k in R]
    a, b = [out["mast"][k] for k in list(PROFILES)[:2]]; t = (2*.48*.014*.88+.52*.50*.019+.12*.20*.11)*2700+3.9; p("  tabernacle: list 90 - 15.5 - 18.2 = %.0f kg, from the drawing %.0f" % (90-15.5-18.2, t))
    out["rigd"] = [("rig", "boom, wires, sails: old lump taken out", -old, 5.02, 0, zo), ("rig", "boom, wires, sails, item by item", n, 5.6, 0, z), ("rig", "mast tube, thinner above 14 m", b[0]-a[0], 4.95, 0, (b[0]*b[1]-a[0]*a[1])/(b[0]-a[0]))]


def cabin(out):
    A = .42653/.03; new = A*(.010*650+.040*80+1.0+1.4); R = [("roof and walls, 14.2 m2", 199.-20.7, new, "skins 4 + 6 mm, foam 40 mm, glue 1.0, glass and paint 1.4 kg/m2"), ("three arches, 60% solid", 78.3, .25038*520*.60, "drawn volume, fir 520 kg/m3"), ("windows, 10.3 m2 acrylic", 122.2+31.9-10.2-6.4+.0, 1190*(8.55*.012+1.78*.012), "12 mm; the 15 mm side panes are in the frames item"), ("hardtop 8.5 m2 with beam and posts", 120-34+6., 8.5*(2*.004*650+.040*80+2.0)+6*.39*2.2+12, "skins 4 mm, foam 40 mm [A]"), ("toilet, bow and locker walls, doors", 94.3-12.2, (3.7+3.0)*(.009*650+1.4)+3.5*(.009*650+1.4)+12, "9 mm plywood, paint and edges 1.4 kg/m2")]; p("CABIN, list against the drawing, kg"); [p("  %-40s list %5.1f, drawing %5.1f  %s" % r) for r in R]; out["cabin"] = R; d = sum(r[2]-r[1] for r in R); p("  together list %.0f, drawing %.0f: difference %+.0f, put on the list" % (sum(r[1] for r in R), sum(r[2] for r in R), d))
    out["cabd"] = [("cabin", "from the drawing, not the list", d, 6.8, 0, 2.2), ("cabin", "toilet wall aft 6 mm on battens, not 9", -2.2*.003*650+.6, 5.57, -1., 1.3)]; p("  taken: after wall of the toilet room, carries nothing, 6 mm on battens: %.1f kg" % out["cabd"][1][2])


def weight(out):
    o46 = json.load(open(os.path.join(HERE, "scow46_out.json"))); s = inspect.getsource(X.weight); a = "; ns = dict(vars(F), EXTRA=ex)"; assert s.count(a) == 1; s = s.replace(a, "; ex += MORE"+a).replace("'\"LOOP 46'", "'\"LOOP 47'").replace("e[:2]), (\"LOOP 44\"", "e[:2]+EXTRA[:-N]), (\"LOOP 44\"").replace('("LOOP 45", B+d+kg', '("LOOP 46", B+d+kg'); more = [("hull", "longer layer on the case walls", out["lap"], 6.1, 0, -.2)]+out["rigd"]+out["cabd"]; s = s.replace("exec(src, ns)", "ns['N'] = len(MORE); exec(src, ns)", 1); ns = dict(vars(X), MORE=more); exec(s, ns); o = dict(kg=o46["kg"]); ns["weight"](o); out["res"], out["groups"] = o["res"], o["groups"]


def report(): out = {}; joints(out); mast(out); rig(out); cabin(out); weight(out); json.dump(out, open(os.path.join(HERE, "scow47_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
