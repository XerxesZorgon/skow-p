"""Scow loop 51: battery vent pipes moved from the side deck to the cabin roof, through the toilet room.
Own design, study only: NOT for construction. Run: python scow52.py. Needs scow51.py and the files it needs. [A] = assumed."""
import contextlib, io, json, math, os
import numpy as np
import scow51 as S, scow18 as W, scow26 as Z26
OLD = ([(4.69,-.80,.15),(4.69,-.80,.28),(4.69,-2.005,.28),(4.69,-2.005,1.476),(4.69,-1.735,1.476),(4.69,-1.735,1.69),(4.69,-1.85,1.69),(4.69,-1.85,1.64)], [(7.6,.684,.04),(7.6,.76,.04),(7.6,.76,.42),(7.6,2.005,.42),(7.49,2.005,.42),(7.49,2.005,1.4),(7.49,1.735,1.4),(7.49,1.735,1.65),(7.49,1.85,1.65),(7.49,1.85,1.6)])
NEW = ([(4.5,-.70,.165),(4.5,-.70,2.61),(4.59,-.70,2.655),(4.68,-.70,2.60)], [(7.05,.11,.07),(5.5,-.66,.15),(5.5,-.70,.165),(5.5,-.70,2.285),(4.8,-.70,2.30),(4.8,-.70,2.61),(4.89,-.70,2.655),(4.98,-.70,2.60)])
LEN = lambda P: sum(math.dist(a, b) for a, b in zip(P[:-1], P[1:]))


def under(s, y, z, D=range(1, 181)):
    """First heel, to the side of the point, at which the sea reaches it; the boat may go right round."""
    for d in D:
        f = math.radians(d)
        if z*math.cos(f)-y*math.sin(f) < S.level(s, d): return d
    return None


def drop(P, q, d=.09):
    A = math.pi*d*d/4; v = q/A; return v, (0.03*LEN(P)/d+.4*(len(P)-2)+1.5+1.)*.5*1.8*v*v     # gas as heavy as 1.8 kg/m3 [A]; bends 0.4, way in and out 1.5, wire gauze 1.0


if __name__ == "__main__":
    it = S.items(); full = W.float_(*W.total(it)); up = W.float_(*Z26.raised(it)); out = {}
    for n, s in (("keels down", full), ("keels raised", up)):
        print("HEEL AT WHICH THE OUTLET GOES UNDER, full load,", n)
        for k, y, z in (("side deck, port (now)", 1.85, 1.64), ("side deck, starboard (now)", 1.85, 1.60), ("roof, 0.70 m off the middle, both (new), port side down", .70, 2.60), ("the same, starboard side down", -.70, 2.60), ("vents of the drive space, under the hardtop, 1.60 m high, 1.46 m off [A]", 1.46, 1.60), ("the same at 2.35 m, against the cabin wall, 1.15 m off", 1.15, 2.35)): d = under(s, y, z); out[n+": "+k] = d; print("   %-78s %s" % (k, "%d deg" % d if d else "never"))
    for i in (0, 1):
        for n, P in (("now", OLD[i]), ("new", NEW[i])):
            r = [drop(P, q) for q in (.0052, .0083, 1.92/60, 4.96/60)]; print("BANK %d %s: pipe %.1f m, %d bends; back pressure: one cell in a minute %.0f Pa, a pack in ten minutes %.0f, a typical pack in one minute %.0f (%.1f m/s), the most gas in one minute %.0f (%.1f m/s)" % (i+1, n, LEN(P), len(P)-2, r[0][1], r[1][1], r[2][1], r[2][0], r[3][1], r[3][0])); out["%d %s" % (i+1, n)] = r
    p6 = out["2 new"][3][1]; print("BOX: %.0f Pa on a lid of 0.65 x 0.65 m is %.0f N; 6 mm plywood sees %.2f MPa" % (p6, p6*.65*.65, .0479*p6*.65**2*6/.006**2/1e6))
    x = 2.6*(1-.100/.77); print("FLOOR FRAMES at 6.03 and 6.73 m: a hole of 100 mm in a web about 0.77 m high: shear x2.6 to x%.1f; keep it 0.15 m from the flange" % x)
    kg = 1.25*(LEN(NEW[0])+LEN(NEW[1])-LEN(OLD[0])-LEN(OLD[1]))+1.0; new = it+[("systems", "battery vents longer, hoods, roof collars", kg, 5., -.7, 1.9)]; r = W.float_(*W.total(new)); print("WEIGHT %+.1f kg before growth (stainless pipe 90 x 0.6 mm, 1.25 kg/m [A], hoods and collars 1)" % kg); W.show("LOOP 51", r); out["kg"] = r["m"]; out["gz"] = {str(k): float(v) for k, v in r["gz"].items()}
    json.dump(out, open(os.path.join(S.HERE, "scow52_out.json"), "w"), default=float)
