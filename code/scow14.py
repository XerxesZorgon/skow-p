"""Scow loop 14: short windscreen corners, bed further aft and lower, storage room in the bow. Own design, study only: NOT for construction.
Run: python scow14.py. Needs scow13.py and scow12_model.py beside it. Metres. Headroom is to the lining, 40 mm under the skin."""
import math
import numpy as np
import scow13 as S
from scow13 import LN, head, zdeck, roof
OPT = {"flat (loop 12)": None, "long corners (loop 13)": (.6, 4.75, 3.0), "short corners (now)": (.8, 3.441, 1.15)}
NOW = OPT["short corners (now)"]


def waterplane():
    """Half width of the hull at the waterline, on a grid of distances from the bow."""
    q = []
    for lo, hi in ((0, 1), (1, 2)):
        for a, b in zip(LN[lo], LN[hi]):
            if a[2] <= 0 <= b[2] and b[2] > a[2]: t = -a[2]/(b[2]-a[2]); q.append((a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t))
    q = np.array(sorted(q))/1e3; x = np.linspace(q[0, 0], q[-1, 0], 2000); return x, np.interp(x, q[:, 0], q[:, 1])


def report():
    g = .01; gx, gy = np.meshgrid(np.arange(2.0, 5.6, g), np.arange(-2.4, 2.4, g), indexing="ij"); E = np.array(LN[3])/1e3; edge = np.interp(gx, E[:, 0], E[:, 1]); ref = None
    print("WINDSCREEN SHAPES")
    for n, c in OPT.items():
        z = roof(gx, gy, c); dk = (z <= zdeck(gx)+1e-6) & (abs(gy) < edge); zx, zy = np.gradient(z, g); m = (z > zdeck(gx)+.02) & (zx > .3); p = (zx**3/(1+zx**2+zy**2))[m].sum()*g*g; ref = ref or p
        foot = 1.65 if c is None else c[0]; a = 0 if c is None else math.degrees(math.atan2(c[1]-2.95, 1.65-c[0]))
        print("  %-23s middle part %.2f m wide, corners swept back %2.0f deg, corner pane %.2f m long at the deck | deck beside the front of the roof %.2f m | open deck %.1f m2 | push of a head sea %.2f" % (n, 2*foot, a, 0 if c is None else math.hypot(c[1]-2.95, 1.65-c[0]), np.interp(2.95, E[:, 0], E[:, 1])-foot, dk.sum()*g*g, p/ref))
    print("BED: 1.56 to 3.56 m from the bow (was 1.06 to 3.06), top of mattress 0.35 m above the waterline (was 0.63)")
    for n, x, t in (("before", 1.2, .63), ("now", 1.7, .35)): print("  sitting height at the headboard %s: %.2f m" % (n, zdeck(x)-.04-t))
    print("  mattress above the floor beside it %.2f m, above the landing %.2f m" % (.35+.10, .35+.25))
    print("HEADROOM now: landing at 3.60 / 3.90 / 4.15 m from bow %.2f / %.2f / %.2f" % tuple(head(x, 0, NOW, -.25) for x in (3.6, 3.9, 4.15)))
    print("  beside the bed, 1.10 m off centre, at 3.0 / 3.2 / 3.3 / 3.5 m: %.2f / %.2f / %.2f / %.2f" % tuple(head(x, 1.1, NOW, -.10) for x in (3.0, 3.2, 3.3, 3.5)))
    print("  with two rises only (landing level with the side floors), at 3.60 / 3.90: %.2f / %.2f" % tuple(head(x, 0, NOW, -.10) for x in (3.6, 3.9)))
    x, y = waterplane(); d = x[1]-x[0]; A = 2*y.sum()*d; f = 2*(x*y).sum()*d/A; I = 2*((x-f)**2*y).sum()*d; L = x[-1]-x[0]
    print("TRIM: waterplane %.1f m2, centre %.2f m from the bow" % (A, f))
    for w, xx in ((100, 1.26), (200, 1.26), (300, 1.26)): t = w/1025.*(f-xx)/I; print("  %d kg in the bow room: bow down %.0f mm, stern up %.0f mm, plus %.0f mm deeper all over; nose-down angle %.2f deg" % (w, 1e3*t*(f-x[0]), 1e3*t*(x[-1]-f), 1e3*w/1025/A, math.degrees(t)))
    print("  up-and-down motion at the pillow from pitching, against before: %.2f" % ((f-1.8)/(f-1.3)))


if __name__ == "__main__": report()
