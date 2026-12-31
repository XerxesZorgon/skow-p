"""Scow loop 13: third step down to the owner's cabin, and angled corners on the windscreen. Own design, study only: NOT for construction.
Run: python scow13.py. Reads lines_v8.json beside it. Metres. Headroom is taken to the lining, 40 mm under the roof skin."""
import json, math, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else "/home/claude/w"
OPT = {"flat": None, "short corners": (.9, 3.7, 1.8), "medium corners": (.7, 4.1, 1.8), "long corners": (.6, 4.75, 3.0)}   # half width of the middle part, where the corner meets the roof side, steepness
FLOOR, SALOON, LINING = -.25, .35, .04
zdeck = lambda x: 1.60-.16*x/11.95


def roof(x, y, c):
    """Height of the outer roof skin; the deck where there is no roof."""
    y = abs(np.asarray(y, float)); z = np.interp(x, [2.95, 3.75, 4.35, 8.3], [1.562, 2.33, 2.40, 2.40]); z = np.minimum(z, zdeck(x)+(1.65-y)/.24)
    if c:
        yc, xb, k = c; t = np.array([xb-2.95, 1.65-yc]); t /= np.hypot(*t); d = (x-2.95)*t[1]-(y-yc)*t[0]; z = np.minimum(z, 1.561+k*d)
    return np.maximum(z, zdeck(x))


def head(x, y, c, floor): return roof(x, y, c)-LINING-floor


def report():
    L = json.load(open(os.path.join(HERE, "lines_v8.json"))); L = L["lines"] if isinstance(L, dict) and "lines" in L else L
    print("CABIN FLOOR %.2f m below the waterline (was 0.12); three risers of %.0f mm to the saloon (were two of 235)" % (-FLOOR, 1000*(SALOON-FLOOR)/3))
    print("HEADROOM on the centreline"); print("  m from bow   floor before  floor now")
    for x in (3.06, 3.2, 3.4, 3.6, 3.88): print("  %.2f         %.2f          %.2f" % (x, head(x, 0, None, -.12), head(x, 0, None, FLOOR)))
    X = np.arange(3.065, 3.885, .001)
    for f, n in ((-.12, "before"), (FLOOR, "now")):
        h = head(X, 0*X, None, f); print("  standing length %s: %.2f m at 1.90 m or more, %.2f m at 2.00 m or more" % (n, (h >= 1.9).mean()*.82, (h >= 2.0).mean()*.82))
    print("FLOOR WIDTH now (flat bottom of the V limits it)")
    K, C = np.array(LN[0]), np.array(LN[1])
    for x in (3.07, 3.4, 3.88):
        zk, zc, yc = np.interp(x, K[:, 0]/1e3, K[:, 2]/1e3), np.interp(x, C[:, 0]/1e3, C[:, 2]/1e3), np.interp(x, C[:, 0]/1e3, C[:, 1]/1e3)
        w = lambda f: 2*(min(((f-.03)-zk)/(zc-zk), 1)*yc-.04); print("  %.2f m from bow: %.2f m wide (was %.2f); %.0f mm from floor underside to hull on the centreline" % (x, w(FLOOR), w(-.12), 1e3*(FLOOR-.03-zk)))
    print("WINDSCREEN SHAPES")
    g = .01; gx, gy = np.meshgrid(np.arange(2.0, 5.6, g), np.arange(-2.4, 2.4, g), indexing="ij"); edge = np.interp(gx, np.array(LN[3])[:, 0]/1e3, np.array(LN[3])[:, 1]/1e3)
    for n, c in OPT.items():
        z = roof(gx, gy, c); dk = (z <= zdeck(gx)+1e-6) & (abs(gy) < edge); zx, zy = np.gradient(z, g); up = z > zdeck(gx)+.02; m = up & (zx > .3); push = (zx**2/(1+zx**2+zy**2))[m].sum()*0+(zx*zx**2/(1+zx**2+zy**2))[m].sum()*g*g
        a = 90. if c is None else math.degrees(math.atan2(1.65-c[0], c[1]-2.95)); foot = 1.65 if c is None else c[0]
        print(" %-15s corner panes %2.0f deg to the centreline | deck beside the front of the roof %.2f m | open deck from 2.0 to 5.6 m: %.1f m2 | push of a head sea or gust on the front, flat = 1: %.2f" % (n, a, np.interp(2.95, np.array(LN[3])[:, 0]/1e3, np.array(LN[3])[:, 1]/1e3)-foot, dk.sum()*g*g, push/REF.setdefault("p", push)))
        print("    headroom m: cabin, 0.6 m off centre at 3.4 / 3.8 m from bow %.2f / %.2f; helm, seated place (4.85, 1.0) %.2f, in front of it (4.6, 0.9) %.2f; toilet room (4.7, 0.95) %.2f, washer front (4.6, 1.2) %.2f, toilet seat (5.2, 1.4) %.2f" % tuple([head(3.4, .6, c, FLOOR), head(3.8, .6, c, FLOOR)]+[head(x, y, c, SALOON) for x, y in ((4.85, 1.0), (4.6, .9), (4.7, .95), (4.6, 1.2), (5.2, 1.4))]))


import re
SRC = open(os.path.join(HERE, "scow12_model.py")).read(); LN = json.loads(re.search(r"^LINES = (.*)$", SRC, re.M).group(1)); REF = {}
if __name__ == "__main__": report()
