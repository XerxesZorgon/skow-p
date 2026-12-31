# -*- coding: utf-8 -*-
"""39 ft plywood scow cruiser, whole-boat FreeCAD model (scow loop 10: raised foredeck in place of the box on the bow, level foils hinged lower; loop 9: keel shafts, cranks, rams, floor frames and foil hinge stocks; hull v7 with a round bow of bent plywood strips, twin swing keels, low foils that fold back under the overhang of the topside, kick-up rudders). Own design, study only: NOT for construction.
FreeCAD: File > Open this .py, then the green arrow. Headless: freecadcmd scow_model.py. Makes scow_keel_down, scow_keel_up and scow_mast_down.
Millimetres. x = aft from bow, y = starboard, z = up from the loaded waterline."""
import math, os
import FreeCAD as App
import Part
from FreeCAD import Vector as V
OUT = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.path.expanduser("~")
# ---------------- PARAMETERS ----------------
LOA, DECK, SOLE, FWD_SOLE, ROOF_IN, ROOF = 11950, 1350, 350, -120, 2350, 2400     # saloon floor and cockpit are one level
CAB = dict(x0=3500, xs=4250, x1=8300, base=1650, top=1450, wall=30)             # raked front from x0 (deck) to xs (roof)
TRUNK = [(1000, 1370), (1330, 1800), (3560, 1810)]                              # raised roof over the bed, side view
FOREDECK = os.environ.get("SCOW_DECK", "sloped")                                # box (as in loop 9), foredeck, sloped or full
RAISE = dict(foredeck=[(0, 1650), (2600, 1800), (3900, 1800), (3901, 1350), (11950, 1350)], sloped=[(0, 1650), (2600, 1800), (3900, 1800), (6200, 1350), (11950, 1350)], full=[(0, 1650), (2600, 1800), (8300, 1800), (8301, 1350), (11950, 1350)]).get(FOREDECK)      # height of the deck along the boat; the added side strip leans 10 degrees inward, so length and beam do not grow
KEEL = dict(px=6354, y=1200, pz=-129, cant=12, chord=(700, 660), t=(100, 96), tip=-1520, shoe=(900, 170), end=-2470, lift=80)   # two swing keels; heights from the pivot; tips lean outward
SLOT = (-450, 2620, 100, 398)                                                   # each slot, measured from the pivot: fore, aft, half width, top
PIN, MAST_FOOT = (5050, 2860), 2480                                             # tabernacle pin on the aft face of the mast; heel of the mast
MAST_X, BOOM_Z, BOOM_L, AIR = 4950, 3150, 5500, 18950
TACK, CLEW, HEAD = (150, 1750), (4650, 2750), 16600
FOIL = dict(x=4600, z=float(os.environ.get('SCOW_FZ', -100)), out=100, chord=650, t=78, span=2200, down=float(os.environ.get('SCOW_FD', 0)), rise=46)      # skew hinge on the 46 degree bilge strip; folds back flat against it
GEAR = dict(head=360, shaft=100, crank_y=-265, arm=380, ram=1050, rod=100, frames=(-320, 320), web=36, rail=(60, 100), hole=170)      # keel gear, measured from the pivot in the keel's leaning plane: radius of the keel head, shaft, crank off the keel centre (inboard), crank arm, ram anchor aft of the pivot, ram diameter, floor frames fore and aft of the pivot, rail width and height
STOCK = dict(d=90, skin=130, gap=300, house=125)                                # foil hinge stock into the hull: diameter, hinge point to skin bearing, on to the inner bearing, housing diameter
RUD = dict(x=11480, z=-250, up=70)                                              # kick-up pivot of the rudder blades
CG_X = 6307
EYE = (4850, 1000, 2150)
LINES = [[[504.9,0.0,300.0],[518.3,0.0,294.2],[557.4,0.0,277.3],[619.1,0.0,251.2],[699.7,0.0,217.9],[795.2,0.0,179.5],[912.7,0.0,134.1],[1029.6,0.0,90.6],[1153.4,0.0,46.6],[1282.5,0.0,2.8],[1415.7,0.0,-40.2],[1552.1,0.0,-82.1],[1691.0,0.0,-122.4],[1832.0,0.0,-161.1],[1974.5,0.0,-198.0],[2118.3,0.0,-232.9],[2263.1,0.0,-265.9],[2422.0,0.0,-299.7],[2568.3,0.0,-328.5],[2715.1,0.0,-355.5],[2862.3,0.0,-380.6],[3009.8,0.0,-403.8],[3157.6,0.0,-425.2],[3305.6,0.0,-444.9],[3453.7,0.0,-462.9],[3601.9,0.0,-479.3],[3750.3,0.0,-494.1],[3898.7,0.0,-507.5],[4047.1,0.0,-519.6],[4209.1,0.0,-531.2],[4357.7,0.0,-540.5],[4506.2,0.0,-548.7],[4654.8,0.0,-555.8],[4803.4,0.0,-561.9],[4952.0,0.0,-567.1],[5100.5,0.0,-571.4],[5249.1,0.0,-574.9],[5397.7,0.0,-577.8],[5546.3,0.0,-580.0],[5694.9,0.0,-581.6],[5857.0,0.0,-582.9],[6005.6,0.0,-583.7],[6154.2,0.0,-584.2],[6302.8,0.0,-584.4],[6451.4,0.0,-584.5],[6600.0,0.0,-584.5],[6847.9,0.0,-583.8],[7116.4,0.0,-580.9],[7364.3,0.0,-575.8],[7612.2,0.0,-568.1],[7880.7,0.0,-556.5],[8128.6,0.0,-542.8],[8376.4,0.0,-526.1],[8645.0,0.0,-504.3],[8892.9,0.0,-480.7],[9140.7,0.0,-453.7],[9409.3,0.0,-420.6],[9657.1,0.0,-386.2],[9905.0,0.0,-348.2],[10173.6,0.0,-302.7],[10421.4,0.0,-256.8],[10669.3,0.0,-207.1],[10937.8,0.0,-148.7],[11185.7,0.0,-90.6],[11433.6,0.0,-28.5],[11702.1,0.0,43.4],[11950.0,0.0,114.1]],[[504.9,0.0,300.0],[518.3,147.8,325.6],[557.4,291.0,339.2],[619.1,426.0,341.7],[699.7,550.7,334.9],[795.2,664.4,320.7],[912.7,776.0,299.0],[1029.6,867.6,275.0],[1153.4,949.7,248.5],[1282.5,1023.3,220.3],[1415.7,1089.1,191.3],[1552.1,1148.0,161.9],[1691.0,1200.7,132.8],[1832.0,1247.7,104.1],[1974.5,1289.7,76.2],[2118.3,1327.2,49.2],[2263.1,1360.5,23.3],[2422.0,1392.6,-3.6],[2568.3,1418.6,-27.0],[2715.1,1441.6,-49.1],[2862.3,1461.8,-69.8],[3009.8,1479.6,-89.3],[3157.6,1495.2,-107.4],[3305.6,1508.8,-124.2],[3453.7,1520.6,-139.7],[3601.9,1530.8,-153.9],[3750.3,1539.5,-166.9],[3898.7,1546.9,-178.7],[4047.1,1553.2,-189.4],[4209.1,1558.8,-199.8],[4357.7,1563.1,-208.3],[4506.2,1566.6,-215.7],[4654.8,1569.4,-222.2],[4803.4,1571.7,-227.8],[4952.0,1573.4,-232.6],[5100.5,1574.7,-236.7],[5249.1,1575.7,-240.0],[5397.7,1576.4,-242.7],[5546.3,1576.9,-244.8],[5694.9,1577.2,-246.4],[5857.0,1577.4,-247.6],[6005.6,1577.6,-248.4],[6154.2,1577.6,-248.9],[6302.8,1577.6,-249.1],[6451.4,1577.6,-249.2],[6600.0,1577.6,-249.2],[6847.9,1577.6,-248.5],[7116.4,1577.2,-245.7],[7364.3,1576.5,-240.7],[7612.2,1575.3,-233.2],[7880.7,1573.3,-222.1],[8128.6,1570.9,-208.9],[8376.4,1567.9,-192.8],[8645.0,1563.7,-171.9],[8892.9,1559.1,-149.3],[9140.7,1553.7,-123.5],[9409.3,1546.9,-91.8],[9657.1,1539.6,-58.9],[9905.0,1531.5,-22.6],[10173.6,1521.5,20.7],[10421.4,1511.3,64.4],[10669.3,1500.1,111.8],[10937.8,1486.7,167.3],[11185.7,1473.2,222.5],[11433.6,1458.6,281.5],[11702.1,1441.5,349.8],[11950.0,1424.4,416.9]],[[74.2,0.0,746.0],[106.8,278.4,772.6],[157.3,460.8,789.2],[231.3,632.1,796.5],[324.6,790.5,795.8],[433.5,935.5,788.8],[566.0,1078.9,775.7],[697.1,1197.5,760.1],[835.4,1305.0,742.3],[979.1,1402.3,723.0],[1127.1,1490.2,702.9],[1278.4,1569.7,682.5],[1432.2,1641.6,662.2],[1587.9,1706.5,642.2],[1745.1,1765.2,622.8],[1903.3,1818.1,604.2],[2062.2,1865.9,586.5],[2236.1,1912.6,568.2],[2395.8,1951.0,552.5],[2555.6,1985.5,537.8],[2715.3,2016.4,524.3],[2874.9,2044.1,511.7],[3034.3,2068.9,500.3],[3193.4,2091.0,489.9],[3352.1,2110.7,480.5],[3510.4,2128.2,472.0],[3668.2,2143.7,464.6],[3825.6,2157.4,458.0],[3982.5,2169.5,452.3],[4153.1,2181.0,447.0],[4308.9,2190.1,443.0],[4464.2,2198.1,439.7],[4619.0,2205.0,437.0],[4773.2,2211.0,434.9],[4927.0,2216.1,433.4],[5080.1,2220.5,432.4],[5232.8,2224.2,431.7],[5385.0,2227.3,431.5],[5536.7,2229.9,431.5],[5688.0,2232.1,431.7],[5852.4,2234.0,432.2],[6002.7,2235.3,432.7],[6152.6,2236.3,433.2],[6302.1,2237.0,433.7],[6451.2,2237.4,434.0],[6600.0,2237.5,434.2],[6847.9,2237.5,434.8],[7116.4,2237.1,437.7],[7364.3,2236.4,442.7],[7612.2,2235.2,450.2],[7880.7,2233.3,461.3],[8128.6,2230.9,474.4],[8376.4,2227.8,490.6],[8645.0,2223.7,511.5],[8892.9,2219.1,534.1],[9140.7,2213.6,559.9],[9409.3,2206.8,591.6],[9657.1,2199.6,624.4],[9905.0,2191.4,660.7],[10173.6,2181.5,704.1],[10421.4,2171.3,747.8],[10669.3,2160.0,795.2],[10937.8,2146.6,850.7],[11185.7,2133.1,905.9],[11433.6,2118.5,964.9],[11702.1,2101.4,1033.2],[11950.0,2084.3,1100.3]],[[0.0,0.0,1350.0],[37.5,293.3,1350.0],[92.6,484.3,1350.0],[170.8,663.1,1350.0],[268.0,828.2,1350.0],[380.3,979.3,1350.0],[516.1,1128.7,1350.0],[650.0,1252.6,1350.0],[790.8,1364.9,1350.0],[937.0,1466.7,1350.0],[1087.4,1559.0,1350.0],[1241.0,1642.6,1350.0],[1397.0,1718.4,1350.0],[1554.9,1786.9,1350.0],[1714.2,1848.9,1350.0],[1874.4,1905.0,1350.0],[2035.4,1955.7,1350.0],[2211.4,2005.4,1350.0],[2373.0,2046.2,1350.0],[2534.6,2082.9,1350.0],[2696.0,2115.9,1350.0],[2857.3,2145.5,1350.0],[3018.3,2172.0,1350.0],[3178.8,2195.6,1350.0],[3338.9,2216.7,1350.0],[3498.6,2235.4,1350.0],[3657.7,2251.9,1350.0],[3816.2,2266.6,1350.0],[3974.2,2279.4,1350.0],[4145.8,2291.6,1350.0],[4302.5,2301.3,1350.0],[4458.6,2309.7,1350.0],[4614.1,2317.0,1350.0],[4769.0,2323.2,1350.0],[4923.4,2328.6,1350.0],[5077.1,2333.1,1350.0],[5230.3,2336.9,1350.0],[5382.9,2340.1,1350.0],[5535.0,2342.7,1350.0],[5686.6,2344.8,1350.0],[5851.3,2346.6,1350.0],[6001.9,2347.9,1350.0],[6152.0,2348.9,1350.0],[6301.7,2349.5,1350.0],[6451.1,2349.9,1350.0],[6600.0,2350.0,1350.0],[6847.9,2349.9,1350.0],[7116.4,2349.1,1350.0],[7364.3,2347.8,1350.0],[7612.2,2345.7,1350.0],[7880.7,2342.4,1350.0],[8128.6,2338.4,1350.0],[8376.4,2333.3,1350.0],[8645.0,2326.6,1350.0],[8892.9,2319.2,1350.0],[9140.7,2310.7,1350.0],[9409.3,2299.9,1350.0],[9657.1,2288.7,1350.0],[9905.0,2276.0,1350.0],[10173.6,2260.8,1350.0],[10421.4,2245.2,1350.0],[10669.3,2228.1,1350.0],[10937.8,2207.9,1350.0],[11185.7,2187.7,1350.0],[11433.6,2165.8,1350.0],[11702.1,2140.3,1350.0],[11950.0,2115.0,1350.0]]]      # keel line, lower corner, upper corner, deck edge (mm); the same place in each list = one straight line in the plywood
# --------------------------------------------
PLY, WHITE, DECKC, DARK, GLASS = (.80, .60, .36), (.93, .94, .95), (.86, .84, .78), (.20, .21, .23), (.55, .75, .88)
WOOD, CLOTH, STEEL, GREEN = (.76, .60, .42), (.42, .53, .68), (.62, .62, .64), (.45, .60, .47)


def box(x0, x1, y0, y1, z0, z1): y0, y1 = sorted((y0, y1)); return Part.makeBox(x1-x0, y1-y0, z1-z0, V(x0, y0, z0))
def rod(a, b, d): v = V(*b).sub(V(*a)); return Part.makeCylinder(d/2.0, v.Length, V(*a), v)
def face(p): return Part.Face(Part.makePolygon([V(*q) for q in p]+[V(*p[0])]))
def mirror(s): return s.mirror(V(0, 0, 0), V(0, 1, 0))


def at(l, x, k):
    for a, b in zip(l, l[1:]):
        if a[0] <= x <= b[0]+1e-6 and b[0] > a[0]: return a[k]+(b[k]-a[k])*(x-a[0])/(b[0]-a[0])
    return l[0][k] if x < l[0][0] else l[-1][k]


def sec(x):
    """The four corner points at x: keel, lower corner, upper corner, deck edge. Behind the bow only (x > 600)."""
    return [[x, at(l, x, 1), at(l, x, 2)] for l in LINES]


def half(x, z):
    """Half width of the hull at x and height z, taken along the straight lines in the plywood, so it is right on the round bow too."""
    if z >= DECK-1: return at(LINES[3], x, 1) if x > LINES[3][0][0] else 0.
    for lo, hi in ((2, 3), (1, 2), (0, 1)):
        q = []
        for a, b in zip(LINES[lo], LINES[hi]):
            if a[2]-1e-6 <= z <= b[2]+1e-6 and b[2]-a[2] > 1e-6: t = (z-a[2])/(b[2]-a[2]); q.append((a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t))
        q.sort()
        for a, b in zip(q, q[1:]):
            if a[0] <= x <= b[0] and b[0] > a[0]: return a[1]+(b[1]-a[1])*(x-a[0])/(b[0]-a[0])
    return 0.


def under(x, y):
    """Height of the hull skin above the point (x, y)."""
    s = sec(x)
    for a, b in zip(s, s[1:]):
        if a[1] <= y <= b[1]: return a[2]+(b[2]-a[2])*(y-a[1])/max(b[1]-a[1], 1e-6)
    return DECK


def rtop(x, s):
    """Top corner of a rudder: in the blade's sloping plane, 4 mm under the hull skin."""
    y = 1500.
    for _ in range(30): z = under(x, y)-4; y = 1720-220*(z+1350)/1410
    return (x, s*y, z)


def panels():
    r = {}; cv = []; u = [0.]
    for a, b in zip(LINES[2], LINES[2][1:]): u.append(u[-1]+math.dist(a, b))
    for l in LINES: c = Part.BSplineCurve(); c.interpolate(Points=[V(*p) for p in l], Parameters=u); cv.append(c.toShape())
    for n, a, b, c in (("bottom", 0, 1, (.72, .50, .28)), ("bilge strip", 1, 2, (.80, .60, .36)), ("side strip", 2, 3, (.88, .72, .50))):
        s = Part.makeRuledSurface(cv[a], cv[b]); r[n+" starboard"] = (s, c); r[n+" port"] = (mirror(s), c)
    q = [tuple(l[-1]) for l in LINES]; r["transom"] = (face(q+[(p[0], -p[1], p[2]) for p in q[::-1][:-1]]), (.72, .50, .28)); return r


def hull_solid():
    """Closed solid under the deck, sewn from the plywood panels."""
    d = panels()["side strip starboard"][0]; e = max(d.Edges, key=lambda k: k.BoundBox.ZMin+(1 if k.Length > 3000 else -9e9)); a, b = LINES[3][-1], LINES[3][-1]
    w = Part.Wire(Part.__sortEdges__([e, e.mirror(V(0, 0, 0), V(0, 1, 0)), Part.makeLine(V(*a), V(a[0], -a[1], a[2]))])); s = Part.makeShell([f for q, _ in panels().values() for f in q.Faces]+[Part.Face(w)]); s.sewShape(); q = Part.Solid(s if s.ShapeType == "Shell" else s.Shells[0])
    if q.Volume < 0: q.reverse()
    return q


def zdeck(x):
    """Height of the deck at x."""
    if not RAISE: return DECK
    return next(a[1]+(b[1]-a[1])*(x-a[0])/float(b[0]-a[0]) for a, b in zip(RAISE, RAISE[1:]) if a[0] <= x <= b[0]) if 0 <= x <= RAISE[-1][0] else DECK


def edge():
    """New deck edge: each point follows the straight line of the plywood up from the old edge, leaning 10 degrees inward."""
    e = LINES[3]; r = []; n = len(e); t = math.tan(math.radians(10))
    for i, p in enumerate(e):
        a, b = e[max(i-1, 0)], e[min(i+1, n-1)]; d = (0., 1.) if i == 0 else (b[0]-a[0], b[1]-a[1]); l = math.hypot(*d); m = (d[1]/l, -d[0]/l); h = 0.      # m points into the boat
        for _ in range(8): h = zdeck(p[0]+t*h*m[0])-DECK
        r.append((p[0]+t*h*m[0], max(p[1]+t*h*m[1], 0.), DECK+h))
    return r


def top_half(x):
    """Half width of the deck at x, measured on the new edge."""
    return at(edge(), x, 1) if RAISE else half(x, DECK)


def raised_shell():
    """Added side strip and new deck, as surfaces."""
    e, q = LINES[3], edge(); f = []; d = []; k = max(i for i, p in enumerate(q) if p[2] > DECK+1)+1
    for a, b, c, g in list(zip(e, e[1:], q, q[1:]))[:k]:
        for s in (1, -1): m = lambda p: (p[0], s*p[1], p[2]); [f.append(face(w)) for w in ((m(a), m(b), m(g)), (m(a), m(g), m(c))) if V(*w[1]).sub(V(*w[0])).cross(V(*w[2]).sub(V(*w[0]))).Length > 50]
    xs = sorted(set([p[0] for p in q]+[r[0] for r in RAISE if r[0] > q[0][0]])); top = [(x, at(q, x, 1), zdeck(x)) for x in xs]
    for a, b in zip(top, top[1:]):
        if b[0]-a[0] > .5: d.append(face([a, b, (b[0], -b[1], b[2]), (a[0], -a[1], a[2])] if a[1] > 1 else [a, b, (b[0], -b[1], b[2])]))
    return Part.makeCompound(f), Part.makeCompound(d)


def raised_body(o=0):
    """Space under the raised deck, for the fit checks."""
    q = edge(); w = []; end = max(p[0] for p in q if p[2] > DECK+1); r = [x for x in (150, 300, 600, 1000, 1500, 2000, 2600, 3200, 3899, 3902, 4600, 5400, 6190, 7200, 8290) if x <= end]
    for x in r: z = max(zdeck(x)-o, DECK+2); w.append(Part.makePolygon([V(x, -half(x, DECK)+o, DECK-5), V(x, -at(q, x, 1)+o, z), V(x, at(q, x, 1)-o, z), V(x, half(x, DECK)-o, DECK-5), V(x, -half(x, DECK)+o, DECK-5)]))
    return Part.makeLoft(w, True, True)


def trunk(o=0):
    if RAISE: return raised_body(o)
    return box_trunk(o)


def box_trunk(o=0):
    z = lambda x: next(a[1]+(b[1]-a[1])*(x-a[0])/(b[0]-a[0]) for a, b in zip(TRUNK, TRUNK[1:]) if a[0] <= x <= b[0]); w = []
    for x in (1000+2*o, 1330+o, 1800, 2400, 3000, 3560): h = min(half(x, DECK-5)-330, 1500)-o; t = z(x)-o; w.append(Part.makePolygon([V(x, -h, DECK-60), V(x, -h*.94, max(t, DECK+5)), V(x, h*.94, max(t, DECK+5)), V(x, h, DECK-60), V(x, -h, DECK-60)]))
    return Part.makeLoft(w, True, True)


def foil(s=1, down=True, fold=None):
    """Foil on one side, fold = 0 out for sailing, 1 folded back along the hull. One skew hinge does both turns: outward to aft, and level to the slope of the bilge strip.
    Returns the foil and the strut that holds it when it is out."""
    f = FOIL; t = fold if fold is not None else (0. if down else 1.); d, a = math.radians(f["down"]), math.radians(f["rise"]); o = lambda x, g=0: V(x, half(x, f["z"])+(f["out"]+g)*math.sin(a), f["z"]-(f["out"]+g)*math.cos(a)); H = o(f["x"])
    c0, s0 = V(1, 0, 0), V(0, math.cos(d), -math.sin(d)); n0 = c0.cross(s0); s1 = o(f["x"]+f["span"]+110).sub(H); s1.normalize(); up = V(0, math.cos(a), math.sin(a)); n1 = s1.cross(up); n1.normalize(); up = n1.cross(s1); c1 = up*SIG; n1 = c1.cross(s1)
    M = lambda c, u, n: App.Rotation(App.Matrix(c.x, u.x, n.x, 0, c.y, u.y, n.y, 0, c.z, u.z, n.z, 0, 0, 0, 0, 1)); R0, R1 = M(c0, s0, n0), M(c1, s1, n1); T_ = R1.multiply(R0.inverted()); g = T_.Angle; ax = T_.Axis
    if g > math.pi: g, ax = 2*math.pi-g, ax.negative()
    R = App.Rotation(ax, math.degrees(g*t)).multiply(R0); e = Part.Ellipse(V(0, 0, 0), f["chord"]/2.0, f["t"]/2.0); e.Axis = V(0, 1, 0); b = Part.Face(Part.Wire(e.toShape())).extrude(V(0, f["span"], 0)); b = b.translated(V(0, 110, 0)).fuse(rod((0, 0, 0), (0, 130, 0), 60)); b.Placement = App.Placement(H, R)
    P = H.add(R0.multVec(V(0, 110+f["span"]/2.0, 45))); k = rod((f["x"], half(f["x"], DECK)+20, DECK-20), (P.x, P.y, P.z), 70)
    return (b, k) if s > 0 else (mirror(b), mirror(k))


def stock(s=1):
    """Fixed line of the foil hinge: the turning stock (solid) and its watertight housing inside the hull."""
    f = FOIL; d, a = math.radians(f["down"]), math.radians(f["rise"]); o = lambda x: V(x, half(x, f["z"])+f["out"]*math.sin(a), f["z"]-f["out"]*math.cos(a)); H = o(f["x"]); c0, s0 = V(1, 0, 0), V(0, math.cos(d), -math.sin(d)); n0 = c0.cross(s0); s1 = o(f["x"]+f["span"]+110).sub(H); s1.normalize(); up = V(0, math.cos(a), math.sin(a)); n1 = s1.cross(up); n1.normalize(); up = n1.cross(s1); c1 = up*SIG; n1 = c1.cross(s1)
    M = lambda c, u, n: App.Rotation(App.Matrix(c.x, u.x, n.x, 0, c.y, u.y, n.y, 0, c.z, u.z, n.z, 0, 0, 0, 0, 1)); T_ = M(c1, s1, n1).multiply(M(c0, s0, n0).inverted()); ax = T_.Axis; ax = ax if ax.z > 0 else ax.negative(); k = STOCK; p = lambda t: tuple(H.add(ax*t))
    q = rod(p(-40), p(k["skin"]+k["gap"]+30), k["d"]); h = rod(p(k["skin"]+15), p(k["skin"]+k["gap"]+45), k["house"]); return (q, h) if s > 0 else (mirror(q), mirror(h))


SIG = -1                                                                        # which edge of the foil is uppermost when folded


def rudder(s=1, up=0):
    """Rudder head (fixed) and blade, kicked up aft by the angle up."""
    w = face([rtop(11250, s), rtop(11700, s), (11640, s*1720, -1350), (11340, s*1720, -1350)]).extrude(V(0, s*45, 0)); h = w.common(box(11000, 12000, -2600, 2600, RUD["z"], 900)); b = w.cut(box(11000, 12000, -2600, 2600, RUD["z"], 900)); b.rotate(V(RUD["x"], 0, RUD["z"]-60), V(0, 1, 0), -up); return h, b


def cabin_body(o=0):
    c = CAB; t = ROOF-(ROOF-ROOF_IN if o else 0); a = face([(c["x0"]-50, -c["base"]+o, DECK-60), (c["x0"]-50, -c["top"]+o, t), (c["x0"]-50, c["top"]-o, t), (c["x0"]-50, c["base"]-o, DECK-60)]).extrude(V(6000, 0, 0))
    k = face([(c["x0"]+o*1.6, -3000, DECK-60), (c["x0"]+o*1.6, -3000, DECK), (c["xs"]+o*1.6, -3000, ROOF), (c["x1"]-o, -3000, ROOF), (c["x1"]-o, -3000, DECK-60)]).extrude(V(0, 6000, 0)); return a.common(k)


def windows():
    w = []; c = CAB; sx = lambda z: c["x0"]+(c["xs"]-c["x0"])*(z-DECK)/float(ROOF-DECK)
    for y0, y1 in ((-1400, -30), (30, 1400)): w.append(face([(sx(1540)-60, y0, 1540), (sx(1540)+120, y0, 1540), (sx(2290)+120, y0, 2290), (sx(2290)-60, y0, 2290)]).extrude(V(0, y1-y0, 0)))
    for s in (-1, 1):
        w.append(face([(sx(1540)+110, s*1000, 1540), (5000, s*1000, 1540), (5000, s*1000, 2270), (sx(2270)+110, s*1000, 2270)]).extrude(V(0, s*900, 0)))
        for x0, x1 in ((5070, 6500), (6570, 8080)): w.append(box(x0, x1, s*1000, s*1900, 1540, 2270))
        w.append(box(c["x1"]-60, c["x1"]+30, s*480, s*1350, 1540, 2270))
    if RAISE: k = face([(3300, -2500, 1300)]+[(x, -2500, max(zdeck(x)+70, 1540)) for x in (3300, 3899, 3902, 4600, 5400, 6200, 8240, 8290)]+[(8290, -2500, 1300)]).extrude(V(0, 5000, 0)); w = [q.cut(k) for q in w]
    return w


def place(q, s):
    """Put a shape drawn round the pivot into the boat: lean it outward, then move it to its side."""
    q = q.copy(); q.rotate(V(0, 0, 0), V(1, 0, 0), KEEL["cant"]); q.translate(V(KEEL["px"], KEEL["y"], KEEL["pz"])); return q if s > 0 else mirror(q)


def keel(angle=0, s=1):
    """One swing keel with a lead-filled tip, turned aft about its pivot."""
    k = KEEL; el = lambda c, t, z, x: Part.Wire(Part.Ellipse(V(x, 0, z), c/2.0, t/2.0).toShape())
    f = Part.makeLoft([el(k["chord"][0], k["t"][0], 220, 0), el(k["chord"][1], k["t"][1], k["tip"], 0)], True, True)
    u = Part.makeLoft([el(k["chord"][1], k["t"][1]+4, k["tip"]+1, 0), el(k["shoe"][0], k["shoe"][1], k["tip"]-170, 40), el(k["shoe"][0], k["shoe"][1], k["end"], 40)], True, True)
    f = f.common(box(-900, 900, -200, 200, -4000, -210)); g = GEAR; h = Part.makeCylinder(g["head"], k["t"][0], V(0, -k["t"][0]/2.0, 0), V(0, 1, 0)).common(box(-175, 400, -200, 200, -210, 400)).fuse(box(-175, 175, -k["t"][0]/2.0, k["t"][0]/2.0, -230, 0)); f = Part.makeCompound([f, u, h]); f.rotate(V(0, 0, 0), V(0, 1, 0), -angle); return place(f, s)


def slot(s=1, wall=0):
    """Space inside a keel slot (wall = 0) or its outer case."""
    a = SLOT; return place(box(a[0]-wall, a[1]+wall, -a[2]-wall, a[2]+wall, -260, a[3]+wall), s)


def gear(angle=0, s=1):
    """Shaft, crank and ram of one keel, turned with it."""
    g = GEAR; y = g["crank_y"]; t = math.radians(-40+angle); tip = (-g["arm"]*math.sin(t), y, g["arm"]*math.cos(t)); sh = rod((0, y-25, 0), (0, 200, 0), g["shaft"]); arm = rod((0, y-20, 0), (0, y+20, 0), 170).fuse(rod((tip[0], y-20, tip[2]), (tip[0], y+20, tip[2]), 80))
    n = (math.cos(t), math.sin(t)); q = [(-n[0]*w+c[0], y-20, -n[1]*w+c[1]) for w, c in ((45, (0, 0)), (32, (tip[0], tip[2])), (-32, (tip[0], tip[2])), (-45, (0, 0)))]; arm = arm.fuse(face(q).extrude(V(0, 40, 0))); A = (g["ram"], y, 300); d = V(*tip).sub(V(*A)); d.normalize(); e = V(*A).add(d*640); ram = rod(A, tuple(e), g["rod"]); r = rod(tuple(e), tip, 50)
    return place(sh, s), place(arm, s), place(ram.fuse(r), s)


def floor_frames(s=1):
    """Two deep floor frames per keel, cut round the slot, with steel rails and straps carrying the push of the keel head from one side of the slot to the other."""
    g = GEAR; o = slot(s, 25); w = []; hs = hull_solid(); hole = place(box(-60, 1200, g["crank_y"]-g["hole"]/2.0, g["crank_y"]+g["hole"]/2.0, 195, 440), s)
    for x in g["frames"]: X = KEEL["px"]+x; w.append(box(X-g["web"]/2.0, X+g["web"]/2.0, 0 if s > 0 else -2400, 2400 if s > 0 else 0, -700, SOLE-27).common(hs).cut(o).cut(hole))
    a, b = g["frames"]; b_, h = g["rail"]; r = []
    for q in (-1, 1): r.append(box(a, b, q*(SLOT[2]+26), q*(SLOT[2]+26+b_), 300-h/2.0, 300+h/2.0))
    r += [box(x-60, x+60, -SLOT[2]-26-b_, SLOT[2]+26+b_, SLOT[3]+26, SLOT[3]+36) for x in (a, b)]; r = Part.makeCompound([place(k, s) for k in r]); return Part.makeCompound(w).cut(r), r


def interior():
    r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c)); g = 40
    def layer(x0, x1, z0, z1, gap=g, n=9, lim=9e9):
        xs = [x0+(x1-x0)*i/(n-1.0) for i in range(n)]; w = [min(half(x, z0), half(x, z1), lim)-gap for x in xs]; return face([(x, y, z0) for x, y in zip(xs, w)]+[(x, -y, z0) for x, y in list(zip(xs, w))[::-1]]).extrude(V(0, 0, z1-z0))
    add("mattress", box(1060, 3060, -850, 850, 640, 780), CLOTH); add("bed base", box(1500, 3060, -800, 800, 560, 638), WOOD); add("headboard", box(1025, 1055, -850, 850, 640, 1300), WOOD)
    for s in (-1, 1): add("pillow %d" % s, box(1130, 1500, s*80, s*700, 782, 880), (.96, .96, .94)); add("bedside shelf %d" % s, box(2000, 3000, s*1150, s*1450, 700, 740), WOOD); add("wardrobe %d" % s, box(3090, 3480, s*1060, s*1640, 290, 1280), WOOD)
    add("cabin floor", layer(2650, 3885, FWD_SOLE-30, FWD_SOLE), WOOD); add("step", box(3890, 4150, -330, 330, FWD_SOLE+205, FWD_SOLE+235), WOOD); add("saloon floor", layer(4155, 8290, SOLE-25, SOLE), WOOD)
    add("mast post", rod((MAST_X, 0, SOLE+2), (MAST_X, 0, ROOF_IN-2), 110), DARK); add("mast step beam", box(4850, 5050, -500, 500, -420, 200), WOOD)
    add("helm seat", box(4980, 5480, 720, 1300, 1250, 1350), CLOTH); add("helm seat back", box(5485, 5550, 720, 1300, 1350, 1900), CLOTH); add("helm seat base", box(5060, 5400, 800, 1220, SOLE+2, 1248), WOOD); add("helm console", box(4330, 4420, 600, 1400, SOLE+2, 1580), (.35, .36, .38)); add("wheel", Part.makeTorus(190, 14, V(4500, 1000, 1500), V(1, 0, -.2)), (.15, .15, .16))
    add("sofa seat", box(5700, 7900, 1250, 1950, 700, 820), CLOTH); add("sofa base", box(5700, 7900, 1300, 1900, SOLE+2, 698), WOOD); add("sofa back", box(5700, 7900, 1860, 1960, 822, 1250), CLOTH); add("sofa return", box(7350, 7900, 600, 1245, 700, 820), CLOTH)
    add("table", box(5750, 7250, 230, 1130, 1050, 1080), WOOD); add("table leg", rod((6500, 680, SOLE+2), (6500, 680, 1048), 90), STEEL); hs = hull_solid(); [add("keel case %d" % q, slot(q, 25).cut(slot(q)).common(hs), GREEN) for q in (-1, 1)]
    for q in (-1, 1): f, r_ = floor_frames(q); add("floor frames %d" % q, f, WOOD); add("keel cradle %d" % q, r_, STEEL); add("foil hinge housing %d" % q, stock(q)[1].common(hs), GREEN)
    [r.__setitem__("saloon floor", (r["saloon floor"][0].cut(stock(q)[1]), WOOD)) for q in (-1, 1)]
    add("galley cabinet", box(5650, 8000, -1960, -1300, SOLE+2, 1230), WOOD); add("worktop", box(5640, 8010, -1970, -1280, 1232, 1260), (.90, .89, .86)); add("hob", box(6000, 6550, -1800, -1350, 1261, 1267), (.08, .08, .09))
    add("toilet wall aft", box(5560, 5590, -1950, -620, SOLE+2, 1290).fuse(box(5560, 5590, -1500, -620, 1290, 2250)), WOOD); add("toilet wall side", box(4350, 5555, -650, -620, SOLE+2, 2250).cut(box(4700, 5300, -700, -600, SOLE, 2150)), WOOD); add("toilet", box(5000, 5450, -1850, -1350, SOLE+2, 780), (.97, .97, .97)); add("washer", box(4480, 4995, -1900, -1320, SOLE+2, 1100), (.9, .9, .92))
    add("battery", box(4300, 4800, -860, -260, -320, 10), STEEL); add("water tank", box(4300, 4830, 150, 800, -300, 20), CLOTH); add("diesel set", box(8450, 9200, -960, -410, -180, 310), (.80, .62, .30)); add("fuel tank", box(8450, 9100, 380, 960, -180, 210), (.70, .35, .30)); add("electric drive", box(9500, 10050, -200, 200, -150, 300), STEEL)
    return r


def deckwork():
    r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c)); n = 49; d = face([tuple(p) for p in LINES[3]]+[(p[0], -p[1], p[2]) for p in LINES[3][::-1][:-1]]); tx = (1080, 1330, 1800, 2400, 3000, 3600); tw = [min(half(x, DECK-5)-370, 1150) for x in tx]; bed = face([(x, y, 1200) for x, y in zip(tx, tw)]+[(x, -y, 1200) for x, y in list(zip(tx, tw))[::-1]]).extrude(V(0, 0, 300)); well = box(8330, LOA+20, -1500, 1500, 1200, 1500); add("deck", (d if not RAISE else Part.makeCompound([raised_shell()[1]])).cut(well).cut(box(3600, 8290, -1640, 1640, 1200, 1500) if not RAISE else cabin_body().cut(box(0, 1, 0, 1, 0, 1)).fuse(box(8250, 8330, -1500, 1500, 1200, 1500))).cut(bed if not RAISE else box(-9, -8, 0, 1, 0, 1)), DECKC)
    xs = [8300+(LOA-20-8300)*i/8.0 for i in range(9)]; h = lambda x: min(half(x, SOLE)-20, 1500); add("cockpit floor", face([(x, h(x), SOLE) for x in xs]+[(x, -h(x), SOLE) for x in xs[::-1]]), DECKC)
    for s in (-1, 1):
        add("cockpit side %d" % s, box(8330, LOA-20, s*1500, s*1530, SOLE, DECK), WHITE); add("cockpit seat %d" % s, box(8500, 10500, s*950, s*1495, SOLE+2, 800), DECKC); add("hardtop post %d" % s, rod((11050, s*1420, 1355), (11050, s*1420, 2440), 50), STEEL)
        add("aft wheel %d" % s, Part.makeTorus(330, 14, V(10800, s*1050, 1250), V(1, 0, 0)), (.15, .15, .16)); add("rudder %d" % s, rudder(s)[1], DARK); add("rudder head %d" % s, rudder(s)[0], STEEL)
    add("hardtop", box(8310, 11150, -1500, 1500, 2442, 2490), WHITE); add("solar panels", box(8400, 11080, -1430, 1430, 2492, 2504).fuse(box(5150, 8250, -1380, 1380, 2404, 2416)), (.08, .11, .22)); return r


def tabernacle():
    c = Part.makeCompound([box(4840, 5160, q*108, q*130, ROOF+1, 2975) for q in (-1, 1)]+[box(4800, 5200, -200, 200, ROOF+1, ROOF+20)]); return c, rod((PIN[0], -150, PIN[1]), (PIN[0], 150, PIN[1]), 40)


def mast(deg=0, roll=0):
    """Mast turned aft on its pin by deg; roll = then moved forward along the boat, on crutches."""
    m = rod((MAST_X, 0, MAST_FOOT), (MAST_X, 0, AIR-350), 200); m.rotate(V(PIN[0], 0, PIN[1]), V(0, 1, 0), deg); m.translate(V(-roll, 0, 0)); return m


def rig():
    r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c)); add("mast", mast(), DARK); add("boom", rod((MAST_X+130, 0, BOOM_Z-70), (MAST_X+BOOM_L, 0, BOOM_Z-70), 130), STEEL)
    add("forestay", rod((TACK[0], 0, TACK[1]), (MAST_X-110, 0, HEAD+200), 10), STEEL)
    for s in (-1, 1): add("shroud %d" % s, rod((5600, s*(top_half(5600)-60), zdeck(5600)), (MAST_X, s*110, HEAD+100), 10), STEEL)
    P = 15100; M = [(MAST_X+130, 0, BOOM_Z), (MAST_X+BOOM_L, 0, BOOM_Z+60)]+[(MAST_X+130+(BOOM_L-250)*(1-t)+1250*math.sin(math.pi*t*.86)+450*t, 0, BOOM_Z+P*t) for t in [i/9.0 for i in range(1, 10)]]+[(MAST_X+130, 0, BOOM_Z+P)]; add("mainsail", face(M), (.97, .97, .95))
    add("jib", face([(TACK[0]+60, 0, TACK[1]+60), (CLEW[0], 0, CLEW[1]), (MAST_X-330, 0, HEAD)]), (.97, .97, .95)); return r


def cabin():
    c = cabin_body().cut(cabin_body(CAB["wall"])).cut(box(CAB["x0"]-100, CAB["x1"]-40, -1600, 1600, DECK-80, DECK+20)); c = c.cut(box(CAB["x1"]-60, CAB["x1"]+30, -330, 430, DECK-80, 2300)); g = []
    c = c.cut(box(3300, 3900, -1000, 1000, DECK-80, 1500 if not RAISE else zdeck(3700)-30))
    for w in windows(): g.append(w.common(c)); c = c.cut(w)
    bk = face([(8300, half(8300, SOLE)-10, SOLE), (8300, half(8300, DECK)-10, DECK-62), (8300, -half(8300, DECK)+10, DECK-62), (8300, -half(8300, SOLE)+10, SOLE)]).extrude(V(-30, 0, 0)).cut(box(8200, 8400, -330, 430, SOLE-1, DECK+10)); return c, Part.makeCompound(g), bk


def build(up=False, mast_down=False):
    r = {n: (s, c, "Hull") for n, (s, c) in panels().items()}; c, g, bk = cabin(); r["cabin"] = (c, WHITE, "Cabin"); r["glass"] = (g, GLASS, "Cabin"); r["aft bulkhead"] = (bk, WHITE, "Cabin")
    if RAISE: f, _ = raised_shell(); r["raised side strip"] = (f, (.93, .80, .60), "Hull")
    else: t = trunk(); r["raised roof forward"] = (t.cut(trunk(25)).cut(box(900, 3700, -1700, 1700, DECK-90, DECK-10)).cut(box(3500, 3700, -1300, 1300, DECK-90, 1900)), WHITE, "Cabin")
    [r.__setitem__("keel %d" % q, (keel(KEEL["lift"] if up else 0, q), DARK, "Keel")) for q in (-1, 1)]
    for q in (-1, 1): out = q > 0 and not up; f, k = foil(q, out); r["foil %d" % q] = (f, DARK, "Keel"); r.update({"foil strut": (k, STEEL, "Keel")} if out else {})
    for q in (-1, 1): [r.__setitem__("keel %s %d" % (n, q), (x, STEEL, "Keel")) for n, x in zip(("shaft", "crank", "ram"), gear(KEEL["lift"] if up else 0, q))]; r["foil stock %d" % q] = (stock(q)[0], STEEL, "Keel")
    t, p = tabernacle(); r["tabernacle"] = (t, STEEL, "Tabernacle"); r["tabernacle pin"] = (p, DARK, "Tabernacle"); r.update({n: (s, c, "Interior") for n, (s, c) in interior().items()}); r.update({n: (s, c, "Deck") for n, (s, c) in deckwork().items()}); r.update({n: (s, c, "Rig") for n, (s, c) in rig().items()})
    if up:
        for q in (-1, 1): r["rudder %d" % q] = (rudder(q, RUD["up"])[1], DARK, "Keel")
    if mast_down:
        for n in [n for n in r if r[n][2] == "Rig"]: del r[n]
        r["mast, lowered"] = (mast(90, 6700), DARK, "Rig"); r["boom, stowed"] = (rod((5200, 420, 2620), (10700, 420, 2620), 130), STEEL, "Rig")
        for x, z in ((1500, 1830), (11000, 2492)): r["crutch %d" % x] = (Part.makeCompound([rod((x, q*260, z), (x, q*20, 2795), 45) for q in (-1, 1)]), STEEL, "Rig")
    return r


def document(name, parts):
    d = App.newDocument(name); gs = {}
    for n, (s, c, g) in parts.items():
        o = d.addObject("Part::Feature", n.replace(" ", "_").replace("-", "m")); o.Shape = s; o.Label = n
        if g not in gs: gs[g] = d.addObject("App::DocumentObjectGroup", g)
        gs[g].addObject(o)
        if App.GuiUp: o.ViewObject.ShapeColor = tuple(float(k) for k in c); o.ViewObject.Transparency = {"glass": 60, "mainsail": 40, "jib": 40}.get(n, 0)
    d.recompute(); d.saveAs(os.path.join(OUT, name+".FCStd"))


if __name__ == "__main__" or (__name__ == "scow_model" and not os.environ.get("TRI_NOBUILD")):
    document("scow_keel_down", build()); document("scow_keel_up", build(True)); document("scow_mast_down", build(True, True)); print("Saved scow_keel_down, scow_keel_up and scow_mast_down in", OUT)
