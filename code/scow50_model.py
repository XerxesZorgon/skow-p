# -*- coding: utf-8 -*-
"""39 ft plywood scow cruiser, whole-boat FreeCAD model (scow loop 50: hatches to the steering sheaves, plywood blocks in the hardtop, flaps on the outlets; loop 49: bearers under the saloon floor; stops, rubber, latches, damper and outside handle of the stern panel; loop 48: guard rails, lifting marks; loop 47: front webs lapped along the keel cases as far as the second floor frame; thinner after wall of the toilet room; loop 46: bottom frames drawn with their real layers, floor frames with thinner webs and timber edges, keel cases tied to the frames before and behind them; loop 45: a cable of its own for each wheel, stern panel that folds down or hangs from its top pins; loop 44: rudders linked by cable, net before the platform, all lines to the end of the cabin with one winch a side; loop 43: rudders linked by a turning tube under the cockpit floor, level way out to the swim platform; loop 42: swim platform recessed flush in the transom, drainage channels with gratings round the cockpit, seat lids; loop 41: transom panel that folds down into a swim platform, ground strip and rod for lightning, walls beside the step 0.95 m; loop 40: open transom with floor slots, higher walls and boards at the step and the cockpit door; loop 39: step beam 144 mm wide, tabernacle cheeks 14 mm; loop 38: every load carried down to the hull: mast block through the floor, forestay plates and webs in the bow, blocks, bearers and straps; loop 37: two fixed ServoProp saildrives under the cockpit seats, plates at the arch feet, windscreen posts carried down to the bottom stringers; loop 36: bow roller with a 33 kg anchor, chain, oak post, two bridle cleats on pads, second anchor in the locker; loop 35: two 15 kW pods on pads, three framed solar panels on the hardtop, ten bendable ones on the roof, six cockpit bearers, power cables; loop 33: deck beams, posts and rails for the hull sides, bilge stringers, stiffeners on bulkheads and transom, lengthwise webs, windscreen beam on two posts; loop 32: arches in two parts with aluminium plates at deck level, deeper bottom frames with level tops, ledge beside the bed higher; loop 31: bottom stringers and frames drawn, batteries and water tank raised above them; loop 30: sill at the cockpit door, coaming and board at the step, hardtop angles, closed battery boxes with vents to the deck, foam under the saloon floor; loop 29: two steerable electric pods under the cockpit seats, walls and tight hatches under the floors, second battery moved aft, bilge pumps; loop 28: rudders on leaning shafts in the side lockers, kick-up heads, bar across the stern in a step, wheel pedestals, steering cylinder; loop 27: carbon mast 280 mm without spreaders, shrouds at 6.09 m on the hull frame, chainplates, new mast foot and wider rollers; loop 25: hull windows as one dark band of short panes with the posts between them; loop 24: window frames inside cabin and hull, folded stern frame stowed under the hardtop; loop 23: removable mast rollers in the tabernacle and on a stern frame, braces on the side posts; loop 22: mast raising gear, third file with the mast half down; loop 20: doublers on the bottom round the keel pivots, floor frame webs 36 mm near the slots; loop 19: no diesel aboard, 41 kWh of battery in two banks, lighter keel gear, small washer-dryer, cap on the mast post, arch feet on the floor frames; roof 40 mm higher; hull v8, arched frames and fore-and-aft strakes inside, opening side windows, scoop hatch over the bed, two front windows that tilt open, row of fixed windows down the middle of the roof with the ropes beside them, two steps to the owner's cabin, bow storage reached from inside, separate anchor locker, flush foredeck, windscreen with short angled corners, bed further aft and lower with a storage room in the bow, long windows in the hull sides, all lines led to the cockpit, no foils; twin swing keels, kick-up rudders). Own design, study only: NOT for construction.
FreeCAD: File > Open this .py, then the green arrow. Headless: freecadcmd scow50_model.py. Makes scow50_keel_down and scow50_keel_up.
Millimetres. x = aft from bow, y = starboard, z = up from the loaded waterline."""
import math, os
import FreeCAD as App
import Part
from FreeCAD import Vector as V
OUT = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.path.expanduser("~")
# ---------------- PARAMETERS ----------------
LOA, DECK, SOLE, FWD_SOLE, ROOF_IN, ROOF = 11950, 1350, 350, -250, 2390, 2440     # saloon floor and cockpit are one level
DECK_LINE = (1600, 1440)                                                        # deck height at the bow and at the stern: one flat plane
CAB = dict(x1=8300, side=500, base=1650, lean=.24, wall=30)                    # roof: aft end, width of the side decks, greatest half width at the deck, inward lean of its sides
ROOFLINE = [(2950, 1562), (3750, 2370), (4350, 2440), (8300, 2440)]              # side view of the roof: foot of the windscreen, its top, saloon roof
CORNER = (800, 3441, 1.15)                                                       # angled corners of the windscreen: half width of the middle part at the deck, where the corner meets the side of the roof, steepness (rise over run); None = flat front
THREE = False                                                                   # True: three rises to the owner's cabin; False: two, with one level floor round the bed
SIDE_SOLE = -100                                                                # floor beside the bed
OPEN = 30                                                                       # angle of the two front windows in the anchored boat (keels up); shut in the sailing boat
FRAMES, F_WIDE, F_MID, F_CORNER, F_LEG = (5390, 6790, 8190), 100, 90, 240, 110       # arched frames inside the cabin: position, width, depth in the middle (roof included), at the corner, of the legs
STRAKES = ((330, 375), (880, 925))                                              # fore-and-aft strakes under the roof, 75 mm deep with the roof
FRONT_BEAMS = [(3830, 3950), (4600, 4720)]                                      # straight beams ahead of the mast
ROOF_PANES = [(3950, 4600), (5450, 6030), (6150, 6730), (6850, 7430), (7550, 8130)]      # fixed windows down the middle of the roof; roof beams between them, solid roof round the mast
ROOF_PANE_HALF, TRAY = 300, (340, 580)                                          # half width of the roof windows; rope trays, measured from the middle
PITCH = 700; PANES = [(1940+PITCH*i, 2540+PITCH*i) for i in range(9) if i != 5]        # hull windows each side: eight equal panes 600 long, posts of 100 between them, three of them on the arches; no pane at the shrouds
BAND = (1660, 1880, 8200, 8290, 38)                                               # dark band round them: point forward, start and end of its full height, aft end at the bottom, margin above and below the panes
POSTS = (2590, 3290, 3990, 4690, 6090, 7490)                                     # frames between the panes from the chine to the deck; the arches do the same at 5390, 6790 and 8190
WIN = (170, 290)                                                                # hull windows: top edge below the deck, height
KEEL = dict(px=6354, y=1200, pz=-129, cant=12, chord=(700, 660), t=(100, 96), tip=-1520, shoe=(900, 170), end=-2470, lift=80)   # two swing keels; heights from the pivot; tips lean outward
SLOT = (-450, 2620, 100, 398)                                                   # each slot, measured from the pivot: fore, aft, half width, top
MAST_D = 280; SHROUD_X = 6090; PIN, MAST_FOOT = (5090, 2900), 2520                                             # tabernacle pin on the aft face of the mast; heel of the mast
POST_Y = 1950                                                                      # side posts for lowering the mast
MAST_X, BOOM_Z, BOOM_L, AIR = 4950, 3190, 5500, 18990
TACK, CLEW, HEAD = (150, 1750), (4650, 2790), 16640
GEAR = dict(head=360, shaft=100, crank_y=-265, arm=380, ram=1050, rod=100, frames=(-320, 320), web=24, rail=(60, 120), hole=170)      # keel gear, measured from the pivot in the keel's leaning plane: radius of the keel head, shaft, crank off the keel centre (inboard), crank arm, ram anchor aft of the pivot, ram diameter, floor frames fore and aft of the pivot, rail width and height
RUD = dict(x=11500, y=1700, z=500, lean=8, up=55, bolt=-600, top=-520, tip=-1868, chord=(460, 360), t=.135, bal=.18, deck=925, arm=(170, 250))       # rudders: place of the lower bearing, lean of the shaft outwards; heights along the shaft from there: kick-up bolt, blade; upper bearing; steering arm
CG_X = 6307
EYE = (4850, 1000, 2150)
LINES = [[[504.9,0.0,300.0],[518.3,0.0,294.2],[557.4,0.0,277.3],[625.7,0.0,248.4],[707.8,0.0,214.5],[804.5,0.0,175.8],[923.0,0.0,130.0],[1040.6,0.0,86.5],[1165.0,0.0,42.4],[1306.5,0.0,-5.3],[1440.3,0.0,-48.2],[1577.2,0.0,-89.8],[1729.3,0.0,-133.5],[1870.7,0.0,-171.7],[2013.6,0.0,-208.1],[2170.9,0.0,-245.5],[2316.0,0.0,-277.8],[2461.8,0.0,-308.2],[2621.6,0.0,-339.0],[2768.6,0.0,-365.3],[2915.9,0.0,-389.7],[3077.0,0.0,-414.2],[3224.8,0.0,-434.9],[3372.9,0.0,-453.8],[3534.6,0.0,-472.6],[3682.9,0.0,-488.1],[3831.2,0.0,-502.2],[3993.2,0.0,-515.9],[4141.7,0.0,-527.1],[4290.2,0.0,-537.0],[4452.2,0.0,-546.5],[4600.8,0.0,-553.9],[4749.4,0.0,-560.4],[4911.4,0.0,-566.4],[5060.0,0.0,-570.9],[5208.6,0.0,-574.7],[5370.7,0.0,-577.9],[5519.3,0.0,-580.2],[5667.9,0.0,-582.0],[5830.0,0.0,-583.4],[5978.6,0.0,-584.2],[6127.2,0.0,-584.8],[6289.3,0.0,-585.1],[6437.9,0.0,-585.2],[6600.0,0.0,-585.2],[6620.7,0.0,-585.2],[6806.6,0.0,-584.7],[7013.1,0.0,-583.1],[7199.0,0.0,-580.4],[7405.6,0.0,-575.8],[7591.5,0.0,-570.2],[7798.1,0.0,-562.3],[7984.0,0.0,-553.5],[8190.5,0.0,-541.9],[8397.1,0.0,-528.2],[8583.0,0.0,-514.1],[8789.6,0.0,-496.3],[8975.5,0.0,-478.4],[9182.0,0.0,-456.4],[9368.0,0.0,-434.6],[9574.5,0.0,-408.1],[9760.4,0.0,-382.2],[9967.0,0.0,-351.1],[10173.6,0.0,-317.6],[10359.5,0.0,-285.2],[10566.0,0.0,-246.9],[10751.9,0.0,-210.1],[10958.5,0.0,-166.8],[11144.4,0.0,-125.6],[11351.0,0.0,-77.3],[11536.9,0.0,-31.5],[11743.4,0.0,22.0],[11950.0,0.0,78.3]],[[504.9,0.0,300.0],[518.3,147.8,325.6],[557.4,291.0,339.2],[625.7,437.7,341.4],[707.8,561.5,333.8],[804.5,674.2,319.1],[923.0,784.7,296.8],[1040.6,875.4,272.6],[1165.0,956.7,245.8],[1306.5,1035.8,214.8],[1440.3,1100.3,185.7],[1577.2,1158.0,156.3],[1729.3,1214.0,124.6],[1870.7,1259.6,96.0],[2013.6,1300.3,68.3],[2170.9,1339.7,39.2],[2316.0,1371.6,13.7],[2461.8,1400.0,-10.6],[2621.6,1427.2,-35.7],[2768.6,1449.2,-57.3],[2915.9,1468.5,-77.6],[3077.0,1486.9,-98.2],[3224.8,1501.6,-115.7],[3372.9,1514.3,-131.9],[3534.6,1526.2,-148.2],[3682.9,1535.6,-161.7],[3831.2,1543.6,-174.1],[3993.2,1550.9,-186.3],[4141.7,1556.5,-196.3],[4290.2,1561.2,-205.2],[4452.2,1565.3,-213.7],[4600.8,1568.4,-220.6],[4749.4,1570.8,-226.5],[4911.4,1572.9,-232.0],[5060.0,1574.3,-236.3],[5208.6,1575.4,-239.8],[5370.7,1576.2,-242.9],[5519.3,1576.8,-245.1],[5667.9,1577.1,-246.8],[5830.0,1577.3,-248.1],[5978.6,1577.5,-248.9],[6127.2,1577.5,-249.5],[6289.3,1577.5,-249.7],[6437.9,1577.5,-249.8],[6600.0,1577.5,-249.9],[6620.7,1577.5,-249.9],[6806.6,1577.5,-249.4],[7013.1,1577.3,-247.8],[7199.0,1576.9,-245.2],[7405.6,1576.2,-240.8],[7591.5,1575.2,-235.4],[7798.1,1573.8,-227.8],[7984.0,1572.1,-219.3],[8190.5,1569.9,-208.2],[8397.1,1567.1,-195.1],[8583.0,1564.2,-181.6],[8789.6,1560.5,-164.6],[8975.5,1556.6,-147.5],[9182.0,1551.8,-126.5],[9368.0,1546.9,-105.8],[9574.5,1540.9,-80.6],[9760.4,1534.9,-55.9],[9967.0,1527.6,-26.4],[10173.6,1519.7,5.4],[10359.5,1511.9,36.1],[10566.0,1502.6,72.5],[10751.9,1493.5,107.3],[10958.5,1482.7,148.3],[11144.4,1472.4,187.3],[11351.0,1460.1,233.1],[11536.9,1448.4,276.4],[11743.4,1434.6,326.9],[11950.0,1419.9,380.1]],[[74.2,0.0,746.0],[106.8,278.4,772.6],[157.3,460.7,789.2],[239.0,647.0,796.7],[333.9,804.1,795.4],[444.0,947.9,787.8],[577.5,1090.1,774.3],[709.4,1207.7,758.4],[848.2,1314.2,740.4],[1005.7,1418.8,719.2],[1154.4,1505.2,698.9],[1306.2,1583.2,678.5],[1474.5,1659.9,656.4],[1630.6,1723.0,636.5],[1788.1,1780.1,617.3],[1960.9,1836.0,597.3],[2120.1,1882.0,579.8],[2279.6,1923.4,563.4],[2453.8,1963.9,546.6],[2613.6,1997.0,532.3],[2773.3,2026.8,519.1],[2947.4,2055.7,505.9],[3106.6,2079.2,494.9],[3265.5,2100.2,484.9],[3438.5,2120.5,475.2],[3596.5,2136.9,467.3],[3754.1,2151.3,460.3],[3925.5,2165.2,453.7],[4082.1,2176.3,448.5],[4238.2,2186.0,444.1],[4407.8,2195.2,440.2],[4562.8,2202.5,437.3],[4717.2,2208.8,435.0],[4885.1,2214.7,433.1],[5038.4,2219.3,431.9],[5191.2,2223.1,431.2],[5357.4,2226.7,430.8],[5509.2,2229.4,430.8],[5660.5,2231.6,431.0],[5825.1,2233.6,431.5],[5975.4,2235.0,432.0],[6125.4,2236.1,432.5],[6288.5,2236.9,433.0],[6437.7,2237.3,433.4],[6600.0,2237.5,433.5],[6620.7,2237.5,433.5],[6806.6,2237.4,433.9],[7013.1,2237.2,435.5],[7199.0,2236.8,438.2],[7405.6,2236.1,442.6],[7591.5,2235.1,448.0],[7798.1,2233.7,455.6],[7984.0,2232.1,464.0],[8190.5,2229.8,475.2],[8397.1,2227.1,488.3],[8583.0,2224.1,501.8],[8789.6,2220.4,518.8],[8975.5,2216.6,535.8],[9182.0,2211.7,556.8],[9368.0,2206.8,577.6],[9574.5,2200.8,602.8],[9760.4,2194.8,627.4],[9967.0,2187.6,657.0],[10173.6,2179.6,688.8],[10359.5,2171.8,719.5],[10566.0,2162.5,755.9],[10751.9,2153.4,790.7],[10958.5,2142.7,831.7],[11144.4,2132.3,870.7],[11351.0,2120.0,916.4],[11536.9,2108.3,959.8],[11743.4,2094.5,1010.3],[11950.0,2079.8,1063.5]],[[-30.7,0.0,1600.4],[7.5,299.8,1599.9],[63.8,494.7,1599.1],[152.0,692.9,1598.0],[252.6,859.5,1596.6],[368.0,1011.6,1595.1],[506.9,1161.6,1593.2],[643.3,1285.8,1591.4],[786.4,1398.2,1589.5],[948.4,1508.7,1587.3],[1100.8,1599.9,1585.3],[1256.3,1682.5,1583.2],[1428.3,1763.6,1580.9],[1587.7,1830.5,1578.7],[1748.3,1891.0,1576.6],[1924.4,1950.3,1574.2],[2086.4,1999.1,1572.1],[2248.6,2043.0,1569.9],[2425.7,2086.0,1567.5],[2587.9,2121.2,1565.4],[2749.9,2152.8,1563.2],[2926.2,2183.5,1560.8],[3087.5,2208.4,1558.7],[3248.3,2230.6,1556.5],[3423.1,2252.1,1554.2],[3582.8,2269.3,1552.0],[3741.9,2284.6,1549.9],[3914.8,2299.1,1547.6],[4072.7,2310.7,1545.5],[4229.9,2320.8,1543.4],[4400.7,2330.2,1541.1],[4556.6,2337.6,1539.0],[4711.9,2344.0,1536.9],[4880.6,2349.9,1534.7],[5034.6,2354.3,1532.6],[5188.0,2358.1,1530.5],[5354.8,2361.4,1528.3],[5507.0,2363.9,1526.3],[5658.8,2365.9,1524.2],[5823.7,2367.5,1522.0],[5974.4,2368.6,1520.0],[6124.7,2369.3,1518.0],[6288.1,2369.8,1515.8],[6437.5,2370.0,1513.8],[6600.0,2369.8,1511.6],[6620.7,2369.8,1511.4],[6806.6,2369.4,1508.9],[7013.1,2368.7,1506.1],[7199.0,2367.6,1503.6],[7405.6,2366.0,1500.8],[7591.5,2364.1,1498.4],[7798.1,2361.4,1495.6],[7984.0,2358.4,1493.1],[8190.5,2354.4,1490.3],[8397.1,2349.8,1487.6],[8583.0,2344.9,1485.1],[8789.6,2338.7,1482.3],[8975.5,2332.5,1479.8],[9182.0,2324.7,1477.1],[9368.0,2317.0,1474.6],[9574.5,2307.5,1471.8],[9760.4,2298.2,1469.3],[9967.0,2287.0,1466.6],[10173.6,2274.8,1463.8],[10359.5,2262.9,1461.3],[10566.0,2248.8,1458.5],[10751.9,2235.1,1456.0],[10958.5,2219.0,1453.3],[11144.4,2203.5,1450.8],[11351.0,2185.3,1448.0],[11536.9,2168.0,1445.5],[11743.4,2147.6,1442.8],[11950.0,2126.1,1440.0]]]
# --------------------------------------------
PLY, WHITE, DECKC, DARK, GLASS = (.80, .60, .36), (.93, .94, .95), (.86, .84, .78), (.20, .21, .23), (.16, .22, .28)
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
    if z >= zdeck(x)-1: return at(LINES[3], x, 1) if x > LINES[3][0][0] else 0.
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
    return zdeck(x)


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
    s = Part.makeShell([f for q, _ in panels().values() for f in q.Faces]+Part.makeRuledSurface(e, e.mirror(V(0, 0, 0), V(0, 1, 0))).Faces); s.sewShape(); q = Part.Solid(s if s.ShapeType == "Shell" else s.Shells[0])
    if q.Volume < 0: q.reverse()
    return q


def zdeck(x):
    """Height of the deck at x."""
    return DECK_LINE[0]+(DECK_LINE[1]-DECK_LINE[0])*x/11950.0


def roof_z(x): return at([(a, 0, b) for a, b in ROOFLINE], x, 2)
def base_half(x): return min(half(x, 9e3)-CAB["side"], CAB["base"])


def solid(q):
    """Closed block between four-cornered sections, each given as (x, half width below, height below, half width above, height above)."""
    f = []; c = [[(x, -b, zb), (x, b, zb), (x, t, zt), (x, -t, zt)] for x, b, zb, t, zt in q]; tri = lambda a, b, d: f.append(face([a, b, d]))
    for a, b in zip(c, c[1:]):
        for i in range(4): j = (i+1) % 4; tri(a[i], a[j], b[j]); tri(a[i], b[j], b[i])
    for e in (c[0], c[-1]): tri(e[0], e[1], e[2]); tri(e[0], e[2], e[3])
    h = Part.makeShell(f); h.sewShape(); h = Part.Solid(h if h.ShapeType == "Shell" else h.Shells[0])
    if h.Volume < 0: h.reverse()
    return h


def deck_plate():
    q = LINES[3]; return Part.makeCompound([face([a, b, (b[0], -b[1], b[2]), (a[0], -a[1], a[2])] if a[1] > 1 else [a, b, (b[0], -b[1], b[2])]) for a, b in zip([tuple(p) for p in q], [tuple(p) for p in q[1:]]) if b[0]-a[0] > .2])


def rud_place(q, s=1, helm=0):
    """From the rudder's own frame (shaft = z axis, lower bearing = 0) to its place in the boat, turned by helm degrees."""
    q = q.copy(); q.rotate(V(0, 0, 0), V(0, 0, 1), helm); q.rotate(V(0, 0, 0), V(1, 0, 0), s*RUD["lean"]); q.translate(V(RUD["x"], s*RUD["y"], RUD["z"])); return q


def foil(c, z):
    n = 14; X = [.5*(1-math.cos(math.pi*i/n)) for i in range(n+1)]; h = [5*RUD["t"]*c*(.2969*math.sqrt(x)-.126*x-.3516*x*x+.2843*x**3-.1036*x**4) for x in X]; x0 = -RUD["bal"]*c; p = [V(x0+c*x, k, z) for x, k in zip(X, h)]+[V(x0+c*x, -k, z) for x, k in list(zip(X, h))[-2:0:-1]]; return Part.makePolygon(p+[p[0]])


def rudder(s=1, up=0, helm=0):
    """Rudder head with its shaft, and blade swung back by the angle up."""
    b = Part.makeLoft([foil(RUD["chord"][0], RUD["top"]), foil(RUD["chord"][1], RUD["tip"])], True, True); b.rotate(V(25, 0, RUD["bolt"]), V(0, 1, 0), -up); w = 33
    c = [box(-85, 310, q*w, q*(w+15), -800, -95) for q in (-1, 1)]+[box(-85, 310, -w-15, w+15, -135, -95), box(-100, -85, -w-15, w+15, -430, -95), rod((25, -60, RUD["bolt"]), (25, 60, RUD["bolt"]), 30), rod((25, -56, RUD["bolt"]-150), (25, 56, RUD["bolt"]-150), 10)]
    tube = rod((0, 0, -96), (0, 0, RUD["deck"]), 130).cut(rod((0, 0, -200), (0, 0, RUD["deck"]+10), 94)); return rud_place(Part.makeCompound(c+[tube]), s, helm), rud_place(b, s, helm)


def steering(helm=0):
    """Bearings, ring frames, arms, bar across the stern in its step, pedestals and cylinder."""
    r = {}; add = lambda n, q, c, g="Deck": r.__setitem__(n, (q, c, g)); H = hull_solid(); za, la = RUD["arm"]; X = RUD["x"]
    for s in (-1, 1):
        h, _ = rudder(s); hole = rud_place(rod((0, 0, -200), (0, 0, 1000), 176), s); add("rudder bearings %d" % s, Part.makeCompound([rud_place(rod((0, 0, a), (0, 0, a+110), 175).cut(rod((0, 0, a-5), (0, 0, a+120), 131)), s) for a in (-10, RUD["deck"]-160)]), WHITE)
        i = H.translated(V(0, -s*31, 0)); add("rudder ring frame %d" % s, i.common(box(X-9, X+9, s*1532, s*2600, 200, zdeck(X)-13)).cut(hole).cut(box(X-10, X+260, s*1400, s*1800, 700, 800) if False else box(X-10, X+10, s*1532, s*1920, 740, 1020)), WOOD)
        c8 = math.cos(math.radians(RUD["lean"])); zl = (950-RUD["z"])/c8; qd = rod((0, 0, zl-24), (0, 0, zl+24), 500).common(face([(0, 0, zl-30), (260, 230, zl-30), (260, 300, zl-30), (-260, 300, zl-30), (-260, 230, zl-30)]).extrude(V(0, 0, 60))); q = qd if s > 0 else mirror(qd); a = rud_place(q.fuse(rod((0, 0, zl-22), (0, 0, zl+22), 170)).cut(rod((0, 0, zl-60), (0, 0, zl+60), 131)), s, helm); add("rudder quadrant %d" % s, a, STEEL)
        O1 = [(11500, 1887, 962), (10910, 1887, 962), (10910, 1520, 300), (10910, 1445, 230), (10910, 1085, 230), (10910, 1085, 1200)]; O2 = [(11500, 1887, 962), (11800, 1887, 962), (11800, 1887, 1050), (11020, 1887, 1050), (11020, 1520, 300), (11020, 1445, 230), (10910, 1015, 160), (10910, 1015, 1200)]     # wheel to its own rudder
        K1 = [(11500, 1887, 938), (10960, 1893, 938), (10960, 1520, 300), (10960, 1445, 230), (10960, 0, 230)]; K2 = [(11500, 1887, 938), (11800, 1869, 938), (11800, 1869, 1050), (11050, 1869, 1050), (11050, 1520, 300), (11050, 1445, 230), (11050, 0, 230)]     # rudder to rudder
        ln = lambda *PP: Part.makeCompound([rod((a_, s*b_, c_), (d_, s*e_, f_), 7) for P_ in PP for (a_, b_, c_), (d_, e_, f_) in zip(P_, P_[1:])]); add("steering cable %d" % s, ln(O1, O2), (.88, .38, .05)); add("link cable %d" % s, ln(K1, K2), (.10, .35, .65))
        def sheave(p0, p1, p2, D=100):
            u = V(*p0).sub(V(*p1)); w = V(*p2).sub(V(*p1)); u.normalize(); w.normalize(); m = u.add(w); m.normalize(); ha = math.acos(max(-1, min(1, u.dot(w))))/2; c_ = V(*p1).add(m.multiply(D/2/math.sin(ha))); ax = u.cross(w); ax.normalize(); return rod(tuple(c_.sub(V(ax).multiply(5))), tuple(c_.add(V(ax).multiply(5))), D)
        S_ = lambda *P_: [(a_, s*b_, c_) for a_, b_, c_ in P_]; mid = (10910, 1500, 265)
        add("steering sheaves %d" % s, Part.makeCompound([sheave(*S_(*k)) for k in (O1[:3], (O1[1], (10910, 1481, 230), O1[4]), O2[2:5], (O2[3], (11020, 1481, 230), O2[6]), K1[:3], (K1[1], (10960, 1481, 230), K1[4]), K2[2:5], (K2[3], (11050, 1481, 230), K2[6]))]+[sheave(*S_((10910, 1300, 230), (10910, 1085, 230), (10910, 1085, 900)), 90), sheave(*S_((11020, 1445, 230), (10910, 1015, 160), (10910, 1015, 900)), 90)]+[rod((11800, s*(y_-5), z_), (11800, s*(y_+5), z_), d_) for y_, z_, d_ in ((1887, 1006, 88), (1869, 994, 112))]), WHITE)
        add("wheel pedestal %d" % s, box(10830, 10990, s*960, s*1140, SOLE+2, 1330), WHITE); add("deck plate, emergency tiller %d" % s, rod((X, s*(RUD["y"]-math.tan(math.radians(RUD["lean"]))*(zdeck(X)-RUD["z"])), zdeck(X)+1), (X, s*(RUD["y"]-math.tan(math.radians(RUD["lean"]))*(zdeck(X)-RUD["z"])), zdeck(X)+7), 170), STEEL)
    zc = (800-RUD["z"])/math.cos(math.radians(8)); add("steering cylinder", Part.makeCompound([rod((10760, -1855, 800), (11360, -1855, 800), 60), rod((11360, -1855, 800), (11500, -1855, 800), 25), rud_place(box(-20, 20, -200, 0, zc-8, zc+8).fuse(rod((0, 0, zc-20), (0, 0, zc+20), 170)).cut(rod((0, 0, zc-60), (0, 0, zc+60), 131)), -1, helm)]), STEEL); return r


POD = dict(x=9780, y=1250, axis=-450, prop=381); WALLS = (4146, 6034, 8285, 10200)        # steerable drives; walls under the floors
HATCH = ((4720, 5280, -940, -400), (4480, 4960, 400, 880), (5250, 5650, -300, 300), (6150, 6600, -300, 300), (7120, 7640, 90, 630), (7120, 7640, -630, -90), (7800, 8150, -300, 300))


def pods(turn=0):
    """Two fixed saildrives, propeller aft, 15 inch; motor inside under the cockpit seats (447 x 340 x 664 mm overall, leg depth assumed)."""
    r = {}; P = POD
    for s in (-1, 1):
        y = s*P["y"]; a = P["axis"]; x0 = P["x"]; f = foil(190, a); g = foil(190, -60); leg = Part.makeLoft([f.translated(V(x0-60, y, 0)), g.translated(V(x0-60, y, 0))], True, True); body = rod((x0-120, y, a), (x0+130, y, a), 95).fuse(Part.makeSphere(47, V(x0-120, y, a)))
        bl = [Part.makeBox(16, 45, P["prop"]/2-20, V(x0+140, y-22, a+20)) for _ in range(3)]; [b.rotate(V(x0, y, a), V(1, 0, 0), 120*k) for k, b in enumerate(bl)]; r["saildrive %d" % s] = (Part.makeCompound([leg, body, rod((x0+130, y, a), (x0+185, y, a), 80)]+bl), DARK, "Deck")
        r["drive motor %d" % s] = (box(x0-223, x0+224, y-170, y+170, 90, 555).fuse(rod((x0, y, -75), (x0, y, 91), 230)), STEEL, "Deck")
    return r


def bilge(solids):
    """Walls under the floors, hatches, pumps."""
    r = {}; H = hull_solid(); cases = [slot(q, 25) for q in (-1, 1)]; w = []
    for k, x in enumerate(WALLS):
        top = SOLE-26 if k < 2 else SOLE-3; p = H.common(box(x-9, x+9, -2600, 2600, -900, top))
        if k == 0: p = p.cut(box(x-20, x+20, -330, 330, 90, 400)); n = [box(4412, 4430, -348, 348, 94, SOLE-2)]+[box(4146, 4412, q*330, q*348, 94, SOLE-2) for q in (-1, 1)]+[box(4137, 4430, -348, 348, 72, 94)]; p = p.fuse(n)
        for c in cases: p = p.cut(c)
        for q in solids:
            if q.BoundBox.intersect(p.BoundBox): p = p.cut(q)
        w.append(p)
    r["walls under the floors"] = (Part.makeCompound(w), GREEN, "Interior"); r["tight hatches"] = (Part.makeCompound([box(a, b, c, d, SOLE+1, SOLE+9) for a, b, c, d in HATCH]), (.75, .30, .10), "Interior")
    z = lambda x, y: next(k for k in range(-900, 400, 10) if H.isInside(V(x, y, k), 1, False))+25; pt = [(1300, 0), (3700, 0), (5200, -300), (7820, 0), (8800, 0), (10500, 0)]
    r["bilge pumps, small"] = (Part.makeCompound([rod((x, y, z(x, y)), (x, y, z(x, y)+130), 100) for x, y in pt]), (.1, .35, .75), "Interior"); r["bilge pump, big"] = (rod((7950, -300, z(7950, -300)), (7950, -300, z(7950, -300)+260), 180), (.1, .35, .75), "Interior"); return r


VENTS = ([(4690, -800, 150), (4690, -800, 280), (4690, -2005, 280), (4690, -2005, 1476), (4690, -1735, 1476), (4690, -1735, 1690), (4690, -1850, 1690), (4690, -1850, 1640)],
         [(7600, 684, 40), (7600, 760, 40), (7600, 760, 420), (7600, 2005, 420), (7490, 2005, 420), (7490, 2005, 1400), (7490, 1735, 1400), (7490, 1735, 1650), (7490, 1850, 1650), (7490, 1850, 1600)])


def safety(r0):
    """Loop 30: sill, step coaming and board, hardtop angles, battery boxes, vents, foam."""
    r = {}; H = hull_solid(); OR = (.90, .45, .08)
    r["cockpit door sill"] = (box(8270, 8300, -330, 430, SOLE, SOLE+200), OR, "Interior")
    r["step coaming"] = (Part.makeCompound([box(4150, 4430, q*330, q*348, SOLE+2, SOLE+200) for q in (-1, 1)]+[box(4137, 4155, q*348, q*2400, SOLE-26, SOLE+200).common(H).cut(Part.makeCompound([s for n, (s, c, g) in r0.items() if g == "Interior" and s.Solids and s.BoundBox.intersect(box(4137, 4155, q*348, q*2400, SOLE-26, SOLE+200).BoundBox)])) for q in (-1, 1)]), WOOD, "Interior"); r["step board"] = (box(4412, 4430, -329, 329, SOLE+2, SOLE+200), OR, "Interior")
    an = []; pad = []
    for q in (-1, 1): an += [box(8300, 8312, q*850, q*1100, 2340, 2470), box(8300, 8400, q*850, q*1100, 2470, 2482)]; pad.append(box(8232, 8268, q*850, q*1100, 2340, 2415))
    r["hardtop angles"] = (Part.makeCompound([an[0].fuse(an[1]), an[2].fuse(an[3])]), STEEL, "Deck"); r["hardtop pads"] = (Part.makeCompound(pad), WOOD, "Interior")
    pipes = []
    for P in VENTS:
        p = None
        for a, b in zip(P[:-1], P[1:]): c = rod(a, b, 90).fuse(Part.makeSphere(45, V(*b))); p = c if p is None else p.fuse(c)
        pipes.append(p)
    for k, (n, P) in enumerate((("battery", pipes[0]), ("battery 2", pipes[1]))):
        b = r0[n][0].BoundBox; o = box(b.XMin-25, b.XMax+25, b.YMin-25, b.YMax+25, b.ZMin-25, b.ZMax+25).common(H).cut(box(b.XMin-2, b.XMax+2, b.YMin-2, b.YMax+2, b.ZMin-2, b.ZMax+2)); r["battery box %d" % (k+1)] = (o.cut(P), (.75, .72, .62), "Interior"); r["battery vent %d" % (k+1)] = (P, (.80, .20, .15), "Interior")
    for n in ("saloon floor", "sofa base"): r[n] = (r0[n][0].cut(Part.makeCompound(pipes)), r0[n][1], r0[n][2])
    f = []; other = [q for n, (q, c, g) in r0.items() if g in ("Interior", "Keel") and q.Solids]+pipes
    for q in (-1, 1):
        for a, b in ((4200, 6000), (6070, 8230)):
            s = H.common(box(a, b, q*1500, q*2600, -600, 300)); s = s.common(s.translated(V(0, -q*30, 0)))
            for k in other:
                if k.BoundBox.intersect(s.BoundBox): s = s.cut(k)
            f += [k for k in s.Solids if k.Volume > 2e6]
    r["foam under the floor"] = (Part.makeCompound(f), (.98, .86, .45), "Interior"); return r


STR_Y, FRAME_X = (150, 450, 750, 1050, 1350), (2400, 3250, 5020, 5390, 7730, 9410, 11100)       # bottom stringers 60 x 95 forward of 4.15 m, 45 x 95 aft of it, 45 x 70 aft of 10.2; bottom frames with level tops
TOPS = {2400: (120, 300, 48), 3250: (120, 148, 48), 5020: (300, 300, 24), 5390: (100, 300, 36), 7730: (300, 300, 24), 9410: (300, 300, 60), 11100: (300, 320, 36)}      # top in the middle, further out, plywood thickness


def skin_z(x, y):
    p = [(at(l, x, 1), at(l, x, 2)) for l in LINES]; y = abs(y)
    for a, b in zip(p, p[1:]):
        if a[0] <= y <= b[0]+1e-6: return a[1]+(b[1]-a[1])*(y-a[0])/max(1e-6, b[0]-a[0])
    return p[-1][1]


LAYERS = {2400: [[397, 12], [496, 24], [595, 36], [991, 48], [1091, 24], [1576, 12], [3000, 36]], 3250: [[537, 12], [1074, 36], [1702, 24], [3000, 48]], 5020: [[3000, 24]], 5390: [[901, 12], [1239, 24], [1685, 36], [3000, 24]], 7730: [[1124, 12], [1684, 24], [1794, 12], [3000, 24]], 9410: [[994, 36], [1325, 48], [1876, 60], [3000, 48]], 11100: [[527, 12], [1053, 36], [1695, 24], [3000, 36]]}      # bottom frames: plywood thickness out to each distance from the middle, mm


def bottom_frames(solids):
    """Stringers along the bottom, frames across it; cut where the keel cases, walls and gear stand."""
    r = {}; st = []; fr = []
    cases = [q for n, q in solids if n.startswith(("keel case", "keel doubler", "floor frames", "keel cradle", "mast step", "anchor locker wall", "bow storage wall", "saloon floor", "cockpit side", "bed base", "drive motor", "step over", "arch 1", "floor beside"))]
    for y in STR_Y:
        x0 = next(x for x in range(1000, 4000, 20) if at(LINES[1], x, 1) > y+60); xs = [x0+(11900-x0)*k/26. for k in range(27)]
        for q in (-1, 1):
            for a, b, w, h in ((x0, 4146, 60, 95), (4146, 10200, 45, 95), (10200, 11900, 45, 70)):
                if b <= x0: continue
                X_ = [max(a, x0)+(b-max(a, x0))*k/12. for k in range(13)]; u = w/2.; lo = [(x, skin_z(x, y+u)+19) for x in X_]; hi = [(x, max(skin_z(x, y+u)+19, skin_z(x, y-u)+18+h)) for x in X_]; k = face([(x, q*y-u, z) for x, z in lo+hi[::-1]]).extrude(V(0, w, 0))
                for c in cases:
                    if c.BoundBox.intersect(k.BoundBox): k = k.cut(c)
                for x in WALLS: k = k.cut(box(x-12, x+12, q*y-40, q*y+40, -700, 500))
                st += [z for z in k.Solids if z.Volume > 1e6]
    H = hull_solid(); inner = H.common(H.translated(V(0, 0, 19)))
    for x in FRAME_X:
        c1, c2 = [(at(l, x, 1), at(l, x, 2)) for l in LINES[1:3]]; z0 = at(LINES[0], x, 2)
        ti, to, tw = TOPS[x]; kk = min(1., max(0., (to-c1[1])/(c2[1]-c1[1]))); yin = max(c1[0]+(c2[0]-c1[0])*kk-280, 950)
        up = [(0, z0+19), (c1[0]-12, c1[1]+21), (c2[0]-30, c2[1]), (c2[0]-140, c2[1])]+([(yin, to)] if c2[1] > to+20 else [(c2[0]-280, to)])+[(900, to), (800, ti), (0, ti)]
        for q in (-1, 1):
            k = face([(x-tw/2., q*y, z) for y, z in up]).extrude(V(tw, 0, 0))
            y0_ = 0; zn = []
            for y1_, t_ in LAYERS[x]: zn.append(box(x-t_/2., x+t_/2., *sorted((q*y0_, q*y1_)), -900, 900)); y0_ = y1_
            k = k.common(Part.makeCompound(zn)) if len(zn) > 1 else k
            for c in st+cases+[slot(q, 25)]:
                if c.BoundBox.intersect(k.BoundBox): k = k.cut(c)
            fr += [z for z in k.Solids if z.Volume > 2e5]
    r["bottom stringers"] = (Part.makeCompound(st), WOOD, "Interior"); r["bottom frames"] = (Part.makeCompound(fr), WOOD, "Interior"); return r


def case_ties(r):
    """Loop 46: webs that carry the inner keel case walls on to the frames at 5.39 and 9.41 m, a 12 mm layer on those walls behind 8.29 m, a timber along their foot behind the pivot."""
    H = hull_solid(); inn = H.common(H.translated(V(0, 0, 19))); low = inn.copy(); up = H.translated(V(0, 0, 91)); names = [(n, r[n][0]) for n in r if n.startswith(("bottom frames", "floor frames", "keel cradle", "keel doubler", "walls under", "cockpit bearers", "bearers", "frames of the trench", "drains", "wall stiffeners", "bottom stringers", "keel case", "cockpit floor", "saloon floor", "battery", "foam", "bilge pump", "arch", "gutter", "side channel", "bilge pumps"))]; cut = [t for _, t in names]
    out = {}; W = {"webs from the keel cases": [], "layer on the keel cases": [], "timber along the keel cases": []}; i0 = -SLOT[2]-25; P = KEEL["px"]
    for q in (-1, 1):
        W["webs from the keel cases"] += [place(box(a-P, b-P, i0, i0+12, -400, 480), q).common(inn).common(box(5000, 10000, -2000, 2000, -900, 268)) for a, b in ((5408, 5879), (8999, 9380))]
        W["layer on the keel cases"].append(place(box(5408-P, 6004-P, i0-12, i0, -400, 480).fuse(box(6004-P, 6637-P, i0-12, i0, -400, 238)).cut(box(-125, 125, i0-20, i0+10, -125, 125)), q).common(inn).common(box(5000, 10000, -2000, 2000, -900, 268)))
        W["layer on the keel cases"].append(place(box(8300-P, 9380-P, i0-12, i0, -400, 440), q).common(inn).common(box(5000, 10000, -2000, 2000, -900, 268)))
        W["timber along the keel cases"].append(place(box(6800-P, 8270-P, i0-45, i0, -400, 440), q).common(inn).cut(up))
    for n, L in W.items():
        o = []
        for k in L:
            for c in cut if n != "layer on the keel cases" else [t for m_, t in names if not m_.startswith(("floor frames", "keel cradle"))]:
                for z in c.Solids:
                    if z.BoundBox.intersect(k.BoundBox): k = k.cut(z)
            o += [z for z in k.Solids if z.Volume > 5e4]
        out[n] = (Part.makeCompound(o), WOOD, "Interior")
    L = out["layer on the keel cases"][0].Solids
    for n in ("floor frames 1", "floor frames -1"):
        k = r[n][0]
        for z in L:
            if z.BoundBox.intersect(k.BoundBox): k = k.cut(z)
        out[n] = (k, *r[n][1:])
    return out


def arch_joints(ar):
    """Each arch cut at deck level inside the cabin wall; two aluminium plates 8 mm on its faces, up the leg and out under the side deck, with 12 bolts M10."""
    r = {}; JZ = 1470; pl = []; bo = []
    for i, x in enumerate(FRAMES):
        a = ar[i]; hi = a.common(box(x-60, x+60, -1630, 1630, JZ+1, 2700)); lo = a.cut(box(x-60, x+60, -1630, 1630, JZ, 2700)); r["arch %d, upper part" % (i+1)] = (hi, (.86, .66, .40), "Interior"); r["arch %d" % (i+1)] = (lo, (.72, .50, .28), "Interior")
        for q in (-1, 1):
            up = [(1500, 1380), (1500, 1470), (1420, 1880), (1525, 1880), (1612, 1488), (1980, 1480), (1980, 1380)]; f = face([(0, q*y, z) for y, z in up]); body = a.common(box(x-60, x+60, q*1300, q*2100, 1300, 1900)); sil = body.translated(V(0, 0, 0))
            for d in (-58, 50): p = f.extrude(V(8, 0, 0)).translated(V(x+d, 0, 0)); p = p.common(Part.makeCompound([sil.translated(V(-8 if d < 0 else 8, 0, 0))])); pl.append(p)
            ax = lambda t: (1552-.24*(t-1470)*1.0, t)
            for t in (1540, 1690, 1840):
                for e in (-30, 30): y_, z_ = ax(t); bo.append(rod((x-68, q*(y_+e), z_), (x+68, q*(y_+e), z_), 10))
            for y_ in (1650, 1790, 1930):
                for z_ in (1405, 1455): bo.append(rod((x-68, q*y_, z_), (x+68, q*y_, z_), 10))
    r["arch plates"] = (Part.makeCompound(pl), STEEL, "Interior"); r["arch bolts"] = (Part.makeCompound(bo), DARK, "Interior"); return r


def turning_braces():
    """Only while the hull is turned over: five beams across between the deck edges and crossed straps in four bays."""
    X = [2080+2070*k for k in range(5)]; b = [box(x-47, x+47, -half(x, zdeck(x)-60)+40, half(x, zdeck(x)-60)-40, zdeck(x)-110, zdeck(x)-15) for x in X]; s = []
    for a, c in zip(X, X[1:]):
        for q in (-1, 1): s.append(rod((a, q*(half(a, zdeck(a)-60)-80), zdeck(a)-8), (c, -q*(half(c, zdeck(c)-60)-80), zdeck(c)-8), 24))
    return Part.makeCompound(b), Part.makeCompound(s)


def feet_and_posts(r):
    """Aluminium plates 5 x 200 mm on both faces of each arch foot; windscreen posts down to blocks on the bottom stringers."""
    H = hull_solid(); inn = H.translated(V(0, 0, 20)); pl = []
    for x in FRAMES:
        for q in (-1, 1):
            zs = [90+68*k for k in range(12)]; o = [V(0, half(x, z)-24, z) for z in zs]; n = []
            for k, w in enumerate(o): t = o[min(k+1, 11)]-o[max(k-1, 0)]; n.append(w+V(0, -t.z, t.y).normalize()*200)
            pg = [(0, q*w.y, w.z) for w in o+n[::-1]]
            for d in (-56, 51): pl.append(face([(x+d, y_, z_) for _, y_, z_ in pg]).extrude(V(5, 0, 0)).common(inn))
    r["arch foot plates"] = (Part.makeCompound(pl), STEEL, "Interior"); c = []
    for q in (-1, 1): z = skin_z(2950, 900)+18+97; c += [box(2920, 2980, q*890-30, q*890+30, z+120, 164), box(2915, 2985, q*900-210, q*900+210, z, z+120), box(2890, 3010, q*890-35, q*890+35, zdeck(2950)-14-118, zdeck(2950)-14-111)]
    r["post blocks and caps"] = (Part.makeCompound(c).common(H), WOOD, "Interior"); return r


def load_paths(r):
    """Loop 38: parts that carry each load on to the hull."""
    q = {}; H = hull_solid(); inn = H.translated(V(0, 0, 19)).common(H); C = Part.makeCompound; put = lambda n, l, c, g="Interior": q.__setitem__(n, (C(l), c, g)); D = lambda x: zdeck(x)-14; under = H.translated(V(0, 0, -14)); xz = lambda ps, y, w: face([(x, y, z) for x, z in ps]).extrude(V(0, w, 0))
    def less(shape, *names):
        for n in r:
            if n.startswith(names) and r[n][0].Solids: k = [t for t in r[n][0].Solids if t.BoundBox.intersect(shape.BoundBox)]; shape = shape.cut(k) if k else shape
        return shape
    # mast: block through the floor, foot plate, thicker frame either side of the step beam
    bl = box(4830, 5070, -120, 120, 200, SOLE); q["mast block through the floor"] = (bl, WOOD, "Interior"); ft = box(4850, 5050, -100, 100, SOLE+2, SOLE+17); m = r["mast post"]; q["mast post"] = (m[0].cut(ft), *m[1:]); put("mast foot plate", [ft], STEEL)
    fr = r["bottom frames"]; fr5 = [t for t in fr[0].Solids if 5000 < t.BoundBox.XMin < 5015]; q["mast frame doubler"] = (C([less(t.common(box(5008, 5020, *sorted((e*502, e*2100)), -700, 500)).translated(V(24, 0, 0)), "bilge str", "arch") for t in fr5 for e in (-1, 1) if e*t.BoundBox.Center.y > 0]), WOOD, "Interior")
    q["bottom frames"] = (C([k for t in fr[0].Solids for k in (t.cut(bl).Solids if t.BoundBox.intersect(bl.BoundBox) else [t])]), *fr[1:])
    # forestay plates either side of the bow roller, on two webs from the bow to the anchor wall
    put("forestay plates", [box(120, 180, *sorted((e*59, e*65)), 950, 1775) for e in (-1, 1)]+[rod((150, -72, 1750), (150, 72, 1750), 20)], STEEL, "Deck")
    wb = [xz([(-60, 830), (998, 830), (998, 1250), (600, 1250), (560, D(560)), (-60, D(0))], e*77-12, 24) for e in (-1, 1)]+[box(-60, 33, *sorted((e*89.5, e*134)), 830, 1590) for e in (-1, 1)]; q["bow webs"] = (C([less(k.common(H.translated(V(19, 0, 0))).common(under), "anchor locker") for k in wb]), WOOD, "Interior")
    # anchor winch hung from two bearers, post heel bolted to the wall, pad under the deck
    n = [k for k in r if k.startswith("windlass")][0]; q[n] = (r[n][0].translated(V(0, 0, -71)), *r[n][1:]); put("anchor winch bearers", [box(a, a+70, -376, 376, D(a)-72, D(a)-2) for a in (650, 820)], WOOD)
    put("anchor post heel and pad", [less(k, "anchor post", "anchor locker", "wall stiff", "deck beams") for k in (box(1015.5, 1024.5, -45, 45, 440, 640), box(980, 999.5, -100, 100, 440, 640), box(1016, 1250, -150, 150, D(1100)-20, D(1100)-2))]+[rod((972, 0, z), (1024, 0, z), 12).cut(r["anchor locker wall"][0]) for z in (490, 590)], WOOD)
    # cockpit
    bk = [less(box(a, b, *sorted((e*1530.5, e*1600)), D(b)-122, D(b)-2), "hull side", "rudder", "deck beams") for a, b in ((10050, 10327), (10373, 11027)) for e in (-1, 1)]+[less(box(11690, 11810, *sorted((e*1531, e*1640)), D(11750)-20, D(11750)-2), "steering", "rudder", "hull side", "step over") for e in (-1, 1)]; put("blocks under posts and winches", bk, WOOD)
    put("pads behind cleats and winch", [box(8252, 8269, *sorted((e*1150, e*1420)), 1500, 2130) for e in (-1, 1)], WOOD)
    put("cross pieces under the cockpit floor", [box(a, a+45, *sorted((e*773, e*1227)), SOLE-83, SOLE-13) for a in (10830, 10975) for e in (-1, 1)], WOOD)
    # batteries, tank, washer, arches, toilet wall
    br, sp = [], []
    for xs, y0, y1, zb, zt in (((4375, 4690), -1005, -355, -215, 165), ((7160, 7560), 35, 685, -290, 120), ((4375, 4720), 350, 1000, -200, 120)):
        for x in xs: br.append(less(box(x, x+36, y0, y1, -620, zb-1).common(inn), "bottom stringers", "keel case", "keel doubler", "walls under", "bilge pumps")); sp.append(box(x-7, x+43, y0-4, y1+4, zb, zt+5).cut(box(x-8, x+44, y0-1, y1+1, zb-1, zt+2)))
    put("bearers under batteries and tank", br, WOOD); put("battery and tank straps", [less(k, "battery vent", "step", "walls under") for k in sp], (.95, .55, .10)); put("washer stand", [box(a, a+18, -1898, -1582, SOLE+2, 778) for a in (4362, 4890)], WOOD)
    def pack(x0, x1, z0, z1, w): return [box(x0, x1, *sorted((e*600, e*2400)), z0, z1).common(inn).common(H.translated(V(0, -e*24, 0))).cut(H.translated(V(0, -e*(24+w), 0))) for e in (-1, 1)]
    cl = ("floor frames", "bilge stringers", "arch bolts", "wall stiff", "sofa", "hull side", "window", "battery vent", "saloon", "galley", "worktop"); put("arch packers", [less(k, *cl) for k in pack(6687, 6733, 90, 324, 350)+pack(8247, 8275, 90, 324, 250)+pack(8247, 8269, 353, 800, 250)], WOOD)
    put("timber under the toilet wall", [less(box(4432, 5006, -658, -613, 229, 324), "battery", "walls under", "step")], WOOD)
    cut = [q[n][0] for n in ("mast block through the floor", "mast frame doubler", "bearers under batteries and tank", "battery and tank straps", "arch packers", "timber under the toilet wall")]
    for n in ("saloon floor", "foam under the floor"):
        a = r[n]; o = []
        for t in a[0].Solids: k = [z for c_ in cut for z in c_.Solids if z.BoundBox.intersect(t.BoundBox)]; o += t.cut(k).Solids if k else [t]
        q[n] = (C(o), *a[1:])
    d = r["deck"]; q["deck"] = (d[0].cut(q["forestay plates"][0]), *d[1:]); return q


def drains(r):
    """Loop 42: channels under gratings round the cockpit floor, trench before the steering step, ducts below the step to the transom, seat lids over the drives."""
    q = {}; C = Part.makeCompound; H = hull_solid(); inn = H.translated(V(0, 0, 19)).common(H); GR = (.25, .27, .28); S = SOLE
    ch, gr, bay, wet = [], [], [], []
    for e in (-1, 1):
        Y = lambda a, b: sorted((e*a, e*b)); ch += [box(8421, 11740.5, *Y(830, 950), S-74, S-65), box(8421, 11740.5, *Y(830, 839), S-65, S), box(8421, 11740.5, *Y(941, 950), S-65, S)]; gr.append(box(8421, 11740.5, *Y(839.5, 940.5), S-26, S-1)); wet.append(box(8421, 11740.5, *Y(830, 950), S-74, S+1)); bay.append(box(8320, 11721, *Y(951, 996), S-83, S-13))
    ch += [box(8301, 8420, -950, 950, S-36, S-30)]; gr.append(box(8302, 8420, -949, 949, S-29, S-1)); wet.append(box(8301, 8420, -950, 950, S-36, S+1))
    x0, x1 = 11740, 11930; trn = box(x0, x1, -950, 950, S-95, S+1); ch += [k.common(inn) for k in (box(x0, x1, -760, 760, S-95, S-83), box(x0, x1, 760, 950, S-83, S-74), box(x0, x1, -950, -760, S-83, S-74), box(x0, x1, 941, 950, S-74, S), box(x0, x1, -950, -941, S-74, S))]; gr.append(box(x0+1, x1-1, -940, 940, S-26, S-1).common(inn)); wet.append(trn)
    du = [(-226, 226), (274, 726), (-726, -274)]; ex = C([box(11900, 11990, a, b, S-83, S-13) for a, b in du])
    fr = [box(11722, 11739, -1400, 1400, -300, S-13).common(inn)]; fr[0] = fr[0].cut(C(wet[:2])); W3 = C(wet)
    f = r["cockpit floor"]; fl = box(8301, 11949, -1499, 1499, S-12.5, S-.5).common(inn).cut(C(wet))
    kn = [z for n in r if n.startswith(("cockpit side", "aft bulkhead", "drive motor", "rudder ring", "rudder bearings", "bottom frames", "walls under", "hull side posts", "wall stiffeners", "bilge stringers", "bottom stringers")) for z in r[n][0].Solids if z.BoundBox.intersect(fl.BoundBox)]; fl = fl.cut(kn) if kn else fl
    q["cockpit floor"] = (fl, *f[1:]); t = r["transom"]; q["transom"] = (t[0].cut(ex), *t[1:]); names = ("bottom stringers", "lengthwise webs", "bottom frames", "walls under the floors", "wall stiffeners")
    for n in names: a = r[n]; q[n] = (C([k for z in a[0].Solids for k in (z.cut(C([W3]+(fr if n in names[:2] else []))).Solids if z.BoundBox.XMax > 8300 else [z])]), *a[1:])
    a = r["cockpit bearers"]; q["cockpit bearers"] = (C([k for z in a[0].Solids for k in z.cut(C(wet+fr)).Solids]+[k for z in bay for k in cutall(z, ("walls under", "bottom frames", "drive motor", "keel case")).Solids] if False else [k for z in a[0].Solids for k in z.cut(C(wet+fr)).Solids]), *a[1:])
    def less(s, *nn):
        for n in nn:
            for z in r[n][0].Solids: s = s.cut(z) if z.BoundBox.intersect(s.BoundBox) else s
        return s
    q["bearers beside the channels"] = (C([less(z, "walls under the floors", "bottom frames") for z in bay]), WOOD, "Interior"); q["frames of the trench"] = (C([less(z, "cockpit side 1", "cockpit side -1", "rudder ring frame 1", "rudder ring frame -1", "bilge stringers") for z in fr]), WOOD, "Interior")
    b_ = r["cross pieces under the cockpit floor"]; q["cross pieces under the cockpit floor"] = (C([z.translated(V(0, 0, -72)) if z.BoundBox.XMax < 11500 else z.common(box(11000, 12000, -727, -480, 0, 500)) for z in b_[0].Solids]+[box(a, a+45, *sorted((e*996.5, e*1140)), S-84, S-13) for a in (10830, 10975) for e in (-1, 1)]), *b_[1:])
    q["drain channels and ducts"] = (C(ch), (.95, .55, .10), "Deck"); q["cockpit gratings"] = (C(gr), GR, "Deck"); q["seat lids over the drives"] = (C([box(9440, 10120, *sorted((e*980, e*1460)), 801, 819) for e in (-1, 1)]), (.95, .55, .10), "Deck"); return q


def platform(r, down=False):
    """Loop 45: down = False (shut), True (folded down on its two bottom pins) or "hang" (swung out on its two top pins, bottom edge free). Loop 41: panel outside the transom opening, hinged at 0.50 m; shut, or folded down as a swim platform with its ropes and ladder. Ground strip under the mast."""
    q = {}; C = Part.makeCompound; X = 11951; S = SOLE; A, B = S+2, 1250; t = 55; bx = box(11895.5, 11990, -834, 834, S+.5, 1700); tr = r["transom"]; q["transom"] = (tr[0].cut(bx), *tr[1:]); w = r["wall stiffeners"]; q["wall stiffeners"] = (C([k for z in w[0].Solids for k in (z.cut(box(11780, 11990, -905, 905, 200, 1700)).Solids if z.BoundBox.XMax > 11800 else [z])]), *w[1:])
    q["edge of the transom opening"] = (C([box(11860, 11949, *sorted((e*835, e*905)), S+2, 1395).cut(box(11800, 11896, -2000, 2000, 1355, 1380)) for e in (-1, 1)]), WOOD, "Interior")
    q["corner plates"] = (C([face([(11949, e*836, 1356), (11949, e*1498, 1356), (11349, e*1498, 1356), (11860, e*836, 1356)]).extrude(V(0, 0, 18)).cut(box(11859, 11950, *sorted((e*835, e*905)), 1300, 1400)) for e in (-1, 1)]), DECKC, "Deck")
    sl = [(-795, -420), (-395, -20), (20, 395), (420, 795)]
    AX = (11962, 284); TP = (11924, 1220); eye = lambda x, z: [rod((x, e*690-22, z), (x, e*690+22, z), 34).cut(rod((x, e*690-30, z), (x, e*690+30, z), 16)) for e in (-1, 1)]
    if down is True:
        x0 = 12030; pn = box(x0, x0+B-A, -830, 830, S-t, S).cut(C([box(x0+15, x0+133, a, b, S-t-5, S+5) for a, b in sl])); br = [box(x0+15, x0+133, a+(b-a)*k/9.-6, a+(b-a)*k/9.+6, S-25, S) for a, b in sl for k in range(1, 9)]; rp = [rod((11940, e*850, 1390), (x0+B-A-34, e*800, S+6), 8) for e in (-1, 1)]; ld = [rod((x0+B-A+16, y, S-5), (x0+B-A+16, y, -560), 28) for y in (-760, -400)]+[box(x0+B-A+2, x0+B-A+30, -760, -400, z, z+24) for z in (200, -60, -320, -560)]; hg = eye(*AX)+[box(11972, x0+60, e*690-20, e*690+20, S-t-13, S-t-1) for e in (-1, 1)]+[box(X+1, x0-1, -830, 830, S-6, S)]
    else: pn = box(11896, X, -830, 830, A, B).cut(C([box(11890, 11960, a, b, A+15, A+133) for a, b in sl])); br = [box(11896, 11921, a+(b-a)*k/9.-6, a+(b-a)*k/9.+6, A+15, A+133) for a, b in sl for k in range(1, 9)]; rp = []; ld = [rod((11878, y, 560), (11878, y, 1240), 28) for y in (-760, -400)]+[box(11864, 11892, -760, -400, z, z+24) for z in (600, 800, 1000, 1200)]; hg = eye(*AX)+[box(X+1, X+13, e*690-20, e*690+20, 292, A+60) for e in (-1, 1)]+[rod((TP[0], e*800, TP[1]), (TP[0], e*880, TP[1]), 16) for e in (-1, 1)]
    hk = [box(X, 11962, e*690+k-4, e*690+k+4, 262, 306).fuse(box(11962, 11984, e*690+k-4, e*690+k+4, 262, 275)) for e in (-1, 1) for k in (-27, 27)]
    if down == "hang":
        for L_ in (br, ld, hg): [k.rotate(V(TP[0], 0, TP[1]), V(0, 1, 0), -50) for k in L_]
        pn.rotate(V(TP[0], 0, TP[1]), V(0, 1, 0), -50)
    q["hooks for the bottom pins"] = (C(hk), STEEL, "Deck"); q["swim platform"] = (C([pn]+br), (.86, .84, .78), "Deck"); q["platform hinges and ropes"] = (C(hg+rp), STEEL, "Deck"); q["swim ladder"] = (C(ld), STEEL, "Deck"); ny = [-800+100*k for k in range(17)]; nz = [S+10+100*k for k in range(11)]; q["net before the platform"] = (C([rod((11850, y, S+10), (11850, y, S+1010), 5) for y in ny]+[rod((11850, -832, z), (11850, 832, z), 5 if 0 < k < 10 else 10) for k, z in enumerate(nz)]), (.12, .30, .55), "Deck")
    z = lambda x: skin_z(x, 0); q["lightning ground strip"] = (C([box(x, x+155, -30, 30, z(x+77)-7, z(x+77)-2) for x in range(4175, 5725, 155)]), (.72, .45, .20), "Keel"); return q


def flood_parts(r):
    """Loop 40: opening and slots in the transom, slots through the steering step, walls and boards against sloshing water."""
    q = {}; H = hull_solid(); inn = H.translated(V(0, 0, 19)).common(H); C = Part.makeCompound
    wl = []
    for e in (-1, 1):
        k = box(4137, 4149, *sorted((e*348, e*2400)), SOLE+201, 950).common(inn).common(H.translated(V(0, -e*14, 0)))
        for n, (z, c, g) in r.items():
            if g in ("Interior", "Cabin") and z.Solids and z.BoundBox.intersect(k.BoundBox): k = k.cut(z)
        wl.append(k)
    q["walls beside the step"] = (C(wl), WOOD, "Interior")
    q["boards against flooding"] = (C([box(4412, 4430, -329, 329, SOLE+201, 950), box(8276, 8294, -329, 429, SOLE+201, 950)]+[box(4150, 4430, *sorted((e*330, e*348)), SOLE+201, 950) for e in (-1, 1)]), (.95, .55, .10), "Interior"); return q


def ground_tackle(r):
    """Anchor on a bow roller, chain to the post, bridle cleats at the bow corners, second anchor flat on the locker floor."""
    z = zdeck(100); q = {}; st = lambda ps, y, w: face([(x, y, h) for x, h in ps]).extrude(V(0, w, 0))
    q["bow roller"] = (Part.makeCompound([box(-330, 420, s_*50-4, s_*50+4, z+3, z+95) for s_ in (-1, 1)]+[rod((-280, -46, z+35), (-280, 46, z+35), 80), box(0, 420, -54, 54, z+2, z+10)]), STEEL, "Deck")
    fl = [face([(-430, 0, z-10), (-150, s_*265, z-120), (-90, 0, z-330)]).extrude(V(9, 0, 3)) for s_ in (-1, 1)]; q["anchor, 33 kg"] = (Part.makeCompound([st([(-400, z+20), (-400, z+90), (330, z+100), (330, z+78)], -11, 22)]+fl), DARK, "Deck")
    q["chain on deck"] = (rod((340, 0, z+88), (1030, 0, z+70), 28), STEEL, "Deck"); zp = zdeck(1070); q["anchor post"] = (box(1025, 1115, -45, 45, zp-1150, zp+190).fuse(rod((1070, -150, zp+130), (1070, 150, zp+130), 30)), WOOD, "Deck")
    c, p = [], []
    for s_ in (-1, 1): y = s_*(half(700, zdeck(700)-40)-260); zc = zdeck(700); c += [box(570, 830, y-18, y+18, zc+48, zc+72), box(640, 665, y-15, y+15, zc+2, zc+48), box(735, 760, y-15, y+15, zc+2, zc+48)]; p.append(box(550, 850, y-150, y+150, zc-32, zc-14))
    q["bridle cleats"] = (Part.makeCompound(c), STEEL, "Deck"); db = r["deck beams"]; hull = hull_solid(); q["cleat pads"] = (Part.makeCompound(p).common(hull), WOOD, "Interior"); cut = q["cleat pads"][0].fuse(q["anchor post"][0]); r["deck beams"] = (Part.makeCompound([k for b in db[0].Solids for k in b.cut(cut).Solids]), *db[1:]); d = r["deck"]; r["deck"] = (d[0].cut(q["anchor post"][0]), *d[1:])
    zl = skin_z(500, 0)+130; q["second anchor, FX-37"] = (Part.makeCompound([box(300, 900, -12, 12, zl, zl+24)]+[box(620, 950, min(k*30, k*250), max(k*30, k*250), zl+4, zl+20) for k in (-1, 1)]).common(hull), STEEL, "Interior"); return q


def stiffening(r0):
    """Loop 33: timber behind the plywood that had none."""
    H = hull_solid(); r = {}; W = (.80, .58, .34); sk = lambda k: H.common(H.translated(V(0, 0, k)))
    def cutall(q, names):
        C_ = []
        for n, (k, c, g) in r0.items():
            if n.startswith(names) and k.Solids: C_ += k.Solids
        out = []
        for s in q.Solids:
            t = [k for k in C_ if k.BoundBox.intersect(s.BoundBox)]
            if t: s = s.cut(t) if len(t) > 1 else s.cut(t[0])
            out += [k for k in s.Solids if k.Volume > 2e4]
        return Part.makeCompound(out)
    # bilge stringer along the middle of each bilge strip
    bs = []; xs = [1560+(11140-1560)*k/14. for k in range(15)]
    for q in (-1, 1):
        for a, b in zip(xs, xs[1:]):
            P = []
            for x in (a, b):
                c1, c2 = [(at(l, x, 1), at(l, x, 2)) for l in LINES[1:3]]; L_ = math.hypot(c2[0]-c1[0], c2[1]-c1[1]); t = ((c2[0]-c1[0])/L_, (c2[1]-c1[1])/L_); n = (-t[1], t[0]); m = ((c1[0]+c2[0])/2, (c1[1]+c2[1])/2)
                P.append([(x, q*(m[0]+t[0]*u+n[0]*w), m[1]+t[1]*u+n[1]*w) for u, w in ((-22, 20), (22, 20), (22, 113), (-22, 113))])
            k = Part.makeLoft([Part.makePolygon([V(*p) for p in p_+p_[:1]]) for p_ in P], True, True); bs.append(k)
    bs = Part.makeCompound(bs); r["bilge stringers"] = (cutall(bs, ("walls under", "floor frames", "bottom frames", "arch", "window beams", "bow storage wall", "aft bulkhead", "rudder ring", "battery vent", "chainplate")), W, "Interior")
    pass
    if 'foam under the floor' in r0: fo = r0['foam under the floor']; r['foam under the floor'] = (Part.makeCompound([k for z_ in fo[0].Solids for k in z_.cut([s for s in r['bilge stringers'][0].Solids if s.BoundBox.intersect(z_.BoundBox)] or [box(-9, -8, 0, 1, 0, 1)]).Solids]), *fo[1:])
    # posts and rails of the hull sides without windows
    po = []
    for x in (2050, 8950, 9650, 10350, 11050):
        for q in (-1, 1): k = H.common(box(x-22, x+22, q*900, q*2600, zchine(x)+15, zdeck(x)-24)); po.append(k.cut(H.translated(V(0, -q*83, 0))).common(H.translated(V(0, -q*13, 0))))
    for a, b in ((1540, 2560), (8330, 11480)):
        for q in (-1, 1): h = lambda x: (zchine(x)+zdeck(x))/2.; k = face([(a, q*600, h(a)-22), (b, q*600, h(b)-22), (b, q*600, h(b)+22), (a, q*600, h(a)+22)]).extrude(V(0, q*2200, 0)).common(H); po.append(k.cut(H.translated(V(0, -q*58, 0))).common(H.translated(V(0, -q*13, 0))))
    r["hull side posts and rails"] = (cutall(Part.makeCompound(po), ("arch", "window", "bow storage wall", "aft bulkhead", "rudder", "cockpit side", "walls", "bottom frames", "steering", "step over")), W, "Interior")
    pass
    # deck beams
    under = lambda x: zdeck(x)-14; db = []; bar = lambda a, b, y0, y1, h: face([(a, y0, under(a)), (b, y0, under(b)), (b, y0, under(b)-h), (a, y0, under(a)-h)]).extrude(V(0, y1-y0, 0))
    for k in range(-6, 7):
        y = 300*k
        if half(1560, zdeck(1560)-40) > abs(y)+30: db.append(bar(1522, 2914, y-22, y+22, 70))
    for k in range(-3, 4): db.append(bar(620, 1488, 400*k-22, 400*k+22, 45))
    for x in (3290, 3990, 4690, 6090, 7490, 8950, 9650, 10350, 11050):
        for q in (-1, 1): y0 = 1535 if x > 8300 else base_half(x)-20; db.append(bar(x-22, x+22, min(q*y0, q*(half(x, zdeck(x)-60)-20)), max(q*y0, q*(half(x, zdeck(x)-60)-20)), 70))
    hs = Part.makeCompound([box(a-22, b+22, c-22, e+22, 1300, 1700) for a, b, c, e in HATCHES]); r["deck beams"] = (cutall(Part.makeCompound(db).cut(hs), ("arch", "window", "hull side posts", "bow storage wall", "anchor locker wall", "windlass", "cabin", "battery vent", "chainplate", "rudder")), W, "Interior")
    y = half(2950, zdeck(2950)-60)-20; b = box(2915, 2985, -y, y, under(2950)-110, under(2950)-2); r["windscreen beam and posts"] = (cutall(b.fuse(box(2920, 2980, -920, -860, 165, under(2950)-111)).fuse(box(2920, 2980, 860, 920, 165, under(2950)-111)), ("window post", "cabin", "cupboard", "side locker")), W, "Interior")
    pass
    # cockpit bearers, stiffeners, webs
    cb = [box(8320, 11880 if abs(y) < 1200 else 11060, y-22, y+22, SOLE-83, SOLE-13) for y in (-1250, -750, -250, 250, 750, 1250)]; r["cockpit bearers"] = (cutall(Part.makeCompound(cb), ("walls", "bottom frames", "drive motor", "keel case", "rudder", "step over", "steering")), W, "Interior")
    st = [box(1520, 1615, y-22, y+22, -200, zdeck(1500)-90) for y in (-1500, -1060, -620, -180, 180, 620, 1060, 1500)]+[box(8224, 8269, y-22, y+22, SOLE+2, zdeck(8250)-90) for y in (-2050, -1550, -1050, -550, 650, 1150, 1650, 2100)]
    tr = [box(11830, 11900, y-22, y+22, -50, zdeck(11900)-90) for y in (-1650, -1100, -550, 0, 550, 1100, 1650)]; r["wall stiffeners"] = (cutall(Part.makeCompound(st+tr).common(sk(20)).cut(box(1400, 1700, -1470, -870, 610, 1430)).cut(box(1400, 1700, 870, 1370, 410, 1430)), ("mattress", "bed base", "headboard", "side locker", "bow storage door", "steering", "rudder", "step over", "bottom stringers", "saloon floor", "galley", "worktop", "sofa", "window", "pillow", "cupboard", "deck beams", "hull side posts", "cockpit", "arch")), W, "Interior")
    pass
    wb = []
    for a, b, y, top in ((1522, 3560, 800, 126), (3562, 4134, 800, -116), (10212, 11900, 750, SOLE-86)):
        X = [a+(b-a)*k/8. for k in range(9)]
        for q in (-1, 1): wb.append(face([(x, q*y-9, skin_z(x, y+9)+19) for x in X]+[(b, q*y-9, top), (a, q*y-9, top)]).extrude(V(0, 18, 0)))
    P = POD; H18 = [face([(P["x"]-300, q*1125-425, -400), (P["x"]+300, q*1125-425, -400), (P["x"]+300, q*1125+425, -400), (P["x"]-300, q*1125+425, -400)]).extrude(V(0, 0, 800)) for q in (-1, 1)]; sk18, sk54 = H.translated(V(0, 0, 19)), H.translated(V(0, 0, 55)); r["pads under the pods"] = (cutall(Part.makeCompound([k.common(H).common(sk18).cut(sk54) for k in H18]), ("bottom frames", "bottom stringers", "drive motor", "saildrive", "walls", "cockpit bearers", "lengthwise")), W, "Interior")
    r["lengthwise webs"] = (cutall(Part.makeCompound(wb), ("bottom frames", "bottom stringers", "walls", "bed base", "side locker", "steering", "step over", "bow storage wall")), W, "Interior"); return r


def corner_plane(s=1):
    """A point on the corner pane's plane at the deck, its level direction, its uphill direction and its outward normal."""
    yc, xb, k = CORNER; a, b = V(2950, yc, 1561), V(xb, CAB["base"], 1561); t = b.sub(a); t.normalize(); n = V(t.y, -t.x, 0); r = math.hypot(1, k); u = V(n.x/r, n.y/r, k/r); w = V(-n.x*k/r, -n.y*k/r, 1/r)
    return [V(q.x, s*q.y, q.z) for q in (a.add(b).multiply(.5), t, u, w)]


def corner_edge(z, aft):
    """Where the corner pane meets the middle pane (aft = False) or the side of the roof (aft = True), at height z."""
    yc, xb, k = CORNER; t = V(xb-2950, CAB["base"]-yc, 0); t.normalize(); nx, ny = t.y, t.x; d = (z-1561)/k
    if aft: y = CAB["base"]-CAB["lean"]*(z-1561); return 2950+(d-(yc-y)*ny)/nx, y
    x = 2950+(z-1562)*800/808.0; return x, yc-(d-(x-2950)*nx)/ny


def cabin_body(o=0):
    b = cabin_block(o)
    if CORNER is None: return b
    for s in (-1, 1):
        p, t, u, w = corner_plane(s); p = p.sub(V(w).multiply(o)); q = [p.add(V(t).multiply(i*6000)).add(V(u).multiply(j*6000)) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]; b = b.cut(face([tuple(k) for k in q]).extrude(V(w).multiply(5000)))
    return b


def cabin_block(o=0):
    """Roof and cabin sides as one block; o = distance inside the outer skin."""
    c = CAB; xs = sorted(set([2950+o*2.3, 3150, 3400, 3750, 4350, c["x1"]-(o and 1)])); q = []
    for x in xs:
        z = roof_z(x)-o*(1.4 if x < 3740 else 1.02); d = zdeck(x)-60; b = base_half(x)-o; z = max(z, zdeck(x)+1); q.append((x, b, d, b-c["lean"]*(z-zdeck(x)), z))
    return solid(q)


def trunk(o=0): return box(5000, 5010, -5, 5, 2000, 2010)


def side_strip(x0, x1, up=75, down=95):
    """Outline of a side window in the roof between two points: deck below, roof line above."""
    xs = [x0]+[x for x in (3749, 3751) if x0 < x < x1]+[x1]; top = lambda x: roof_z(x)-(150 if x < 3750 else down); return [(x, zdeck(x)+up) for x in (x0, x1)]+[(x, max(top(x), zdeck(x)+up+8)) for x in xs[::-1]]


def windows():
    w = []; z0, z1 = 1650, 2310; first = 3330 if CORNER is None else max(corner_edge(z0, True)[0], corner_edge(z1, True)[0])+130
    for a, b in ((first, 5330), (5450, 6730), (6850, 8130)) if first < 4700 else ((first, 6500), (6570, 8180)):
        for s in (-1, 1):
            q = side_strip(a, b)
            if CORNER and a == first: q[0] = (corner_edge(q[0][1], True)[0]+80, q[0][1]); q[-1] = (corner_edge(q[-1][1], True)[0]+80, q[-1][1])      # front edge follows the corner post
            w.append(face([(x, s*900, z) for x, z in q]).extrude(V(0, s*900, 0)))
    sx = lambda z: 2950+(z-1562)*800/808.0; e = lambda z: 1440 if CORNER is None else corner_edge(z, False)[1]-60
    for s in (-1, 1): w.append(face([(sx(z0)-80, s*30, z0), (sx(z0)-80, s*e(z0), z0), (sx(z1)-80, s*e(z1), z1), (sx(z1)-80, s*30, z1)]).extrude(V(160, 0, 0)))
    if CORNER:
        for s in (-1, 1):
            n = corner_plane(s)[3]; q = []
            for z, aft in ((z0, 0), (z0, 1), (z1, 1), (z1, 0)): (xa, ya), (xb, yb) = corner_edge(z, aft), corner_edge(z, not aft); l = math.hypot(xb-xa, yb-ya); q.append(V(xa+(xb-xa)*60/l, s*(ya+(yb-ya)*60/l), z).sub(V(n).multiply(70)))
            w.append(face([tuple(p) for p in q]).extrude(V(n).multiply(140)))
    for s in (-1, 1): w.append(box(CAB["x1"]-60, CAB["x1"]+30, s*480, s*1130, 1640, 2310))
    w += [box(a, b, -ROOF_PANE_HALF, ROOF_PANE_HALF, 2290, 2490) for a, b in ROOF_PANES]
    return w


def hull_window(a, b, s):
    """Block that cuts one window through the hull side, parallel to the deck edge."""
    t, h = WIN; return face([(a, s*1200, zdeck(a)-t), (b, s*1200, zdeck(b)-t), (b, s*1200, zdeck(b)-t-h), (a, s*1200, zdeck(a)-t-h)]).extrude(V(0, s*1400, 0))


HATCHES = [(420, 960, -280, 280), (1650, 2350, -350, 350), (2250, 2800, -1050, -500), (2250, 2800, 500, 1050)]      # flush hatches in the foredeck


def place(q, s):
    """Put a shape drawn round the pivot into the boat: lean it outward, then move it to its side."""
    q = q.copy(); q.rotate(V(0, 0, 0), V(1, 0, 0), KEEL["cant"]); q.translate(V(KEEL["px"], KEEL["y"], KEEL["pz"])); return q if s > 0 else mirror(q)


def keel(angle=0, s=1):
    """One swing keel with a lead-filled tip, turned aft about its pivot."""
    k = KEEL; el = lambda c, t, z, x: Part.Wire(Part.Ellipse(V(x, 0, z), c/2.0, t/2.0).toShape())
    f = Part.makeLoft([el(k["chord"][0], k["t"][0], 220, 0), el(k["chord"][1], k["t"][1], k["tip"], 0)], True, True)
    u = Part.makeLoft([el(k["chord"][1], k["t"][1]+4, k["tip"]+1, 0), el(k["shoe"][0], k["shoe"][1], k["tip"]-170, 40), el(k["shoe"][0], k["shoe"][1], k["end"], 40)], True, True)
    f = f.common(box(-900, 900, -200, 200, -4000, -210)); g = GEAR; h = Part.makeCylinder(g["head"], k["t"][0], V(0, -k["t"][0]/2.0, 0), V(0, 1, 0)).common(box(-175, 400, -200, 200, -210, 400)).fuse(box(-175, 175, -k["t"][0]/2.0, k["t"][0]/2.0, -230, 0)).cut(Part.makeCompound([rod((x_, -200, z_), (x_, 200, z_), 90) for x_, z_ in ((-125, 115), (0, 170), (125, 115))])); f = Part.makeCompound([f, u, h]); f.rotate(V(0, 0, 0), V(0, 1, 0), -angle); return place(f, s)


def slot(s=1, wall=0):
    """Space inside a keel slot (wall = 0) or its outer case."""
    a = SLOT; return place(box(a[0]-wall, a[1]+wall, -a[2]-wall, a[2]+wall, -260, a[3]+wall), s)


def gear(angle=0, s=1):
    """Shaft, crank and ram of one keel, turned with it."""
    g = GEAR; y = g["crank_y"]; t = math.radians(-40+angle); tip = (-g["arm"]*math.sin(t), y, g["arm"]*math.cos(t)); sh = rod((0, y-25, 0), (0, 200, 0), g["shaft"]); arm = rod((0, y-20, 0), (0, y+20, 0), 170).fuse(rod((tip[0], y-20, tip[2]), (tip[0], y+20, tip[2]), 80))
    n = (math.cos(t), math.sin(t)); q = [(-n[0]*w+c[0], y-20, -n[1]*w+c[1]) for w, c in ((45, (0, 0)), (32, (tip[0], tip[2])), (-32, (tip[0], tip[2])), (-45, (0, 0)))]; arm = arm.fuse(face(q).extrude(V(0, 40, 0))); A = (g["ram"], y, 300); d = V(*tip).sub(V(*A)); d.normalize(); e = V(*A).add(d*640); ram = rod(A, tuple(e), g["rod"]); r = rod(tuple(e), tip, 50)
    return place(sh, s), place(arm, s), place(ram.fuse(r), s)


def doubler(s=1):
    """Plywood glued on the inside of the bottom round one keel slot: 18 mm, and 36 mm close to the pivot."""
    hs = hull_solid(); r = []
    for t, a, c, d in ((18, -500, 500, 350), (36, -300, 300, 250)):
        up = hs.copy(); up.translate(V(0, 0, t+18)); lo = hs.copy(); lo.translate(V(0, 0, 18)); y = s*KEEL["y"]; r.append(box(KEEL["px"]+a, KEEL["px"]+c, y-d, y+d, -700, -250).common(lo).cut(up))
    return r[0].fuse(r[1]).cut(slot(s, 25))


def floor_frames(s=1):
    """Two deep floor frames per keel, cut round the slot, with steel rails and straps carrying the push of the keel head from one side of the slot to the other."""
    g = GEAR; o = slot(s, 25); w = []; hs = hull_solid(); hole = place(box(-60, 1200, g["crank_y"]-g["hole"]/2.0, g["crank_y"]+g["hole"]/2.0, 195, 440), s)
    for x in g["frames"]:
        X = KEEL["px"]+x; lo, hi = (0, 2400) if s > 0 else (-2400, 0); yk = s*KEEL["y"]; zt = SOLE-27; near = lambda a, z0: box(X-a, X+a, yk-500, yk+500, z0, zt)      # web 18 mm, 36 near the case; timber edge 60 x 60, 60 x 90 near the case
        k = box(X-9, X+9, lo, hi, -700, zt).fuse([near(18, -700), box(X-30, X+30, lo, hi, zt-60, zt), near(30, zt-90)]); w.append(k.common(hs).cut(o).cut(hole).cut(doubler(s)))
    a, b = g["frames"]; b_, h = g["rail"]; r = []
    for q in (-1, 1): r.append(box(a, b, q*(SLOT[2]+26), q*(SLOT[2]+26+b_), 300-h/2.0, 300+h/2.0))
    r += [box(x-60, x+60, -SLOT[2]-26-b_, SLOT[2]+26+b_, SLOT[3]+26, SLOT[3]+30) for x in (a, b)]; r = Part.makeCompound([place(k, s) for k in r]); return Part.makeCompound(w).cut(r), r


def interior():
    r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c)); g = 40
    def layer(x0, x1, z0, z1, gap=g, n=9, lim=9e9):
        xs = [x0+(x1-x0)*i/(n-1.0) for i in range(n)]; w = [min(half(x, z0), half(x, z1), lim)-gap for x in xs]; return face([(x, y, z0) for x, y in zip(xs, w)]+[(x, -y, z0) for x, y in list(zip(xs, w))[::-1]]).extrude(V(0, 0, z1-z0))
    hs = hull_solid(); add("mattress", box(1560, 3560, -850, 850, 210, 350), CLOTH); add("bed base", box(1700, 3560, -800, 800, 130, 208), WOOD); add("headboard", box(1525, 1555, -850, 850, 210, 1200), WOOD); doors = {1: box(1480, 1530, 880, 1360, 420, 1420), -1: box(1480, 1530, -1460, -880, 620, 1420)}; wall = box(1490, 1520, -2300, 2300, -400, 1530).common(hs); add("bow storage wall", wall.cut(doors[1]).cut(doors[-1]), WOOD); add("anchor locker wall", box(990, 1015, -2300, 2300, -400, 1530).common(hs), WOOD)
    for s in (-1, 1): add("bow storage door %d" % s, doors[s].common(box(1495, 1515, -2300, 2300, 0, 1500)), (.93, .90, .84))
    for s in (-1, 1):
        add("pillow %d" % s, box(1630, 2000, s*80, s*700, 352, 450), (.96, .96, .94)); add("side locker %d" % s, box(1530, 2880, s*870, s*2300, -400, 300 if s > 0 else 600).common(hs), WOOD); add("cupboard %d" % s, box(2950, 3500, s*1500, s*2300, 130, 1050).common(hs), WOOD)
        xs = [2905+655*i/6.0 for i in range(7)]; add("floor beside bed %d" % s, face([(x, s*(880 if x < 3561 else 1200), 148) for x in xs+[3562, 4135]]+[(x, s*(half(x, 148)-g), 148) for x in [4135, 3562]+xs[::-1]]).extrude(V(0, 0, 12)), WOOD)
    if THREE: fl, tr = FWD_SOLE, [(4155, FWD_SOLE+200), (4410, FWD_SOLE+400)]
    else: fl, tr = SIDE_SOLE, [(4155, SIDE_SOLE+225)]
    add("cabin floor", box(3565, 4135, -1200, 1200, fl-12, fl), WOOD); [add("step %d" % (k+1), box(x, x+250, -330, 330, z-30, z), WOOD) for k, (x, z) in enumerate(tr)]; add("saloon floor", layer(4155, 8290, SOLE-25, SOLE).cut(box(4100, tr[-1][0]+255, -335, 335, SOLE-60, SOLE+10)), WOOD)
    add("mast post", rod((MAST_X, 0, SOLE+2), (MAST_X, 0, ROOF_IN-2), 110).fuse(box(MAST_X-150, MAST_X+150, -150, 150, ROOF_IN-14, ROOF_IN-2)).fuse(box(MAST_X-150, MAST_X+150, -4, 4, ROOF_IN-74, ROOF_IN-14)).fuse(box(MAST_X-4, MAST_X+4, -150, 150, ROOF_IN-74, ROOF_IN-14)), DARK); add("mast step beam", box(4878, 5022, -500, 500, -420, 200), WOOD)
    add("helm seat", box(4980, 5480, 720, 1300, 1250, 1350), CLOTH); add("helm seat back", box(5485, 5550, 720, 1300, 1350, 1900), CLOTH); add("helm seat base", box(5060, 5400, 800, 1220, SOLE+2, 1248), WOOD); add("helm console", box(4330, 4420, 600, 1400, SOLE+2, 1580), (.35, .36, .38)); add("inside steering pump", rod((4425, 1000, 1470), (4600, 1000, 1500), 90), STEEL); add("wheel", Part.makeTorus(190, 14, V(4500, 1000, 1500), V(1, 0, -.2)), (.15, .15, .16))
    add("sofa seat", box(5700, 7900, 1250, 1950, 700, 820), CLOTH); add("sofa base", box(5700, 7900, 1300, 1900, SOLE+2, 698), WOOD); add("sofa back", box(5700, 7900, 1860, 1960, 822, 1250), CLOTH); add("sofa return", box(7350, 7900, 600, 1245, 700, 820), CLOTH)
    add("table", box(5750, 7250, 230, 1130, 1050, 1080), WOOD); add("table leg", rod((6500, 680, SOLE+2), (6500, 680, 1048), 90), STEEL); hs = hull_solid(); [add("keel case %d" % q, slot(q, 25).cut(slot(q)).common(hs), GREEN) for q in (-1, 1)]
    for q in (-1, 1): f, r_ = floor_frames(q); add("floor frames %d" % q, f, WOOD); add("keel cradle %d" % q, r_, STEEL)
    add("galley cabinet", box(5650, 8000, -1960, -1300, SOLE+2, 1230), WOOD); add("worktop", box(5640, 8010, -1970, -1280, 1232, 1260), (.90, .89, .86)); add("hob", box(6000, 6550, -1800, -1350, 1261, 1267), (.08, .08, .09))
    add("toilet wall aft", box(5569, 5590, -1950, -620, SOLE+2, 1290).fuse(box(5569, 5590, -1480, -620, 1290, 2290)), WOOD); add("toilet wall side", box(4350, 5555, -650, -620, SOLE+2, 2388).cut(box(4700, 5300, -700, -600, SOLE, 2150)), WOOD); add("toilet", box(5000, 5450, -1850, -1350, SOLE+2, 780), (.97, .97, .97)); add("washer", box(4360, 4910, -1900, -1580, 780, 1430), (.9, .9, .92))
    add("battery", box(4300, 4800, -980, -380, -190, 140), STEEL); add("water tank", box(4300, 4830, 350, 1000, -200, 120), CLOTH); add("battery 2", box(7080, 7680, 60, 660, -265, 95), STEEL)
    for i, q in enumerate(window_posts()): add("window post %d" % i, q, WHITE)
    fr = frames(); [add(n, q, (.95, .95, .93)) for n, q in fr.items()]; cutter = Part.makeCompound(list(fr.values()))
    for n in ("toilet wall side", "toilet wall aft"): r[n] = (r[n][0].cut(cutter), r[n][1])
    [add(n, q, (.55, .58, .55)) for n, q in screens().items()]
    return r


def arch(x):
    """One arched frame: roof beam curving down into legs on both sides, a knee under each side deck and a piece down the hull side."""
    side = lambda z: CAB["base"]-CAB["lean"]*(z-zdeck(x))-33; top = ROOF-32; ey = lambda y: F_MID if y < 750 else F_MID+(F_CORNER-F_MID)*(1-math.sqrt(max(0., 1-((min(y, 1400)-750)/650.)**2)))
    ys = [0, 750]+[750+650*math.sin(math.radians(a)) for a in range(8, 90, 8)]; inner = [(y, ROOF-ey(y)) for y in ys if y < side(ROOF-ey(y))-F_LEG]+[(side(z)-F_LEG, z) for z in (2170, 1470)]
    outer = [(side(1470), 1470), (side(top), top), (0, top)]; p = inner+outer; h = face([(x-F_WIDE/2., y, z) for y, z in p]).extrude(V(F_WIDE, 0, 0)); d = zdeck(x)-22
    lo = box(x-F_WIDE/2., x+F_WIDE/2., 1500, 2600, SOLE+4, d).common(hull_solid()); q = [(1000, 300), (half(x, 360)-110, 300), (half(x, 620)-110, 620), (half(x, 1380)-100, d-140), (1000, d-140)]; lo = lo.cut(face([(x-200, y, z) for y, z in q]).extrude(V(400, 0, 0)))
    h = h.fuse(lo.cut(h)); return h.fuse(mirror(h)).removeSplitter()


def frames():
    r = {}; ar = [arch(x) for x in FRAMES]
    for i, a in enumerate(ar): r["arch %d" % (i+1)] = a
    pr = lambda a, b, y0, y1, d: face([(x, y0, z) for x, z in ((a, roof_z(a)-32), (b, roof_z(b)-32), (b, roof_z(b)-d), (a, roof_z(a)-d))]).extrude(V(0, y1-y0, 0)); allb = []
    for i, (a, b) in enumerate(FRONT_BEAMS): w = 900 if i == 0 else 1330; q = pr(a, b, -w, w, 90); r["front beam %d" % (i+1)] = q; allb.append(q)
    st = [pr(a, b, s*y0 if s > 0 else -y1, s*y1 if s > 0 else -y0, 75) for a, b in ((3951, 4349), (4351, 8240)) for s in (-1, 1) for y0, y1 in STRAKES if a > 4000 or y1 < 800]; r["strakes"] = Part.makeCompound(st).cut(Part.makeCompound(ar+allb)); return r


def grow(w, k=45):
    """A window block made k mm larger all round, by joining shifted copies."""
    r = w
    for d in ((k, 0, 0), (0, k, 0), (0, 0, k), (k, 0, k), (k, 0, -k), (0, k, k), (0, k, -k)):
        for s in (1, -1): r = r.fuse(w.translated(V(*[s*i for i in d])))
    return r


def band(s, m=0):
    """Block that cuts the dark band out of the hull side: a point forward, slanting aft end."""
    t, h = WIN; a, b, c, d, e = BAND; p = [(a, -h*.45), (b, e), (c, e), (d, -h-e), (b+60, -h-e)]; return face([(x, s*1200, zdeck(x)-t+u) for x, u in p]).extrude(V(0, s*1400, 0))


def zchine(x):
    l = LINES[2]; k = next(i for i in range(1, len(l)) if l[i][0] >= x); a, b = l[k-1], l[k]; return a[2]+(b[2]-a[2])*(x-a[0])/(b[0]-a[0])


def window_frames():
    """Timber rims glued inside the cabin wall round every opening, and plywood rims, beams and posts inside the hull windows. They stop at the opening, to keep the view; each pane is to be 24 to 30 mm larger than its opening all round and sits in a rebate in the wall (not drawn)."""
    lay = cabin_body(CAB["wall"]).cut(cabin_body(CAB["wall"]+20)); ws = windows(); cut = Part.makeCompound(ws[:10]); side = lay.cut(cabin_body(CAB["wall"]+32).translated(V(0, 0, 40))); r = [(side if i < 6 else lay).common(grow(w)).cut(cut) for i, w in enumerate(ws[:10])]; h = hull_solid(); z = []; b = []
    for s in (-1, 1):
        i1, i2, i3, i4 = (h.translated(V(0, -s*u, 0)) for u in (13, 31, 76, 126)); t, k = WIN; e = 55; a, c = PANES[0][0]-e, PANES[-1][1]+e
        g = face([(x, s*1200, zdeck(x)-t+u) for x, u in ((a, e), (c, e), (c, -k-e), (a, -k-e))]).extrude(V(0, s*1400, 0)).cut(Part.makeCompound([hull_window(p, q, s) for p, q in PANES])); z.append(i1.common(g).cut(i2)); lo = lambda x: zdeck(x)-t-k-12
        post = Part.makeCompound([i2.common(box(x-22, x+22, s*1200, s*2600, zchine(x)+15, zdeck(x)-24)).cut(i4) for x in POSTS]); b.append(post)
        beam = face([(a, s*1200, lo(a)), (c, s*1200, lo(c)), (c, s*1200, lo(c)-45), (a, s*1200, lo(a)-45)]).extrude(V(0, s*1400, 0)); b.append(i2.common(beam).cut(i3).cut(post))
    return Part.makeCompound([k for k in r if k.Volume > 1]), Part.makeCompound(z), Part.makeCompound(b)


def stowed_frame():
    """Stern frame folded flat and hung under the starboard edge of the hardtop."""
    X, Y, Z = 8375, 1265, 2440; return Part.makeCompound([rod((X+40, Y+q*32, Z), (X+2010, Y+q*32, Z), 50) for q in (-1, 1)]+[rod((X+40, Y+90, Z), (X+700, Y+90, Z), 40), box(X, X+40, Y-190, Y+190, Z-20, Z+20)])


def screens():
    """Insect screens, inside each opening."""
    r = {}; sx = lambda z: 2950+(z-1562)*800/808.0; r["screens, front"] = Part.makeCompound([face([(sx(1650)+45, s*70, 1650), (sx(1650)+45, s*700, 1650), (sx(2300)+45, s*730, 2300), (sx(2300)+45, s*70, 2300)]).extrude(V(4, 0, 0)) for s in (-1, 1)])
    r["screen, scoop hatch"] = box(1660, 2340, -340, 340, zdeck(2000)-60, zdeck(2000)-56); return r


def window_posts():
    """Posts inside the window frames, drawn as 70 mm rounds, set just inside the skin."""
    r = []; zs = (1600, 2330); sx = lambda z: 2950+(z-1562)*800/808.0; r.append([(sx(z)+75, 0, z) for z in zs])
    for s in (-1, 1):
        r.append([(corner_edge(z, False)[0]+80, s*(corner_edge(z, False)[1]-35), z) for z in zs]); r.append([(corner_edge(z, True)[0]+55, s*(corner_edge(z, True)[1]-85), z) for z in zs])
        pass
    return [rod(a, b, 70) for a, b in r]


def deckwork(scoop=0):
    r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c)); well = box(8330, LOA+20, -1500, 1500, 1200, 1800); hs_ = [box(a, b, c, e, 1300, 1700) for a, b, c, e in HATCHES]; dp = deck_plate(); hq = [dp.common(h) for h in hs_]; hq[1] = hq[1].copy(); hq[1].rotate(V(2350, 0, zdeck(2350)), V(0, 1, 0), scoop); add("flush hatches", Part.makeCompound(hq), GLASS); [r.__setitem__("d", 0) for _ in ()]; dp = dp.cut(Part.makeCompound(hs_)); add("deck", dp.cut(well).cut(cabin_body()).cut(box(8250, 8331, -1500, 1500, 1200, 1800)), DECKC)
    xs = [8300+(LOA-20-8300)*i/8.0 for i in range(9)]; h = lambda x: min(half(x, SOLE)-20, 1500); add("cockpit floor", face([(x, h(x), SOLE) for x in xs]+[(x, -h(x), SOLE) for x in xs[::-1]]), DECKC)
    for s in (-1, 1):
        add("cockpit side %d" % s, face([(8330, s*1500, SOLE), (LOA-20, s*1500, SOLE), (LOA-20, s*1500, zdeck(LOA)-4), (8330, s*1500, zdeck(8330)-4)]).extrude(V(0, s*30, 0)), WHITE); add("cockpit seat %d" % s, box(8750, 10500, s*950, s*1495, SOLE+2, 800), DECKC); add("hardtop post %d" % s, rod((10450, s*1560, zdeck(10450)+5), (10450, s*1420, 2480), 50), STEEL)
        add("aft wheel %d" % s, Part.makeTorus(330, 14, V(10800, s*1050, 1250), V(1, 0, 0)), (.15, .15, .16)); add("rudder %d" % s, rudder(s)[1], DARK); add("rudder head %d" % s, rudder(s)[0], STEEL)
    for s in (-1, 1):                                                          # lines: covered tray on the roof, down the aft wall, clutches and winch on a console
        add("rope tray %d" % s, box(5350, 8290, s*TRAY[0], s*TRAY[1], ROOF+1, 2480).fuse(box(8252, 8290, s*TRAY[1], s*1400, ROOF+1, 2480)), STEEL); y6 = [s*(1180+40*k) for k in range(6)]
        add("turning blocks %d" % s, Part.makeCompound([rod((8325, y-9, 2415), (8325, y+9, 2415), 48) for y in y6]), STEEL); add("clutches %d" % s, Part.makeCompound([box(8301, 8365, y-18, y+18, 1970, 2110) for y in y6]), DARK); add("winch %d" % s, rod((8301, s*1280, 1620), (8470, s*1280, 1620), 150), STEEL)
        add("lines down the wall %d" % s, Part.makeCompound([rod((8349, y, 2415), (8349, y, 1980), 10) for y in y6]), (.75, .15, .12)); add("mainsheet to the wall %d" % s, Part.makeCompound([rod((10440, s*1170, 2465), (8340, s*1180, 2465), 10), rod((8349, s*1180, 2465), (8349, s*1180, 2415), 10)]), (.12, .30, .55))
    add("windlass, in a locker under the deck", box(640, 900, -130, 130, zdeck(620)-190, zdeck(620)-20), STEEL)
    for s in (-1, 1): add("mainsheet block %d" % s, box(10410, 10490, s*1160, s*1240, 2545, 2630), STEEL)
    add("hardtop", box(8310, 11150, -1500, 1500, 2482, 2530), WHITE); add("solar panels, framed", Part.makeCompound([box(8268, 9990, -1136, -2, 2550, 2580), box(8268, 9990, 2, 1136, 2550, 2580), box(9998, 11132, -861, 861, 2550, 2580)]), (.08, .11, .22)); add("solar panel feet", Part.makeCompound([box(x, x+60, y-30, y+30, 2531, 2549) for x, y in ((8500, 300), (8500, 1000), (9780, 300), (9780, 1000), (8500, -300), (8500, -1000), (9780, -300), (9780, -1000), (10200, 600), (10200, -600), (10950, 600), (10950, -600))]), STEEL); add("solar panels, bendable", Part.makeCompound([box(5380+556*k, 5926+556*k, min(q*440, q*1295), max(q*440, q*1295), 2502, 2505) for k in range(5) for q in (-1, 1)]), (.08, .11, .22)); return r


def tabernacle():
    """Two cheeks clear of the mast, a base plate, a rocker block under the heel; the pin only holds the mast while it is lowered."""
    c = Part.makeCompound([box(4790, 5270, q*150, q*164, ROOF+1, 3290) for q in (-1, 1)]+[box(4750, 5270, -250, 250, ROOF+1, ROOF+20), box(MAST_X-60, MAST_X+60, -100, 100, ROOF+20, MAST_FOOT-1)]); return c, rod((PIN[0], -195, PIN[1]), (PIN[0], 195, PIN[1]), 40)


def chainplates():
    """Strap on the inside of each hull side at the frame, from the deck to below the windows, and the plywood pad that spreads its pull."""
    h = hull_solid(); a, b = [], []
    for s in (-1, 1):
        i = [h.translated(V(0, -s*u, 0)) for u in (31, 43)]; z = zdeck(SHROUD_X); lo = z-WIN[0]-WIN[1]-14; q = i[0].common(box(SHROUD_X-350, SHROUD_X+350, s*1200, s*2600, zchine(SHROUD_X)+20, lo-48)).cut(i[1]); b.append(q); y = s*(half(SHROUD_X, 9e3)-60); a.append(box(SHROUD_X-6, SHROUD_X+6, y-40, y+40, z-20, z+90))
    return Part.makeCompound(a), Part.makeCompound(b)


def mast(deg=0, roll=0):
    """Mast turned aft on its pin by deg; roll = then moved forward along the boat, on crutches."""
    m = rod((MAST_X, 0, MAST_FOOT), (MAST_X, 0, AIR-350), MAST_D); m.rotate(V(PIN[0], 0, PIN[1]), V(0, 1, 0), deg); m.translate(V(-roll, 0, 0)); return m


def rig():
    r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c)); add("mast", mast(), DARK); add("boom", rod((MAST_X+MAST_D/2+30, 0, BOOM_Z-70), (MAST_X+BOOM_L, 0, BOOM_Z-70), 130), STEEL)
    add("forestay", rod((TACK[0], 0, TACK[1]), (MAST_X-MAST_D/2-10, 0, HEAD+200), 12), STEEL)
    for s in (-1, 1): add("shroud %d" % s, rod((SHROUD_X, s*(half(SHROUD_X, 9e3)-60), zdeck(SHROUD_X)+60), (MAST_X, s*(MAST_D/2+10), HEAD+100), 14), STEEL)
    P = 15100; M = [(MAST_X+MAST_D/2+30, 0, BOOM_Z), (MAST_X+BOOM_L, 0, BOOM_Z+60)]+[(MAST_X+130+(BOOM_L-250)*(1-t)+1250*math.sin(math.pi*t*.86)+450*t, 0, BOOM_Z+P*t) for t in [i/9.0 for i in range(1, 10)]]+[(MAST_X+MAST_D/2+30, 0, BOOM_Z+P)]; add("mainsail", face(M), (.97, .97, .95))
    add("jib", face([(TACK[0]+60, 0, TACK[1]+60), (CLEW[0], 0, CLEW[1]), (MAST_X-370, 0, HEAD)]), (.97, .97, .95)); return r


def vroller(x, z, flank=30, l=150, d=70):
    """Two rollers making a V under the round mast whose middle is at height z."""
    f = math.radians(flank); r = []
    for s in (-1, 1):
        n, t = (s*math.sin(f), -math.cos(f)), (s*math.cos(f), math.sin(f)); c = (n[0]*(MAST_D/2+1+d/2.0), z+n[1]*(MAST_D/2+1+d/2.0)); r.append(rod((x, c[0]-t[0]*l/2.0, c[1]-t[1]*l/2.0), (x, c[0]+t[0]*l/2.0, c[1]+t[1]*l/2.0), d))
    return Part.makeCompound(r)


RAILS = (450, 2050, 4000, 5850, 7800, 9750, 11250)                # guard rail posts, mm from the bow; gate between the fifth and sixth
LIFT_AT = (4150, 9410)                                          # where the slings of a travel lift must go: on a wall and a frame, clear of the raised keels and the drive legs


def guard_rails():
    """Posts of aluminium tube 48 x 4 mm, 0.75 m high; two wires a side; a rigid rail round each corner of the bow, open in the middle for anchor, forestay and mast tackle."""
    r = {}; po, wi, pa, mk = [], [], [], []; top = 750
    for s in (-1, 1):
        P = [(x, s*(half(x, 9e3)-45), zdeck(x)) for x in RAILS]
        for x, y, z in P: po.append(rod((x, y, z+2), (x, y, z+top), 48).cut(rod((x, y, z), (x, y, z+top-6), 40))); pa.append(box(x-60, x+60, y-32, y+32, z+2, z+10).cut(rod((x, y, z), (x, y, z+20), 48))); 
        for a, b in zip(P[:-1], P[1:]):
            for h in (375, top-10): wi.append(rod((a[0]+25, a[1], a[2]+h), (b[0]-25, b[1], b[2]+h), 5))
        x, y, z = P[0]
        for h in (375, top-15): wi += [rod((x-25, y, z+h), (190, s*650, z+h), 30), rod((190, s*650, z+h), (190, s*330, z+h), 30)]
        po.append(rod((190, s*330, zdeck(190)+2), (190, s*330, zdeck(190)+top), 48)); po.append(rod((190, s*650, zdeck(190)+2), (190, s*650, zdeck(190)+top), 48))
        for x in LIFT_AT: y = half(x, 1250); mk.append(box(x-125, x+125, s*(y-4), s*(y+6), 1330, 1400))
    r["guard rail posts"] = (Part.makeCompound(po), STEEL, "Deck"); r["guard rail wires"] = (Part.makeCompound(wi), STEEL, "Deck"); r["guard rail feet"] = (Part.makeCompound(pa), STEEL, "Deck"); r["lifting marks"] = (Part.makeCompound(mk), (.85, .15, .10), "Deck"); return r


def loop49(r):
    """Bearers 30 x 60 mm every 0.30 m under the saloon floor; what the stern panel strikes against, and how to open it from the water."""
    q = {}; H = hull_solid().translated(V(0, 0, 30)); C = Part.makeCompound; T = [s for n, (k, c, g) in r.items() if g in ("Interior", "Keel") and k.Solids and n not in ("saloon floor", "foam under the floor") for s in k.Solids if s.BoundBox.ZMax > SOLE-86 and s.BoundBox.ZMin < SOLE-26 and s.BoundBox.XMax > 4155 and s.BoundBox.XMin < 8290]; b = []
    for k in range(-7, 7):
        y = 150+300*k; s = box(4432 if abs(y) < 345 else 4155, 8268, y-15, y+15, SOLE-86, SOLE-26).common(H); t = [z for z in T if z.BoundBox.intersect(s.BoundBox)]; s = s.cut(t) if t else s; b += [z for z in s.Solids if z.Volume > 1e5]
    q["saloon floor bearers"] = (C(b), WOOD, "Interior"); fo = r["foam under the floor"]; q["foam under the floor"] = (C([z for s in fo[0].Solids for z in s.cut([k for k in b if k.BoundBox.intersect(s.BoundBox)] or [box(-9, -8, 0, 1, 0, 1)]).Solids]), *fo[1:])
    q["stops of the stern panel"] = (C([box(11856, 11874, *sorted((e*800, e*834)), SOLE+30, 1180) for e in (-1, 1)]), WOOD, "Interior"); q["rubber of the stern panel"] = (C([box(11875, 11895, *sorted((e*800, e*829)), SOLE+30, 1180) for e in (-1, 1)]), (.10, .10, .11), "Deck")
    z = 480; y = 1130; q["release handle by the water"] = (C([Part.makeTorus(70, 9, V(11985, y, z), V(1, 0, 0)), rod((11952, y, z+70), (11985, y, z+70), 14)]), (.85, .10, .08), "Deck"); q["release cable"] = (C([rod((11938, y, z+80), (11938, y, 1330), 6), rod((11938, y, 1330), (11938, 905, 1330), 6)]), (.85, .10, .08), "Deck"); return q


def loop50(r):
    """Hatches to the steering sheaves in the cockpit sides and beside the pedestals; plywood blocks in the hardtop at its two angles; rubber flaps on the three outlets."""
    q = {}; C = Part.makeCompound; OR = (.95, .45, .10); lid = []; bl = []; ho = r["hardtop"][0]; zb = ho.BoundBox
    for e in (-1, 1):
        n = "cockpit side %d" % e; c = r[n][0]
        for x0, x1, z0, z1 in ((10745, 11045, 420, 820), (11560, 11840, 680, 1080)):
            c = c.cut(box(x0, x1, *sorted((e*1400, e*1600)), z0, z1)); lid.append(box(x0-30, x1+30, *sorted((e*1487, e*1499.5)), z0-30, z1+30))
        q[n] = (c, *r[n][1:]); lid.append(rod((10715, e*1100, SOLE+.5), (10715, e*1100, SOLE+7), 230)); b = box(8312, 8562, *sorted((e*825, e*1125)), zb.ZMin-100, zb.ZMax+100).common(ho); bl.append(b); ho = ho.cut(b)
    f = r["cockpit floor"]; q["cockpit floor"] = (f[0].cut(C([rod((10715, e*1100, SOLE-40), (10715, e*1100, SOLE+5), 200) for e in (-1, 1)])), *f[1:]); q["hardtop"] = (ho, *r["hardtop"][1:])
    q["blocks in the hardtop"] = (C([z for b in bl for z in b.Solids]), WOOD, "Deck"); q["hatches to the steering"] = (C(lid), OR, "Deck")
    q["flaps on the outlets"] = (C([box(11951, 11955, a-8, b+8, SOLE-90, SOLE-3).cut([k for n in ("hooks for the bottom pins", "platform hinges and ropes") if n in r for k in r[n][0].Solids]) for a, b in ((-226, 226), (274, 726), (-726, -274))]), (.10, .10, .11), "Deck"); return q


def rollers():
    """Parts put in place just before the mast is lowered: roller and hold-down roller in the tabernacle, V rollers on a frame over the stern."""
    r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c, "Mast gear")); X, Z = 11750, PIN[1]+PIN[0]-MAST_X; BLUE = (.10, .30, .75); foot = zdeck(X)+5
    lo, hi = Z-MAST_D/2-40, Z+MAST_D/2+40; add("front roller", rod((5215, -148, lo), (5215, 148, lo), 78), BLUE); add("hold-down roller", rod((5215, -148, hi), (5215, 148, hi), 78), BLUE); add("roller pins", Part.makeCompound([rod((5215, -195, z), (5215, -149, z), 25).fuse(rod((5215, 149, z), (5215, 195, z), 25)) for z in (lo, hi)]), STEEL)
    b0 = Z-MAST_D/2-125; add("aft V rollers", vroller(X, Z, l=190), BLUE); br = [rod((X, q*1515, foot), (X, q*225, b0+35), 50) for q in (-1, 1)]+[box(X-30, X+30, -235, 235, b0, b0+30)]+[box(X-30, X+30, q*237, q*247, b0, b0+260) for q in (-1, 1)]+[rod((X-32, 0, b0+15), (11155, 0, 2560), 40), box(11152, 11160, -60, 60, 2490, 2600)]; add("stern roller frame", Part.makeCompound(br), STEEL); return r


def raising(deg=45):
    """Mast on its pin at deg above level, boom turned into a forward prop, tackle to the bow, halyard, side posts level with the pin and side guys."""
    t = math.radians(deg); X, Z = PIN; up = lambda k: (X+k*math.cos(t), 0, Z+k*math.sin(t)); e = lambda k: (X-k*math.sin(t), 0, Z+k*math.cos(t)); foot = (350, 0, zdeck(350)+60); r = {}; add = lambda n, s, c: r.__setitem__(n, (s, c, "Mast gear"))
    add("mast, half down", mast(90-deg), DARK); add("boom as prop", rod(e(300), e(5300), 130), STEEL); add("bow tackle", Part.makeCompound([rod((foot[0], y, foot[2]), (e(4500)[0], y, e(4500)[2]), 12) for y in (-30, 30)]), (.85, .2, .15)); add("halyard, boom to mast head", rod(e(4500), up(13000), 14), (.85, .2, .15)); add("winch rope", rod((600, 0, zdeck(600)+90), foot, 12), (.85, .2, .15)); add("bow winch", rod((750, 0, zdeck(750)+2), (750, 0, zdeck(750)+190), 170), STEEL)
    for s in (-1, 1):
        y = s*POST_Y; add("side post %d" % s, Part.makeCompound([rod((X+dx, s*(POST_Y+dy), zdeck(X+dx)), (X, y, Z), 48) for dx, dy in ((-900, 150), (500, 150))]+[rod((X, y, Z), (X, s*1250, roof_z(X)+20), 40)]), STEEL); add("side guy %d" % s, rod((X, y, Z), up(6000), 10), (.85, .2, .15))
    return r


def cabin(tilt=0):
    c = cabin_body().cut(cabin_body(CAB["wall"])).cut(box(900, CAB["x1"]-40, -1700, 1700, 1300, 1400)); c = c.cut(box(CAB["x1"]-60, CAB["x1"]+30, -330, 430, 1300, 2340)); g = []; low = [(x, zdeck(x)-2) for x in (900, 8240)]
    c = c.cut(face([(900, -1700, 1300), (8240, -1700, 1300), (8240, -1700, low[1][1]), (900, -1700, low[0][1])]).extrude(V(0, 3400, 0)))
    for i, w in enumerate(windows()):
        q = w.common(c); c = c.cut(w)
        if i in (6, 7) and tilt: q.rotate(V(3680, 0, 2315), V(0, 1, 0), tilt)
        if i in (4, 5) and tilt: q = q.common(box(6800, 7480, -2000, 2000, 1500, 2400)); g.append(q.translated(V(0, 25*(1 if i == 4 else -1), 0)))      # rear side window: the aft half slid forward, open
        g.append(q)
    z = zdeck(8300)-62; bk = face([(8300, half(8300, SOLE)-10, SOLE), (8300, half(8300, z)-10, z), (8300, -half(8300, z)+10, z), (8300, -half(8300, SOLE)+10, SOLE)]).extrude(V(-30, 0, 0)).cut(box(8200, 8400, -330, 430, SOLE-1, 1700)); return c, Part.makeCompound(g), bk


def build(up=False, mast_down=False, half=None):
    r = {n: (s, c, "Hull") for n, (s, c) in panels().items()}; c, g, bk = cabin(OPEN if up else 0); r["cabin"] = (c, WHITE, "Cabin"); r["glass"] = (g, GLASS, "Cabin"); r["aft bulkhead"] = (bk, WHITE, "Cabin")
    for s, n in ((1, "side strip starboard"), (-1, "side strip port")): k = Part.makeCompound([hull_window(a, b, s) for a, b in PANES]); q, c_, g_ = r[n]; r["hull windows "+n.split()[-1]] = (q.common(k), GLASS, "Hull"); w = band(s); r["window band "+n.split()[-1]] = (q.common(w).cut(k), (.07, .08, .09), "Hull"); r[n] = (q.cut(w), c_, g_)
    [r.__setitem__("keel %d" % q, (keel(KEEL["lift"] if up else 0, q), DARK, "Keel")) for q in (-1, 1)]
    for q in (-1, 1): [r.__setitem__("keel %s %d" % (n, q), (x, STEEL, "Keel")) for n, x in zip(("shaft", "crank", "ram"), gear(KEEL["lift"] if up else 0, q))]
    fr = window_frames(); r["window rims, cabin"] = (fr[0], WOOD, "Cabin"); r["window rims, hull"] = (fr[1], WOOD, "Interior"); r["window beams and posts, hull"] = (fr[2], WOOD, "Interior")
    if not mast_down and not half: r["stern frame, folded"] = (stowed_frame(), STEEL, "Deck")
    [r.__setitem__("keel doubler %d" % q, (doubler(q), WOOD, "Interior")) for q in (-1, 1)]
    t, p = tabernacle(); r["tabernacle"] = (t, STEEL, "Tabernacle"); r["tabernacle pin"] = (p, DARK, "Tabernacle"); r.update({n: (s, c, "Interior") for n, (s, c) in interior().items()}); r.update({n: (s, c, "Deck") for n, (s, c) in deckwork(45 if up else 0).items()}); r.update({n: (s, c, "Rig") for n, (s, c) in rig().items()})
    solid_ = [r[n][0] for n in r if n.startswith(("arch", "window post", "strakes"))]
    for n in ("window rims, cabin", "window rims, hull", "window beams and posts, hull"): r[n] = (r[n][0].cut(Part.makeCompound(solid_)), *r[n][1:])
    for n in [n for n in r if n.startswith(("cupboard", "side locker"))]: r[n] = (r[n][0].cut(r["window rims, hull"][0]).cut(r["window beams and posts, hull"][0]), *r[n][1:])
    r.update(steering()); k = [rud_place(rod((0, 0, -140), (0, 0, RUD["deck"]+2), 176), q) for q in (-1, 1)]; hole = Part.makeCompound(k)
    for n in [n for n in r if n.startswith(("bilge", "side strip", "cockpit side")) or n == "deck"]: r[n] = (r[n][0].cut(hole) if n.startswith("cockpit") else r[n][0].cut(hole), *r[n][1:])
    inner = hull_solid().translated(V(0, 0, 20))
    for n in [n for n in r if n.startswith(("cockpit side", "step over", "rudder bearings"))]: r[n] = (r[n][0].common(inner), *r[n][1:])
    r.update(pods()); r.update(bilge([r[n][0] for n in r if r[n][2] in ("Interior", "Keel") and r[n][0].Solids]))
    r.update(arch_joints([r['arch %d' % (k+1)][0] for k in range(len(FRAMES))])); r.update(bottom_frames([(n, r[n][0]) for n in r])); r.update(safety(r)); r.update(stiffening(r)); r.update(ground_tackle(r)); r.update(feet_and_posts(r)); r.update(load_paths(r)); r.update(flood_parts(r)); r.update(platform(r, up)); r.update(drains(r)); cp, pd = chainplates(); r["chainplates"] = (cp, STEEL, "Deck"); r["chainplate pads"] = (pd.cut(r["window beams and posts, hull"][0]).cut(Part.makeCompound(solid_)), WOOD, "Interior")
    for n, k in (("lengthwise webs", Part.makeCompound([rod((x_, -900, 230), (x_, 900, 230), 26) for x_ in (10960, 11050)])),): r[n] = (Part.makeCompound([z for t_ in r[n][0].Solids for z in (t_.cut(k).Solids if t_.BoundBox.XMax > 10000 else [t_])]), *r[n][1:])
    r.update(case_ties(r)); r.update(guard_rails()); r.update(loop49(r)); r.update(loop50(r))
    if up:
        for q in (-1, 1): r["rudder %d" % q] = (rudder(q, RUD["up"])[1], DARK, "Deck")
    if mast_down:
        for n in [n for n in r if r[n][2] == "Rig"]: del r[n]
        r["mast, lowered"] = (mast(90, 6700), DARK, "Rig"); r["boom, stowed"] = (rod((5300, 440, 2660), (10800, 440, 2660), 130), STEEL, "Rig")
        r["mast, lowered"] = (mast(90, 6740 if mast_down != "pinned" else 0), DARK, "Rig"); r.update(rollers())
        if mast_down != "pinned": r["bow crutch"] = (Part.makeCompound([rod((1500, q*260, 1830), (1500, q*60, 2850), 45) for q in (-1, 1)]), STEEL, "Mast gear")
    if half:
        for n in [n for n in r if r[n][2] == "Rig"]: del r[n]
        r.update(raising(half)); r.update(rollers()); del r["hold-down roller"]                  # the hold-down goes in only when the mast is level
    return r


def document(name, parts):
    d = App.newDocument(name); gs = {}
    for n, (s, c, g) in parts.items():
        o = d.addObject("Part::Feature", n.replace(" ", "_").replace("-", "m")); o.Shape = s; o.Label = n
        if g not in gs: gs[g] = d.addObject("App::DocumentObjectGroup", g)
        gs[g].addObject(o)
        if App.GuiUp: o.ViewObject.ShapeColor = tuple(float(k) for k in c); o.ViewObject.Transparency = {"glass": 60, "mainsail": 40, "jib": 40}.get(n, 0)
    d.recompute(); d.saveAs(os.path.join(OUT, name+".FCStd"))


if __name__ == "__main__" or (__name__ == "scow50_model" and not os.environ.get("TRI_NOBUILD")):
    document("scow50_keel_down", build()); document("scow50_keel_up", build(True)); document("scow50_mast_half_down", build(half=45)); document("scow50_mast_on_rollers", build(mast_down="pinned")); document("scow50_mast_rolled", build(mast_down=True)); print("Saved five scow50 files in", OUT)
