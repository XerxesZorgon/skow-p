"""Scow loop 23: removable rollers for moving the lowered mast forward; strength of the side posts.
Own design, study only: NOT for construction. Run: python scow23.py. Needs scow22.py and the files it needs. SI units; [A] = assumed."""
import json, math, os
import numpy as np
import scow22 as S, scow16 as H
G = 9.81; PINX, AXIS, HEEL, TOP = 5.05, 3.00, 4.67, 20.79                              # mast lying level on its pin: pin, height of its middle, heel and top (m from the bow)
FRONT, TRAVEL, WAKE = 5.05, 6.74, 1.5                                                  # front roller set in the tabernacle; distance to roll; bounce factor [A]
AFT = [("aft end of the cabin roof", 8.25), ("hardtop, over its posts", 10.45), ("aft edge of the hardtop", 11.10), ("frame on the stern deck", 11.75)]
FLANK, AXLE = 30., .025                                                                # slope of the V rollers, degrees; axle


def balance(jib=True):
    q = S.PARTS if jib else S.PARTS[:2]; m = sum(k for _, k, _ in q); return m, PINX+sum(k*r for _, k, r in q)/m


def loads(xa, s, jib=True):
    """kg on the aft roller and on the front set (minus = the mast lifts) after rolling s metres forward."""
    m, x = balance(jib); a = m*(x-s-FRONT)/(xa-FRONT); return a, m-a


def truss(P, legs, F):
    """Forces in three straight legs from their feet to P under load F; plus = tension."""
    u = np.array([(np.array(f)-P)/np.linalg.norm(np.array(f)-P) for f in legs]).T; return -np.linalg.solve(u, F)


def report():
    p = print; out = {}
    for j in (True, False): m, x = balance(j); p("LOWERED MAST, %s: %.0f kg, balance point %.2f m from the bow, %.2f m behind the stern" % ("jib left on" if j else "jib taken off first", m, x, x-11.95)); out["bal%d" % j] = (m, x)
    p("AFT ROLLER, where to put it (kg at the start; steady)")
    for n, xa in AFT:
        for j in (True, False): a, f = loads(xa, 0, j); m, x = balance(j); p("  %-28s %s: aft roller %4.0f, heel lifts with %4.0f kg; safe without a hold-down only after rolling %.1f m" % (n, "jib on " if j else "jib off", a, -f, max(0, x-xa))); out.setdefault("aft", []).append((n, xa, j, a, -f, max(0, x-xa)))
    xa = AFT[3][1]; p("ROLLING with the frame on the stern, jib off")
    for s in (0, 1, 2, 3, 4, 5, 6, TRAVEL): a, f = loads(xa, s, False); p("  %.1f m: aft %4.0f, front %4.0f kg; mast from %.1f to %.1f m" % (s, a, f, HEEL-s, TOP-s))
    q = H.hardtop("moved")
    for n, x, xx in (("roller on the hardtop over its posts", 10.45, 10.45),): P = loads(x, 0)[0]*G*WAKE; p("HARDTOP, %s, %.1f kN in a wake: %s" % (n, P/1e3, H.line(q.solve(spots=[(xx, 0, P, .12)]))))
    R = loads(xa, 0)[0]*G*WAKE; n = R/2/math.cos(math.radians(FLANK)); M = n*.14/4; p("ROLLERS, worst case jib on, in a wake: %.1f kN on the aft pair, %.1f kN each; axle %.0f mm: %.0f MPa; mast climbs out of the V at %.0f degrees of steady heel" % (R/1e3, n/1e3, AXLE*1e3, M/(math.pi*AXLE**3/32)/1e6, FLANK))
    z0 = 1.42; P = np.array([xa, 0, 2.86]); side = R*math.tan(math.radians(10)); fwd = .1*R; I = math.pi/64*(.05**4-.044**4); A = math.pi/4*(.05**2-.044**2); L_ = [np.linalg.norm(P-np.array(f)) for f in ((xa, 1.5, z0), (xa, -1.5, z0), (11.15, 0, 2.52))]
    f = truss(P, ((xa, 1.5, z0), (xa, -1.5, z0), (11.15, 0, 2.52)), np.array([-fwd, side, -R])); p("STERN FRAME, two legs 50 x 3 mm aluminium and a strut to the hardtop: legs %.1f and %.1f kN, strut %.1f kN (minus = push); leg %.1f m long buckles at %.0f kN" % (*(f/1e3), L_[0], math.pi**2*70e9*I/L_[0]**2/1e3))
    m, x = balance(True); up = max(0, -loads(xa, 0)[1])*G*WAKE; p("HOLD-DOWN roller over the heel: %.1f kN in a wake with the jib on, %.1f with it off" % (up/1e3, max(0, -loads(xa, 0, False)[1])*G*WAKE/1e3))
    a, b = loads(xa, 0); drag = .05*(abs(a)+abs(b))*G; p("PULL to roll: rollers %.0f N, bow 3 degrees down or up %.0f N, together %.0f N (%.0f lb)" % (drag, m*G*math.sin(math.radians(3)), drag+m*G*math.sin(math.radians(3)), (drag+m*G*math.sin(math.radians(3)))/4.448))
    p("  hitch the winch rope at least %.1f m up from the heel for the last part: the heel ends %.1f m ahead of the bow, past the winch" % (TRAVEL+.75-HEEL+.5, TRAVEL-HEEL))
    p("SIDE POSTS, guy 3.9 kN (10 degrees, 20 kn), tubes 48 x 3 mm"); I = math.pi/64*(.048**4-.042**4); A = math.pi/4*(.048**2-.042**2)
    T = np.array([5.05, 1.95, 2.90]); feet = ((4.15, 2.10, 1.60), (5.55, 2.10, 1.60)); br = (5.05, 1.25, 2.46)
    for deg in (0, 45, 90):
        t = math.radians(deg); g = np.array([5.05+6*math.cos(t), .1, 2.90+6*math.sin(t)])-T; F = 3.9e3*g/np.linalg.norm(g); lat = abs(F[1]); lev = 1.30; k = truss(T, (*feet, br), F); s2 = lat*lev/2/(I/.024)/1e6; w = max(abs(v)/A/1e6 for v in k); L1 = np.linalg.norm(T-np.array(feet[0])); p("  mast %2d deg: two legs alone bend to %3.0f MPa; with a brace to the roof edge: legs %5.1f and %5.1f, brace %5.1f kN, %.0f MPa; longest leg buckles at %.0f kN" % (deg, s2, *(k/1e3), w, math.pi**2*70e9*I/L1**2/1e3))
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "scow23_out.json"), "w"), default=float)


if __name__ == "__main__": report()
