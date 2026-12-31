"""Scow loop 15: roof windows with the ropes beside them, two steps, bow storage from inside. Own design, study only: NOT for construction.
Run: python scow15.py. Needs scow14.py, scow13.py and scow12_model.py beside it. SI units; [A] = assumed."""
import math
import numpy as np
import scow14 as N
from scow13 import head
PANES, HALF = [(3.95, 4.60), (5.45, 6.03), (6.15, 6.73), (6.85, 7.43), (7.55, 8.13)], .30


def spot(P, b, t, r=.05, nu=.37, beta=.95):
    """Bending stress under a small round load on a long pane held along two edges (Roark's plate formula)."""
    return 3*P/(2*math.pi*t*t)*((1+nu)*math.log(2*b/(math.pi*r))+beta)


def report():
    A = sum(b-a for a, b in PANES)*2*HALF; print("ROOF WINDOWS: %d, 0.60 m wide, 0.58 to 0.65 m long, %.2f m2 together" % (len(PANES), A))
    b = .56
    for t in (.012, .015): print("  acrylic %.0f mm: one foot, 150 kg on a 100 mm circle [A], %.1f MPa; 10 kPa of water [A] %.1f MPa; %.0f kg" % (1e3*t, spot(150*9.81, b, t)/1e6, .75*1e4*b*b/t/t/1e6, A*t*1190))
    for n, g in (("clear", .85), ("dark tint", .45)): print("  heat let in with the sun overhead, 1000 W/m2, share passed %.2f [A], %s: %.0f W" % (g, n, 1000*A*g))
    f, r0, r1 = 2.68*2.86, 2.9*2.76, 2.9*2*1.02; print("SOLAR: hardtop %.1f m2, roof before %.1f, roof now %.1f; total %.1f to %.1f m2 (%.0f%% less), about %.0f W peak less at 210 W/m2 [A]" % (f, r0, r1, f+r0, f+r1, 100*(r0-r1)/(f+r0), 210*(r0-r1)))
    print("LOOKING UP past the boom (0.35 m wide sail bag on the middle line, 3.0 to 3.4 m up [A]); share of the roof windows' width that is free of it")
    y = np.linspace(-HALF, HALF, 2001)
    for n, ye, ze in (("sofa, seated", 1.45, 1.60), ("table, seated nearer the middle", .70, 1.60), ("standing in the middle", 0., 1.98), ("standing at the galley", -.90, 1.98)):
        hit = np.zeros(len(y), bool)
        for z in np.linspace(3.0, 3.4, 41): hit |= abs(ye+(y-ye)*(z-ze)/(2.38-ze)) < .175
        print("  %-32s %.0f%%" % (n, 100*(1-hit.mean())))
    print("TWO STEPS: rises of %.3f m; headroom at 3.60 / 3.90 / 4.15 m from the bow %.2f / %.2f / %.2f; opening in the saloon floor 0.66 x 0.25 m" % ((.45/2,)+tuple(head(x, 0, N.NOW, -.10) for x in (3.6, 3.9, 4.15))))
    print("BOW STORAGE: starboard door 0.48 x 1.00 m, port door 0.58 x 0.80 m; crouching height over the starboard locker %.2f m, over the port one %.2f m" % (1.58-.04-.30, 1.58-.04-.60))


if __name__ == "__main__": report()
