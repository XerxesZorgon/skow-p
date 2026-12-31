"""Scow loop 25: hull windows as one dark band of short panes, frames between them, acrylic windscreen without a wiper.
Own design, study only: NOT for construction. Run: python scow25.py (needs scow24.py, scow24_out.json). SI units; [A] = assumed."""
import json, math, os
import numpy as np
import scow24 as Z
HERE = os.path.dirname(os.path.abspath(__file__)); A, G = Z.ACR, 9.81
OLD, NEW = [1.45, 1.39, .89, 1.20], [.60]*8                  # pane lengths each side, loop 24 and now
H, PITCH, WOOD = .29, .70, 85e6                              # pane height, frame spacing, bending strength of clear spruce [A]
CHINE_DECK, WINLOW = 1.08, .47                               # height of the side strip; from the deck down to the lower edge of the panes
VOL = dict(rims=.0371, beams=.0753)                          # m3, both sides, measured in the 3D model after cuts


def rect(l, h): return [[0, 0], [l, 0], [l, h], [0, h]]


def report():
    p = print; out = {}
    p("PANES, 12 mm acrylic unless said, wave slap %.0f kPa [A]" % (Z.HULL/1e3))
    for l, t in ((1.45, .012), (.60, .012), (.60, .010)):
        s, w = Z.plate(rect(l, H), t, A, Z.HULL); k = Z.plate(rect(l, H), t, A, load=150*G)[0]
        out["%.2f/%d" % (l, t*1e3)] = dict(cold=A["s"]/s, hot=A["hot"]/s, sag=w*1e3, foot=A["s"]/k); p("  %.2f x %.2f m, %2.0f mm: %.1f MPa, sag %.1f mm, cold x%.1f, hot x%.1f, 150 kg on one spot x%.1f, ends move %.1f mm at 50 C change" % (l, H, t*1e3, s/1e6, w*1e3, A["s"]/s, A["hot"]/s, A["s"]/k, (A["a"]-Z.PLY)*50*l/2*1e3))
    p("GLASS each side: %.2f m2 before, %.2f now (%.0f%%)" % (sum(OLD)*H, sum(NEW)*H, 100*sum(NEW)/sum(OLD)))
    R = 5.6; p("CURVE of the bow side, radius %.1f m: a flat pane stands off %.0f mm at 0.60 m long, %.0f mm at 1.45 m" % (R, .6**2/8/R*1e3, 1.45**2/8/R*1e3))
    q = Z.HULLAV; p("FRAMES between the panes, chine to deck %.2f m, %.2f m apart, %.0f kPa over the whole field with no help from the plywood" % (CHINE_DECK, PITCH, q/1e3))
    M = q*PITCH*CHINE_DECK**2/8
    for d in (.070, .095): S = .045*d*d/6; p("  45 x %.0f mm: %.0f MPa (x%.1f)" % (d*1e3, M/S/1e6, WOOD/(M/S)))
    out["frame"] = WOOD/(M/(.045*.095**2/6)); Mb = q*(H/2+.15)*PITCH**2/8; out["beam"] = WOOD/(Mb/(.045**3/6)); p("  beam 45 x 45 mm under the band: %.0f MPa (x%.1f)" % (Mb/(.045**3/6)/1e6, out["beam"]))
    a = WINLOW+.02; P = q*(H/2+.15)*.725; Mc = P*a*(CHINE_DECK-a)/CHINE_DECK
    p("LOOP 24 ERROR: its mid posts ended at the beam. A post from the deck to the beam alone has nothing to push against at its foot, so it holds nothing; the beam was then at x1.6. As a hanging arm it would need %.0f MPa in 45 x 70 mm" % (P*a/(.045*.07**2/6)/1e6))
    T = 35e3; V = T*math.cos(math.atan(4.7/15.)); f = V/2/1.9; Q = f*PITCH; Mp = Q*H/2; S = (.012+.018)*.10**2/6; out["wall"] = 40e6/(Mp/S)
    p("WALL PIECES between the panes, 100 mm wide, 12 mm side + 18 mm doubler, carrying the pull of the forestay (%.0f kN [A]) down the side: %.1f kN each, %.0f MPa in bending; plywood breaks at about 40 [A] (x%.1f); without the doubler x%.1f" % (T/1e3, Q/1e3, Mp/S/1e6, 40e6/(Mp/S), 40e6/(Mp/S)*.4))
    ws = next(o for o in json.load(open(os.path.join(HERE, "scow24_out.json")))["p"] if o["name"].startswith("windscreen")); s = [Z.plate(ws["p"], t, A, Z.BIG) for t in (.012, .015)]; m = [ws["area"]*x for x in (25.8, .012*1190, .015*1190)]; out["ws"] = [A["s"]/s[0][0], A["s"]/s[1][0]]
    p("WINDSCREEN PANE at 20 kPa: acrylic 12 mm x%.1f, sag %.0f mm, %.1f kg; 15 mm x%.1f, sag %.0f mm, %.1f kg; glass was x1.5, %.1f kg" % (A["s"]/s[0][0], s[0][1]*1e3, m[1], A["s"]/s[1][0], s[1][1]*1e3, m[2], m[0]))
    e = lambda n: 2*sum(2*(l+H) for l in n); a = lambda n: 2*sum(n)*H
    old = 25.6e-3*650+.0417*Z.WOODT; new = VOL["rims"]*650+VOL["beams"]*Z.WOODT; seat = (e(NEW)-e(OLD))*.024*(.012*1190-9); glue = (e(NEW)-e(OLD))*(.024*.006*1300+.010*.012*1300+.10); pane = (a(NEW)-a(OLD))*.012*1190; ws_ = 2*(m[2]-m[0]); out["d"] = d = dict(frames=new-old, seat=seat, glue=glue, panes=pane, windscreen=ws_)
    p("WEIGHT against loop 24, kg without growth:", {k: round(v, 1) for k, v in d.items()}, "sum %+.1f" % sum(d.values())); out["dkg"] = sum(d.values()); json.dump(out, open(os.path.join(HERE, "scow25_out.json"), "w"), default=float)


if __name__ == "__main__": report()
