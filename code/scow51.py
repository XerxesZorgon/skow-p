"""Scow 51: floating condition and stability for the design summary. Weight list of loop 50; full and light; keels down and raised;
cockpit counted as open to the sea; cabin above the deck counted or not; heel at which openings go under.
Own design, study only: NOT for construction. Run: python scow51.py. Needs scow50.py and the files it needs. Metres, kg, kNm; trim is held while the boat heels."""
import contextlib, io, json, math, os
import numpy as np
from scipy.optimize import brentq
import scow, scow18 as W, scow26 as Z26, scow48 as A48, scow50 as F50
HERE = os.path.dirname(os.path.abspath(__file__)); clip = scow.H.clip


def items():
    """Weight list of loop 50, as in scow50.weight."""
    o = json.load(open(os.path.join(HERE, "scow49_out.json")))
    with contextlib.redirect_stdout(io.StringIO()): _, it = A48.state({})
    return it+[(s[0], "loop 49: "+s[1], s[3]-s[2], s[5], 0, s[6]) for s in o["S"]]+[("deck", "lighter saloon floor", -o["cut"][0], 6.24, 0, .3), ("hull", "parts of the stern panel", 5.5, 11.9, 0, .8)]+[(g, n, k, x, 0, z) for g, n, k, x, z in F50.KG]


def box(x0, x1, y0, y1, z0, z1): x = np.linspace(x0, x1, 30); return x, np.repeat(np.array([(y1, z0), (y1, z1), (y0, z1), (y0, z0)])[None], 30, 0)


WELL = box(8.33, 11.97, -1.5, 1.5, .35, 1.45); SEATS = [box(8.75, 10.5, .95, 1.495, .35, .80), box(8.75, 10.5, -1.495, -.95, .35, .80)]


def hydro(h, f, cockpit_open, cabin):
    b = W.Q_["b"]; V = My = 0.
    for k, x, p in [(1, *q) for q in b.h]+([(1, *b.cabin())] if cabin else [])+([(-1, *WELL)]+[(1, *q) for q in SEATS] if cockpit_open else []): A, my, _ = clip(p, h, f); V += k*np.trapezoid(A, x); My += k*np.trapezoid(my, x)
    return V, My


def level(s, d, co=True, cab=True): return brentq(lambda q: hydro(q, math.radians(d), co, cab)[0]-s["me"]/1025, -5, 5, xtol=1e-6)


def moment(s, d, co=True, cab=True): f = math.radians(d); V, My = hydro(level(s, d, co, cab), f, co, cab); return (My/V-s["ke"]*math.sin(f))*s["me"]*9.81/1e3


if __name__ == "__main__":
    it = items(); out = ("food", "clothing", "fresh water", "waste", "tools", "dinghy", "fenders", "less: lighter infl", "less: 7", "less: fewer", "less: clothes"); lt = [q for q in it if not (q[0] == "loads" and q[1].startswith(out))]
    S = {"full, keels down": W.float_(*W.total(it)), "full, keels raised": W.float_(*Z26.raised(it)), "light, keels down": W.float_(*W.total(lt)), "light, keels raised": W.float_(*Z26.raised(lt))}
    for n, s in S.items():
        W.show(n, s)
        for t, co, cab in (("cockpit closed, cabin shut", 0, 1), ("cockpit open, cabin shut", 1, 1), ("cockpit open, no lift from the cabin", 1, 0)):
            g = {d: moment(s, d, co, cab) for d in range(5, 151, 5)}; z = next(d for d in range(40, 151, 5) if g[d] < 0); print("   %-38s %s kNm at 18/30/45/60/90, most %.0f, stops at %.1f deg, metacentric height %.2f m" % (t, " / ".join("%.0f" % moment(s, d, co, cab) for d in (18, 30, 45, 60, 90)), max(g.values()), z-5+5*g[z-5]/(g[z-5]-g[z]), moment(s, 1, co, cab)*1e3/s["me"]/9.81/math.radians(1)))
    s = S["full, keels down"]; print("HEEL AT WHICH A POINT GOES UNDER, full load, keels down")
    for k, y, z in (("deck edge at 6 m", 2.37, 1.52), ("cockpit rim", 1.5, 1.45), ("aft door over its sill", .43, .55), ("side window, open", 1.62, 1.566), ("battery vent at the deck", 1.85, 1.64), ("hatch over the bed", .35, 1.58)): w = [d for d in range(1, 121) if z*math.cos(math.radians(d))-y*math.sin(math.radians(d)) < level(s, d)]; print("   %-26s %s" % (k, "%d deg" % w[0] if w else "never up to 120 deg"))
