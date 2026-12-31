"""Scow loop 50: small items. Hatches and pads for the steering sheaves; hardtop where its two angles bolt on; repeated loading of plywood notches, bow plates and rudder shaft; flaps on the cockpit outlets; heat and damp of the drives.
Own design, study only: NOT for construction. Run: python scow50.py. Needs scow49.py, scow48.py and the files they need. SI units; [A] = assumed, [S] = published."""
import contextlib, io, json, math, os
import numpy as np
import scow48 as A, scow18 as W
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO, WAVES = 9.81, 1025., 10.8e6
def p(*a): print(*a, flush=True)


def spectrum(s1, life, n=20000):
    """Damage when the load ranges follow the straight-line spectrum of waves: WAVES loads in the life, the largest once. life(s) = loads to failure at size s."""
    s = np.linspace(s1/n, s1, n); f = WAVES*math.log(WAVES)/s1*np.exp(-s*math.log(WAVES)/s1); g = f/life(s); return float(((g[1:]+g[:-1])/2*np.diff(s)).sum())


def wood(out):
    """Loads to failure N at a stress S (share of the strength): S = 1 - 0.1 log10 N [A]; harsher than the tests found."""
    life = lambda s: 10**((1-s)/.1); p("PLYWOOD, %.1f million waves in 30 years [A, loop 20]. Loads to failure at 80, 50 and 30%% of the strength: %.0f, %.0f, %.0f [A]" % (WAVES/1e6, life(.8), life(.5), life(.3))); out["wood"] = []
    for n, x, k in (("frame notch, corner left sharp", 2.0, 2.4), ("frame notch, corner rounded to 15 mm", 2.0, 1.5), ("frame notch, corner rounded to 15 mm, wet wood", 2.0*.75, 1.5), ("end of a 12 mm frame layer, cut square", 2.0, 2.0), ("end of a 12 mm frame layer, tapered over 100 mm", 2.0, 1.2), ("webs of the forestay in the bow, glue", 2.0, 1.2), ("keel case web, taped joint at 5.39 m", 3.8, 1.5)):
        D = spectrum(k/x, life); out["wood"].append((n, x, k, D)); p("  %-52s strength / load %.1f, local peak %.1f [A]: damage %.3f%s" % (n, x, k, D, "  <-- over 0.5" if D > .5 else ""))


def metal(out):
    out["metal"] = []; p("METAL, same waves; salt water halves the life [A]; damage must stay under 0.5")
    def life(cat, m1, c=1.):                                       # range at 2 million loads, slope; no lower limit in salt water
        return lambda s: 2e6*(cat*1e6/np.maximum(s, 1.))**m1/2.
    f = 37.1e3/2/((.060-.021)*.006); b = 37.1e3/2/(.020*.006); s1 = 8.3e3*1.10*(.130/2)/(math.pi/64*(.130**4-.094**4))
    for n, r, c, m in (("bow plates at the 20 mm pin, steel", f*(39-9)/39, 71, 3.), ("bow plates at the bolt holes, steel", f*.8*(39-9)/39, 90, 3.), ("rudder shaft, plain tube, aluminium", 2*s1, 63, 4.), ("rudder shaft with a weld at the lower bearing", 2*s1, 36, 3.4), ("the same weld 0.3 m further down, at the head", 2*s1*.80/1.10, 36, 3.4)): D = spectrum(r, life(c, m)); out["metal"].append((n, r/1e6, D)); p("  %-50s largest range %3.0f MPa, class %d [A]: damage %.2f%s" % (n, r/1e6, c, D, "  <-- over 0.5" if D > .5 else ""))
    p("  rudder: largest load that keeps coming back 8.3 kN each way (stall at 10 kn), arm 1.10 m as in loop 28; the 16 kN of loop 28 is a single event; pin pressure in the bow plate %.0f MPa" % (b/1e6))


def hardtop(out):
    """13.4 kN fore and aft at each angle, from 10.5 kN of sideways mainsheet acting 2.5 m behind the joint, and a quarter of the 10.5 on each bolt pair."""
    E, F = 13.4e3, 10.5e3; b = math.hypot(E/4, F/8); d, dw = .010, .040; out["top"] = []; p("HARDTOP AT ITS TWO ANGLES: %.1f kN on each of four M10 bolts, in the plane of the panel (loop 30 wrote 'up or down': wrong, they pull fore and aft)" % (b/1e3))
    for n, t, cr, sh in (("foam core, skins 4 mm, no block", .008, 30e6, 6e6), ("timber band as in loop 33, grain across the pull", .042, 8e6, 1.5e6), ("block of plywood 40 mm, 300 x 250 mm, instead of the foam", .048, 30e6, 6e6)):
        x1 = cr/(b/(d*t)); x2 = sh/(b/(2*.050*t)); out["top"].append((n, x1, x2)); p("  %-58s hole crushed x%.1f, bolt torn out of the edge, 50 mm, x%.1f" % (n, x1, x2))
    g = 1.9e6/(E/(2*.30*.25)); s = 33.6e6*.5/(E/(.25*.008)); up = .5*1.225*(50*.514)**2*1.2*8.5/2/4; w = 6e6/(up/(math.pi*dw*.048)); out["topx"] = (g, s, w); p("  block: glue to the skins x%.0f, skins behind it x%.1f, wind of 50 kn pulling the bolts through x%.0f" % (g, s, w))


def sheaves(out):
    F = 9.9e3; out["sh"] = []; p("BRACKETS OF THE STEERING SHEAVES, %.1f kN at a quarter turn (one rudder doing all, 14 kn)" % (F/1e3))
    for n, k, d, t in (("two M10 into the 9 mm cockpit side", 2, .010, .009), ("four M8 through the side and an 18 mm pad", 4, .008, .027)): x = 30e6/(F/k/(d*t)); out["sh"].append((n, x)); p("  %-46s hole crushed x%.1f" % (n, x))
    x = 1.9e6/(F/(.18*.18)); out["pad"] = x; p("  pad 180 x 180 mm glued: x%.1f" % x); q = 11e3*.30*.40; M = .0479*11e3*.36**2*1.6; s = 33.6e6/(6*M/.012**2); out["hatch"] = (q, s); p("  hatches 300 x 400 mm on the cockpit face, 60 mm larger than the hole: a full cockpit presses them shut with %.1f kN; 12 mm lid x%.0f" % (q/1e3, s))


def flaps(out):
    b, h, t = .452, .070, .004; p("FLAPS on the three outlets, rubber %.0f mm, hung from the top edge outside" % (t*1e3)); out["flap"] = []
    for n, q in (("sea 0.3 m above the outlet", .3*RHO*G), ("wave slap 20 kPa [A]", 20e3)):
        for l, k in ((h, "no bar"), (h/2, "bar along the middle")): s = q*l*l/8*6/t**2; out["flap"].append((n, k, s/1e6, 8e6/s)); p("  %-28s %-22s %.2f MPa of 8 [A]: x%.1f" % (n, k, s/1e6, 8e6/s))
    a0 = .177+.078; a1 = .177*.80+.078*.80; out["drain"] = (8.5*a0/a1, 17.5*a0/a1); p("  flaps take about a fifth of the flow [A]: half of a full cockpit gone in %.1f s, not 8.5, with the panel shut; 3.5 as before if it opens" % (8.5*a0/a1)); v = .6*.033*math.sqrt(2*G*.3); out["leak"] = v*60; p("  one flap lost: %.1f m3 a minute comes in while the sea stands 0.3 m above the outlet; it stays in the channel while the boat is upright and the floor above the sea" % (v*60))


def heat(out):
    P, eta = 12e3, .90; L = P*(1-eta); vol, area, U = 5., 16., 3.; out["heat"] = []; p("DRIVES: %.0f kW each for hours; %.0f%% lost [A] = %.1f kW of heat a drive. The makers' liquid cooling takes it to the sea; a tenth to a fifth stays in the space [A]" % (P/1e3, 100*(1-eta), L/1e3))
    for n, q, fl in (("cooling works, space shut", 2*L*.2, 0.), ("cooling works, fan 60 m3/h", 2*L*.2, 60.), ("cooling of one drive fails, space shut", L*.8+L*.2, 0.), ("cooling of one drive fails, fan", L*1.0, 60.)): dT = q/(U*area+fl/3600*1.2*1005); out["heat"].append((n, q, dT)); p("  %-42s %4.0f W: %2.0f degrees above the air outside, %2.0f on a 33 degree day" % (n, q, dT, 33+dT))
    v = 60/3600/(math.pi/4*.075**2); out["duct"] = v; p("  the two 75 mm pipes of loop 42 are already there: port one becomes the inlet, starboard the outlet with a fan; air at %.1f m/s, %.0f changes an hour of %.0f m3 [A]; space shared under the cockpit floor" % (v, 60/vol, vol))


KG = [("hull", "hatches and pads for the steering sheaves", 4*(.36*.46*.012*550+.6)+2*.7+20*.18*.18*.018*550, 10.95, .5), ("cabin", "plywood blocks in the hardtop at the angles", 2*.30*.25*.040*(550-80), 8.45, 2.5), ("hull", "flaps on the outlets", .9, 11.95, .3), ("systems", "fan, heat and damp alarms for the drives", 1.2, 9.8, .6)]


def weight(out):
    import scow49 as F
    o = json.load(open(os.path.join(HERE, "scow49_out.json"))); r = {}
    with contextlib.redirect_stdout(io.StringIO()): _, it = A.state({})
    add = [(s[0], "loop 49: "+s[1], s[3]-s[2], s[5], 0, s[6]) for s in o["S"]]+[("deck", "lighter saloon floor", -o["cut"][0], 6.24, 0, .3), ("hull", "parts of the stern panel", 5.5, 11.9, 0, .8)]; new = [(g, n, k, x, 0, z) for g, n, k, x, z in KG]
    p("ADDED, kg before growth:", "; ".join("%s %.1f" % (q[1], q[2]) for q in KG), "together %.1f" % sum(q[2] for q in KG))
    for n, l in (("LOOP 49", it+add), ("LOOP 50", it+add+new)): s = W.float_(*W.total(l)); W.show(n, s); r[n] = s["m"]
    out["res"] = r; out["gz"] = {str(k): float(v) for k, v in s["gz"].items()}


def report():
    out = {}; sheaves(out); hardtop(out); wood(out); metal(out); flaps(out); heat(out); weight(out); json.dump(out, open(os.path.join(HERE, "scow50_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
