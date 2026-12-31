"""Scow loop 49: the hanging stern panel in waves (stops, self-closing catches, release from the water); deck, furniture and deck gear added up piece by piece from the drawing.
Own design, study only: NOT for construction. Run: python scow49.py. Needs scow48.py, scow45.py and the files they need, vol49.txt (sizes measured on the model of loop 48). SI units; [A] = assumed, [S] = published."""
import contextlib, io, json, math, os
import numpy as np
import scow48 as A, scow45 as F, scow18 as W
HERE = os.path.dirname(os.path.abspath(__file__)); G, RHO = 9.81, 1025.; H, B, M = F.H_, F.W_, F.PANEL
def p(*a): print(*a, flush=True)


def slam(out):
    """Panel swings shut. Angle a from shut. Water between panel and opening must get out through the closing gap; if there is none, nothing brakes it."""
    I0 = M*H*H/3; Ia = RHO*math.pi*9/128*H**4*B; out["I"] = (I0, Ia); p("STERN PANEL SWINGING SHUT: panel %.1f kg m2, water carried along %.0f [A: flat plate turning about its edge]" % (I0, Ia))
    left = math.radians(max(F.flap(.10, .10)[0], 5)); out["left"] = math.degrees(left)
    def run(head, wet, a0=math.radians(50), w0=0.):
        a, w, t, dt = a0, w0, 0., 2e-5; I = I0+(Ia if head else 0.)
        while a > math.radians(.6) and t < 20:
            drive = -RHO*G*head*B*H*H/2-M*G*H/2*math.sin(a); d = H*a; v = B*H*H/2*abs(w)/((B+H)*d*.6) if wet else 0.; brake = min(.5*RHO*v*v, 2e6)*B*H*H/2*wet; w += (drive+(brake if w < 0 else -brake))/I*dt; a += w*dt; t += dt
        return abs(w)*H, .5*I*w*w, t
    out["shut"] = {}
    for n, h, wet in (("no water about, own weight", 0., 0.), ("sea 0.3 m higher outside, water inside", .3, 1.), ("the same, water only covers a third of the panel", .3, .33), ("last 0.1 m of water leaving, panel %.0f degrees open, sea strikes" % out["left"], .3, .11), ("sea 0.3 m higher outside, cockpit empty, panel wide open", .3, 0.)): r = run(h, wet, left) if "last" in n else run(h, wet); out["shut"][n] = r; p("  %-62s edge arrives at %.2f m/s, %4.0f J, after %.1f s" % (n, *r))
    E1 = max(v[1] for n, v in out["shut"].items() if "wide open" not in n); E = max(v[1] for v in out["shut"].values()); L = B+H; k = 25e3; s = .020; cap = .5*k*s*L; F0 = k*L*math.sqrt(min(1, E/cap)); out["rubber"] = (E1, E, cap, F0, F0/(B*H)); p("  rubber D strip 50 mm along the foot and both sides, %.0f kN per metre when squeezed 20 mm [A, no maker's curve found]: takes %.0f J; own weight or the last water needs %.0f (x%.1f), the wide open case %.0f (x%.1f); greatest force %.0f kN, like %.0f kPa on the panel, which stands 70 (x%.1f)" % (k/1e3, cap, E1, cap/E1, E, cap/E, F0/1e3, F0/B/H/1e3, 70e3/(F0/B/H)))
    hard = 2*E/.004; p("  without rubber, wood on wood, 4 mm of give [A]: %.0f kN" % (hard/1e3)); out["hard"] = hard; q = max(F0, 28e3*B*H); a = 2*H*.045+B*.045; out["stop"] = 1.9e6/(q/a); p("  stops: none drawn before, the flush panel could have been pushed in through the opening; now strips 45 mm wide inside, glue %.2f MPa (x%.1f)" % (q/a/1e6, 1.9e6/(q/a)))
    f = lambda z: F.push(z, z)/F.PIN; out["open"] = {z: f(z) for z in (.05, .10, .15, .25)}; p("  catches: plain ones stay open once released, so the panel swings until somebody shuts it. Slam-shut latches close again by themselves; each still lets go at 236 N. The panel is held open only while water stands inside:", {k: round(v) for k, v in out["open"].items()}, "N at the foot")
    P0 = M*G/2*.3; w = math.sqrt(M*G*H/I0); out["drop"] = (2*P0, w*H, M*G*H/2); p("RELEASE FROM THE WATER: both top pins need %.0f N with friction 0.3, say 100 N at the handle with its cable; the panel then falls with %.1f m/s at its edge, %.0f J, onto whoever pulled. Damper: %.0f N over 0.15 m of arm lowers it in about %.0f s; handle 0.3 m outside the path of the panel" % (2*P0, w*H, M*G*H/2, M*G*H/2/.15, (math.pi/2)/.5))


def weights(out):
    v = {l[13:53].strip(): (float(l[57:66]), float(l[76:83])) for l in open(os.path.join(HERE, "vol49.txt"))}; ply = lambda t, coat: t*500*1.10+coat; S, sk, pa = [], 1.32, .7
    g = lambda grp, n, old, new, src, x, z: S.append((grp, n, old, new, src, x, z)); L = {q[1]: q for q in out["it"]}; o = lambda *n: sum(float(L[k][2]) for k in n)
    a = v["deck"][1]; g("deck", "deck skin", 21.8*8.02-12.5, a*ply(.012, sk+pa)-6.8*.003*550, "%.1f m2, 12 mm, foredeck 9; glass and paint 2 kg/m2" % a, 5.9, 1.51)
    a = v["cockpit floor"][0]/12; g("deck", "cockpit floor", o("cockpit floor", "less: floor cut away under the gratings"), a*ply(.012, sk+pa), "%.1f m2, 12 mm; bearers are in loop 33" % a, 10.1, .34)
    a = v["cockpit side 1"][1]; g("deck", "cockpit sides", o("cockpit sides", "cut: Cockpit sides (had no uprights)"), a*ply(.009, sk+pa)+16*.9*.045*.045*550, "%.1f m2, 9 mm, 16 uprights" % a, 10.1, .9)
    a = 2*(1.75*.545+1.75*.45+2*.545*.45); g("deck", "cockpit seats", 28.8, a*ply(.009, 1.4), "%.1f m2, 9 mm" % a, 9.6, .7)
    a = v["saloon floor"][0]/25; m = .95*a/.40; g("deck", "saloon floor, 12 mm", 154.8-17*.006*500, a*ply(.012, 1.5), "%.1f m2; sealed and varnished 1.5 kg/m2" % a, 6.24, .32); g("deck", "bearers of the saloon floor, never on the list", 0., m*.045*.07*520*1.1, "45 x 70 mm every 0.40 m, %.0f m; length measured on the model" % m, 6.24, .28); g("deck", "cabin floors, step", 27., 3.3*ply(.012, 1.5), "3.3 m2", 3.7, -.12); out["floor"] = (a, m)
    fu = lambda t=.006: t*550+1.2
    for n, old, new, s, x, z in (("bed base, headboard, lockers, cupboards", 46.8, (2.97+4.4+3.0)*fu()+1.68*fu()+5, "12.1 m2 of 6 mm on battens, slats 5 kg", 2.5, .35), ("mattress, pillows", 19., .476*36+2, "foam 36 kg/m3 [A]", 2.5, .28), ("sofa, base and cushions", 21.45, 2.6*fu()+.32*35+3, "2.6 m2; cushions 0.32 m3", 6.8, .75), ("table", 16.9, 1.35*6.5+6.5, "foam core, aluminium leg", 6.5, .95), ("galley cabinet and worktop", 46.8, 5.9*fu()+1.62*(.018*550+1.2), "5.9 m2 of 6 mm, 1.6 m2 worktop 18 mm", 6.83, .85), ("helm seat, console, wheel", 33.8, (1.37+2.2)*fu()+2.5+6+3+2.5, "sprung foot 6, wheel 3, trim [A]", 4.95, 1.), ("toilet room lining, tray, basin", 19.5, 5+5*1.6+5, "[A]", 5., .9), ("linings of roof and sides", 48.75, 23*2.0, "23 m2 at 2 kg [A]", 6., 1.8), ("drawers, latches, trim", 26., 13+2.5+6+2, "10 drawers [A]", 5.5, .8)): g("furniture", n, old, new, s, x, z)
    ro = {"12 mm": (181, .111), "10 mm": (87, .0747), "8 mm": (25, .048)}; rope = sum(a*b for a, b in ro.values()); old = o("winches, clutches, ropes, trays, hatches, rails, cleats", "less: lighter deck gear", "less: two sheet winches and their bases", "less: two consoles, strips and knees", "two pads, turning blocks", "mainsheet longer, four blocks under the hardtop")
    dg = [("two winches size 40, handles", 2*3.8+1.2, "S"), ("four triple clutches", 4*.68, "S"), ("ropes, 293 m", rope, "S"), ("four deck hatches", 10.6+3*7.8, "S"), ("blocks at the roof edge, mast, boom", 12*.35+8*.45+6*.5, "A"), ("jib track across the cabin, cars", 7.2, "A"), ("covers of the ropes on the roof", 6.4, "A"), ("handrails", 10., "A"), ("six cleats, fairleads", 7., "A"), ("rubbing strip, 24 m", 12., "A"), ("pads, bolts, sealant", 13., "A"), ("stern eyes, small parts", 3., "A")]
    out["gear"] = dg; g("deck gear", "winches, ropes, hatches, cleats, handrails", old, sum(q[1] for q in dg), "%.0f%% from published weights" % (100*sum(q[1] for q in dg if q[2] == "S")/sum(q[1] for q in dg)), 6.2, 1.8)
    g("deck gear", "harness lines, already in the safety gear", 4., 0., "counted twice in loop 48", 5., 1.6); g("systems", "extinguishers, already in 'fire gear'", 10., 0., "counted twice in loop 48", 6.5, .9); g("deck gear", "guard rails", 51., 14*(.75*1.49+.9)+3.4*2*.69+4*.72*1.49+44*.1+3+14*.2*.2*.018*550+4, "from the drawing of loop 48", 4.6, 1.85)
    p("DECK, FURNITURE, DECK GEAR: list against the drawing, kg before growth")
    for grp in ("deck", "furniture", "deck gear", "systems"): q = [s for s in S if s[0] == grp]; [p("  %-48s list %5.1f, counted %5.1f  %+6.1f  %s" % (s[1], s[2], s[3], s[3]-s[2], s[4])) for s in q]; p("  %s together: %.0f -> %.0f" % (grp.upper(), sum(s[2] for s in q), sum(s[3] for s in q)))
    p("  deck gear in detail:", "; ".join("%s %.1f [%s]" % q for q in dg)); out["S"] = S
    x12 = 3.0; x9 = x12*(9/12.)**2*(.40-.045)/(.30-.030); m9 = .95*a/.30; M_ = max(7e3*.30*1.1**2/8, 1.5e3*1.1/4); Zb = .030*.060**2/6; xb = 45e6/(M_/Zb); xo = 45e6/(max(7e3*.4*1.1**2/8, 1.5e3*1.1/4)/(.045*.07**2/6))
    save = a*.003*550+m*.045*.07*572-m9*.030*.060*572; out["cut"] = (save, x9, xb, m9); p("SALOON FLOOR, better design: 9 mm on bearers 30 x 60 mm every 0.30 m instead of 12 mm on 45 x 70 every 0.40: person on one heel x%.1f to x%.1f (needs 2), bearers x%.1f to x%.1f with a person in the middle of 1.1 m (fir 45 MPa [A]), water from below x%.0f; saves %.0f kg" % (x12, x9, xo, xb, 9.2*(9/12.)**2*(.355/.255)**2, save))


def total(out):
    r = []
    for n, l in (("LOOP 48", []), ("counted from the drawing", [(s[0], "loop 49: "+s[1], s[3]-s[2], s[5], 0, s[6]) for s in out["S"]]), ("LOOP 49, with the lighter floor and the panel's parts", [(s[0], "loop 49: "+s[1], s[3]-s[2], s[5], 0, s[6]) for s in out["S"]]+[("deck", "lighter saloon floor", -out["cut"][0], 6.24, 0, .3), ("hull", "stops, rubber, latches, damper, handle of the stern panel", 5.5, 11.9, 0, .8)])):
        s = W.float_(*W.total(out["it"]+l)); W.show(n, s); r.append((n, s))
    s = r[-1][1]; it = out["it"]+[("x", "", 0, 0, 0, 0)]; out["res"] = {n: q["m"] for n, q in r}; out["gz"] = {str(k): float(v) for k, v in s["gz"].items()}; out["trim"] = (s["bow"], s["stern"]); L = out["it"]+[(q[0], "", q[3]-q[2], 0, 0, 0) for q in out["S"]]+[("deck", "", -out["cut"][0], 0, 0, 0), ("hull", "", 5.5, 0, 0, 0)]; gr = {}
    for q in L: gr[q[0]] = gr.get(q[0], 0)+float(q[2])
    out["groups"] = gr; p("  groups before growth:", {k: round(v) for k, v in sorted(gr.items(), key=lambda q: -q[1])})


def report():
    out = {}
    with contextlib.redirect_stdout(io.StringIO()): _, out["it"] = A.state({})
    slam(out); weights(out); total(out); del out["it"]; json.dump(out, open(os.path.join(HERE, "scow49_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
