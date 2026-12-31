"""Scow loop 44: rudders linked by cable; platform that drops open when the cockpit fills, with a net in front of it; all lines to the end of the cabin with one winch a side.
Design study, NOT for construction. [A] = assumed, [S] = published. x = strength divided by load."""
import contextlib, io, json, math, os
import numpy as np
import scow40 as F, scow43 as K, scow33 as V
HERE = os.path.dirname(os.path.abspath(__file__)); p = print; G, RHO, pi = 9.81, 1025., math.pi
W_, FLOOR, TOP = 1.66, .352, 1.25; H_ = TOP-FLOOR; PANEL = 26.                                       # platform opening; panel weight, kg


# ---------------------------------------------------------------- draining through the dropped platform
def hold(h, w=W_): return RHO*G*w*h**3/6                                     # turning moment of water h deep about the hinge at the floor


def drain(out):
    b = F.boat(); lev = np.array([.02, .1, .2, .3, .42, .55, .7, .85]); T = [F.solve(b, [], 0., None, float(d), (1.25, .8)) for d in lev]; Vv = np.array([k["water"]/RHO for k in T]); hd = np.array([k["head"] for k in T]); ins = np.array([k["inside"] for k in T]); A0, Ad = .177, .078; out["drain"] = {}
    p("COCKPIT FULL, %.1f t. Level inside above the floor at the transom %.2f m; the sea outside stands %.2f m %s the floor there" % (Vv[-1]*1.025, ins[-1]-.35, abs(ins[-1]-hd[-1]-.35), "above" if ins[-1]-hd[-1] > .35 else "below"))
    def run(net, trig, slots=1., delay=1.):
        v, t, op, H = Vv[-1], 0., None, [(0., Vv[-1])]
        while v > .3 and t < 600:
            h = max(float(np.interp(v, Vv, hd)), 0.); z = max(float(np.interp(v, Vv, ins))-.35, 0.)
            if trig is not None and op is None and z >= trig: op = t
            if op is not None and t >= op+delay: d = max(z-h, 0.); e = min(h, z); q = .6*net*W_*math.sqrt(2*G*e)*(d+2/3*e)+.6*Ad*math.sqrt(2*G*(h+.04))      # upper part falls freely, lower part runs out under the level of the sea
            else: q = .6*slots*(A0*math.sqrt(2*G*h)+Ad*math.sqrt(2*G*(h+.04)))
            v -= max(q, 1e-5)*.05; t += .05; H.append((t, v))
        half = next(a for a, c in H if c < Vv[-1]/2); return t, half, H[::max(1, len(H)//150)]
    for n, a in (("platform stays shut, slots and outlets", (0., None)), ("platform drops by itself, no net", (1., .40)), ("platform drops, net in front, clean", (.85, .40)), ("platform drops, net half covered by cushions and rope", (.42, .40)), ("platform jammed, slots half blocked", (0., None, .5))): r = run(*a); out["drain"][n] = r; p("  %-56s half gone in %4.1f s, down to 0.3 t in %4.1f s" % (n, r[1], r[0]))


def release(out):
    p("RELEASE. Water inside pushes the panel outward, the sea outside pushes it shut against its stops, so it works as a one-way valve"); out["rel"] = {}
    for h in (.2, .3, .4, .5, .7, .9): M = hold(h); out["rel"][h] = M/H_; p("  water %.1f m deep at the transom: %4.0f N at the top edge of the panel" % (h, M/H_))
    pitch = PANEL*G*H_/2*math.sin(math.radians(20)); heel = .25; p("  not to open by accident: the panel's own weight with the stern 20 degrees down asks %.0f N; so two spring catches of 100 N each, set for 0.40 m of water (%.0f N)" % (pitch/H_, hold(.4)/H_)); p("  a person leaning on it with 200 N or more also opens it: hence the net")
    E = PANEL*G*H_/2+hold(.9)*math.radians(30); L = math.hypot(H_, 1.05)
    for n, k, B in (("Dyneema 6 mm", 30e3/(.035*L), 30e3), ("nylon 12 mm", 9e3/(.15*L), 30e3)): f = math.sqrt(2*k*E/2); p("  the falling panel and the water behind it carry up to %.1f kJ [A: full water pressure over the first 30 degrees]; two ropes of %s stop it with %.1f kN each, x%.1f" % (E/1e3, n, f/1e3, B/f)); out["rope "+n] = B/f
    p("  to pull it shut again: %.0f N on a rope to the rail, by one person" % (PANEL*G*H_/2/(H_*math.sin(math.radians(49)))))


def net(out):
    m, v, s = 100., 3., .25; Fp = 2*.5*m*v*v/s; Ten = Fp*W_/(4*s); a = .5; n = a/.030; one = 220*G; p("NET: a person of 100 kg thrown against it at 3 m/s [A], net gives 0.25 m: %.1f kN; pull along the net %.1f kN over %.0f meshes of 220 kg [S]: x%.1f; %.2f kg of net" % (Fp/1e3, Ten/1e3, n, n*one/Ten, 1.05*W_*.625)); Mp = Ten/2*1.05/4*1.0; out["net"] = n*one/Ten
    p("  side post 70 x 90 mm with that pull in the middle: x%.1f" % (V.FIR/(Ten*1.05/4/(.09*.07**2/6)))); p("  tailgate net 52 x 17 inch = %.2f x %.2f m against an opening of %.2f x %.2f m" % (52*.0254, 17*.0254, W_, 1.05))


# ---------------------------------------------------------------- cable
def cable(out):
    J = json.load(open(os.path.join(HERE, "scow28_out.json")))["loads"]; Tw, Tn = J["14"]["T"]*1.2, J["7"]["T"]*.25; Rq = .25; F0, Fn = Tw/Rq, Tn/Rq; ls = .02/90
    A_ = [("rudder side, rail height to floor", 60), ("into the crossing", 60)]; run_a = 2*(60+60)+2*(90+90+180); run_b = 2*(180+60+60); eff = lambda d: (1-.02)**(d/90)
    half_a = 60+60+90+90+180; L_a = 2*(.59+.78+1.47+2*1.05); L_b = 2*(.30+.80+.78+1.47); p("CABLE: quadrant %.2f m radius on each rudder shaft, two runs across under the floor. Forward run %.1f m, over both wheels; after run %.1f m" % (Rq, L_a, L_b)); worst = F0/eff(run_a/2+120)
    EA = 90e9*pi/4*.00635**2*.55*1.0; BL = 28.5e3; pre = .5*F0; p("  pull at 14 kn, one rudder doing all: %.1f kN at that rudder, %.1f kN where it enters the wheel after friction (2%% for each quarter turn [A]); 1/4 inch 7x19 stainless, 28 kN [A]: x%.1f; normal steering %.2f kN" % (F0/1e3, worst/1e3, BL/worst, Fn/1e3))
    st = lambda f: math.degrees(f*(L_b)/(EA*2)/Rq); p("  stretch between the rudders: %.1f degrees at worst, %.2f normally, when both runs are kept tight with %.1f kN at the dock (tube: 5.7 and 0.3)" % (st(F0), st(Fn), pre/1e3)); p("  loss by friction from a wheel to the far rudder about %.0f%%" % (100*(1-eff(run_a/2+120))))
    p("  sheaves 100 mm = %.0f times the wire; load on one at a quarter turn %.1f kN" % (100/6.35, math.sqrt(2)*(F0+pre)/1e3)); p("  hand on a cockpit wheel as in loop 28: 2.0 turns, 22 N normally / %.2f = %.0f N" % (eff(run_a/2+120), 22/eff(run_a/2+120)))
    KGc = {"wire 16 m at 0.17 kg": (L_a+L_b)*.17, "two quadrants": 2*2.2, "ten sheaves with brackets, four foot sheaves": 10*.45+4*.35, "tighteners, ends, guards": 1.5}; out["cable_kg"] = KGc; old = sum(v for k, v in json.load(open(os.path.join(HERE, "scow43_out.json")))["steer_kg"].items() if v > 0); p("  weight:", {k: round(v, 1) for k, v in KGc.items()}, "%.1f kg; tube with its rods and wires %.1f" % (sum(KGc.values()), old)); out["cable"] = dict(x=BL/worst, st=st(F0), stn=st(Fn), loss=1-eff(run_a/2+120), kg=sum(KGc.values()), old=old)


# ---------------------------------------------------------------- lines
SIDE = {"starboard": ["main halyard", "reef 1", "reef 2", "reef 3", "vang", "mainsheet, starboard end"], "port": ["jib furler", "jib sheet", "jib halyard", "preventer 1", "preventer 2", "mainsheet, port end"]}


def lines(out):
    roof, floor, hard = 2.44, .35, 2.482; p("LINES. The cabin roof is %.2f m above the cockpit floor and the hardtop starts %.0f mm above it: nobody can reach a cleat or turn a handle on top" % (roof-floor, (hard-roof)*1e3)); p("  so: turning blocks at the roof edge; cleats on the end wall just below it, %.2f m above the cockpit floor; one winch a side below them at %.2f m" % (2.02-floor, 1.62-floor))
    for n, l in SIDE.items(): p("  %-9s %d lines, %.0f mm wide at 40 mm each: %s" % (n, len(l), 40*len(l), ", ".join(l)))
    ms = 760.*G; n = 6; e = .95; pull = ms/sum(e**k for k in range(1, n+1)); hand = lambda f: f/(39.9*.65); jib = 290*G; p("  mainsheet %.1f kN; six parts with 5%% loss at each block [A]: %.2f kN on the rope; handle of a size 40 winch %.0f N; jib sheet %.1f kN, handle %.0f N; winch rated 8.3 kN [S], reefing or halyard 5 kN [A]" % (ms/1e3, pull/1e3, hand(pull), jib/1e3, hand(jib)))
    tail = pull/math.exp(.12*2*pi*3); p("  three turns on the drum leave %.0f N on the tail: led back to a cam cleat by the wheel, the helmsman frees the mainsheet with a flick" % tail); out["tail"] = tail; out["ms"] = pull
    M = 5e3*.10+10e3*.05; Z = .30*.012*.040; p("  wall behind: 18 mm pad 0.30 x 0.60 m inside; winch 5 kN and cleats 10 kN [A] bend it with %.1f kNm: x%.1f; glue x%.0f" % (M/1e3, V.PLY/(M/Z), 1.9e6/(15e3/(.30*.60)))); out["pad"] = V.PLY/(M/Z)
    out["line_kg"] = {"less: two sheet winches and their bases": -16., "less: two consoles, strips and knees": -(11.3+3.0), "two pads, turning blocks": 3.6+1.8, "mainsheet longer, four blocks under the hardtop": 2.4}; p("  weight:", out["line_kg"], "%.1f kg" % sum(out["line_kg"].values()))


def weight(out):
    import inspect
    o43 = json.load(open(os.path.join(HERE, "scow43_out.json"))); src = inspect.getsource(K.weight); a = "    p(\"WEIGHT\"); one"; assert src.count(a) == 1; src = src.replace(a, "    KEEP.update(base=base+a+c, mv=mv, Z=Z); return\n"+a); keep = {}; ns = dict(vars(K), KEEP=keep, CUT=o43["cuts"]); exec(src, ns)
    with contextlib.redirect_stdout(io.StringIO()): ns["weight"](dict(steer_kg=o43["steer_kg"], plat_kg=o43["plat_kg"]))
    b, Z = keep["base"], keep["Z"]; c = [("rudders", "cable instead of tube", out["cable"]["kg"]-out["cable"]["old"], 11.0, 0, .5)]; l = [("deck gear", k, v, 10.6 if "sheet winches" in k else 8.6, 0, 1.6) for k, v in out["line_kg"].items()]; n = [("hull", "net, spring catches, nylon ropes", 1.2+1.0+.8, 11.85, 0, .9)]; out["res"] = {}
    p("WEIGHT")
    for nm, q in (("LOOP 43", b), ("LOOP 44", b+c+l+n), ("LOOP 44, stores moved forward", b+c+l+n+keep["mv"])):
        f = io.StringIO()
        with contextlib.redirect_stdout(f): s = Z.show2(nm, q)
        p(f.getvalue().strip()); out["res"][nm] = float(s["m"])
    p("  cable %+.1f, lines %+.1f, net %+.1f kg" % (c[0][2], sum(k[2] for k in l), n[0][2]))


def report():
    out = {}; drain(out); release(out); net(out); cable(out); lines(out); weight(out); json.dump(out, open(os.path.join(HERE, "scow44_out.json"), "w"), default=float); return out


if __name__ == "__main__": report()
