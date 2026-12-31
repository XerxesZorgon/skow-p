"""Scow loop 20: keel gear joints, buckling and weld fatigue; the Great Loop without a diesel; motoring into wind.
Own design, study only: NOT for construction. Run: python scow20.py. Needs scow19.py and the files it needs. SI units; [A] = assumed, [S] = published."""
import json, math, os
import numpy as np
import scow19 as L, scow18 as W, scow9 as K9
G, RHO, KN, E, NU, FY = 9.81, 1025., .514444, 200e9, .3, 460e6
FACE, STEP, WEB = .008, .95, .036                      # faces of the fin box beyond the step; distance of the step from the pivot; floor frame web within 0.5 m of the case, m


# ---------------------------------------------------------------- BUCKLING
def buckle(t, b):
    """Stress at which a steel face plate between two webs buckles; Johnson's correction near yield."""
    s = 4*math.pi**2*E/(12*(1-NU**2))*(t/b)**2; return s, s if s < FY/2 else FY*(1-FY/4/s)


# ---------------------------------------------------------------- FATIGUE
def damage(rng, fat, n, sea=2.0, h=1.0):
    """Miner's sum. rng = largest stress range in n waves, ranges follow a Weibull law with shape h [A]; one slope m = 3 for all ranges (safe side); sea = life divided by this for salt water [A]."""
    return sea*n/2e6*(rng/math.log(n)**(1/h)/fat)**3*math.gamma(1+3/h)


HOURS, WAVE = 15000., 5.                                # hours under sail or in waves in the boat's life (30 years at 500 h) [A]; seconds per wave
N = HOURS*3600/WAVE


# ---------------------------------------------------------------- GREAT LOOP
RIVER = [("Mississippi, Alton to Cairo", 202.5/1.15078, 2.5), ("Ohio, Cairo to Paducah", 46/1.15078, -1.5)]       # nautical miles [S]; current along the way, kn [A]


def power(w, kn, wind=0., wave=1.):
    """Battery power, kW: calm power of loop 19, plus air drag of a head wind (kn) and a factor on water drag for waves [A]."""
    V = kn*KN; p0 = L.motor(w, kn); a0 = .5*1.225*V*V*14*.9; a = .5*1.225*(V+wind*KN)**2*14*.9; return ((p0*.5e3/V-a0)*wave+a)*V/.5/1e3


def river(w, kn, cap, house=4.5, sun=.8*L.SUN, hours=8.):
    """Alton to Paducah with no shore power, mast down: energy to the propeller, days under way, days of waiting for sun."""
    P = power(w, kn); t = sum(d/(kn+c) for _, d, c in RIVER); need = P*t; days = t/hours; have = cap*L.USE; wait = max(0., (need-have-days*(sun-house))/(sun-house)); return dict(P=P, h=t, need=need, days=days, wait=wait, total=days+wait)


# ---------------------------------------------------------------- REPORT
def report():
    import scow14 as M; W.Q_["wp"] = M.waterplane(); W.setup(); p = print; b, w = W.Q_["b"], W.Q_["w"]; k = K9.K; out = {}
    f = W.float_(*W.total(W.items())); w8 = dict(w, m=f["m"], me=f["me"], ke=f["ke"], xe=f["xe"]); q, rm = K9.keel_cases(b, w8); P = {n: K9.keel_check(c) for n, c in q.items()}; c = P["tip stuck, boat pushed sideways"]; side = q["tip stuck, boat pushed sideways"][0]
    M, top, low = c["M"], c["top"], c["low"]; p("WORST CASE, tip stuck and boat pushed sideways: %.0f kN at the tip, %.0f kNm at the skin, pads %.0f kN at the top and %.0f kN at the skin" % (side/1e3, M/1e3, top/1e3, low/1e3))
    wd, d, t, tw = k["box"]; bb = wd-2*tw; Z = lambda t_: K9.box_section(wd, d, t_, tw)[0]; m_ = side*(k["end"]-STEP)
    p("BUCKLING of the fin box faces, %.0f mm between webs" % (bb*1e3)); out["buckle"] = []
    for n, tt, mm in (("10 mm at the skin", t, M), ("6.5 mm at the step (loop 19)", .0065, m_), ("%.0f mm at the step (now)" % (FACE*1e3), FACE, m_)):
        e, j = buckle(tt, bb); s = mm/Z(tt); out["buckle"].append((n, s/1e6, j/1e6)); p("  %-30s stress %.0f MPa, buckles at %.0f (thin plate formula %.0f): x%.2f" % (n, s/1e6, j/1e6, e/1e6, j/s))
    s_sail = P["sailing, one keel takes all, x2"]["M"]; out["fat"] = []; p("FATIGUE, %.1f million waves; largest range in the life = +-(one keel takes all, x2); damage must stay under 0.5" % (N/1e6))
    ms = 14e3*2*(1.27-STEP)
    for n, r, fat in (("skin, plate with only lengthwise welds, ground (class 90)", 2*s_sail/Z(t), 90), ("skin, with any crosswise fillet weld (class 63)", 2*s_sail/Z(t), 63), ("step in the faces, butt weld, ground (class 80)", 2*ms/Z(FACE), 80), ("head plates to box, crosswise fillet (class 63)", 2*s_sail/(.66*.008*.092), 63), ("same, head plates 12 mm", 2*s_sail/(.66*.012*.088), 63), ("same, 8 mm plates slotted in, lengthwise welds (class 71)", 2*s_sail/(.66*.008*.092), 71)):
        D = damage(r/1e6, fat, N); out["fat"].append((n, r/1e6, D)); p("  %-60s range %.0f MPa, damage %.2f" % (n, r/1e6, D))
    p("JOINTS between keel gear and hull"); J = []
    J.append(("edge of the slot, crushing: 18 mm bottom alone", low/(.33*.018)/1e6, 20.)); J.append(("same with 36 mm of doubler round the pivot", low/(.33*.054)/1e6, 20.))
    fr = top/2; J.append(("frame web near the case, 24 mm, shear", fr/(.6*.024)/1e6, 8.)); J.append(("same, 36 mm within 0.5 m of the case", fr/(.6*WEB)/1e6, 8.))
    fl = fr/.6; J.append(("frame to bottom, glue under 75 mm glass tape both sides, shear", fl/(2*.075)/1e6, 4.)); J.append(("same, glass itself, 3 mm a side at 45 degrees, shear", fl/(2*.003)/1e6, 90.))
    J.append(("strap over the slot, 120 x 6 mm steel, tension", fr/(.12*.006)/1e6, 460.)); J.append(("strap to frame flange, 400 mm lap, glue shear on 90 mm", fr/(.4*.09)/1e6, 4.)); J.append(("same, the 90 mm lap allowed in loop 19", fr/(.09*.09)/1e6, 4.))
    tie = low/2; J.append(("shaft as tie between the case walls, tension", tie/(math.pi/4*(.1**2-.06**2))/1e6, 460.)); J.append(("bolts of each bearing block, 8 x M12", tie/(8*84e-6)/1e6, 450.)); g = P["grounding, keel swings back"]["pin"]; J.append(("bearing block to case wall in a grounding, glue 200 x 300 mm", g/2/(.2*.3)/1e6, 4.)); dr = P["dropped on one tip, x1.5"]["pin"]; J.append(("same, boat dropped on one keel", dr/2/(.2*.3)/1e6, 4.))
    pr = 20e3; J.append(("foot of the case wall, 20 kPa inside, glass tape tension", pr*.55**2/8/.034/.0015/1e6, 120.)); fk = k["lead"]*1.27*G*math.sin(math.radians(60)); J.append(("folded keel, boat heeled 60 deg, on foam: pad 300 x 60 mm", fk/(.3*.06)/1e6, 1.0)); J.append(("same, on a solid plywood strip", fk/(.3*.06)/1e6, 8.))
    for n, s, a in J: p("  %-66s %6.1f MPa, strength %.0f: x%.1f%s" % (n, s, a, a/s, "  <-- too weak" if a/s < 1.5 else ""))
    out["joints"] = J
    # ---- weight
    chk, gear = L.keel(w8); l1, l2 = STEP-.20, k["fin"]-(STEP-.20); extra = {"steel boxes in the fins": 2*7800*2*wd*(FACE-.0065)*l2, "floor frames": 4*2*.5*.6*.012*650, "keel case walls and tops": 2*(1.3*.9+.8*.6)*.018*650+2*2*2.6*.10*.031*570, "steel cradles at the pivots": 2*2*(1.05*.12*.006-.30*.0012)*7800+8}
    new = {n: (v[0], v[1]+extra.get(n, 0), v[2]) for n, v in gear.items()}; p("WEIGHT put back, kg:", {n: round(v, 1) for n, v in extra.items()}, "together %.0f" % sum(extra.values())); p("  keel gear: loop 9 %.0f, loop 19 %.0f, now %.0f" % tuple(sum(v[i] for v in s.values()) for s, i in ((gear, 0), (gear, 1), (new, 1))))
    it = L.items(new, 8); s = W.float_(*W.total(it)); W.show("LOOP 20, no diesel, 41 kWh", s); out["m"] = s["m"]; out["gear"] = {n: (gear[n][0], gear[n][1], new[n][1]) for n in gear}
    w9 = dict(w, me=s["me"], xe=s["xe"])
    p("MOTORING, battery kW and range on 33 kWh usable"); out["motor"] = {}
    for n, wind, wave in (("flat calm", 0, 1.), ("15 kn head wind, sheltered water", 15, 1.1), ("20 kn head wind, chop", 20, 1.4)):
        r = {v: power(w9, v, wind, wave) for v in (3, 4, 5, 6)}; out["motor"][n] = {v: (x, 8*L.PACK*L.USE/x*v) for v, x in r.items()}; p("  %-34s" % n, " | ".join("%d kn: %.1f kW, %.0f nm" % (v, x, 8*L.PACK*L.USE/x*v) for v, x in r.items()))
    p("GREAT LOOP, Alton to Paducah, %.0f nm, no shore power, mast down, 8 h a day, 80%% of the sun [A], 4.5 kWh a day aboard" % sum(r[1] for r in RIVER)); out["loop"] = []
    for cap in (8, 10):
        for v in (3, 3.5, 4, 5):
            r = river(w9, v, cap*L.PACK); out["loop"].append((cap*L.PACK, v, r)); p("  %.0f kWh, %.1f kn through the water: %.0f h, %.0f kWh; %.1f days under way + %.1f days waiting for sun = %.1f days" % (cap*L.PACK, v, r["h"], r["need"], r["days"], r["wait"], r["total"]))
    r = river(w9, 4, 8*L.PACK); p("  fastest mix: 3 kn down the Mississippi, 4 kn up the Ohio"); t1, t2 = RIVER[0][1]/5.5, RIVER[1][1]/2.5; nd = t1*power(w9, 3)+t2*power(w9, 4); dd = (t1+t2)/8; net = .8*L.SUN-4.5; [p("    %.0f kWh battery: %.0f kWh needed, %.1f days under way + %.1f waiting" % (c_*L.PACK, nd, dd, max(0, (nd-c_*L.PACK*L.USE-dd*net)/net))) for c_ in (8, 10)]; out["mix"] = (nd, dd, net); p("  a small diesel set on deck for this leg, at 4 kn: needs about %.0f kWh = %.0f L" % (max(0, r["need"]-8*L.PACK*L.USE-r["days"]*(.8*L.SUN-4.5)), max(0, r["need"]-8*L.PACK*L.USE-r["days"]*(.8*L.SUN-4.5))*.35))
    for c1, c2 in ((1.5, -1.5), (2.5, -2.5), (3.5, -1.)):
        RIVER[0], RIVER[1] = (*RIVER[0][:2], c1), (*RIVER[1][:2], c2); r = river(w9, 4, 8*L.PACK); p("  currents %.1f and %.1f kn, 4 kn: %.0f kWh, %.1f days in all" % (c1, c2, r["need"], r["total"]))
    json.dump(out, open(os.path.join(W.HERE, "scow20_out.json"), "w"), default=float)


if __name__ == "__main__": report()
