"""Scow loop 18: weight list measured from the 3D model, trim and stability with the roof 40 mm higher, and lighter choices.
Own design, study only: NOT for construction. Run: python scow18.py. Needs vols18.json (made by scow18_vols.py from scow18_model.py) and the earlier scow*.py files.
Areas and volumes come from the model; weights per m2 and of equipment are estimates [A] unless a source is named. Metres, kg; x aft from the bow, y to starboard, z up from the waterline of loop 11."""
import json, math, os
import numpy as np
import scow12 as F, scow11 as Q, scow10 as T, scow9 as N9
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else "/home/claude/w"
RHO, G, L = 1025., 9.81, 11.95
F.FRONT = (F.FRONT[0], F.FRONT[1]+np.array([0, .04, .04, .04])); V = json.load(open(os.path.join(HERE, "vols18.json"))); DF = 530*1.08      # Douglas fir with glue
LEAD = 2000.
v = lambda n: V[n]["v"][0]
at = lambda n: V[n]["v"][1:]
ha = lambda n: V[n]["a"]/2


def pair(n): return n+" 1", n+" -1"


def items(light=False):
    """(group, name, kg, x, y, z)"""
    r = []; add = lambda g, n, m, p: r.append((g, n, m, *p)); W, _ = N9.weights(T.base()[2]); f = .65 if light else 1.
    # ---- hull and decks: single-face areas x weight per m2
    ln = [np.array(q)/1e3 for q in __import__("scow13").LN]; k = (18., 15., 9.8)
    for i, n in enumerate(("bottom", "bilge strips", "topsides")):
        a, b = ln[i], ln[i+1]; m = min(len(a), len(b)); a, b = a[:m], b[:m]; t = np.r_[[.5*np.cross(a[j+1]-a[j], b[j]-a[j]) for j in range(m-1)], [.5*np.cross(b[j+1]-a[j+1], b[j]-a[j+1]) for j in range(m-1)]]; s = np.linalg.norm(t, axis=1); c = np.r_[(a[1:]+a[:-1]+b[:-1])/3, (a[1:]+b[1:]+b[:-1])/3]; add("hull", n, 2*s.sum()*k[i]*(1.02), ((c[:, 0]*s).sum()/s.sum(), 0, (c[:, 2]*s).sum()/s.sum()))
    add("hull", "transom", 4.4*9.8, (11.9, 0, .75)); add("hull", "hull windows, extra over plywood", 2.9*(14.3-9.8)+30, (4.9, 0, 1.22)); add("hull", "frames in the bottom and bilges, 8 [A]", 8*17., (6., 0, .05))
    add("deck", "deck, 12 mm plywood, glass, beams", V["deck"]["a"]*11., (5.9, 0, 1.51)); add("deck", "cockpit floor", V["cockpit floor"]["a"]*11., (10.1, 0, .34)); add("deck", "cockpit sides", 8.3*9., at("cockpit side 1")[:1]+[0, .91]); add("deck", "cockpit seats", 3.6*8., (9.6, 0, .70)); add("deck", "saloon floor and bearers", 17.2*9., (6.24, 0, .32)); add("deck", "cabin floors, step", 3.*9., (3.7, 0, -.12))
    # ---- cabin
    shell = v("cabin")/.03; add("cabin", "roof and cabin walls, foam core", shell*14., (5.9, 0, 2.25)); add("cabin", "edge timbers, solid block at the mast", 47., (6., 0, 2.36)); hol = .60 if light else 1.
    add("cabin", "three arches", sum(v("arch %d" % i) for i in (1, 2, 3))*DF*hol, (6.79, 0, 1.70)); add("cabin", "strakes and front beams", (v("strakes")+v("front beam 1")+v("front beam 2"))*DF, (5.4, 0, 2.38)); add("cabin", "window posts, aluminium", 14., (3.6, 0, 1.97)); add("cabin", "aft bulkhead, door", 4.1*11+14, (8.28, 0, 1.)); gl = v("glass")/.03-1.78
    add("cabin", "windows, 12 mm acrylic, %.1f m2" % gl, gl*14.3, (5.2, 0, 1.98)); add("cabin", "roof windows, 15 mm", 1.78*17.9, (6.4, 0, 2.43)); add("cabin", "window frames, hinges, sliders, shades, screens", 62., (5.3, 0, 2.))
    add("cabin", "hardtop, beam, posts", 8.5*(8. if light else 12.)+18, (9.75, 0, 2.5)); add("cabin", "walls: bow, anchor locker, toilet, doors", (3.7+3.0)*9+3.5*8+6, (2.9, -.25, .95))
    # ---- keels, rudders, rig, gear
    for n, (m, z) in W.items(): add("keel gear", n, m, (6.45, 0, z))
    add("keel gear", "mast step beam and mast post", 45+5., (4.95, 0, .05)); add("rudders", "two rudders, kick-up heads, steering, wheels", 145., (11.2, 0, .15)); add("rig", "mast, boom, rigging, furlers, sails", 404., (5.02, 0, 7.64)); add("rig", "tabernacle, pin, crutches, chainplates", 90., (5.1, 0, 2.05)); add("deck gear", "winches, clutches, ropes, trays, hatches, rails, cleats", 230., (6.6, 0, 1.75)); add("hull", "fairing, paint, bonding", 168., (6., 0, .6))
    # ---- furniture
    j = [("bed base, headboard, lockers, cupboards", 72., (2.5, 0, .35)), ("mattress, pillows", 19., (2.5, 0, .28)), ("sofa, base and cushions", 33., (6.8, 1.5, .75)), ("table", 26., (6.5, .68, .95)), ("galley cabinet and worktop", 72., (6.83, -1.63, .85)), ("helm seat, console, wheel", 52., (4.95, 1.0, 1.)), ("toilet room lining, tray, basin", 30., (5., -1.2, .9)), ("linings of roof and sides", 75., (6., 0, 1.8)), ("drawers, latches, trim", 40., (5.5, 0, .8))]
    for n, m, p in j: add("furniture", n, m*(1 if "mattress" in n else f), p)
    # ---- systems, where the model has them
    s = [("electric drive and controls", 87.5, (9.78, 0, .05)), ("battery, 20 kWh", 162.5, (4.55, -.65, -.14)), ("diesel generator", 90. if light else 105., (8.82, -.69, .05)), ("inverter, chargers, wiring", 115., (5.4, 0, .5)), ("solar panels, 13.7 m2, and rails", 90., (8.46, 0, 2.53)), ("plumbing, tanks, toilet", 105., (5.2, -.8, .3)), ("refrigerator and freezer", 47.5, (7.6, -1.6, .8)), ("washer/dryer", 22. if light else 69.5, (4.63, -1.61, .73)), ("watermaker", 35., (8.9, .9, .5)), ("recirculating shower", 20., (4.9, -1.2, .4)), ("stove and microwave", 22.5, (6.3, -1.6, 1.1)), ("electronics, Starlink, TV, autopilot", 52.5, (5.6, .6, 1.4)), ("ventilation, heating, fire gear", 25., (6.5, 0, .9))]
    for q in s: add("systems", *q)
    # ---- loads, full tanks
    l = [("crew of two", 165., (9., 0, 1.3)), ("food, 14 days", 65., (6.8, -1.6, .8)), ("clothing, bedding, galley kit", 130., (3.6, -.3, .6)), ("fresh water", 100. if light else 200., (4.57, .68, -.14)), ("diesel, 60 L", 50., (8.78, .67, .0)), ("waste tank, half full", 30., (5.3, -.8, .0)), ("anchors, chain, windlass", 120., (.75, 0, .75)), ("liferaft, safety gear", 72.5, (10.6, 0, .8)), ("dinghy and motor", 50. if light else 75., (11.9, 0, 1.3)), ("tools and spares", 65., (8.6, 0, .1))]
    for q in l: add("loads", *q)
    return r


def total(r, grow=1.08):
    """8% growth on everything but loads and lead."""
    m = np.array([q[2]*(1. if q[0] == "loads" else grow) for q in r]); P = np.array([q[3:] for q in r], float); w = Q_["w"]; zl = w["pz"]-1.99*math.cos(w["beta"]); m = np.r_[m, LEAD]; P = np.vstack([P, [6.354+.04, 0, zl]]); return m.sum(), (m[:, None]*P).sum(0)/m.sum()


Q_ = {}


def setup():
    b8, w, *_ = Q.boat(); b = F.Hull12.__new__(F.Hull12); b.__dict__ = b8.__dict__; Q_.update(b=b, w=w)


def float_(m, c):
    """Sinkage, trim and list with the keel slots flooded; and righting moments."""
    b, w = Q_["b"], Q_["w"]; ms = RHO*w["slot"]; me = m+ms; xg, y, zg = c[0], c[1], c[2]; xe = (m*xg+ms*7.35)/me; ke = (m*zg-ms*.15)/me; from_ = me/RHO; lo, hi = -.3, .3
    for _ in range(50):
        h = (lo+hi)/2; q = b.hydro(h, 0., False)[0]; up = b.hydro(.01, 0., False)[0] > b.hydro(0., 0., False)[0]
        if (q < from_) == up: lo = h
        else: hi = h
    x, hb = Q_["wp"]; d = x[1]-x[0]; A = 2*hb.sum()*d; f = 2*(x*hb).sum()*d/A; IL = 2*((x-f)**2*hb).sum()*d; t = (xe-b.hydro(h, 0., False)[1])*from_/IL; sink = (me-w["me"])/(RHO*A)
    gz = {a: b.gz(a, me, ke)*me*G/1e3 for a in (3, 10, 18, 30, 45, 60, 75, 90, 100, 110, 120, 130)}; lst = math.degrees(math.asin(m*y*G/1e3/(gz[3]/math.sin(math.radians(3)))))
    return dict(m=m, me=me, xg=xg, zg=zg, ke=ke, xe=xe, sink=1e3*sink, bow=1e3*(sink-t*(f-x[0])), stern=1e3*(sink+t*(x[-1]-f)), trim=math.degrees(t), list=lst, gz=gz, zero=T.zero({k: v_ for k, v_ in gz.items() if k > 40}))


def show(n, s): print("%-34s %5.0f kg | centre of gravity %.2f m from bow, %+.2f m high | %+.0f mm deeper at the bow, %+.0f at the stern (against loop 11) | lists %.1f deg | righting moment 18/30/45/60/90: %s kNm, stops at %.0f deg" % (n, s["m"], s["xg"], s["zg"], s["bow"], s["stern"], s["list"], " / ".join("%.0f" % s["gz"][k] for k in (18, 30, 45, 60, 90)), s["zero"]))


def sail(s):
    d = np.arange(0, 46, 3); b, w = Q_["b"], Q_["w"]; t = [b.gz(q, s["me"], s["ke"])*s["me"]*G/1e3 for q in d]; g = lambda q: float(np.interp(q, d, t)); w2 = dict(w, m=s["m"], me=s["me"], ke=s["ke"], xg=s["xg"], xe=s["xe"]); o = []
    for tws, twa in ((10, 50), (15, 50), (18, 50), (10, 95), (15, 95), (20, 120)): U, M = T.drive(w2, g(18), tws, twa); o.append("%d kn at %d deg: %.1f kn, heel %.0f" % (tws, twa, U/.514444, T.heel(w2, g, U, M)[0]))
    return "; ".join(o)


def report():
    import scow14 as N; Q_["wp"] = N.waterplane(); setup(); w = Q_["w"]; r = items(); print("WEIGHT LIST, kg (before 8% growth)"); gr = {}
    for q in r: gr.setdefault(q[0], []).append(q)
    for g, l in gr.items():
        print("%s %.0f" % (g.upper(), sum(q[2] for q in l)))
        for q in sorted(l, key=lambda q: -q[2]): print("   %-52s %5.0f   x %5.2f  y %+.2f  z %+.2f" % q[1:])
    old = dict(me=9343.8, m=8963.); print("LEAD 2000; keel case water %.0f kg carried but not counted as weight" % (RHO*w["slot"]))
    a = float_(*total(r)); lt = items(True); b = float_(*total(lt)); show("NOW, everything, full tanks", a); 
    lo, hi = [total([q[:2]+(q[2]*(1 if q[0] == "loads" else k),)+q[3:] for q in r]) for k in (.93, 1.07)]; print("   if my estimates are 7%% low or high: %.0f to %.0f kg" % (lo[0], hi[0])); show("   the heavy case", float_(*hi))
    z = [q for q in r]; m2, c2 = total(z); show("   roof back 40 mm lower", float_(m2-6, c2-np.array([0, 0, .04*(shift(r))/m2]))); show("LIGHTER CHOICES", b)
    for n, k in (("KEELS RAISED, now", r), ("KEELS RAISED, lighter", lt)):
        m, c = total(k); sw = math.cos(math.radians(80)); up = LEAD*1.99*math.cos(w["beta"])*(1-sw)+1.08*(190*(1.06-.13)+44*(1.11-.13))*(1-sw); aft = LEAD*1.99*math.sin(math.radians(80))+1.08*(190*.95+44*1.)*math.sin(math.radians(80)); show(n, float_(m, c+np.array([aft/m, 0, up/m])))
    print("SAVINGS, kg"); 
    for p, q in zip(r, lt):
        if q[2] != p[2]: print("   %-52s %5.0f -> %4.0f" % (p[1], p[2], q[2]))
    print("   furniture together %.0f -> %.0f" % tuple(sum(q[2] for q in k if q[0] == "furniture") for k in (r, lt)))
    print("SAILING now:     ", sail(a)); print("SAILING lighter: ", sail(b)); E = dict(r=[list(q) for q in r], lt=[list(q) for q in lt], a=a, b=b); json.dump(E, open(os.path.join(HERE, "scow18_out.json"), "w"), default=float); return a, b


def shift(r): return sum(q[2]*1.08 for q in r if q[1].startswith(("roof and cabin", "edge", "strakes", "roof windows", "hardtop", "solar", "mast, boom")))


if __name__ == "__main__": report()
