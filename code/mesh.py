import sys,json; sys.path.insert(0,"/tmp/mr/envs/fc/lib"); import FreeCAD as A, Part, MeshPart, numpy as np
V=A.Vector; import scow52v as S
def pipe(P,r=45.):
    s=None
    for a,b in zip(P[:-1],P[1:]):
        a,b=V(*[q*1e3 for q in a]),V(*[q*1e3 for q in b]); c=Part.makeCylinder(r,(b-a).Length,a,b-a).fuse(Part.makeSphere(r,b)); s=c if s is None else s.fuse(c)
    return s
N=[pipe(P) for P in S.NEW]; H=[Part.makeCylinder(47,3000,V(P[1][0]*1e3 if i==0 else 4800,-700,300),V(0,0,1)) for i,P in enumerate(S.NEW)]+[Part.makeCylinder(47,400,V(5500,-700,100),V(0,0,1))]
for st in ("keel_down","keel_up","mast_half_down","mast_on_rollers","mast_rolled"):
    d=A.openDocument("/home/claude/w/scow50_%s.FCStd"%st); L={}
    for o in d.Objects: L.setdefault(o.Label,o)
    for i in (0,1): L["battery vent %d"%(i+1)].Shape=N[i]
    for n in ("cabin","saloon floor","saloon floor bearers","timber under the toilet wall"):
        q=L[n].Shape
        if n=="cabin" and L[n].isDerivedFrom("App::DocumentObjectGroup"): continue
        L[n].Shape=q.cut(H[0]).cut(H[1]) if n=="cabin" else q.cut(H[0]).cut(H[2])
    fr=L["floor frames -1"].Shape; L["floor frames -1"].Shape=fr.cut(pipe(S.NEW[1][:2],50))
    d.saveAs("/home/claude/w/scow51_%s.FCStd"%st); print("saved",st,flush=True)
    if st=="keel_down":
        bad=[]
        for o in d.Objects:
            if not hasattr(o,"Shape") or o.Shape.isNull() or o.Label.startswith("battery") or o.Label in("Hull","Cabin","Deck","Keel","Interior","Rig","Tabernacle"): continue
            for i in (0,1):
                if o.Shape.Solids and o.Shape.BoundBox.intersect(N[i].BoundBox):
                    v=sum(z.common(N[i]).Volume for z in o.Shape.Solids if z.BoundBox.intersect(N[i].BoundBox))
                    if v>300: bad.append((o.Label,i+1,round(v/1e3)))
        print("CLASHES",bad,flush=True); out={}
        for o in d.Objects:
            if hasattr(o,"Shape") and not o.Shape.isNull() and o.Label not in("Hull","Cabin","Deck","Keel","Interior","Rig","Tabernacle"):
                m=MeshPart.meshFromShape(Shape=o.Shape,LinearDeflection=2.0,AngularDeflection=.2,Relative=False); P,F=m.Topology; out[o.Label+"|v"]=np.array([(p.x,p.y,p.z) for p in P]); out[o.Label+"|f"]=np.array(F)
        np.savez_compressed("/home/claude/w/mesh51.npz",**out); print("meshes",len(out)//2,flush=True)
    A.closeDocument(d.Name)
print("ALL",flush=True)
