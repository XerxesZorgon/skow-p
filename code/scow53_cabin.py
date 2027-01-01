"""Owner's cabin, 2027-01-01: the starboard locker beside the bed raised from 300 to 600 mm to match the port one, the starboard bow storage door shortened to suit, and wooden tops on both cupboards. Edits the scow51 FreeCAD files and writes scow53."""
import sys; sys.path.insert(0,"/tmp/mr/envs/fc/lib"); import FreeCAD as A, Part, MeshPart, numpy as np
V=A.Vector; C=lambda a,b,c,d,e,f: Part.makeBox(b-a,d-c,f-e,V(a,c,e))
def R(q):
    try: return q.removeSplitter()
    except Exception as e: print("   no merge:",q.ShapeType,round(q.Volume/1e3),"cm3"); return q
GRP=("Hull","Cabin","Deck","Keel","Interior","Rig","Tabernacle")
for st in ("keel_down","keel_up","mast_half_down","mast_on_rollers","mast_rolled"):
    d=A.openDocument("/home/claude/w/scow51_%s.FCStd"%st); L={}
    for o in d.Objects: L.setdefault(o.Label,o)
    old=L["side locker 1"].Shape; new=L["side locker -1"].Shape.mirror(V(0,0,0),V(0,1,0)); L["side locker 1"].Shape=new
    w=L["bow storage wall"]; patch=w.Shape.mirror(V(0,0,0),V(0,1,0)).common(C(1480,1530,870,1370,300,620)); w.Shape=R(w.Shape.fuse(patch)); print("  wall patch cm3",round(patch.Volume/1e3))
    k=L["bow storage door 1"]; k.Shape=k.Shape.common(C(1400,1600,800,1500,620,1500))
    tops=[]
    for s in (-1,1):
        c=L["cupboard %d"%s]; lo,hi=sorted((s*1480,s*2300)); sl=c.Shape.common(C(2900,3600,-2400,2400,1028,1050)).translated(V(0,0,0)); bb=c.Shape.BoundBox
        face=[f for f in c.Shape.Faces if abs(f.CenterOfMass.z-1050)<1 and f.normalAt(0,0).z>.9]; print(st,"cupboard",s,"top faces",len(face),[round(f.Area/1e4) for f in face],"solids",len(c.Shape.Solids),"z",round(bb.ZMax)) if st=="keel_down" else None
        t=face[0].extrude(V(0,0,20)); [t:=t.fuse(f.extrude(V(0,0,20))) for f in face[1:]]; b=t.BoundBox; t=R(t.fuse(C(2935,2950,*sorted((s*1485,s*min(abs(b.YMin if s<0 else b.YMax),1900))),1050,1070)).fuse(C(3500,3515,*sorted((s*1485,s*min(abs(b.YMin if s<0 else b.YMax),1900))),1050,1070)).fuse(C(2935,3515,*sorted((s*1485,s*1500)),1050,1070)))
        o=d.addObject("Part::Feature","cupboard_top"); o.Label="cupboard top %d"%s; 
        g=next((q for q in c.InList if q.isDerivedFrom("App::DocumentObjectGroup")),None); g and g.addObject(o); tops.append((o,t,s))
    for o,t,s in tops:
        for n in ("window rims, hull","window beams and posts, hull","hull side posts","window band"):
            if n in L and L[n].Shape.BoundBox.intersect(t.BoundBox): t=t.cut(L[n].Shape)
        o.Shape=t
    chk=[L["side locker 1"]]+[o for o,_,_ in tops]
    for q in d.Objects:
        if not hasattr(q,"Shape") or q.Shape.isNull() or q.Label in GRP or q in chk: continue
        for c in chk:
            if q.Shape.Solids and q.Shape.BoundBox.intersect(c.Shape.BoundBox):
                v=sum(z.common(c.Shape).Volume for z in q.Shape.Solids if z.BoundBox.intersect(c.Shape.BoundBox))
                u=sum(z.common(old).Volume for z in q.Shape.Solids) if c is chk[0] else 0
                if v>300 and st=="keel_down": print("  overlap",c.Label,q.Label,round(v/1e3),"cm3; before",round(u/1e3),flush=True)
                if v>u+300 and c is chk[0] and q.Label.startswith(("window","hull side","wall stiff","lengthwise")): q.Shape=q.Shape.cut(c.Shape)
    d.recompute(); d.saveAs("/home/claude/w/scow53_%s.FCStd"%st); print("saved",st,flush=True)
    if st=="keel_down":
        M=dict(np.load("mesh51.npz"))
        for n in ("side locker 1","bow storage wall","bow storage door 1","cupboard top -1","cupboard top 1"):
            q=next(o for o in d.Objects if o.Label==n); m=MeshPart.meshFromShape(Shape=q.Shape,LinearDeflection=2.,AngularDeflection=.2,Relative=False); P,F=m.Topology; M[n+"|v"]=np.array([(p.x,p.y,p.z) for p in P]); M[n+"|f"]=np.array(F)
        for q in d.Objects:
            if q.Label.startswith(("window beams","hull side posts","wall stiff","lengthwise")) and hasattr(q,"Shape") and not q.Shape.isNull():
                m=MeshPart.meshFromShape(Shape=q.Shape,LinearDeflection=2.,AngularDeflection=.2,Relative=False); P,F=m.Topology; M[q.Label+"|v"]=np.array([(p.x,p.y,p.z) for p in P]); M[q.Label+"|f"]=np.array(F)
        np.savez_compressed("mesh53.npz",**M); print("locker litres",round(old.Volume/1e6),"->",round(new.Volume/1e6))
    A.closeDocument(d.Name)
