"""Realistic pictures of the scow from the FreeCAD model (mesh53.npz, millimetres). Blender 5 as a Python module: python photo.py scene out.png width samples"""
import bpy, bmesh, sys, math, random, numpy as np
from mathutils import Vector, Matrix, Euler
SC, OUT, WID, SPP = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]); random.seed(4)
bpy.ops.wm.read_factory_settings(use_empty=True); S=bpy.context.scene; D=np.load("/home/claude/w/mesh53.npz"); names=sorted({k[:-2] for k in D.files}); INT=SC in("saloon","cabin","helm")
def link(o): S.collection.objects.link(o); return o
# ------------------------------------------------------------ materials
M={}
def mat(n,col=(.8,.8,.8),rough=.5,metal=0,coat=0,trans=0,ior=1.45,bump=None,wood=None,sheen=0,emit=0):
    if n in M: return M[n]
    m=bpy.data.materials.new(n); m.use_nodes=True; t=m.node_tree; b=t.nodes["Principled BSDF"]; I=b.inputs; I["Base Color"].default_value=(*col,1); I["Roughness"].default_value=rough; I["Metallic"].default_value=metal; I["Coat Weight"].default_value=coat; I["Coat Roughness"].default_value=.08; I["Transmission Weight"].default_value=trans; I["IOR"].default_value=ior; I["Sheen Weight"].default_value=sheen
    if emit: I["Emission Color"].default_value=(*col,1); I["Emission Strength"].default_value=emit
    N=t.nodes.new; Lk=t.links.new; tc=N("ShaderNodeTexCoord")
    if wood:
        ax,plank=wood; mp=N("ShaderNodeMapping"); mp.inputs["Scale"].default_value={"x":(1.1,14,14),"y":(14,1.1,14),"z":(14,14,1.1)}[ax]; Lk(tc.outputs["Object"],mp.inputs["Vector"]); no=N("ShaderNodeTexNoise"); no.inputs["Scale"].default_value=2.2; no.inputs["Detail"].default_value=9; no.inputs["Distortion"].default_value=.6; Lk(mp.outputs[0],no.inputs["Vector"]); r=N("ShaderNodeValToRGB"); d=[c*.52 for c in col]; r.color_ramp.elements[0].position=.32; r.color_ramp.elements[1].position=.72; r.color_ramp.elements[0].color=(*d,1); r.color_ramp.elements[1].color=(*col,1); Lk(no.outputs["Fac"],r.inputs["Fac"]); out=r.outputs["Color"]
        if plank:
            br=N("ShaderNodeTexBrick"); br.inputs["Scale"].default_value=1; br.inputs["Brick Width"].default_value=1.6; br.inputs["Row Height"].default_value=plank; br.inputs["Mortar Size"].default_value=.0022; br.inputs["Color1"].default_value=(1,1,1,1); br.inputs["Color2"].default_value=(.80,.80,.80,1); br.inputs["Mortar"].default_value=(.10,.08,.06,1); Lk(tc.outputs["Object"],br.inputs["Vector"]); mx=N("ShaderNodeMixRGB"); mx.blend_type="MULTIPLY"; mx.inputs[0].default_value=1; Lk(out,mx.inputs[1]); Lk(br.outputs["Color"],mx.inputs[2]); out=mx.outputs[0]
        Lk(out,I["Base Color"])
    if bump:
        sc,st=bump; no=N("ShaderNodeTexNoise"); no.inputs["Scale"].default_value=sc; no.inputs["Detail"].default_value=4; Lk(tc.outputs["Object"],no.inputs["Vector"]); bu=N("ShaderNodeBump"); bu.inputs["Strength"].default_value=st; bu.inputs["Distance"].default_value=.002; Lk(no.outputs["Fac"],bu.inputs["Height"]); Lk(bu.outputs[0],I["Normal"])
    M[n]=m; return m
white=lambda: mat("gelcoat",(.86,.87,.86),.22,coat=.6)
inner=lambda: mat("inner white",(.80,.785,.75),.55)
teak=lambda: mat("oak x",(.62,.40,.20),.35,coat=.25,wood=("x",0))
oaky=lambda: mat("oak y",(.62,.40,.20),.35,coat=.25,wood=("y",0))
oakz=lambda: mat("oak z",(.62,.40,.20),.35,coat=.25,wood=("z",0))
floor=lambda: mat("floor",(.50,.33,.18),.38,coat=.2,wood=("x",.11))
alu=lambda: mat("alu",(.70,.71,.72),.28,1)
ss=lambda: mat("steel",(.75,.75,.76),.14,1)
black=lambda: mat("black",(.018,.02,.022),.32)
fab=lambda: mat("fabric",(.34,.40,.45),.9,sheen=.4,bump=(900,.5))
fabw=lambda: mat("linen",(.80,.77,.71),.9,sheen=.3,bump=(700,.4))
def glassy():
    m=mat("tint",(.32,.38,.42),.02,trans=1,ior=1.0 if INT else 1.49)
    if INT:                                                   # thin pane: see through, light tint, weak mirror
        t=m.node_tree; t.nodes.clear(); o=t.nodes.new("ShaderNodeOutputMaterial"); a=t.nodes.new("ShaderNodeBsdfTransparent"); a.inputs[0].default_value=(.80,.86,.87,1); g=t.nodes.new("ShaderNodeBsdfGlossy"); g.inputs["Roughness"].default_value=.01; f=t.nodes.new("ShaderNodeLayerWeight"); f.inputs[0].default_value=.05; x=t.nodes.new("ShaderNodeMixShader"); t.links.new(f.outputs[0],x.inputs[0]); t.links.new(a.outputs[0],x.inputs[1]); t.links.new(g.outputs[0],x.inputs[2]); t.links.new(x.outputs[0],o.inputs[0])
    else:
        t=m.node_tree; t.nodes.clear(); o=t.nodes.new("ShaderNodeOutputMaterial"); a=t.nodes.new("ShaderNodeBsdfTransparent"); a.inputs[0].default_value=(.16,.20,.22,1); g=t.nodes.new("ShaderNodeBsdfGlossy"); g.inputs["Roughness"].default_value=.015; f=t.nodes.new("ShaderNodeFresnel"); f.inputs[0].default_value=1.5; x=t.nodes.new("ShaderNodeMixShader"); t.links.new(f.outputs[0],x.inputs[0]); t.links.new(a.outputs[0],x.inputs[1]); t.links.new(g.outputs[0],x.inputs[2]); t.links.new(x.outputs[0],o.inputs[0])
    return m
def pv():
    m=mat("pv",(.012,.015,.035),.12,coat=1); t=m.node_tree
    if len(t.nodes)<6:
        tc=t.nodes.new("ShaderNodeTexCoord"); br=t.nodes.new("ShaderNodeTexBrick"); br.offset=0; br.inputs["Scale"].default_value=1; br.inputs["Brick Width"].default_value=.09; br.inputs["Row Height"].default_value=.09; br.inputs["Mortar Size"].default_value=.0012; br.inputs["Color1"].default_value=br.inputs["Color2"].default_value=(.012,.015,.035,1); br.inputs["Mortar"].default_value=(.10,.11,.13,1); t.links.new(tc.outputs["Object"],br.inputs["Vector"]); t.links.new(br.outputs["Color"],t.nodes["Principled BSDF"].inputs["Base Color"])
    return m
RULE=[(("glass","hull windows","flush"),glassy),(("window band",),black),(("solar panels",),pv),(("solar panel feet",),alu),
 (("side strip",),white),(("bilge strip","bottom port","bottom star"),lambda: mat("hull low",(.86,.87,.86),.25,coat=.5)),(("transom","hatches to"),white),
 (("deck beams",),oaky),(("deck plate",),ss),(("deck",),lambda: mat("deck paint",(.55,.56,.55),.8,bump=(260,.8))),
 (("cabin floor","floor beside"),floor),(("cabin",),inner if INT else white),(("hardtop post",),ss),(("hardtop",),white),
 (("mattress",),fabw),(("pillow",),lambda: mat("pillow",(.86,.86,.85),.9,sheen=.3)),(("sofa seat","sofa back","sofa return","helm seat back"),fab),(("helm seat base",),alu),(("helm seat",),fab),
 (("sofa base","bed base","headboard","cupboard","side locker","galley cabinet","table leg"),lambda: mat("white oak",(.70,.52,.32),.4,coat=.15,wood=("z",0))),
 (("table",),teak),(("worktop",),lambda: mat("stone",(.70,.69,.66),.25,coat=.4,bump=(60,.05))),(("hob",),lambda: mat("hob",(.01,.01,.012),.06,coat=1)),
 (("toilet wall","bow storage","aft bulkhead","anchor locker"),inner),(("toilet","washer stand"),white),(("washer",),white),(("helm console",),lambda: mat("console",(.06,.065,.07),.55)),
 (("arch plates","arch bolts"),alu),(("arch",),oaky),(("strakes",),teak),(("front beam",),oaky),(("window rims","window beams","hull side posts"),teak),(("window post","windscreen beam"),lambda: mat("post",(.82,.82,.80),.4)),
 (("saloon floor",),floor),(("cockpit grat",),lambda: mat("grate",(.10,.11,.12),.6)),(("cockpit seat",),lambda: mat("cockpit teak",(.55,.37,.21),.55,wood=("x",.06))),(("cockpit floor",),lambda: mat("cockpit teak2",(.55,.37,.21),.55,wood=("x",.06))),(("cockpit",),white),
 (("mast post","tabernacle","mast foot","platform hinges","swim ladder","chainplates","guard","bow roller","winch","anchor,","chain","bridle"),ss),(("mast block","wheel pedestal","tabernacle pin"),alu),(("mast","boom"),lambda: mat("carbon",(.03,.032,.035),.25,coat=.8)),
 (("aft wheel","wheel"),black),(("forestay","shroud"),ss),(("anchor post",),teak),(("net",),lambda: mat("net",(.75,.76,.76),.7)),(("swim platform",),white),(("rope tray",),white),(("lines","mainsheet","clutches","turning"),lambda: mat("rope",(.10,.20,.42),.8)),(("rudder head",),alu),(("rudder","keel","saildrive"),lambda: mat("dark blue",(.02,.05,.10),.5)),(("battery vent",),alu),(("step","walls beside"),oaky)]
SKIP=("lifting","screen","stern frame","boards against","step board","hatches to the st" if INT else "zz","guard rail feet","foam","tight hatches","mainsail","jib","drive motor","bilge pump","steering","link cable","battery box","battery and","bilge stringers","bottom frames","wall stiffeners","post blocks","arch foot","arch packers","walls under","cockpit bearers","release","toilet wall aftX")
def add(n,V,F,m,smooth=True,ang=30):
    me=bpy.data.meshes.new(n); me.from_pydata([tuple(p) for p in V],[],[tuple(f) for f in F]); me.validate(); me.update()
    if smooth: me.shade_smooth(); me.set_sharp_from_angle(angle=math.radians(ang))
    o=link(bpy.data.objects.new(n,me)); o.data.materials.append(m); return o
def bevel(o,w,seg=4,sub=0):
    b=bmesh.new(); b.from_mesh(o.data); bmesh.ops.remove_doubles(b,verts=b.verts,dist=1e-5); bmesh.ops.dissolve_limit(b,angle_limit=.02,verts=b.verts,edges=b.edges); b.to_mesh(o.data); b.free(); q=o.modifiers.new("b","BEVEL"); q.width=w; q.segments=seg; q.limit_method="ANGLE"; o.data.shade_smooth(); o.data.set_sharp_from_angle(angle=math.radians(40))
boat=link(bpy.data.objects.new("boat",None)); OBJ={}
EXT=("deck","hatches to","side strip","bilge strip","bottom st","bottom po","transom","cabin","glass","window band","hull windows","hardtop","solar","keel 1","keel -1","saildrive","rudder 1","rudder -1","rudder head","mast","boom","forestay","shroud","tabernacle","flush","anchor","bow roller","chain on","bridle","aft wheel","wheel","cockpit","aft bulkhead","guard","swim","edge of the tr","corner pl","platform hin","net","sofa","galley","worktop","table","helm","toilet wall","saloon floor","arch 1, u","arch 2, u","arch 3, u","strakes","window rims, cabin","rope tray","clutches","turning","winch","lines","mainsheet","battery vent")
UP=np.load("/home/claude/w/mesh51u.npz") if SC=="anchor" else None
for n in names:
    if n.startswith(SKIP) or (not INT and (not n.startswith(EXT) or n.startswith(("deck beams","saloon floor bearers","cockpit bearers","anchor locker","anchor winch","anchor post heel","mast frame","mast step","mast foot","guard rail feet")))): continue
    if SC=="anchor" and n.startswith("net"): continue
    m=next((f for k,f in RULE if n.startswith(k)),None); X=UP if UP is not None and n+"|v" in UP.files else D; V=X[n+"|v"]/1e3
    if len(V)==0: continue
    o=add(n,V,X[n+"|f"],(m or (teak if INT else white))()); o.parent=boat; OBJ[n]=o
    if INT:
        if n.startswith(("sofa seat","sofa back","sofa return","mattress","helm seat")) and "base" not in n: bevel(o,.045 if n!="mattress" else .06,6)
        elif n.startswith("pillow"): bevel(o,.049,6)
        elif n.startswith(("table","worktop","galley","headboard","sofa base","washer","helm console","strakes","front beam","arch 1, u","arch 2, u","arch 3, u")): bevel(o,.006,3)
def grain(o,col):
    me=o.data; n=len(me.vertices); par=list(range(n))
    def f(i):
        while par[i]!=i: par[i]=par[par[i]]; i=par[i]
        return i
    for e in me.edges: a,b=f(e.vertices[0]),f(e.vertices[1]); par[a]=b
    co=np.array([v.co for v in me.vertices]); r=np.array([f(i) for i in range(n)]); ax={k:"xyz"[int(np.ptp(co[r==k],axis=0).argmax())] for k in set(r)}
    ms={a:mat("w%s%.2f"%(a,col[0]),col,.35,coat=.25,wood=(a,0)) for a in "xyz"}; me.materials.clear(); [me.materials.append(ms[a]) for a in "xyz"]
    for p in me.polygons:
        k="xyz".index(ax[r[p.vertices[0]]]); p.material_index=(2 if k!=2 else 0) if abs(p.normal[k])>.8 else k
if INT:
    for n,o in OBJ.items():
        if n.startswith(("window rims","window beams","hull side posts","strakes","front beam","arch 1","arch 2","arch 3","step","walls beside","deck beams","table")) and "leg" not in n: grain(o,(.62,.40,.20))
        elif n.startswith(("side locker","sofa base","cupboard")): grain(o,(.70,.52,.32))
if INT:                                                                  # cupboard tops: matte oak, so a low view shows wood and not a mirror of the sky
    for n in ("cupboard top 1","cupboard top -1"):
        o=OBJ[n]; q=mat("matte oak",(.70,.52,.32),.9,wood=("y",0)); q.node_tree.nodes["Principled BSDF"].inputs["Specular IOR Level"].default_value=.08; o.data.materials.clear(); o.data.materials.append(q)
        for p in o.data.polygons: p.material_index=0
# paint below the waterline
if not INT:
    m=M["hull low"]; t=m.node_tree; g=t.nodes.new("ShaderNodeTexCoord"); s=t.nodes.new("ShaderNodeSeparateXYZ"); r=t.nodes.new("ShaderNodeValToRGB"); r.color_ramp.interpolation="CONSTANT"; r.color_ramp.elements[0].color=(.015,.04,.09,1); r.color_ramp.elements[1].position=.5; r.color_ramp.elements[1].color=(.86,.87,.86,1); a=t.nodes.new("ShaderNodeMath"); a.operation="ADD"; a.inputs[1].default_value=.5-.16; t.links.new(g.outputs["Object"],s.inputs[0]); t.links.new(s.outputs["Z"],a.inputs[0]); t.links.new(a.outputs[0],r.inputs[0]); t.links.new(r.outputs[0],t.nodes["Principled BSDF"].inputs["Base Color"])
def sail(n,outline,cam,sheet,px):
    """Outline by height: (z, x front, x back). Camber as a share of the chord, turned about the mast by sheet degrees."""
    V=[];F=[];nz,nx=90,40; zs=np.linspace(outline[0][0],outline[-1][0],nz); fx=np.interp(zs,[p[0] for p in outline],[p[1] for p in outline]); bx=np.interp(zs,[p[0] for p in outline],[p[2] for p in outline])
    for k,(z,a,b) in enumerate(zip(zs,fx,bx)):
        tw=math.radians(sheet+9*(k/nz)**1.2)
        for j in range(nx):
            u=j/(nx-1); c=b-a; y=cam*c*(3.2*u*(1-u)**1.25)*1.25; x=a-px+u*c; dx=x; V.append((px+dx*math.cos(tw)-y*math.sin(tw)*1,dx*math.sin(tw)+y*math.cos(tw),z))
    for k in range(nz-1):
        for j in range(nx-1): i=k*nx+j; F.append((i,i+1,i+nx+1,i+nx))
    m=mat("sail",(.83,.82,.78),.65,bump=(140,.15)); t=m.node_tree
    if "Translucent" not in [q.name for q in t.nodes]:
        tr=t.nodes.new("ShaderNodeBsdfTranslucent"); tr.name="Translucent"; tr.inputs[0].default_value=(.85,.80,.68,1); x=t.nodes.new("ShaderNodeMixShader"); x.inputs[0].default_value=.35; t.links.new(t.nodes["Principled BSDF"].outputs[0],x.inputs[1]); t.links.new(tr.outputs[0],x.inputs[2]); t.links.new(x.outputs[0],t.nodes["Material Output"].inputs[0])
        g=t.nodes.new("ShaderNodeTexCoord"); s=t.nodes.new("ShaderNodeSeparateXYZ"); w=t.nodes.new("ShaderNodeMath"); w.operation="MULTIPLY"; w.inputs[1].default_value=1/1.25; f=t.nodes.new("ShaderNodeMath"); f.operation="FRACT"; c=t.nodes.new("ShaderNodeMath"); c.operation="LESS_THAN"; c.inputs[1].default_value=.012; mx=t.nodes.new("ShaderNodeMixRGB"); mx.inputs[1].default_value=(.83,.82,.78,1); mx.inputs[2].default_value=(.45,.45,.45,1); t.links.new(g.outputs["Object"],s.inputs[0]); t.links.new(s.outputs["Z"],w.inputs[0]); t.links.new(w.outputs[0],f.inputs[0]); t.links.new(f.outputs[0],c.inputs[0]); t.links.new(c.outputs[0],mx.inputs[0]); t.links.new(mx.outputs[0],t.nodes["Principled BSDF"].inputs["Base Color"])
    o=add(n,V,F,m); o.parent=boat; return o
def sun(el,az,st,size=.6,sky=.25):
    w=bpy.data.worlds.new("w"); S.world=w; w.use_nodes=True; t=w.node_tree; k=t.nodes.new("ShaderNodeTexSky"); k.sky_type="MULTIPLE_SCATTERING"; k.sun_elevation=math.radians(el); k.sun_rotation=math.radians(az); k.sun_disc=False; k.air_density=1.; bg=t.nodes["Background"]; bg.inputs[1].default_value=sky
    n=t.nodes.new("ShaderNodeTexNoise"); tc=t.nodes.new("ShaderNodeTexCoord"); mp=t.nodes.new("ShaderNodeMapping"); mp.inputs["Scale"].default_value=(1.2,1.2,5.); n.inputs["Scale"].default_value=2.3; n.inputs["Detail"].default_value=8; n.inputs["Roughness"].default_value=.58; r=t.nodes.new("ShaderNodeValToRGB"); r.color_ramp.elements[0].position=.52; r.color_ramp.elements[1].position=.78; r.color_ramp.elements[1].color=(.55,.55,.55,1); mx=t.nodes.new("ShaderNodeMixRGB"); mx.inputs[2].default_value=(4.2,4.1,4.0,1) if el>15 else (2.6,1.9,1.5,1); t.links.new(tc.outputs["Generated"],mp.inputs[0]); t.links.new(mp.outputs[0],n.inputs["Vector"]); t.links.new(n.outputs["Fac"],r.inputs[0]); t.links.new(r.outputs[0],mx.inputs[0]); t.links.new(k.outputs[0],mx.inputs[1]); t.links.new(mx.outputs[0],bg.inputs[0])
    l=bpy.data.lights.new("sun","SUN"); l.energy=st; l.angle=math.radians(size); l.color=(1,.96,.90) if el>15 else (1,.72,.48); o=link(bpy.data.objects.new("sun",l)); a,e=math.radians(az),math.radians(el); d=Vector((math.sin(a)*math.cos(e),math.cos(a)*math.cos(e),math.sin(e))); o.rotation_euler=d.to_track_quat("Z","Y").to_euler()
def sea(wave,wind,size=60,rep=7,z=.05,res=14):
    me=bpy.data.meshes.new("sea"); o=link(bpy.data.objects.new("sea",me)); q=o.modifiers.new("o","OCEAN"); q.geometry_mode="GENERATE"; q.repeat_x=q.repeat_y=rep; q.resolution=res; q.spatial_size=size; q.wave_scale=wave; q.wind_velocity=wind; q.choppiness=.9; q.wave_scale_min=.02; q.random_seed=3; q.time=2.; q.wave_alignment=.3; o.location=(6-size*rep/2+size/2,-size*rep/2+size/2,z); o.scale=(1,1,1)
    m=mat("water",(.008,.040,.050),.05,ior=1.333,bump=(1.7,.55 if wave>.3 else .22)); m.node_tree.nodes["Bump"].inputs["Distance"].default_value=.10; [setattr(q.inputs["Detail"],"default_value",9) for q in m.node_tree.nodes if q.type=="TEX_NOISE"]; o.data.materials.append(m); o.data.shade_smooth(); 
    bpy.ops.mesh.primitive_plane_add(size=9000,location=(0,0,z-.35)); bpy.context.object.data.materials.append(m); return o
def foam(L,strength=1.):
    """Bow wave and wake: a sheet just above the water, white where noise passes a limit that falls away from the hull."""
    m=bpy.data.materials.new("foam"); m.use_nodes=True; t=m.node_tree; b=t.nodes["Principled BSDF"]; b.inputs["Base Color"].default_value=(.9,.93,.94,1); b.inputs["Roughness"].default_value=.7; at=t.nodes.new("ShaderNodeAttribute"); at.attribute_name="d"; tc=t.nodes.new("ShaderNodeTexCoord"); mp=t.nodes.new("ShaderNodeMapping"); mp.inputs["Scale"].default_value=(.8,2.2,1); no=t.nodes.new("ShaderNodeTexNoise"); no.inputs["Scale"].default_value=3.2; no.inputs["Detail"].default_value=10; no.inputs["Roughness"].default_value=.68; su=t.nodes.new("ShaderNodeMath"); su.operation="ADD"; r=t.nodes.new("ShaderNodeValToRGB"); r.color_ramp.elements[0].position=.90; r.color_ramp.elements[1].position=1.12 if False else 1.; t.links.new(tc.outputs["Object"],mp.inputs[0]); t.links.new(mp.outputs[0],no.inputs["Vector"]); t.links.new(no.outputs["Fac"],su.inputs[0]); t.links.new(at.outputs["Fac"],su.inputs[1]); t.links.new(su.outputs[0],r.inputs[0]); t.links.new(r.outputs[0],b.inputs["Alpha"])
    for sd in(-1,1):
        V=[];F=[];A=[];nx,ny=260,24
        for i in range(nx):
            x=.2+i/(nx-1)*L; hw=float(np.interp(x,[.2,1.2,3,6,9,11.9,16,30],[.0,1.0,1.62,1.83,1.80,1.35,.6,.0])); w=float(np.interp(x,[.2,2,6,12,30],[.35,.9,1.3,2.0,3.2]))
            for j in range(ny):
                v=j/(ny-1); y=hw+v*w; z=.10+.26*math.exp(-((x-1.5)/1.3)**2)*math.exp(-(v*3)**2)+.05*math.sin(x*1.1)*(1-v); V.append((x,sd*y,z)); A.append(strength*(.62*math.exp(-(v*2.2)**1.4)*float(np.interp(x,[0,1,4,9,12,20,30],[.9,1.,.72,.62,.95,.7,.2]))+.02*v))
        for i in range(nx-1):
            for j in range(ny-1): k=i*ny+j; F.append((k,k+1,k+ny+1,k+ny))
        o=add("foam",V,F,m); q=o.data.attributes.new("d","FLOAT","POINT"); q.data.foreach_set("value",A); w=o.modifiers.new("s","SHRINKWRAP"); w.target=bpy.data.objects["sea"]; w.wrap_method="PROJECT"; w.use_project_z=True; w.use_negative_direction=True; w.use_positive_direction=True; w.offset=.03
def hills(cx,cy,r,h,seed):
    V=[];F=[];n=160; rs=np.random.RandomState(seed); ph=rs.rand(8)*6
    for j in range(5):
        for i in range(n): a=i/(n-1)*math.radians(150)+math.radians(seed*47); q=sum(math.sin(a*(3+2.6*k)+ph[k])/(1+k) for k in range(8)); R=r+j*90; V.append((cx+R*math.cos(a),cy+R*math.sin(a),max(-2,(h*(.55+.35*q))*(j/4.)**.8-1)))
    for j in range(4):
        for i in range(n-1): k=j*n+i; F.append((k,k+1,k+n+1,k+n))
    return add("hill",V,F,mat("hill",(.035,.06,.035),1.,bump=(.05,1)))
def camera(p,q,lens,shift=0,fst=None):
    c=bpy.data.cameras.new("c"); c.lens=lens; c.clip_start=.02; c.clip_end=8000; c.shift_y=shift; o=link(bpy.data.objects.new("c",c)); o.location=p; o.rotation_euler=(Vector(q)-Vector(p)).to_track_quat("-Z","Y").to_euler(); S.camera=o
    if fst: c.dof.use_dof=True; c.dof.focus_distance=(Vector(q)-Vector(p)).length; c.dof.aperture_fstop=fst
def bx(n,a,b,m,bev=.0):
    v=[(x,y,z) for x in(a[0],b[0]) for y in(a[1],b[1]) for z in(a[2],b[2])]; o=add(n,v,[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)],m,True); o.parent=boat
    if bev: bevel(o,bev,4)
    return o
def area(p,q,sx,sy,w,col=(1,.93,.84)):
    l=bpy.data.lights.new("a","AREA"); l.shape="RECTANGLE"; l.size=sx; l.size_y=sy; l.energy=w; l.color=col; o=link(bpy.data.objects.new("a",l)); o.location=p; o.rotation_euler=(Vector(q)-Vector(p)).to_track_quat("-Z","Y").to_euler(); o.visible_camera=False; o.visible_glossy=False
exec(open("/home/claude/w/photo_scenes.py").read())
H=int(WID*S.get("ar",.625)); r=S.render; r.engine="CYCLES"; r.resolution_x=WID; r.resolution_y=H; c=S.cycles; c.samples=SPP; c.use_denoising=True; c.denoiser="OPENIMAGEDENOISE"; c.max_bounces=9 if INT else 7; c.transparent_max_bounces=16; c.sample_clamp_indirect=6; c.caustics_reflective=c.caustics_refractive=False; c.use_adaptive_sampling=True; c.adaptive_threshold=.02; r.threads_mode="AUTO"
S.view_settings.view_transform="AgX"; S.view_settings.look=S.get("look","AgX - Medium High Contrast"); S.view_settings.exposure=S.get("ex",0.); r.image_settings.file_format="PNG"; r.filepath=OUT; bpy.ops.render.render(write_still=True); print("DONE",OUT,flush=True)
