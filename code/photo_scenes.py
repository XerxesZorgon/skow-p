MAIN=[(3.25,5.13,10.40),(6,5.13,10.05),(9,5.13,9.35),(12,5.13,8.35),(15,5.13,7.05),(18.2,5.13,5.95)]
JIB=[(1.95,.25,.6),(2.75,.50,4.45),(4,.90,4.42),(8,2.13,4.38),(12,3.37,4.42),(16.4,4.70,4.75)]
def rig(sheet):
    for n in ("boom",):
        o=OBJ[n]; o.matrix_parent_inverse=Matrix(); o.matrix_local=Matrix.Translation((5.05,0,0))@Matrix.Rotation(math.radians(sheet),4,"Z")@Matrix.Translation((-5.05,0,0))
if SC=="sail":
    sun(30,215,4.2,sky=.13); sea(.42,9); rig(-14); sail("main",MAIN,-.10,-14,5.05); sail("jib",[(z,a,b) for z,a,b in JIB],-.11,-12,.3)
    boat.rotation_euler=(math.radians(9),0,0); boat.location=(0,0,.0); foam(26,1.3); hills(0,0,1500,75,1); hills(0,0,2100,120,3); hills(0,0,1800,90,4); hills(0,0,1700,90,2); camera((-8.0,-18.5,2.6),(6.2,-1.2,7.6),29.5); S["ar"]=1.25; S["ex"]=-.1
if SC=="anchor":
    sun(13,62,3.6,sky=.17); sea(.10,4); hills(0,0,700,60,1); hills(0,0,1100,95,2); hills(0,0,900,60,4); hills(0,0,800,70,3); camera((22.6,-9.5,2.9),(7.4,.1,2.15),37); S["ar"]=.68; S["ex"]=.1
    bpy.ops.mesh.primitive_cylinder_add(radius=.17,depth=5.0,location=(7.75,0,3.38),rotation=(0,math.pi/2,0)); k=bpy.context.object; k.scale=(1.35,.85,1); k.data.materials.append(mat("bag",(.035,.06,.11),.85,bump=(40,.8))); bevel(k,.08,5)
    a,b=Vector((.20,0,1.95)),Vector((4.70,0,16.4)); bpy.ops.mesh.primitive_cylinder_add(radius=.085,depth=(b-a).length,location=(a+b)/2,rotation=(b-a).to_track_quat("Z","Y").to_euler()); k=bpy.context.object; k.data.materials.append(mat("roll",(.80,.80,.77),.8,bump=(30,.6))); k.data.shade_smooth()
    for x in (5.2,6.8): area((x,0,2.3),(x,0,0),.6,.6,30,(1,.72,.42))
if SC in("saloon","helm"):
    sun(36,140,3.2,sky=.30); sea(.12,4,z=-.02,rep=5); hills(0,0,420,45,1); hills(0,0,600,60,2); hills(0,0,520,45,4)
    # furnishing that the model leaves out
    oak=M["white oak"]; dk=mat("gap",(.03,.03,.03),.8)
    for i in range(4):
        a=5.70+i*.575; bx("front%d"%i,(a+.006,-1.302,.45),(a+.569,-1.284,.80 if i in(0,3) else 1.205),oak,.003); bx("h%d"%i,(a+.20,-1.284,.75 if i in(0,3) else 1.14),(a+.38,-1.268,.765 if i in(0,3) else 1.155),black(),.002)
        if i in(0,3): bx("top%d"%i,(a+.006,-1.302,.815),(a+.569,-1.284,1.205),oak,.003); bx("k%d"%i,(a+.20,-1.284,1.14),(a+.38,-1.268,1.155),black(),.002)
    bx("sink",(7.0,-1.78,1.255),(7.55,-1.42,1.2625),ss(),.004); bx("sink in",(7.03,-1.75,1.2626),(7.52,-1.45,1.2632),mat("bowl",(.20,.20,.21),.3,1)); bx("tap",(7.26,-1.86,1.26),(7.285,-1.835,1.52),ss(),.006); bx("tap2",(7.26,-1.86,1.50),(7.285,-1.66,1.52),ss(),.006)
    for y,c in ((1.42,(.62,.30,.16)),(1.62,(.78,.72,.62))): o=bx("cush",(0,0,0),(.42,.14,.42),mat("c%.1f"%y,c,.95,sheen=.4,bump=(700,.4)),.065); o.location=(5.74+ (y-1.42)*2.0,1.72,.83); o.rotation_euler=(math.radians(-14),0,math.radians(8))
    bx("book",(6.75,.55,1.081),(7.0,.74,1.105),mat("bk",(.12,.22,.33),.6),.003); bx("book2",(6.77,.57,1.106),(6.98,.73,1.122),mat("bk2",(.75,.70,.60),.6),.003)
    for x,y in ((6.15,.80),(6.35,.55)):
        bpy.ops.mesh.primitive_cylinder_add(radius=.038,depth=.09,location=(x,y,1.127)); k=bpy.context.object; k.data.materials.append(mat("cup",(.80,.79,.76),.3,coat=.6)); k.parent=boat; bevel(k,.006,3)
    bx("screen",(4.395,.80,1.50),(4.425,1.20,1.76),mat("scr",(.02,.02,.022),.1,coat=1),.006); bx("pic",(4.4255,.815,1.515),(4.4262,1.185,1.745),mat("chart",(.10,.30,.42),.3,emit=.9))
    for x in (5.0,6.2,7.4):
        for y in (-1.15,1.15): bx("spot",(x-.035,y-.035,2.352),(x+.035,y+.035,2.360),mat("lamp",(1,.86,.66),.3,emit=6))
    area((6.4,0,2.32),(6.4,0,0),3.,1.4,26)
if SC=="saloon": camera((8.16,-.28,1.93),(4.9,.22,1.52),17.5); S["ex"]=.55; S["ar"]=.62
if SC=="helm": camera((5.75,.62,1.80),(2.9,.35,1.55),20); S["ex"]=.45
if SC=="cabin":
    sun(38,120,3.2,sky=.30); sea(.12,4,z=-.02,rep=5); hills(0,0,420,45,1); hills(0,0,600,60,2); hills(0,0,520,45,4)
    bx("throw",(2.75,-.875,.12),(3.45,.875,.374),mat("throw",(.20,.30,.36),.95,sheen=.5,bump=(300,.8)),.05)
    for s in(-1,1): o=bx("cush",(0,0,0),(.13,.45,.40),mat("cu",(.62,.42,.26),.95,sheen=.4,bump=(700,.4)),.06); o.location=(1.95,-.225+s*.40,.43); o.rotation_euler=(0,math.radians(-22),0)
    for s in(-1,1): bx("read",(1.56,s*.62-.02,1.02),(1.66,s*.62+.02,1.06),mat("lamp",(1,.86,.66),.3,emit=9),.006)
    area((3.3,0,1.45),(3.0,0,0),1.2,1.2,9); camera((4.62,-.02,1.78),(2.1,.0,.74),18); S["ex"]=.7; S["ar"]=.66
