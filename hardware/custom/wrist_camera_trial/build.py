"""FreeCAD Python, mm. Run with bundled Python and FreeCAD lib in PYTHONPATH."""
import math, shutil, json
from pathlib import Path
import FreeCAD as A, Part, Mesh, MeshPart
D=Path(__file__).resolve().parent
src=D.parent/'so101_wrist_reference/SO101_wrist_opposite_reference_only.stl'
d=A.newDocument('WristTrial'); V=A.Vector

def obj(typ,name): return d.addObject('Part::'+typ,name)
def box(name,x,y,z,sx,sy,sz):
 o=obj('Box',name);o.Length=sx;o.Width=sy;o.Height=sz;o.Placement.Base=V(x,y,z); return o
def cyl(name,x,y,z,r,h):
 o=obj('Cylinder',name);o.Radius=r;o.Height=h;o.Placement.Base=V(x,y,z);return o
def fuse(name,parts):
 o=obj('MultiFuse',name);o.Shapes=parts;o.Refine=True;return o
def cut(name,a,b):
 o=obj('Cut',name);o.Base=a;o.Tool=b;o.Refine=True;return o
def slot(name,x,y,z,dx,dy,r,h):
 return fuse(name,[cyl(name+'A',x,y,z,r,h),cyl(name+'B',x+dx,y+dy,z,r,h),box(name+'Web',x-(r if dy else 0),y-(r if dx else 0),z,abs(dx) or 2*r,abs(dy) or 2*r,h)])
# Two long rails and right-hand tie, plus USB-side L shaped arm. Rear-view
# PCB front is at z=4.0; only the three designated bearing lands reach it.
base=[box('UpperRail',-21.4,-15.85,0,37.25,5.25,2.4),box('LowerRail',-15.85,10.3,0,31.7,5.55,2.4),box('RightTie',11.15,-14,0,4.7,28,2.4),box('SlotArm',-21.4,-14,0,5.55,15.2,2.4),slot('MiddleBearing',-19.6,.8,0,1.6,0,2.65,4)]
for nm,y,ystart,span in [('Top',-13.15,-15.6,8.15),('Bottom',13.05,5.95,9.7)]:
 base.append(box(nm+'EdgeLand',-10,ystart,0,4.65,span,4));base.append(cyl(nm+'NutBoss',-7.675,y,0,2.65,4))
tray=fuse('TrayBlank',base);holes=[cyl('LegacyBore',x,y,-1,1.18,7) for x in (-13.5,13.5) for y in (-13.5,13.5)]
holes+= [slot('MiddleSlot',-19.6,.8,-1,1.6,0,1.32,7),slot('HeadRecess',-19.6,.8,-.1,1.6,0,2.1,2.0)]
for y in [-13.15,13.05]:
 holes.append(cyl('ClampScrew',-7.675,y,-1,1.15,7));nut=obj('Prism','M2NutPocket');nut.Polygon=6;nut.Circumradius=2.40;nut.Height=1.95;nut.Placement.Base=V(-7.675,y,-.1);holes.append(nut)
tray=cut('AdapterTray',tray,fuse('BoresAndRecesses',holes))
clip=cut('EdgeFinger',box('FingerStock',-2.3,-2.5,0,4.6,10,2.0),slot('FingerTravel',0,0,-1,0,3,1.15,4));rings=[]
for name,h in [('Thin',.8),('Thick',1.6)]:rings.append(cut(name+'Ring',cyl('RingBlank',0,0,0,2.45,h),cyl('RingBore',0,0,-1,1.18,h+2)))
d.recompute()
for o in [tray,clip]+rings: assert len(o.Shape.Solids)==1 and o.Shape.isValid(), o.Name
# Optical datum of original mesh. X right, Y down, Z into wrist.
c,s=math.cos(math.radians(25)),math.sin(math.radians(25));X=V(0,0,1);Y=V(c,-s,0);Z=V(s,c,0);C=V(-18.302,-13.319,0); rot=A.Rotation(X,Y,Z,'ZXY');depth=4.201
pl=A.Placement(C+Z*depth,rot)
def moved(shape,p):
 a=shape.copy();a.Placement=p.multiply(a.Placement);return a
def loc(x,y,z,deg=0):return A.Placement(V(x,y,z),A.Rotation(V(0,0,1),deg))
def link(name,part,p):
 o=d.addObject('App::Link',name);o.LinkedObject=part;o.LinkPlacement=p;return o
assembly=link('TrayInstalled',tray,pl);links=[assembly];installed=moved(tray.Shape,pl)
# Nominal PCB 1.6 is illustrative; omit or change washers as measured.
for nm,y,deg in [('Upper',-13.15,0),('Lower',13.05,180)]:
 links.append(link(nm+'PivotShim',rings[1],pl.multiply(loc(-7.675,y,4))))
 links.append(link(nm+'FingerInstalled',clip,pl.multiply(loc(-7.675,y+(-1.55 if deg==0 else .75),5.6,deg))))
mesh=Mesh.Mesh(str(src));sf=Part.Shape();sf.makeShapeFromMesh(mesh.Topology,.0001);wrist=Part.makeSolid(sf.Shells[0]).removeSplitter();assert wrist.isValid();ref=obj('Feature','WristBase');ref.Shape=wrist
for o in d.Objects:o.Visibility=False
for o in links+[ref]:o.Visibility=True
d.recompute();d.saveAs(str(D/'WristTrial.FCStd'))
def export(sh,file):
 m=MeshPart.meshFromShape(Shape=sh,LinearDeflection=.04,AngularDeflection=.13,Relative=False);assert m.isSolid(),file;m.write(str(D/(file+'.stl')))
export(tray.Shape,'AdapterTray');export(installed,'TrayInstalled');shutil.copyfile(src,D/'WristBase.stl');arr=[moved(clip.Shape,loc(x,0,0)) for x in [0,8]]
for j in range(2):
 for i in range(8):arr.append(moved(rings[j].Shape,loc(i*6.4,13+j*6.4,0)))
export(Part.makeCompound(arr),'SmallParts')
coll=wrist.common(installed).Volume;assert coll<.001,coll
pcb=moved(Part.makeBox(40,18,1.6,V(-35,-10,4)),pl);barrel=moved(Part.makeCylinder(6,14,V(0,0,-10)),pl)
report=dict(shell_tray_intersection_mm3=coll,shell_tray_distance_mm=wrist.distToShape(installed)[0],shell_pcb_intersection_mm3=wrist.common(pcb).Volume,tray_pcb_intersection_mm3=installed.common(pcb).Volume,barrel_shell_gap_mm=wrist.distToShape(barrel)[0],barrel_tray_gap_mm=installed.distToShape(barrel)[0],tray_volume_mm3=tray.Shape.Volume,small_part_count=len(arr),photo_to_world=dict(origin=[C.x,C.y,C.z],x=list(X),y=list(Y),inward=list(Z),tray_depth=depth,pcb_front_depth=depth+4));assert report['shell_pcb_intersection_mm3']<.001 and report['tray_pcb_intersection_mm3']<.001 and report['barrel_shell_gap_mm']>1.9
(D/'verification.json').write_text(json.dumps(report,indent=2)+'\n');print(report)
