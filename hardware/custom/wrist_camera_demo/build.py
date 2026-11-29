"""FreeCAD Python (mm). Build a display model, not manufacturing geometry.
macOS: F=/Applications/FreeCAD.app/Contents/Resources; PYTHONPATH=$F/lib $F/bin/python build.py
"""
import json, math
from pathlib import Path
import FreeCAD as A, Part, MeshPart
D=Path(__file__).resolve().parent
OUT=Path('/tmp/xl_wrist_demo_mesh'); OUT.mkdir(exist_ok=True)
source=A.openDocument(str(D.parent/'wrist_camera_trial/WristTrial.FCStd'))
V=A.Vector
# Photo origin: lens axis, x right (+global Z), y down, z inward from window.
angle=math.radians(25); c,s=math.cos(angle),math.sin(angle)
frame=A.Placement(V(-18.302,-13.319,0),A.Rotation(V(0,0,1),V(c,-s,0),V(s,c,0),'ZXY'))
F=8.201; scale=19/258 # uniform; trial middle bore x=-19 mm, photo delta=258 px
X=lambda px:(px-460)*scale
Y=lambda py:(py-132)*scale
box=lambda x,y,z,l,w,h:Part.makeBox(l,w,h,V(x,y,z))
cyl=lambda x,y,z,r,h:Part.makeCylinder(r,h,V(x,y,z))
def rect(l,t,r,b,z,h):return box(X(l),Y(t),z,(r-l)*scale,(b-t)*scale,h)
def ring(x,y,z,ro,ri,h):return cyl(x,y,z,ro,h).cut(cyl(x,y,z-.1,ri,h+.2))
parts={}; manifest=[]
colors=dict(wrist=(133,147,159),tray=(76,129,164),clamp=(234,157,67),fixing=(162,169,178),camera=(35,36,40))
def add(name,shape,group='camera',color=None,world=False):
 if not world:shape=shape.copy();shape.Placement=frame.multiply(shape.Placement)
 assert shape.isValid() and shape.Volume>0,name
 parts[name]=(shape,group);manifest.append(dict(file=name+'.stl',group=group,color=list(color or colors[group])))
for n,g in [('WristBase','wrist'),('TrayInstalled','tray'),('UpperFingerInstalled','clamp'),('LowerFingerInstalled','clamp'),('UpperPivotShim','clamp'),('LowerPivotShim','clamp')]:add(n,source.getObject(n).Shape,g,world=True)
board=rect(12,12,520,230,F,1.6)
for nm,u,v in [('Middle',202,144),('Corner',491,37)]:
 x,y=X(u),Y(v);board=board.cut(cyl(x,y,F-.1,1.18,2)).cut(cyl(x,y,F-.1,1.72,.15));add(nm+'GoldPad',ring(x,y,F,1.72,1.18,.05),color=(211,165,63))
add('PCB',board,color=(39,41,42))
# Recess open at the photo-left edge. Socket, terminals, packages and lens heights are estimates.
housing=rect(10,20,74,132,F-3.5,3.5).cut(rect(8,28,64,124,F-2.95,2.25));add('LeftWireSocket',housing,color=(229,226,211))
for i in range(6):add('ConnectorPin'+str(i+1),rect(25,36+i*14,69,39+i*14,F-1.30,.32),color=(184,163,111))
add('LensBase',box(-6.5,-6.5,F-2.4,13,13,2.4))
add('LensShoulder',cyl(0,0,F-3.4,6.05,1),color=(51,52,56));add('LensBarrel',cyl(0,0,F-7.4,5.75,4),color=(44,45,48));add('LensRim',ring(0,0,F-8,5.75,4.75,.6),color=(51,53,56));add('LensGlass',cyl(0,0,F-7.85,4.75,.45),color=(34,60,80))
for nm,l,t,r,b,h in [('LowerIC',272,156,362,215,1.3),('UpperIC',289,35,367,83,1.1)]:
 add(nm,rect(l,t,r,b,F-h,h));pins=[]
 for i in range(8):
  p=l+4+i*(r-l-10)/7
  for yy in (t-3,b):pins.append(rect(p,yy,p+2,yy+3,F-.18,.18))
 add(nm+'Pins',Part.makeCompound(pins),color=(166,169,163))
for i,(u,v,w,h) in enumerate([(76,160,15,10),(104,160,15,10),(132,164,14,9),(78,185,13,8),(109,188,20,12),(84,211,16,10),(128,215,16,10)]):
 add('Passive'+str(i+1),rect(u,v,u+w,v+h,F-.72,.72),color=(130,110,86)); ends=[rect(e,v,e+2,v+h,F-.73,.73) for e in (u-2,u+w)];add('Solder'+str(i+1),Part.makeCompound(ends),color=(170,173,168))
def hexagon(x,y,z,rad,h):
 pts=[V(x+rad*math.cos(i*math.pi/3),y+rad*math.sin(i*math.pi/3),z) for i in range(6)];return Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(0,0,h))
def screw(n,x,y,head_z,shank_z,length,head_r,head_h):
 sh=cyl(x,y,shank_z,1,length).fuse(cyl(x,y,head_z,head_r,head_h));start=head_z-.01 if head_z<shank_z else head_z+head_h-.65
 add(n,sh.cut(hexagon(x,y,start,.84,.67)),'fixing')
def nut(n,x,y,z):add(n,hexagon(x,y,z,2/math.cos(math.pi/6),1.6).cut(cyl(x,y,z-.1,1,1.8)),'fixing')
for i,(x,y) in enumerate([(x,y) for x in (-13.5,13.5) for y in (-13.5,13.5)],1):
 screw('FrameScrew'+str(i),x,y,-1.8,0,10,1.95,1.8);nut('FrameNut'+str(i),x,y,6.601)
x,y=X(202),Y(144);screw('MiddleScrew',x,y,4.301,6.101,6,1.95,1.8);add('MiddleInsulator',ring(x,y,9.801,2.15,1.05,.4),'fixing',(213,216,199));nut('MiddleNut',x,y,10.201)
for n,y in [('Upper',-13.15),('Lower',13.05)]:
 x=-7.675;screw(n+'FingerScrew',x,y,12.401,4.401,8,1.95,1.9);nut(n+'FingerNut',x,y,4.451);add(n+'Washer',ring(x,y,11.801,2.18,1.04,.6),'fixing')
def dump(path,data):path.write_text(json.dumps(data,indent=2)+'\n')
for p in manifest:
 sh=parts[Path(p['file']).stem][0];m=MeshPart.meshFromShape(Shape=sh,LinearDeflection=.035,AngularDeflection=.15,Relative=False);assert m.isSolid(),p;m.write(str(OUT/p['file']))
dump(OUT/'manifest.json',dict(units='mm',frame='original wrist global',parts=manifest))
A.ParamGet('User parameter:BaseApp/Preferences/Document').SetInt('CountBackupFiles',0)
for docname,only in [('PhotoCamera',True),('WristCameraDemo',False)]:
 d=A.newDocument(docname)
 for n,(sh,g) in parts.items():
  if only and g!='camera':continue
  o=d.addObject('Part::Feature',n);o.Shape=sh
 d.recompute();d.saveAs(str(D/(docname+'.FCStd')));A.closeDocument(d.Name)
# Exact OCC: preserve tangency as zero gap, report penetration volume separately.
rows=[]
for n,(a,g) in parts.items():
 if g!='camera':continue
 for m,(b,k) in parts.items():
  if k=='camera':continue
  dist=a.distToShape(b)[0];vol=a.common(b).Volume if dist<1e-5 else 0
  rows.append(dict(camera=n,other=m,group=k,gap_mm=round(dist,5),overlap_mm3=round(max(0,vol),5)))
dump(D/'fit.json',rows)
