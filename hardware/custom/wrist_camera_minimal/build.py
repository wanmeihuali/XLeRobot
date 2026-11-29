"""Rebuild with the FreeCAD distribution's Python, from any directory. Units: mm."""
import json, math, shutil
from pathlib import Path
import FreeCAD as A, Part, MeshPart
D=Path(__file__).resolve().parent
T=Path('/tmp/xl_wrist_minimal_mesh'); T.mkdir(exist_ok=True)
V=A.Vector
c,s=math.cos(math.radians(25)),math.sin(math.radians(25))
frame=A.Placement(V(-18.302,-13.319,0),A.Rotation(V(0,0,1),V(c,-s,0),V(s,c,0),'ZXY'))
def move(sh,p):
 sh=sh.copy(); sh.Placement=p.multiply(sh.Placement); return sh
def cyl(x,y,z,r,h):return Part.makeCylinder(r,h,V(x,y,z))
def box(x,y,z,l,w,h):return Part.makeBox(l,w,h,V(x,y,z))
def contour(points,z,h):
 edges=[];p=V(*points[0],z)
 for q in points[1:]+[points[0]]:
  if len(q)==4:
   m=V(q[0],q[1],z);end=V(q[2],q[3],z);edges.append(Part.Arc(p,m,end).toShape())
  else:
   end=V(*q,z);edges.append(Part.makeLine(p,end))
  p=end
 return Part.Face(Part.Wire(edges)).extrude(V(0,0,h))
baseDoc=A.openDocument(str(D.parent/'wrist_camera_trial/WristTrial.FCStd'));base=move(baseDoc.WristBase.Shape,frame.inverse());cam=A.openDocument(str(D.parent/'wrist_camera_demo/PhotoCamera.FCStd'))
F=8.201;scale=19/258;yb=(230-132)*scale;yt=(12-132)*scale;xm=-19;ym=12*scale
# Imported polygon faces are microscopically noncoplanar. Allow a 0.006-mm
# skin (less than one FDM layer) to avoid unstable coincident Boolean faces.
plugs=[cyl(x,y,-.006,2.4,4.212) for x in (-13.5,13.5) for y in (-13.5,13.5)]
plugs.append(box(-12.8,-8.3,-.006,25.6,16.6,4.212))
body=base.multiFuse(plugs).cut(cyl(0,0,-.1,8.5,4.5)).cut(Part.makeCone(9.0,8.5,.5,V(0,0,-.01))).removeSplitter()
# Skim the original front plane by 0.02 mm across its full width so plug
# boundaries disappear even in high-resolution renders; arm interface is behind it.
body=body.cut(box(-18,-16,-.1,36,35,.12)).removeSplitter()
# A slim opaque wing shading the board from the front. Free socket exit at left.
wing=contour([(-15,-12),(-21,-11.6),(-31.9,-10.55),(-33.8,-9.6,-34.1,-7.5),(-34.1,6.2),(-33.5,8.3,-31.7,8.95),(-21,9.75),(-15,10.2)],1.65,2.05)
# Stiff blind tapped boss and two bearing pads directly under board edges.
boss=cyl(xm,ym,2.4,2.55,F-2.4)
# Low skids outside the PCB. Two faces oppose rotation without preload.
rails=[]
for top in (True,False):
 y=yt-.25-1.35 if top else yb+.25
 rail=box(-29.8,y,3.4,8,1.35,5.95);rails.append(rail)
 # narrow lands only on component-free front edge. Stops never overhang rear.
 yy=yt-.5 if top else yb-.65
 rails.append(box(-28 if top else -32.35,yy,3.4,3.0,1.15,F-3.4))
# Close long wing overlap prior to boring, independent of fastener.
join=body.common(wing).Volume
body=body.multiFuse([wing,boss]+rails).cut(cyl(xm,ym,F-4.35,.8,4.55)).removeSplitter()
assert join>5 and body.isValid() and len(body.Solids)==1,(join,len(body.Solids))
# ISO 4762 envelope; pitch/thread flanks not modeled. Tap M2x0.4 after printing.
rear=F+1.6;shank=cyl(xm,ym,rear-5,.999,5);head=cyl(xm,ym,rear,1.9,2);pts=[V(xm+.866*math.cos(i*math.pi/3),ym+.866*math.sin(i*math.pi/3),rear+1) for i in range(6)]
screw=shank.fuse(head).cut(Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(0,0,1.2))).removeSplitter()
world=move(body,frame);fix=move(screw,frame);parts=[('MinimalWrist','wrist',world,[102,110,118]),('RearM2x5','fixing',fix,[115,120,125])]
A.ParamGet('User parameter:BaseApp/Preferences/Document').SetInt('CountBackupFiles',0)
def add(d,n,sh):o=d.addObject('Part::Feature',n);o.Shape=sh
for n,asm in [('MinimalWrist',False),('MinimalAssembly',True)]:
 d=A.newDocument(n);add(d,'MinimalWrist',world)
 if asm:
  add(d,'RearM2x5',fix)
  for o in cam.Objects:add(d,o.Name,o.Shape)
 d.recompute();d.saveAs(str(D/(n+'.FCStd')));A.closeDocument(d.Name)
manifest=[]
for n,g,sh,col in parts:
 m=MeshPart.meshFromShape(Shape=sh,LinearDeflection=.035,AngularDeflection=.12,Relative=False);assert m.isSolid() and m.countComponents()==1,(n,m.isSolid(),m.countComponents());m.write(str(D/(n+'.stl')));shutil.copyfile(D/(n+'.stl'),T/(n+'.stl'));manifest.append(dict(file=n+'.stl',group=g,color=col))
def dump(p,a):p.write_text(json.dumps(a,indent=2)+'\n')
dump(D/'manifest.json',dict(units='mm',frame='original wrist global',parts=manifest));shutil.copyfile(D/'manifest.json',T/'manifest.json')
rows=[]
for o in cam.Objects:
 for n,g,sh,col in parts:
  gap=o.Shape.distToShape(sh)[0];vol=max(0,o.Shape.common(sh).Volume) if gap<.00001 else 0; rows.append(dict(camera=o.Name,other=n,gap_mm=round(gap,6),common_mm3=round(vol,8)))
dump(D/'verification.json',dict(camera_count=len(cam.Objects),root_overlap_mm3=join,solid_volume_mm3=body.Volume,parts=rows,thread_envelope_overlap_mm3=fix.common(world).Volume));assert max(r['common_mm3'] for r in rows)<1e-5
