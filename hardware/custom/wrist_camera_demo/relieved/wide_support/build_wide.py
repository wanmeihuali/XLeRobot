"""Alternative lower clamp pivot at x=-19.5; uses original trial tree in memory only.
Run with FreeCAD Python after the parent demo build. V1 and narrow-relief unchanged.
"""
from pathlib import Path
import json
import FreeCAD as A, Part, MeshPart
V=A.Vector; D=Path(__file__).resolve().parent; demo=D.parent.parent
OUT=Path('/tmp/xl_wrist_wide_mesh');OUT.mkdir(exist_ok=True)
A.ParamGet('User parameter:BaseApp/Preferences/Document').SetInt('CountBackupFiles',0)
t=A.openDocument(str(demo.parent/'wrist_camera_trial/WristTrial.FCStd'))
def shift(o,x,y):
 p=o.Placement;p.Base=p.Base+V(x,y,0);o.Placement=p
X=-19.5;dx=X+7.675
for name in ('BottomEdgeLand','BottomNutBoss','ClampScrew001','M2NutPocket001'):
 o=t.getObject(name);assert o and o.Placement.Base.y>0;shift(o,dx,0)
rail=t.LowerRail;end=X-2.85;old=rail.Placement.Base.x;shift(rail,end-old,0);rail.Length=15.85-end
t.recompute();tray=t.AdapterTray.Shape.copy();assert tray.isValid() and len(tray.Solids)==1
single=A.newDocument('WideSupportTray');single.addObject('Part::Feature','WideSupportTray').Shape=tray;single.recompute();single.saveAs(str(D/'WideSupportTray.FCStd'))
def mesh(sh,f):
 m=MeshPart.meshFromShape(Shape=sh,LinearDeflection=.035,AngularDeflection=.15,Relative=False);assert m.isSolid();m.write(str(f))
mesh(tray,D/'WideSupportTray.stl');d=A.openDocument(str(demo/'WristCameraDemo.FCStd'));pl=t.TrayInstalled.LinkPlacement;tray.Placement=pl.multiply(tray.Placement);d.TrayInstalled.Shape=tray
changed={'TrayInstalled','LowerFingerInstalled','LowerPivotShim','LowerFingerScrew','LowerFingerNut','LowerWasher'}
for n in changed-{'TrayInstalled'}:
 sh=d.getObject(n).Shape.copy();sh.translate(pl.Rotation.multVec(V(dx,-.25 if n=='LowerFingerInstalled' else 0,0)));d.getObject(n).Shape=sh
d.recompute();d.saveAs(str(D/'WideSupportAssembly.FCStd'))
m=json.loads(Path('/tmp/xl_wrist_demo_mesh/manifest.json').read_text());names={Path(p['file']).stem:p for p in m['parts']}
for n in changed:mesh(d.getObject(n).Shape,OUT/names[n]['file'])
def dump(f,data):f.write_text(json.dumps(data,indent=2)+'\n')
dump(OUT/'manifest.json',dict(units=m['units'],frame=m['frame'],parts=[p for n,p in names.items() if n in changed]))
rows=[]
for i,a in enumerate(names):
 for b in list(names)[i+1:]:
  if not ({a,b}&changed):continue
  sa,sb=[d.getObject(n).Shape for n in (a,b)];gap=sa.distToShape(sb)[0];vol=max(0,sa.common(sb).Volume) if gap<1e-5 else 0
  rows.append(dict(a=a,b=b,gap_mm=round(gap,5),overlap_mm3=round(vol,5)))
edge=(230-132)*19/258
report=dict(lower_land_depth_mm=edge-5.95,lower_finger_depth_mm=edge-6.05,clamped_area_mm2=4.6*(edge-6.05),changed_pairs=rows,intersections=[r for r in rows if r['overlap_mm3']>1e-5]);dump(D/'wide_fit.json',report);print(report['intersections'])
