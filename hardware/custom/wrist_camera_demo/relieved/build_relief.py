"""Variant: trim only the front edge of the lower tray bearing land. All placement unchanged.
Run after ../build.py with the same FreeCAD Python. No original files are saved.
"""
import json,math
from pathlib import Path
import FreeCAD as A, Part, MeshPart
D=Path(__file__).resolve().parent; OUT=Path('/tmp/xl_wrist_relief_mesh');OUT.mkdir(exist_ok=True)
V=A.Vector
trial=A.openDocument(str(D.parent.parent/'wrist_camera_trial/WristTrial.FCStd'))
d=A.newDocument('RelievedTray');stock=d.addObject('Part::Feature','UnmodifiedTrialTray');stock.Shape=trial.AdapterTray.Shape.copy()
# Rectangular notch, open on the inner edge. Stop well before the lower pivot screw/boss.
cut=d.addObject('Part::Box','LowerBearingTrim');cut.Length=4.85;cut.Width=1.05;cut.Height=4.2;cut.Placement.Base=V(-10.1,5.8,-.1)
o=d.addObject('Part::Cut','RelievedAdapterTray');o.Base=stock;o.Tool=cut;o.Refine=True;d.recompute();stock.Visibility=False;cut.Visibility=False
sh=o.Shape.copy();assert sh.isValid() and len(sh.Solids)==1
removed=stock.Shape.Volume-sh.Volume
assert abs(removed-4.65*.9*4)<1e-4
A.ParamGet('User parameter:BaseApp/Preferences/Document').SetInt('CountBackupFiles',0)
d.saveAs(str(D/'RelievedTray.FCStd'))
def mesh(sh,f):
 m=MeshPart.meshFromShape(Shape=sh,LinearDeflection=.035,AngularDeflection=.15,Relative=False);assert m.isSolid();m.write(str(f))
mesh(sh,D/'RelievedAdapterTray.stl');sh.Placement=trial.TrayInstalled.LinkPlacement.multiply(sh.Placement);mesh(sh,OUT/'TrayInstalled.stl')
def dump(p,data):p.write_text(json.dumps(data,indent=2)+'\n')
m=json.loads(Path('/tmp/xl_wrist_demo_mesh/manifest.json').read_text());dump(OUT/'manifest.json',dict(units=m['units'],frame=m['frame'],parts=[p for p in m['parts'] if p['file']=='TrayInstalled.stl']))
base=A.openDocument(str(D.parent/'WristCameraDemo.FCStd'));base.TrayInstalled.Shape=sh;base.recompute();base.saveAs(str(D/'RelievedWristCameraDemo.FCStd'))
rows=[]
for p in m['parts']:
 if p['group']!='camera':continue
 n=Path(p['file']).stem;a=base.getObject(n).Shape;dist=a.distToShape(sh)[0];vol=a.common(sh).Volume if dist<1e-5 else 0;rows.append(dict(camera=n,other='TrayInstalled',group='tray',gap_mm=round(dist,5),overlap_mm3=round(max(0,vol),5)))
allrows=[r for r in json.loads((D.parent/'fit.json').read_text()) if r['other']!='TrayInstalled']+rows
assert max(r['overlap_mm3'] for r in allrows)==0
width=4.65;overlap=(230-132)*19/258-6.85
report=dict(removed_mm3=removed,cut_inner_edge_y_mm=6.85,remaining_land_pcb_contact_width_mm=overlap,remaining_land_pcb_contact_area_mm2=width*overlap,remaining_directly_sandwiched_area_mm2=4.6*overlap,camera_vs_installed_pairs=len(allrows),maximum_overlap_mm3=0,tray_pairs=rows);dump(D/'relief_fit.json',report)
print({r['camera']:r['gap_mm'] for r in rows if r['camera'] in ('LowerIC','LowerICPins','LensBase')},report['remaining_directly_sandwiched_area_mm2'])
