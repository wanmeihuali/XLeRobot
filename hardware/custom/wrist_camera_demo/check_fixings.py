"""Check every modeled screw/nut/washer against all six original installed bodies."""
import json
from pathlib import Path
import FreeCAD as A, Part
D=Path(__file__).resolve().parent
parts=json.loads(Path('/tmp/xl_wrist_demo_mesh/manifest.json').read_text())['parts']
d=A.openDocument(str(D/'WristCameraDemo.FCStd'));out=[]
for p in parts:
 if p['group']!='fixing':continue
 for q in parts:
  if q['group'] not in ('wrist','tray','clamp'):continue
  n,m=[Path(f['file']).stem for f in (p,q)];a,b=[d.getObject(k).Shape for k in (n,m)]
  dist=a.distToShape(b)[0];vol=max(0,a.common(b).Volume) if dist<1e-5 else 0
  out.append(dict(fixing=n,other=m,gap_mm=round(dist,5),overlap_mm3=round(vol,5)))
(D/'fixing_fit.json').write_text(json.dumps(out,indent=2)+'\n');print([r for r in out if r['overlap_mm3']>0])
