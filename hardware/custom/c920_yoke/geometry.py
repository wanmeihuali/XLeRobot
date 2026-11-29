import hashlib
from pathlib import Path
import numpy as np,trimesh as t, manifold3d as mf, zipfile
from lxml import etree as E
HERE=Path(__file__).resolve().parent
HW=HERE.parents[1]
X=np.array([.99992385,.00872517,.00872725]);X/=np.linalg.norm(X)
Y=np.array([-.00872654,.99996192,.000076]);Z=np.cross(X,Y);Z/=np.linalg.norm(Z);Y=np.cross(Z,X);R=np.array([X,Y,Z]) # rows: axes in shell local frame

def load():
 archive=HW/'XLeRobot_0_3_0.3mf';shell=HW/'custom/c920_reference/c920_shell_local_mm.stl'
 for p,h in [(archive,'4b41ae03895144ffff0a22b0d1a76e02d4ff0db0bc5ff0066ab528df8ce4fa4d'),(shell,'b5b206dc9d412cada43f00c6200e65eff740ce21529902637592ca21720a5814')]:
  if hashlib.sha256(p.read_bytes()).hexdigest()!=h:raise ValueError(f'Unexpected input: {p}')
 with zipfile.ZipFile(archive) as z, z.open('3D/3dmodel.model') as stream:
  for _,o in E.iterparse(stream,events=('end',),tag='{*}object'):
   if o.get('id')=='23':
    mesh=o.find('{*}mesh'); d=t.Trimesh([[float(v.get(k)) for k in 'xyz'] for v in mesh[0]],[[int(v.get(k)) for k in ('v1','v2','v3')] for v in mesh[1]]);break
   o.clear()
 return t.load(HW/'custom/c920_reference/c920_shell_local_mm.stl'),d
