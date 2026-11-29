"""Build the flush variant (mm) using FreeCAD's Python; previous project is read-only."""
from pathlib import Path
import FreeCAD as A
import Part, Sketcher
import numpy as np

HERE = Path(__file__).resolve().parent
FRONT_SHIFT = 13.4082
X = np.array([.99992385,.00872517,.00872725]); X /= np.linalg.norm(X)
Y = np.array([-.00872654,.99996192,.000076]); Z = np.cross(X,Y); Z /= np.linalg.norm(Z); Y = np.cross(Z,X)
R = np.array([X,Y,Z]); tf = np.eye(4); tf[:3,:3] = R.T
orient = A.Placement(A.Matrix(*tf.ravel())).Rotation
previous = A.openDocument(str(HERE.parent/'c920_yoke_cad'/'C920_pitch_mount.FCStd'))
# Shape.copy retains the as-assembled placement in the prior document.
shell_shape, fork_shape = previous.Shell.Shape.copy(), previous.Fork.Shape.copy()
A.closeDocument(previous.Name)
shell_shape.translate(A.Vector(*(X*FRONT_SHIFT)))
doc = A.newDocument('C920Flush'); parts = []
for name,shape in [('Shell',shell_shape),('Fork',fork_shape)]:
    obj=doc.addObject('Part::Feature',name); obj.Shape=shape; parts.append(obj)
profile=[(18.50,-30.5),(28.20,-30.5),(28.20,-19.3),(25.40,-10.7),(18.50,-10.7)]
for i,yl in enumerate([-13., 4.8],1):
    sk=doc.addObject('Sketcher::SketchObject','Profile'+str(i));sk.Label='External rib profile '+str(i)
    sk.Placement=A.Placement(A.Vector(*(R.T@[0.,yl,0.])),orient.multiply(A.Rotation(A.Vector(1,0,0),-90)))
    for a,b in zip(profile,profile[1:]+profile[:1]):
        k=sk.addGeometry(Part.LineSegment(A.Vector(a[0],-a[1],0),A.Vector(b[0],-b[1],0)),False)
        sk.addConstraint(Sketcher.Constraint('Block',k))
    rib=doc.addObject('Part::Extrusion','Rib'+str(i));rib.Base=sk;rib.DirMode='Normal';rib.LengthFwd=8.2;rib.Solid=True;sk.Visibility=False;parts.append(rib)
mount=doc.addObject('Part::MultiFuse','Mount');mount.Shapes=parts;mount.Refine=True;doc.recompute()
for obj in parts: obj.Visibility=False
mount.Visibility=True
s=mount.Shape;assert len(s.Solids)==1 and s.isValid() and s.Volume>0
base=str(HERE/'C920_flush');doc.saveAs(base+'.FCStd');s.exportStep(base+'.step');volume=s.Volume
# Independent disk read (as a CAD solid, not a mesh or compound).
A.closeDocument(doc.Name);rt=Part.read(base+'.step');assert len(rt.Solids)==1 and rt.isValid() and abs(rt.Volume-volume)<.05
print('STEP re-read: 1 valid solid, volume mm3',rt.Volume)
