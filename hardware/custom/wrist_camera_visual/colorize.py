"""Save an independent coloured FreeCAD copy. Run under Qt's offscreen backend."""
import sys,json
from pathlib import Path
import FreeCAD as A,FreeCADGui as G
from PySide import QtWidgets
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([]);G.showMainWindow()
meta=json.loads(Path(sys.argv[1]).read_text()); colors={Path(p['file']).stem:p['color'] for p in meta['parts']};src,out=map(Path,sys.argv[2:4]);doc=A.openDocument(str(src.resolve()));count=0
for ob in doc.Objects:
 if ob.Name not in colors:continue
 color=tuple(v/255. for v in colors[ob.Name]);ob.ViewObject.ShapeColor=color;ob.ViewObject.LineWidth=1.
 if 'Shaded' in ob.ViewObject.listDisplayModes(): ob.ViewObject.DisplayMode='Shaded'
 count+=1
assert count>3
# Front three-quarter view using the same data as the assembly illustrations.
C=A.Vector(-18.302,-13.319,0);u=A.Vector(0,0,1);v=A.Vector(.906307787,-.422618262,0);w=A.Vector(.422618262,.906307787,0);back=(-.50*u-.34*v-1*w);back.normalize();right=(-v).cross(back);right.normalize();up=back.cross(right);orientation=A.Rotation(right,up,back,'ZXY');gui=G.activeDocument().activeView();gui.setCameraOrientation(orientation.Q);gui.fitAll();doc.recompute();doc.saveAs(str(out.resolve()));A.closeDocument(doc.Name)
d=A.openDocument(str(out.resolve()));assert all(max(abs(a-b/255.) for a,b in zip(o.ViewObject.ShapeColor[:3],colors[o.Name]))<.006 for o in d.Objects if o.Name in colors);print('Verified colours:',count,'in',out,flush=True);A.closeDocument(d.Name)
