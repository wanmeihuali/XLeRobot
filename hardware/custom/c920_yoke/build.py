"""Run: python build.py (requires numpy, trimesh, lxml, manifold3d, scipy).
Outputs are millimetres in the verified bare-shell STL coordinate frame.
F = R @ p is an auxiliary orthonormal frame. Neither source mesh is scaled.
"""
from geometry import *
import json

def solid(m):
 a=mf.Manifold(mf.Mesh64(np.asarray(m.vertices,dtype=np.float64),np.asarray(m.faces,dtype=np.uint64)));assert a.status()==mf.Error.NoError and not a.is_empty();return a

def box(lo,hi): # aligned frame -> shell local
 b=mf.Manifold.cube(tuple(np.subtract(hi,lo))).translate(tuple(lo));return b.transform(np.c_[R.T,np.zeros(3)])

def tri(a):
 q=a.to_mesh64();return t.Trimesh(q.vert_properties[:,:3],q.tri_verts,process=False)

def main():
 s,d=load();S=solid(s);D0=solid(d);shift=R.T@[17.,0.,-51.];D=D0.translate(tuple(shift));
 rails=[box([5.03,y0,-30.5],[28.2,y1,-19]) for y0,y1 in [(-13,-4.8),(4.8,13)]]
 # Upper trapezoidal gussets reach thick corner below the camera-bay floor.
 poly=np.array([[5.03,-19.3],[24,-19.3],[12,-10.7],[5.03,-10.7]]) # (X,Z)
 for i,(yl,yh) in enumerate([(-13,-4.8),(4.8,13)]):
  g=mf.CrossSection([poly]).extrude(yh-yl).transform([[1,0,0,0],[0,0,-1,yh],[0,1,0,0]])
  rails[i]=rails[i]+g.transform(np.c_[R.T,np.zeros(3)])
 A=D+rails[0]+rails[1]; U=S+A;overlaps=[[float((v^w).volume()) for w in (S,D)] for v in rails]; assert min(np.ravel(overlaps))>10
 assert U.status()==mf.Error.NoError and len(U.decompose())==1
 # All of the camera bay above its original floor; the full open-ended
 # underside channel from its inner wall toward -X, including continuation
 # down to the new assembly's lowest point, must be free of additions.
 for lo,hi in [([-100,-70,-8.52],[100,70,100]),([-100,-70,-100],[4.56,70,100])]: assert (A^box(lo,hi)).is_empty()
 # No added material over either original tiny skirt bore (+X access ray)
 assert (A^box([4.56,14.45,-25.5],[100,15.55,-23.2])).is_empty()
 assert (A^box([4.56,-15.55,-25.5],[100,-14.45,-23.2])).is_empty()
 # In the complete servo envelope, not just at four hole centers, donor and
 # final material must be exactly equal. The protected region extends 19.6 mm
 # above pivot centre to donor F.Z=8, taking in both cheeks and horn seats.
 G=box([-100,-100,-120],[100,100,-43]);e1=((U-D)^G).volume();e2=((D-U)^G).volume();assert abs(e1)+abs(e2)<1e-7
 dest=HERE/'c920_shell_pitch_yoke.stl';tri(U).export(dest);final=t.load(dest);assert final.is_volume and final.is_watertight and len(final.split(only_watertight=False))==1
 # Compare the original and reloaded triangles in the protected region by
 # winding-preserving cyclic vertex order, not vertex indexing.
 def keys(tris):
  from collections import Counter
  def k(row):
   a,b,c=map(tuple,row);return min((a,b,c),(b,c,a),(c,a,b))
  mask=np.max((tris@R.T)[:,:,2],axis=1)<-43.001
  return Counter(k(row) for row in tris[mask].astype('float32'))
 orig=keys((np.asarray(d.triangles)+shift));actual=keys(final.triangles);exact=(orig&actual).total()
 assert exact==orig.total()==actual.total()
 # Strict solid agreement above; STL boolean engine may retriangulate coplanar faces.
 print(json.dumps(dict(shell_frame_rows=R.tolist(),donor_translation_shell_local=shift.tolist(),rail_overlap_mm3_shell_then_donor=overlaps,protected_volume_differences_mm3=[e1,e2],protected_original_faces=orig.total(),protected_final_faces=actual.total(),exact_oriented_faces_in_common=exact,final_bounds=final.bounds.tolist(),final_faces=len(final.faces),final_volume_mm3=final.volume,components=1),indent=2))
if __name__=='__main__':main()
