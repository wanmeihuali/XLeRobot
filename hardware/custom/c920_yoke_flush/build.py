"""Run: python build.py (requires numpy, trimesh, lxml, manifold3d, scipy).
Outputs are millimetres in the verified bare-shell STL coordinate frame.
F = R @ p is an auxiliary orthonormal frame. Neither source mesh is scaled.
"""
from pathlib import Path
import sys
sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'c920_yoke'))
from geometry import R, load, np, mf, t
import hashlib
import json

def solid(m):
 a=mf.Manifold(mf.Mesh64(np.asarray(m.vertices,dtype=np.float64),np.asarray(m.faces,dtype=np.uint64)));assert a.status()==mf.Error.NoError and not a.is_empty();return a

def box(lo,hi): # aligned frame -> shell local
 b=mf.Manifold.cube(tuple(np.subtract(hi,lo))).translate(tuple(lo));return b.transform(np.c_[R.T,np.zeros(3)])

def tri(a):
 q=a.to_mesh64();return t.Trimesh(q.vert_properties[:,:3],q.tri_verts,process=False)

def main():
 s,d=load(); shift=R.T@[17.,0.,-51.]; D=solid(d).translate(tuple(shift))
 # Area-weighted plane intercept of the outermost broad +X panel; reject edges.
 def plane(m):
  v=m.vertices@R.T; f=m.faces; x=v[f,0].mean(axis=1)
  mask=((m.face_normals@R[0])>.99999)&(x>v[:,0].max()-.005)
  assert m.area_faces[mask].sum()>200 and np.ptp(x[mask])<.001
  return float(np.average(x[mask],weights=m.area_faces[mask]))
 shell_front=plane(s); donor_front=plane(d)+17; dx=donor_front-shell_front
 assert 13.407<dx<13.409
 S=solid(s).translate(tuple(R.T@[dx,0,0])); poly=[[18.5,-30.5],[28.2,-30.5],[28.2,-19.3],[25.4,-10.7],[18.5,-10.7]]
 rails=[]
 for yl,yh in [(-13,-4.8),(4.8,13)]:
  g=mf.CrossSection([poly]).extrude(yh-yl).transform([[1,0,0,0],[0,0,-1,yh],[0,1,0,0]])
  rails.append(g.transform(np.c_[R.T,np.zeros(3)]))
 A=D+rails[0]+rails[1]; U=S+A;overlaps=[[float((v^w).volume()) for w in (S,D)] for v in rails]; assert min(np.ravel(overlaps))>10
 shoulder=[(r^S^box([20,-15,-14],[26,15,-10.69])).volume() for r in rails];assert min(shoulder)>10
 assert U.status()==mf.Error.NoError and len(U.decompose())==1
 for lower,upper in [([-100,-70,-8.52],[100,70,100]),([-100,-70,-25.52],[4.57+dx,70,100]),([4.56+dx,14.45,-25.52],[100,15.55,-23.2]),([4.56+dx,-15.55,-25.52],[100,-14.45,-23.2])]:assert (A^box(lower,upper)).is_empty()
 # Extract actual vertices of the bore lip; clearance is a conservative Y gap.
 v=d.vertices@R.T+[17,0,-51]; lip=v[(abs(v[:,2]+27.45965)<.001)&(abs(v[:,0]-16.97536)<3.51)&(abs(v[:,1])<3.51)]
 assert len(lip)>80 and np.ptp(lip[:,1])>6.99
 gap=4.8-max(abs(lip[:,1]));assert gap>1.299
 assert ((rails[0]+rails[1])^box([-100,-4.799,-100],[100,4.799,100])).is_empty()
 # In the complete servo envelope, not just at four hole centers, donor and
 # final material must be exactly equal. The protected region extends 19.6 mm
 # above pivot centre to donor F.Z=8, taking in both cheeks and horn seats.
 G=box([-100,-100,-120],[100,100,-43]);e1=((U-D)^G).volume();e2=((D-U)^G).volume();assert abs(e1)+abs(e2)<1e-7
 dest=HERE/'c920_shell_pitch_yoke_flush.stl';tri(U).export(dest);final=t.load(dest);assert final.is_volume and final.is_watertight and len(final.split(only_watertight=False))==1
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
 report=dict(shell_outer_x=shell_front,yoke_front_x=donor_front,shell_shift_F=[dx,0,0],rib_polygon_F_xz=poly,shoulder_overlap_mm3=shoulder,center_bore_lateral_clearance_mm=gap,stl_sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),shell_frame_rows=R.tolist(),donor_translation_shell_local=shift.tolist(),rail_overlap_mm3_shell_then_donor=overlaps,protected_volume_differences_mm3=[e1,e2],protected_original_faces=orig.total(),protected_final_faces=actual.total(),exact_oriented_faces_in_common=exact,final_bounds=final.bounds.tolist(),final_faces=len(final.faces),final_volume_mm3=final.volume,components=1)
 text=json.dumps(report,indent=2);(HERE/'verification.json').write_text(text+'\n');print(text)
if __name__=='__main__':main()