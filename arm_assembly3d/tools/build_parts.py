
import struct, base64, json, math, re
import numpy as np
import xml.etree.ElementTree as ET

ASSET='simulation/xlerobot/meshes/xlerobot/assets/'
URDF='simulation/xlerobot/xlerobot.urdf'

def rpy_to_R(r,p,y):
    cr,sr=math.cos(r),math.sin(r); cp,sp=math.cos(p),math.sin(p); cy,sy=math.cos(y),math.sin(y)
    Rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    Ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
    Rz=np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])
    return Rz@Ry@Rx

def T(xyz,rpy):
    M=np.eye(4); M[:3,:3]=rpy_to_R(*rpy); M[:3,3]=xyz; return M

def axis_rot(axis,q):
    a=np.array(axis,dtype=float); a/=np.linalg.norm(a)
    K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
    M=np.eye(4); M[:3,:3]=np.eye(3)+math.sin(q)*K+(1-math.cos(q))*(K@K); return M

root=ET.parse(URDF).getroot()
joints={}; child_of={}
for j in root.findall('joint'):
    name=j.get('name'); o=j.find('origin'); a=j.find('axis')
    joints[name]=dict(parent=j.find('parent').get('link'), child=j.find('child').get('link'), type=j.get('type'),
        xyz=[float(x) for x in (o.get('xyz') if o is not None else '0 0 0').split()],
        rpy=[float(x) for x in (o.get('rpy') if o is not None else '0 0 0').split()],
        axis=[float(x) for x in (a.get('xyz') if a is not None else '0 0 1').split()])
    child_of[j.find('child').get('link')]=name

POSE={'Rotation_L':0.0,'Pitch_L':0.78,'Elbow_L':1.25,'Wrist_Pitch_L':0.42,'Wrist_Roll_L':0.0,'Jaw_L':0.0}

def world_of(link):
    chain=[]; l=link
    while l in child_of:
        chain.append(child_of[l]); l=joints[child_of[l]]['parent']
    M=np.eye(4)
    for jn in reversed(chain):
        j=joints[jn]; M=M@T(j['xyz'],j['rpy'])
        if j['type'] in ('revolute','continuous'): M=M@axis_rot(j['axis'],POSE.get(jn,0.0))
    return M

vis={}
for ln in root.findall('link'):
    name=ln.get('name')
    for v in ln.findall('visual'):
        g=v.find('geometry'); m=g.find('mesh') if g is not None else None
        if m is None: continue
        sc=m.get('scale'); o=v.find('origin')
        vis.setdefault(name,[]).append(dict(
            file=m.get('filename'),
            scale=[float(x) for x in sc.split()] if sc else [1,1,1],
            xyz=[float(x) for x in (o.get('xyz') if o is not None else '0 0 0').split()],
            rpy=[float(x) for x in (o.get('rpy') if o is not None else '0 0 0').split()]))

STEP={'Base':1,'Rotation_Pitch':2,'Upper_Arm':3,'Lower_Arm':4,'Wrist_Pitch_Roll':5,'Fixed_Jaw':6,'Moving_Jaw':6,'Right_Arm_Camera':7}
def step_of(link):
    if link in STEP: return STEP[link]
    m=re.match(r'(.+)_geom_\d+$', link)
    if m and m.group(1) in STEP: return STEP[m.group(1)]
    return None

meshes={}
def load_stl(path, scale):
    with open(path,'rb') as f: data=f.read()
    n=struct.unpack('<I',data[80:84])[0]
    arr=np.frombuffer(data,dtype=np.uint8,count=50*n,offset=84).reshape(n,50)
    v=arr[:,12:48].copy().view('<f4').reshape(n,3,3).astype(np.float64)
    return (v*np.array(scale)).reshape(-1,3)

BASE=world_of('Base'); inv=np.linalg.inv(BASE)
parts=[]; centers={}
for link,items in vis.items():
    st=step_of(link)
    if st is None: continue
    for it in items:
        key=it['file'].split('/')[-1]
        if key not in meshes: meshes[key]=load_stl(ASSET+key, it['scale'])
        M = inv @ world_of(link) @ T(it['xyz'],it['rpy'])
        parts.append(dict(link=link, mesh=key, step=st, M=M))
        vv=meshes[key]
        c=M[:3,:3]@vv.mean(0)+M[:3,3]
        centers.setdefault(st,[]).append(c)
        print('%-24s s%d %-26s %s' % (link, st, key, M[:3,3].round(3)))

# joints of the right arm, rebased to Base
JOINTS=['Rotation_L','Pitch_L','Elbow_L','Wrist_Pitch_L','Wrist_Roll_L','Jaw_L']
jinfo=[]
for jn in JOINTS:
    j=joints[jn]
    Mj = inv @ world_of(j['parent']) @ T(j['xyz'],j['rpy'])
    ax = Mj[:3,:3] @ np.array(j['axis'],dtype=float)
    ax = ax/np.linalg.norm(ax)
    jinfo.append(dict(name=jn, pos=[round(float(x),5) for x in Mj[:3,3]],
                      axis=[round(float(x),5) for x in ax]))

allv=np.concatenate([meshes[p['mesh']] for p in parts])
print('bbox', allv.min(0).round(3), allv.max(0).round(3))

out={'meshes':{},'parts':[],'joints':jinfo,'bbox':[allv.min(0).tolist(),allv.max(0).tolist()]}
for k,v in meshes.items():
    out['meshes'][k]=dict(n=int(v.shape[0]), b=base64.b64encode(v.astype('<f4').tobytes()).decode())
for p in parts:
    out['parts'].append(dict(link=p['link'],mesh=p['mesh'],step=p['step'],m=[round(float(x),6) for x in p['M'].T.reshape(-1)]))

js='window.ARM_DATA='+json.dumps(out,separators=(',',':'))+';'
open('arm_assembly3d/data/parts.js','w').write(js)
print('parts.js MB', round(len(js)/1e6,2))
