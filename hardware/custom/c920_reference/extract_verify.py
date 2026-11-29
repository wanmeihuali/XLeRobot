"""Rebuild or audit the tested single-shell mesh, in source object coordinates.

python3 extract_verify.py /path/to/SO101-lekiwi-nosup.3mf [--write-stl]
Under the FreeCAD Python interpreter, add --write-fcstd or --check-fcstd.
No Part conversion, remeshing, centering, repair or slicer metadata transform.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from zipfile import ZipFile

OUT = Path(__file__).resolve().parent
STL = OUT / 'c920_shell_local_mm.stl'
FCSTD = OUT / 'c920_shell_local_mm.FCStd'
TRI = struct.Struct('<12fH')
ID = (1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0)


def only(nodes):
    n, = nodes
    return n


def transform(node):
    return tuple(map(float, node.get('transform').split())) if 'transform' in node.attrib else ID


def apply(p, m):
    return tuple(sum(p[i] * m[i*3+j] for i in range(3)) + m[9+j] for j in range(3))


def bbox(points):
    return tuple((min(axis), max(axis)) for axis in zip(*points))


def diff(a, b):
    return tuple(x-y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def normal(tri):
    a, b, c = tri
    n = cross(diff(b, a), diff(c, a))
    d = math.sqrt(sum(x*x for x in n))
    return tuple(x/d for x in n) if d else (0, 0, 0)


def f32(p):
    return struct.unpack('<3f', struct.pack('<3f', *p))


def read_source(path):
    with ZipFile(path) as z:
        root = ET.fromstring(z.read('3D/3dmodel.model'))
        item = only(root.findall('{*}build/{*}item'))
        assembly = only(root.findall('{*}resources/{*}object'))
        assert assembly.get('id') == item.get('objectid') == '2'
        component = only(assembly.findall('{*}components/{*}component'))
        ref = component.get('{http://schemas.microsoft.com/3dmanufacturing/production/2015/06}path').lstrip('/')
        model = ET.fromstring(z.read(ref))
        obj = only(model.findall('{*}resources/{*}object'))
        assert obj.get('id') == component.get('objectid') == '1'
        assert root.get('unit') == model.get('unit') == 'millimeter'
        assert transform(component) == ID  # preserve mesh frame verbatim
        mesh = only(obj.findall('{*}mesh'))
        v = [tuple(float(n.get(k)) for k in 'xyz') for n in mesh.findall('{*}vertices/{*}vertex')]
        f = [tuple(int(n.get(k)) for k in ('v1','v2','v3')) for n in mesh.findall('{*}triangles/{*}triangle')]
        print(f'Source: {ref}#{obj.get("id")}; {len(v)} vertices, {len(f)} triangles')
        print('Component:', transform(component), '\nBuild:', transform(item))
        print('Bounds local:', bbox(v), '\nBounds build:', bbox([apply(p, transform(item)) for p in v]))
        return v, f


def topology(faces):
    edges = defaultdict(list)
    adj = [set() for _ in faces]
    for i, (a,b,c) in enumerate(faces):
        for u,v in ((a,b),(b,c),(c,a)):
            edges[min(u,v),max(u,v)].append((i,u<v))
    for refs in edges.values():
        for i,_ in refs:
            adj[i].update(j for j,_ in refs if j!=i)
    todo = set(range(len(faces)))
    sizes = []
    while todo:
        stack = [todo.pop()]
        size = 0
        while stack:
            i = stack.pop()
            size += 1
            other = adj[i] & todo
            todo -= other
            stack.extend(other)
        sizes.append(size)
    print('Edge-connected component sizes:', sizes, '; edge incidence histogram:', dict(Counter(map(len,edges.values()))),
          '; inconsistent 2-face edge orientations:', sum(len(r)==2 and r[0][1]==r[1][1] for r in edges.values()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path)
    for flag in ('write-stl', 'write-fcstd', 'check-fcstd'):
        p.add_argument('--'+flag, action='store_true')
    args = p.parse_args()
    v, f = read_source(args.source)
    topology(f)
    tris = [[v[i] for i in face] for face in f]
    if args.write_stl:
        with STL.open('wb') as s:
            s.write(b'3MF original shell; object-local; units mm'.ljust(80,b'\0') + struct.pack('<I',len(f)))
            for tri in tris:
                s.write(TRI.pack(*normal(tri), *tri[0], *tri[1], *tri[2], 0))
    # Read back disk bytes; compare each indexed face and each corner in order.
    stl = STL.read_bytes()
    assert struct.unpack_from('<I',stl,80)[0] == len(f) and len(stl) == 84+50*len(f)
    worst = 0.
    for i, tri in enumerate(tris):
        record = TRI.unpack_from(stl,84+i*50)
        for j,p in enumerate(tri):
            q = record[3+j*3:6+j*3]
            assert q == f32(p), (i,j,q,p)
            worst = max(worst,max(abs(a-b) for a,b in zip(p,q)))
    print('All ordered STL face corners match source float32; max abs axis error vs XML (mm):',worst)
    print('source SHA256:', hashlib.sha256(args.source.read_bytes()).hexdigest())
    print('STL SHA256:', hashlib.sha256(stl).hexdigest())
    if args.write_fcstd or args.check_fcstd:
        import FreeCAD as App
        import Mesh
        if args.write_fcstd:
            d = App.newDocument('C920ShellReference')
            mesh = d.addObject('Mesh::Feature','OriginalShell')
            mesh.Label = 'Original shell (3MF object-local, mm)'
            mesh.Mesh = Mesh.Mesh(str(STL))
            d.recompute()
            d.saveAs(str(FCSTD))
            App.closeDocument(d.Name)
        d = App.openDocument(str(FCSTD))
        mesh = only(d.Objects)
        assert mesh.TypeId == 'Mesh::Feature' and mesh.Placement.isIdentity()
        pts, faces = mesh.Mesh.Topology
        # FreeCAD may reorder faces on import. Test triangle multiplicity,
        # winding and coordinates, independent of starting corner per triangle.
        def canonical(t):
            a,b,c = t
            return min((a,b,c),(b,c,a),(c,a,b))
        source = Counter(canonical(tuple(f32(p) for p in tri)) for tri in tris)
        actual = Counter(canonical(tuple(tuple(pts[i]) for i in face)) for face in faces)
        assert actual == source
        print('Reopened FCStd:',len(d.Objects),'object;',len(pts),'points;',len(faces),'matching oriented faces')
        App.closeDocument(d.Name)


if __name__ == '__main__':
    main()
