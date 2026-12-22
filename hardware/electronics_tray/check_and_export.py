"""Rebuild the tray, clamp and railed middle block in Fusion 360, check the fit and write the STLs.

Needs the Fusion design that make_tray.py was first run in, with the bodies
top_shell_brep and middle_block_brep (Oreo's STLs converted to solids).
Prints the overlap of every pair in mm^3: 0 means no collision.
"""

import os
import struct

import adsk.core
import adsk.fusion

HERE = os.path.dirname(os.path.abspath(__file__))


def run(_context):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    ns = {'__name__': 'tray'}
    with open(os.path.join(HERE, 'make_tray.py')) as f:
        exec(compile(f.read(), 'make_tray.py', 'exec'), ns)
    tray = ns['run']()

    tmp = adsk.fusion.TemporaryBRepManager.get()
    P = adsk.core.Point3D.create

    def body(n):
        for i in range(root.bRepBodies.count):
            if root.bRepBodies.item(i).name == n:
                return root.bRepBodies.item(i)
        return None

    def box(x0, y0, z0, x1, y1, z1):
        S = 0.1
        return tmp.createBox(adsk.core.OrientedBoundingBox3D.create(
            P((x0 + x1) / 2 * S, (y0 + y1) / 2 * S, (z0 + z1) / 2 * S),
            adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
            (x1 - x0) * S, (y1 - y0) * S, (z1 - z0) * S))

    def inter(a, b):
        a = tmp.copy(a)
        b = tmp.copy(b)
        tmp.booleanOperation(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return round(a.volume * 1000, 2)

    shell, mid = body('top_shell_brep'), body('middle_block_brep')
    clamp, block = body('xiao_clamp'), body('middle_block_rails')
    env = {k: box(*v) for k, v in ns['board_envelopes']().items()}
    r = {'tray_cm3': round(tray.volume, 2)}
    if shell and block:
        r['tray/shell'] = inter(tray, shell)
        r['tray/block'] = inter(tray, block)        # must be 0: the tray slides on the rails
        r['block/shell'] = inter(block, shell)      # rails vs the shell's walls and bosses
        r['clamp/shell'] = inter(clamp, shell)
        for k, v in env.items():
            r[k + '/shell'] = inter(v, shell)
    r['clamp/tray'] = inter(clamp, tray)
    for k, v in env.items():
        r[k + '/tray'] = inter(v, tray)
        r[k + '/clamp'] = inter(v, clamp)
    print(r)

    # STLs straight from Fusion's mesh (ExportManager's STL export wrote nothing here)
    for name, fname in (('electronics_tray', 'coconut_electronics_tray.stl'),
                        ('xiao_clamp', 'xiao_clamp.stl'),
                        ('middle_block_rails', 'middle_block_rails.stl')):
        b = body(name)
        if b:
            write_stl(b, os.path.join(HERE, fname))


def write_stl(b, path):
    calc = b.meshManager.createMeshCalculator()
    calc.setQuality(adsk.fusion.TriangleMeshQualityOptions.HighQualityTriangleMesh)
    calc.surfaceTolerance = 0.002
    mesh = calc.calculate()
    c, idx = mesh.nodeCoordinatesAsDouble, mesh.nodeIndices
    n = len(idx) // 3
    with open(path, 'wb') as f:
        f.write(b'Coconut (CERN-OHL-S-2.0) mm'.ljust(80, b' '))
        f.write(struct.pack('<I', n))
        for t in range(n):
            p = [[c[3 * idx[3 * t + k] + j] * 10 for j in range(3)] for k in range(3)]
            u = [p[1][j] - p[0][j] for j in range(3)]
            v = [p[2][j] - p[0][j] for j in range(3)]
            nn = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            ln = sum(x * x for x in nn) ** 0.5 or 1
            f.write(struct.pack('<12fH', *[x / ln for x in nn], *p[0], *p[1], *p[2], 0))
    print('wrote', path, n, 'triangles')
