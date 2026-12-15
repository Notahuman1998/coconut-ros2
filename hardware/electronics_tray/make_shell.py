"""Coconut top shell with a USB-C opening: Fusion 360 generator script.

Takes Oreo's top shell (body `top_shell_brep`: top_shell.stl converted to a
solid) and makes `top_shell_usb`: the same shell with a USB-C opening in the
back wall, for the XIAO ESP32-S3.

Frame and units: as make_tray.py (robot frame, X forward, Y left, Z up, mm).
License: CERN-OHL-S-2.0 (a modified version of Oreo's top_shell.stl).
"""

import adsk.core
import adsk.fusion

WALL_OUT_X, WALL_IN_X = -55.08, -53.81   # back wall faces (vertical up to z ~70)

# USB-C opening (same as v1/v2)
USB_Y, USB_Z = -13.1, 67.6
USB_W, USB_H, USB_R = 13.5, 8.0, 2.0

def build_ports(shell):
    tmp = adsk.fusion.TemporaryBRepManager.get()
    P = adsk.core.Point3D.create
    S = 0.1
    U = adsk.fusion.BooleanTypes.UnionBooleanType
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType

    def box(x0, y0, z0, x1, y1, z1):
        x0, x1 = min(x0, x1), max(x0, x1)
        y0, y1 = min(y0, y1), max(y0, y1)
        z0, z1 = min(z0, z1), max(z0, z1)
        return tmp.createBox(adsk.core.OrientedBoundingBox3D.create(
            P((x0 + x1) / 2 * S, (y0 + y1) / 2 * S, (z0 + z1) / 2 * S),
            adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
            (x1 - x0) * S, (y1 - y0) * S, (z1 - z0) * S))

    def xcyl(x0, x1, y, z, d):
        return tmp.createCylinderOrCone(P(x0 * S, y * S, z * S), d / 2 * S,
                                        P(x1 * S, y * S, z * S), d / 2 * S)

    def rrect_x(x0, x1, yc, zc, w, h, r):
        """Rounded rectangle prism along X."""
        b = box(x0, yc - w / 2 + r, zc - h / 2, x1, yc + w / 2 - r, zc + h / 2)
        tmp.booleanOperation(b, box(x0, yc - w / 2, zc - h / 2 + r, x1, yc + w / 2, zc + h / 2 - r), U)
        for dy in (-1, 1):
            for dz in (-1, 1):
                tmp.booleanOperation(b, xcyl(x0, x1, yc + dy * (w / 2 - r), zc + dz * (h / 2 - r), 2 * r), U)
        return b

    body = tmp.copy(shell)
    # USB-C opening
    tmp.booleanOperation(body, rrect_x(WALL_OUT_X - 1, WALL_IN_X + 1, USB_Y, USB_Z, USB_W, USB_H, USB_R), D)

    return body


def run(context=None):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    shell = None
    for i in range(root.bRepBodies.count):
        if root.bRepBodies.item(i).name == 'top_shell_brep':
            shell = root.bRepBodies.item(i)
    body = build_ports(shell)
    for i in range(root.bRepBodies.count - 1, -1, -1):
        if root.bRepBodies.item(i).name == 'top_shell_usb':
            root.features.removeFeatures.add(root.bRepBodies.item(i))
    if des.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = root.features.baseFeatures.add()
        bf.startEdit()
        root.bRepBodies.add(body, bf)
        bf.finishEdit()
        bf.name = 'top_shell_usb'
        new = bf.bodies.item(0)
    else:
        new = root.bRepBodies.add(body)
    new.name = 'top_shell_usb'
    return new
