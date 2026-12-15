"""Coconut top shell with ports: Fusion 360 generator script.

Takes Oreo's top shell (body `top_shell_brep`: top_shell.stl converted to a
solid) and makes `top_shell_ports`:
  - a USB-C opening in the back wall, for the XIAO ESP32-S3;
  - an XT30 battery socket: a sleeve on the OUTSIDE of the back wall, left of
    the USB-C opening. The XT30 is pushed into the sleeve from outside, and a
    smaller hole in the wall stops it (it takes the push when you plug the
    battery in), while its wires go inside to the fuse and the PCA9685. Glue it
    in with a drop of hot glue or CA. The sleeve reaches down to the shell's
    bottom edge, so it prints without supports.

Frame and units: as make_tray.py (robot frame, X forward, Y left, Z up, mm).
License: CERN-OHL-S-2.0 (a modified version of Oreo's top_shell.stl).
"""

import adsk.core
import adsk.fusion

SHELL_BOTTOM_Z = 53.8
WALL_OUT_X, WALL_IN_X = -55.08, -53.81   # back wall faces (vertical up to z ~70)

# USB-C opening (same as v1/v2)
USB_Y, USB_Z = -13.1, 67.6
USB_W, USB_H, USB_R = 13.5, 8.0, 2.0

# XT30 (standard, on a cable). Body cross-section, plus fit clearance.
XT30_W, XT30_H = 10.2, 5.2       # body width (Y) x height (Z): measure yours
XT30_CLR = 0.3                   # added to each size: snug, then a drop of glue
XT30_Y, XT30_Z = 8.0, 60.5       # centre of the socket
SLEEVE_L = 11.0                  # how far the sleeve sticks out of the wall (connector body length is ~16)
SLEEVE_WALL = 1.6
STOP_W, STOP_H = 8.0, 3.8        # hole through the wall: wires pass, the body stops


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

    # XT30 sleeve, outside the back wall, down to the shell's bottom edge
    hw, hh = (XT30_W + XT30_CLR) / 2, (XT30_H + XT30_CLR) / 2
    x_out = WALL_OUT_X - SLEEVE_L
    sleeve = box(x_out, XT30_Y - hw - SLEEVE_WALL, SHELL_BOTTOM_Z,
                 WALL_OUT_X + 0.3, XT30_Y + hw + SLEEVE_WALL, XT30_Z + hh + SLEEVE_WALL)
    tmp.booleanOperation(body, sleeve, U)
    # socket for the body (open to the outside), and the smaller stop hole through the wall
    tmp.booleanOperation(body, box(x_out - 1, XT30_Y - hw, XT30_Z - hh, WALL_OUT_X, XT30_Y + hw, XT30_Z + hh), D)
    tmp.booleanOperation(body, box(WALL_OUT_X - 0.5, XT30_Y - STOP_W / 2, XT30_Z - STOP_H / 2,
                                   WALL_IN_X + 1, XT30_Y + STOP_W / 2, XT30_Z + STOP_H / 2), D)
    # small chamfer-like lead-in at the mouth (0.5 mm wider for the first 1 mm)
    tmp.booleanOperation(body, box(x_out - 1, XT30_Y - hw - 0.4, XT30_Z - hh - 0.4,
                                   x_out + 1.0, XT30_Y + hw + 0.4, XT30_Z + hh + 0.4), D)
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
        if root.bRepBodies.item(i).name == 'top_shell_ports':
            root.features.removeFeatures.add(root.bRepBodies.item(i))
    if des.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = root.features.baseFeatures.add()
        bf.startEdit()
        root.bRepBodies.add(body, bf)
        bf.finishEdit()
        bf.name = 'top_shell_ports'
        new = bf.bodies.item(0)
    else:
        new = root.bRepBodies.add(body)
    new.name = 'top_shell_ports'
    return new
