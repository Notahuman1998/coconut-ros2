"""Coconut battery cover (slide-on, with a snap): Fusion 360 generator script.

Takes Oreo's bottom cover (body `bottom_cover_brep`: bottom_cover.stl converted
to a solid) and makes `bottom_cover_latch`, which closes the battery bay
without screws:
  - Two L-hooks on top of the cover, at the front and back ends (where Oreo's
    screws were). They go up into pockets in the middle block; when the cover
    slides forward 2.4 mm, their lips catch under ledges in the block.
  - A flexible tongue at the back right, with a barb on top. When the cover is
    fully forward, the barb clicks up into a pocket in the block, so the cover
    can't slide back. A tab on the tongue sticks out 2.5 mm behind the robot.
The 4 screw holes are filled. Oreo's 4 magnet pockets stay (magnets optional).
The matching pockets in the middle block are cut by make_tray.py (latch_*).

To close: hold the cover flat, 2.4 mm behind its closed place, push it up
against the block, and slide it forward until it clicks.
To open: press the tongue's tab (back right) down, slide the cover back 2.4 mm
and lower it.

Frame and units: as make_tray.py (robot frame, X forward, Y left, Z up, mm).
License: CERN-OHL-S-2.0 (a modified version of Oreo's bottom_cover.stl).
"""

import adsk.core
import adsk.fusion

COVER_TOP = 38.1          # cover top = middle block bottom
COVER_BOTTOM = 30.8

# L-hooks (must match LATCH_* in make_tray.py): post x, lip x (lip points forward)
HOOKS = [((45.6, 47.6), (47.6, 50.0)),       # front
         ((-49.8, -47.8), (-47.8, -45.4))]   # back
HOOK_HALF_W = 5.0                 # hooks are 10 mm wide (Y)
HOOK_LIP_Z = (40.8, 42.6)

# Snap tongue at the back right: flexes down, barb on top
TONGUE_Y = (-21.0, -15.0)
TONGUE_X = (-57.6, -41.0)         # from the finger tab (outside) to the root
TONGUE_Z = (36.6, COVER_TOP)      # 1.5 mm thick, flush with the cover top
FREE_X = (-55.3, -41.5)           # the tongue is free between these (cut around)
RELIEF_Z = 34.0                   # room under the tongue to flex down
SLOT_W = 0.8                      # cut on each side of the tongue
BARB_X = (-53.4, -52.6, -51.4)    # lock face, end of the flat top, end of the ramp
BARB_TOP = 39.3

# Screw holes to fill (Oreo's front and back M2 screw holes)
FILL = [(-49.5, -42.5), (42.0, 49.5)]
FILL_HALF_W = 8.4                 # stop short of the magnet pockets at |y| = 8.7


def build_cover(cover):
    tmp = adsk.fusion.TemporaryBRepManager.get()
    P = adsk.core.Point3D.create
    V = adsk.core.Vector3D.create
    S = 0.1
    U = adsk.fusion.BooleanTypes.UnionBooleanType
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType

    def box(x0, y0, z0, x1, y1, z1):
        x0, x1 = min(x0, x1), max(x0, x1)
        y0, y1 = min(y0, y1), max(y0, y1)
        z0, z1 = min(z0, z1), max(z0, z1)
        return tmp.createBox(adsk.core.OrientedBoundingBox3D.create(
            P((x0 + x1) / 2 * S, (y0 + y1) / 2 * S, (z0 + z1) / 2 * S), V(1, 0, 0), V(0, 1, 0),
            (x1 - x0) * S, (y1 - y0) * S, (z1 - z0) * S))

    body = tmp.copy(cover)
    for x0, x1 in FILL:
        # cut the screw-hole area out as a clean box, then put a solid box back (a plain
        # union leaves the faceted hole walls inside the solid)
        tmp.booleanOperation(body, box(x0, -FILL_HALF_W, COVER_BOTTOM - 1, x1, FILL_HALF_W, COVER_TOP + 1), D)
        tmp.booleanOperation(body, box(x0, -FILL_HALF_W, COVER_BOTTOM, x1, FILL_HALF_W, COVER_TOP), U)

    # L-hooks
    for (p0, p1), (l0, l1) in HOOKS:
        tmp.booleanOperation(body, box(p0, -HOOK_HALF_W, COVER_TOP - 0.5, p1, HOOK_HALF_W, HOOK_LIP_Z[1]), U)
        tmp.booleanOperation(body, box(l0 - 0.1, -HOOK_HALF_W, HOOK_LIP_Z[0], l1, HOOK_HALF_W, HOOK_LIP_Z[1]), U)

    # snap tongue: clear a pocket, then put back a thin tongue with a barb and a tab
    y0, y1 = TONGUE_Y
    tmp.booleanOperation(body, box(FREE_X[0], y0 - SLOT_W, RELIEF_Z, FREE_X[1], y1 + SLOT_W, COVER_TOP + 1), D)
    tmp.booleanOperation(body, box(TONGUE_X[0], y0, TONGUE_Z[0], TONGUE_X[1], y1, TONGUE_Z[1]), U)
    tmp.booleanOperation(body, box(BARB_X[0], y0, COVER_TOP - 0.1, BARB_X[1], y1, BARB_TOP), U)
    ramp = box(BARB_X[1] - 0.05, y0, COVER_TOP - 0.1, BARB_X[2], y1, BARB_TOP)
    # cut the ramp's front-upper half off along its diagonal
    H = 10.0
    cx, cz = (BARB_X[1] + BARB_X[2]) / 2, (COVER_TOP - 0.1 + BARB_TOP) / 2
    dx, dz = BARB_X[2] - BARB_X[1], BARB_TOP - COVER_TOP + 0.1
    ln = (dx * dx + dz * dz) ** 0.5
    n = (dz / ln, dx / ln)                     # normal of the diagonal, towards +x, +z
    cut = tmp.createBox(adsk.core.OrientedBoundingBox3D.create(
        P((cx + n[0] * H / 2) * S, (y0 + y1) / 2 * S, (cz + n[1] * H / 2) * S), V(0, 1, 0), V(n[1], 0, -n[0]),
        (y1 - y0 + 2) * S, H * S, H * S))
    tmp.booleanOperation(ramp, cut, D)
    tmp.booleanOperation(body, ramp, U)
    return body


def run(context=None):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    cover = None
    for i in range(root.bRepBodies.count):
        if root.bRepBodies.item(i).name == 'bottom_cover_brep':
            cover = root.bRepBodies.item(i)
    body = build_cover(cover)
    for i in range(root.bRepBodies.count - 1, -1, -1):
        if root.bRepBodies.item(i).name == 'bottom_cover_latch':
            root.features.removeFeatures.add(root.bRepBodies.item(i))
    if des.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = root.features.baseFeatures.add()
        bf.startEdit()
        root.bRepBodies.add(body, bf)
        bf.finishEdit()
        bf.name = 'bottom_cover_latch'
        new = bf.bodies.item(0)
    else:
        new = root.bRepBodies.add(body)
    new.name = 'bottom_cover_latch'
    return new
