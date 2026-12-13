"""Coconut electronics tray: Fusion 360 generator script.

Builds a removable tray that sits on the Oreo middle block's top deck, inside
the top shell, and holds the XIAO ESP32-S3, MPU6050 (GY-521), PCA9685 and
LM2596 buck converter.

Run it in Fusion 360 (Utilities > Add-Ins > Scripts > + > this file), or exec it
through the Fusion MCP. Change the board numbers below to your caliper values
and run it again: it deletes the old tray body and builds a new one.

Frame: the robot's body frame, as in the Oreo STLs and the URDF meshes:
X forward, Y left, Z up, feet on the ground at z = 0. All numbers are in mm.

License: this tray is a design adapted to Oreo's housing (CERN-OHL-S-2.0);
it is released under CERN-OHL-S-2.0 too. See LICENSE.md in this folder.
"""

import adsk.core
import adsk.fusion

# ---------------------------------------------------------------- housing
DECK_Z = 53.8          # top of the middle block's deck (= bottom of the top shell)
FLOOR_T = 2.0          # tray floor thickness
CEILING_Z = 86.19      # inside of the top shell's roof
PILLAR_GAP = 0.3       # gap between the hold-down pillars and the roof

# Tray outline: inside the top shell walls (x -53.81..52.87, y -27.69..27.55)
TRAY_X = (-53.2, 52.3)
TRAY_Y = (-27.0, 26.9)
# Corner notches for the shell's corner screw bosses
BACK_NOTCH = (-47.0, 25.0)   # remove x < -47.0 where |y| > 25.0
FRONT_NOTCH = (44.0, 23.5)   # remove x >  44.0 where |y| > 23.5

# ---------------------------------------------------------------- boards
CLR = 0.25             # clearance around each board

# Seeed XIAO ESP32-S3, USB-C to the back (-X), through the shell's back wall
XIAO_L, XIAO_W, XIAO_T = 21.0, 17.8, 1.2
XIAO_BACK_X = -53.0    # board's USB edge (shell back wall inside is at -53.81)
XIAO_Y = -13.1         # board centre, left/right
XIAO_LIFT = 9.0        # board bottom above the tray floor (room for header pins)

# MPU6050 GY-521, X arrow forward, header row on the right (-Y) long edge
MPU_L, MPU_W, MPU_T = 21.0, 16.0, 1.6
MPU_X, MPU_Y = -8.0, -9.65    # board centre
MPU_PAD = 7.0                 # board bottom above the tray floor
MPU_HOLE_IN = 2.6             # hole centres: this far in from the short edges and the +Y long edge

# PCA9685, servo header on the outer (+Y, left) long edge
PCA_L, PCA_W = 62.2, 25.4
PCA_X0, PCA_Y0 = -47.2, 0.0   # back-right corner of the board
PCA_HOLE_DX, PCA_HOLE_DY = 3.1, 3.2   # hole centres in from the board corners
PCA_POST = 3.0                # board bottom above the tray floor

# LM2596 buck converter, front right
BUCK_L, BUCK_W = 43.2, 21.0
BUCK_X0, BUCK_Y0 = 4.2, -23.6  # back-right corner of the board
BUCK_HOLE_DX, BUCK_HOLE_DY = 3.5, 3.0   # two holes at diagonal corners
BUCK_POST = 3.0

# Screws: M2 self-tapping into printed posts
PILOT_D = 1.7
POST_D = 5.5

# Hold-down pillars (the top shell presses the tray onto the deck)
PILLARS = [(30.0, 17.0), (-24.9, -15.0)]
PILLAR_D = 7.0

# Zip-tie anchors: (x, y, tunnel axis 'x' or 'y')
ANCHORS = [(-5.0, -23.5, 'x'), (-24.0, -4.0, 'y'), (20.0, -0.2, 'y')]

# Power lane (buck -> PCA V+): two ribs
LANE_RIBS = [(18.0, 40.0, 3.0), (18.0, 40.0, 9.0)]   # x0, x1, y (rib starts at y, 1.2 wide)

# ---------------------------------------------------------------- derived
F = DECK_Z + FLOOR_T   # floor top


def build():
    tb = adsk.core.Point3D.create
    tmp = adsk.fusion.TemporaryBRepManager.get()
    S = 0.1  # mm -> cm

    def box(x0, y0, z0, x1, y1, z1):
        x0, x1 = min(x0, x1), max(x0, x1)
        y0, y1 = min(y0, y1), max(y0, y1)
        z0, z1 = min(z0, z1), max(z0, z1)
        c = tb((x0 + x1) / 2 * S, (y0 + y1) / 2 * S, (z0 + z1) / 2 * S)
        ob = adsk.core.OrientedBoundingBox3D.create(
            c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
            (x1 - x0) * S, (y1 - y0) * S, (z1 - z0) * S)
        return tmp.createBox(ob)

    def cyl(x, y, z0, z1, d):
        return tmp.createCylinderOrCone(tb(x * S, y * S, z0 * S), d / 2 * S,
                                        tb(x * S, y * S, z1 * S), d / 2 * S)

    def hcyl(p0, p1, d):
        return tmp.createCylinderOrCone(tb(*[v * S for v in p0]), d / 2 * S,
                                        tb(*[v * S for v in p1]), d / 2 * S)

    U = adsk.fusion.BooleanTypes.UnionBooleanType
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType
    body = box(TRAY_X[0], TRAY_Y[0], DECK_Z, TRAY_X[1], TRAY_Y[1], F)
    adds, cuts = [], []

    # corner notches
    for sy in (1, -1):
        cuts.append(box(TRAY_X[0] - 1, sy * BACK_NOTCH[1], DECK_Z - 1, BACK_NOTCH[0], sy * 30, F + 1))
        cuts.append(box(FRONT_NOTCH[0], sy * FRONT_NOTCH[1], DECK_Z - 1, TRAY_X[1] + 1, sy * 30, F + 1))

    # ---- XIAO cradle
    xb, xf = XIAO_BACK_X, XIAO_BACK_X + XIAO_L
    yr, yl = XIAO_Y - XIAO_W / 2, XIAO_Y + XIAO_W / 2
    zb = F + XIAO_LIFT                  # board bottom
    zt = zb + XIAO_T                    # board top
    adds.append(box(xb, yr, F, xb + 1.8, yl, zb))           # back support (under the USB end)
    adds.append(box(xf - 1.8, yr, F, xf, yl, zb))           # front support
    # solid stop in front of the board: takes the force of plugging in the cable
    sx0 = xf + CLR
    adds.append(box(sx0, yr - CLR - 1.3, F, sx0 + 2.4, yl + CLR + 1.3, zt + CLR + 1.2))
    # brace behind the stop
    adds.append(box(sx0 + 2.4, XIAO_Y - 1.5, F, sx0 + 6.0, XIAO_Y + 1.5, zb))
    # lips over the front corners (board slides under them)
    for y0, y1 in ((yr - CLR, yr + 2.5), (yl - 2.5, yl + CLR)):
        adds.append(box(xf - 1.0, y0, zt + CLR, sx0, y1, zt + CLR + 1.2))
    # side guides at the front corners
    for y0, y1 in ((yr - CLR - 1.3, yr - CLR), (yl + CLR, yl + CLR + 1.3)):
        adds.append(box(xf - 4.0, y0, F, sx0, y1, zt))
    # snap arms at the back corners, with round hooks over the board's top edge
    for side, y0, y1, yin in ((-1, yr - CLR - 1.3, yr - CLR, yr - CLR), (1, yl + CLR, yl + CLR + 1.3, yl + CLR)):
        hz = zt + CLR + 0.85
        adds.append(box(xb + 0.4, y0, F, xb + 2.6, y1, hz))
        adds.append(hcyl((xb + 0.4, yin, hz), (xb + 2.6, yin, hz), 1.6))

    # ---- MPU6050 pad with a pocket rim
    mx0, mx1 = MPU_X - MPU_L / 2, MPU_X + MPU_L / 2
    my0, my1 = MPU_Y - MPU_W / 2, MPU_Y + MPU_W / 2
    mzb = F + MPU_PAD
    adds.append(box(mx0 - CLR - 1.2, my0 - CLR - 1.2, F, mx1 + CLR + 1.2, my1 + CLR + 1.2, mzb + MPU_T - 0.3))
    cuts.append(box(mx0 - CLR, my0 - CLR, mzb, mx1 + CLR, my1 + CLR, mzb + 10))
    # header slot (pins pointing down), right (-Y) long edge, through the floor
    hy = my0 + 1.3
    cuts.append(box(mx0 + 0.3, hy - 1.5, DECK_Z - 1, mx1 - 0.3, hy + 1.5, mzb + 1))
    # finger notches to lift the board out
    cuts.append(box(MPU_X - 3, my1, mzb - 1.5, MPU_X + 3, my1 + CLR + 2, mzb + 10))
    for hx in (mx0 + MPU_HOLE_IN, mx1 - MPU_HOLE_IN):
        cuts.append(cyl(hx, my1 - MPU_HOLE_IN, F - 0.8, mzb + 1, PILOT_D))
    # X arrow on the pad side (raised): points forward
    adds.append(box(mx1 + CLR + 1.2, MPU_Y - 0.6, F, mx1 + CLR + 4.0, MPU_Y + 0.6, F + 0.8))

    # ---- PCA9685 posts
    for hx in (PCA_X0 + PCA_HOLE_DX, PCA_X0 + PCA_L - PCA_HOLE_DX):
        for hy2 in (PCA_Y0 + PCA_HOLE_DY, PCA_Y0 + PCA_W - PCA_HOLE_DY):
            adds.append(cyl(hx, hy2, F - 0.1, F + PCA_POST, POST_D))
            cuts.append(cyl(hx, hy2, F - 0.8, F + PCA_POST + 1, PILOT_D))

    # ---- Buck posts: screw posts at two diagonal corners, plain rests at the others
    b = [(BUCK_X0 + BUCK_HOLE_DX, BUCK_Y0 + BUCK_HOLE_DY, True),
         (BUCK_X0 + BUCK_L - BUCK_HOLE_DX, BUCK_Y0 + BUCK_W - BUCK_HOLE_DY, True),
         (BUCK_X0 + BUCK_HOLE_DX, BUCK_Y0 + BUCK_W - BUCK_HOLE_DY, False),
         (BUCK_X0 + BUCK_L - BUCK_HOLE_DX, BUCK_Y0 + BUCK_HOLE_DY, False)]
    for hx, hy2, screw in b:
        adds.append(cyl(hx, hy2, F - 0.1, F + BUCK_POST, POST_D if screw else 4.0))
        if screw:
            cuts.append(cyl(hx, hy2, F - 0.8, F + BUCK_POST + 1, PILOT_D))

    # ---- hold-down pillars (hollow, light)
    for px, py in PILLARS:
        adds.append(cyl(px, py, F - 0.1, CEILING_Z - PILLAR_GAP, PILLAR_D))
        cuts.append(cyl(px, py, F + 1.0, CEILING_Z + 1, PILLAR_D - 2.4))

    # ---- zip-tie anchors: bridge 7 long, 4.5 wide, 3.6 tall, tunnel 3.4 x 1.8
    for ax, ay, axis in ANCHORS:
        if axis == 'x':   # tunnel runs along x, bundle runs along y
            adds.append(box(ax - 2.25, ay - 3.5, F - 0.1, ax + 2.25, ay + 3.5, F + 3.6))
            cuts.append(box(ax - 3, ay - 1.7, F - 0.2, ax + 3, ay + 1.7, F + 1.8))
        else:
            adds.append(box(ax - 3.5, ay - 2.25, F - 0.1, ax + 3.5, ay + 2.25, F + 3.6))
            cuts.append(box(ax - 1.7, ay - 3, F - 0.2, ax + 1.7, ay + 3, F + 1.8))

    # ---- power lane ribs
    for x0, x1, y in LANE_RIBS:
        adds.append(box(x0, y, F - 0.1, x1, y + 1.2, F + 3.0))

    for a in adds:
        tmp.booleanOperation(body, a, U)
    for c in cuts:
        tmp.booleanOperation(body, c, D)
    return body


def board_envelopes():
    """Rough boxes around each board and its tallest parts, for fit checks."""
    zb = F + XIAO_LIFT
    pz = F + PCA_POST
    return {
        'xiao': (XIAO_BACK_X - 0.6, XIAO_Y - XIAO_W / 2, zb, XIAO_BACK_X + XIAO_L, XIAO_Y + XIAO_W / 2, zb + XIAO_T + 3.3),
        'mpu': (MPU_X - MPU_L / 2, MPU_Y - MPU_W / 2, F + MPU_PAD, MPU_X + MPU_L / 2, MPU_Y + MPU_W / 2, F + MPU_PAD + MPU_T + 8.5),
        'pca': (PCA_X0, PCA_Y0, pz, PCA_X0 + PCA_L, PCA_Y0 + PCA_W, pz + 1.6 + 10),
        'pca_plugs': (PCA_X0 + 8, PCA_Y0 + PCA_W - 7.6, pz + 1.6, PCA_X0 + 8 + 40.6, PCA_Y0 + PCA_W, pz + 1.6 + 17),
        'buck': (BUCK_X0, BUCK_Y0, F + BUCK_POST, BUCK_X0 + BUCK_L, BUCK_Y0 + BUCK_W, F + BUCK_POST + 14),
    }


def run(context=None):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    for i in range(root.bRepBodies.count - 1, -1, -1):
        if root.bRepBodies.item(i).name == 'electronics_tray':
            root.features.removeFeatures.add(root.bRepBodies.item(i))
    body = build()
    if des.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = root.features.baseFeatures.add()
        bf.startEdit()
        new = root.bRepBodies.add(body, bf)
        bf.finishEdit()
        bf.name = 'electronics_tray'
        new = bf.bodies.item(0)
    else:
        new = root.bRepBodies.add(body)
    new.name = 'electronics_tray'
    return new
