"""Coconut electronics tray: Fusion 360 generator script.

Builds three parts (v3):
  - electronics_tray: removable tray that holds the XIAO ESP32-S3, MPU6050
    (GY-521), PCA9685 and LM2596 buck converter. It slides in from the back
    along two dovetail rails and is stopped in front by the rails' end caps.
    With the top shell on, the shell's back wall locks it.
  - middle_block_rails: Oreo's middle block with the two rails added on its deck, and
    an opening in its back wall for the battery's main and balance leads, and the
    pockets for the battery cover's hooks and snap (make_cover.py).
  - xiao_clamp: small screw-down clamp bar that holds the XIAO from above.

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

# Tray outline: inside the top shell walls (x -53.81..52.87, y -27.69..27.55)
TRAY_X = (-53.2, 52.3)
TRAY_HALF_W = 24.0           # tray floor half-width at the top (above the dovetail)
FRONT_NOTCH = (44.0, 23.5)   # remove x > 44.0 where |y| > 23.5 (shell's front screw bosses)

# Dovetail slide: rails on the middle block's deck, a 45 deg bevel on the tray's long edges.
# Tray edge: full width TAIL_W up to DECK_Z + TAIL_H, then 45 deg in to TRAY_HALF_W.
TAIL_H = 0.8                 # straight part of the tray edge, from the deck
TAIL_W = TRAY_HALF_W + 0.8   # tray half-width at the bottom
RAIL_CLR = 0.2               # sideways gap between tray and rail
RAIL_OUT = 27.0              # rail's outer face (shell inside is at |y| ~27.6 here)
RAIL_TOP = DECK_Z + 1.6      # rail top: 0.4 below the tray floor top, so parts that
                             # overhang the tray edge slide over the rail
RAIL_X = (-47.0, 41.0)       # rail length (clear of the shell's corner bosses); open at the back
RAIL_CAP = 1.6               # closed front end of each rail: the tray's stop

# Battery wire opening in the middle block's back wall (battery bay -> outside), for the
# XT30 main lead and the balance lead (wires only: lay them in from below; the plugs
# stay outside). Open at the bottom: the bottom cover is its floor.
# The wall's middle (y -16..16) holds the bottom cover's screw holes, so it sits to one side.
BATT_HOLE_Y = (16.7, 22.0)   # left side (+Y); use (-22.0, -16.7) for the right side
BATT_HOLE_TOP = 48.0         # top of the opening (the deck plate starts at ~50)
BATT_WALL_X = (-55.1, -42.8) # back wall, outside to inside

# Battery cover latch (see make_cover.py): slide-on. Two L-hook pockets in the middle
# block (front and back wall, where Oreo's cover screws were), each with a ledge the
# cover's hook catches under after it slides forward by LATCH_SLIDE, plus a pocket for
# the cover's snap barb, which stops it sliding back.
LATCH_SLIDE = 2.4
LATCH_HOOKS_X = [(43.0, 47.8, 50.8), (-52.4, -47.6, -44.6)]  # entry start, ledge start, undercut end
LATCH_HOOK_Z = (40.6, 43.0)          # undercut height (the ledge is 38.1..40.6)
LATCH_HOOK_HALF_W = 5.4
LATCH_SLOT_FILL = (-47.0, -45.3, 6.0, 44.9)   # fill Oreo's back screw slot: x0, x1, half-width, top
LATCH_BARB_POCKET = (-53.6, -51.2, -21.4, -14.6, 39.6)  # x0, x1, y0, y1, top

# ---------------------------------------------------------------- boards
CLR = 0.25             # clearance around each board

# Seeed XIAO ESP32-S3, USB-C to the back (-X), through the shell's back wall
XIAO_L, XIAO_W, XIAO_T = 21.0, 17.8, 1.2
XIAO_BACK_X = -53.0    # board's USB edge (shell back wall inside is at -53.81)
XIAO_Y = -13.1         # board centre, left/right
XIAO_LIFT = 9.0        # board bottom above the tray floor (room for wires soldered underneath)
XIAO_LEDGE_W = 8.0     # width of the ledges under the short ends, centred (clear of the edge pins)
XIAO_TOP_H = 3.2       # tallest part on top = USB-C socket, above the PCB top (measure it!)
XIAO_CLAMP_W = 8.0     # clamp bar width, centred: presses the USB socket and the front edge
XIAO_CLAMP_T = 2.2     # clamp bar thickness
XIAO_BLOCK = (6.0, 10.0)  # screw block in front of the board: depth (X), width (Y)
XIAO_SCREW_DY = 2.8    # the two M2 clamp screws: +- this from the board centre line
XIAO_TIE_DX = 0.0      # zip-tie position, from the middle of the board along X
XIAO_ANTENNA_SIDE = -1 # front corner where the antenna coax leaves: -1 = right (-Y), 1 = left (+Y)

# MPU6050 GY-521, X arrow forward, header row on the right (-Y) long edge
MPU_L, MPU_W, MPU_T = 21.0, 16.0, 1.6
MPU_X, MPU_Y = -12.5, -10.3   # board centre (v3: 4.5 mm further back, away from the buck)
MPU_CLR = 1.0                 # extra room around the board for soldered wires
MPU_RIM_FRONT = 0.6           # thinner rim on the front (+X) side
MPU_PAD = 7.0                 # board bottom above the tray floor
MPU_HOLE_IN = 2.6             # hole centres: this far in from the short edges and the +Y long edge

# PCA9685, servo header on the outer (+Y, left) long edge
PCA_L, PCA_W = 62.2, 25.4
PCA_X0, PCA_Y0 = -47.2, 0.0   # back-right corner of the board
PCA_HOLE_DX, PCA_HOLE_DY = 3.1, 3.2   # hole centres in from the board corners
PCA_POST = 3.0                # board bottom above the tray floor

# LM2596 buck converter, front right
BUCK_L, BUCK_W = 43.2, 21.0
BUCK_X0, BUCK_Y0 = 5.0, -23.6  # back-right corner of the board (v3: 0.8 mm forward, as far as the
                               # sloping front wall allows; ~5.4 mm from the MPU rim)
BUCK_HOLE_DX, BUCK_HOLE_DY = 3.5, 3.0   # hole centres in from the corners; screw posts at all 4,
                                        # so either diagonal hole pattern fits
BUCK_POST = 3.0

# Screws: M2 self-tapping into printed posts
PILOT_D = 1.7
POST_D = 5.5

# Zip-tie anchors: (x, y, tunnel axis 'x' or 'y')
ANCHORS = [(-2.0, -21.7, 'y'), (-28.5, -3.0, 'y'), (20.0, -0.2, 'y')]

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

    def wedge(x0, x1, ya, yb, za, zb, s, remove):
        """Box x0..x1, |y| ya..yb (side s), za..zb with the triangle at the corner
        `remove` (|y|, z) cut off along the diagonal. The YZ section must be square."""
        w = box(x0, s * ya, za, x1, s * yb, zb)
        yc, zc = (ya + yb) / 2, (za + zb) / 2
        ny, nz = remove[0] - yc, remove[1] - zc
        ln = (ny * ny + nz * nz) ** 0.5
        ny, nz = s * ny / ln, nz / ln
        H = 10.0
        c = tb((x0 + x1) / 2 * S, (s * yc + ny * H / 2) * S, (zc + nz * H / 2) * S)
        ob = adsk.core.OrientedBoundingBox3D.create(
            c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, nz, -ny),
            (x1 - x0 + 2) * S, H * S, H * S)
        tmp.booleanOperation(w, tmp.createBox(ob), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        return w

    def hcyl(p0, p1, d):
        return tmp.createCylinderOrCone(tb(*[v * S for v in p0]), d / 2 * S,
                                        tb(*[v * S for v in p1]), d / 2 * S)

    U = adsk.fusion.BooleanTypes.UnionBooleanType
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType
    body = box(TRAY_X[0], -TRAY_HALF_W, DECK_Z, TRAY_X[1], TRAY_HALF_W, F)
    adds, cuts = [], []

    # dovetail edges (tails), only as far forward as the rails' end caps
    tail_x1 = RAIL_X[1] - RAIL_CLR
    zt0, zt1 = DECK_Z + TAIL_H, RAIL_TOP
    for s in (1, -1):
        adds.append(box(TRAY_X[0], s * TRAY_HALF_W, DECK_Z, tail_x1, s * TAIL_W, zt0))
        adds.append(wedge(TRAY_X[0], tail_x1, TRAY_HALF_W, TAIL_W, zt0, zt1, s, (TAIL_W, zt1)))

    # front notches for the shell's screw bosses
    for sy in (1, -1):
        cuts.append(box(FRONT_NOTCH[0], sy * FRONT_NOTCH[1], DECK_Z - 1, TRAY_X[1] + 1, sy * 30, F + 1))

    # ---- XIAO holder v3: screw clamp. Made for wires soldered to the edge pins on
    # the underside: both long sides stay open below the board. The board rests on
    # two narrow ledges centred under its short ends. A separate clamp bar
    # (xiao_clamp) presses the USB socket and the middle of the front edge down,
    # screwed with 2x M2 to a block in front of the board. The block also takes the
    # force of plugging the cable in; small tabs behind the back corners stop it
    # from being pulled back.
    xb, xf = XIAO_BACK_X, XIAO_BACK_X + XIAO_L
    yr, yl = XIAO_Y - XIAO_W / 2, XIAO_Y + XIAO_W / 2
    zb = F + XIAO_LIFT                  # board bottom
    zt = zb + XIAO_T                    # board top
    zs = zt + XIAO_TOP_H                # clamp seat (top of the screw block)
    hw = XIAO_LEDGE_W / 2
    adds.append(box(xb, XIAO_Y - hw, F, xb + 2.0, XIAO_Y + hw, zb))   # back ledge (under the USB end)
    adds.append(box(xf - 2.0, XIAO_Y - hw, F, xf, XIAO_Y + hw, zb))   # front ledge
    # screw block in front of the board
    sx0 = xf + CLR
    bd, bw = XIAO_BLOCK
    adds.append(box(sx0, XIAO_Y - bw / 2, F, sx0 + bd, XIAO_Y + bw / 2, zs))
    for dy in (-XIAO_SCREW_DY, XIAO_SCREW_DY):
        cuts.append(cyl(sx0 + bd / 2, XIAO_Y + dy, F + 1.0, zs + 1, PILOT_D))
    # L-shaped guides at the USB-end corners: side guide + a small stop tab behind
    # the corner (outside the USB plug's width)
    for sgn, y0, y1 in ((-1, yr - CLR - 1.2, yr - CLR), (1, yl + CLR, yl + CLR + 1.2)):
        adds.append(box(xb - 0.6, y0, F, xb + 1.5, y1, zt - 0.2))
        yi = yr + 1.0 if sgn < 0 else yl - 1.0
        adds.append(box(xb - 0.6, y0, F, xb - CLR / 2, yi, zt - 0.2))
    # one short guide at the front corner WITHOUT the antenna, so the front end
    # can't swing sideways while the antenna corner stays fully open
    if XIAO_ANTENNA_SIDE < 0:
        adds.append(box(xf - 1.5, yl + CLR, F, xf, yl + CLR + 1.2, zt - 0.2))
    else:
        adds.append(box(xf - 1.5, yr - CLR - 1.2, F, xf, yr - CLR, zt - 0.2))
    # zip-tie bridge under the board's middle (optional extra): tunnel runs left-right (Y)
    tx = xb + XIAO_L / 2 + XIAO_TIE_DX
    adds.append(box(tx - 2.5, XIAO_Y - hw, F - 0.1, tx + 2.5, XIAO_Y + hw, F + 4.0))
    cuts.append(box(tx - 1.8, XIAO_Y - hw - 1, F - 0.2, tx + 1.8, XIAO_Y + hw + 1, F + 2.0))

    # ---- MPU6050 pad with a pocket rim
    mx0, mx1 = MPU_X - MPU_L / 2, MPU_X + MPU_L / 2
    my0, my1 = MPU_Y - MPU_W / 2, MPU_Y + MPU_W / 2
    mzb = F + MPU_PAD
    # pad with a rim on 3 sides; the header (-Y) side has no rim, so wires can leave there
    adds.append(box(mx0 - MPU_CLR - 1.2, my0 - MPU_CLR, F, mx1 + MPU_CLR + MPU_RIM_FRONT, my1 + MPU_CLR + 1.2, mzb + MPU_T - 0.3))
    cuts.append(box(mx0 - MPU_CLR, my0 - MPU_CLR - 1, mzb, mx1 + MPU_CLR, my1 + MPU_CLR, mzb + 10))
    # header slot (pins pointing down), right (-Y) long edge, through the floor
    hy = my0 + 1.3
    cuts.append(box(mx0 + 0.3, hy - 1.5, DECK_Z - 1, mx1 - 0.3, hy + 1.5, mzb + 1))
    # finger notches to lift the board out
    cuts.append(box(MPU_X - 3, my1, mzb - 1.5, MPU_X + 3, my1 + MPU_CLR + 2, mzb + 10))
    for hx in (mx0 + MPU_HOLE_IN, mx1 - MPU_HOLE_IN):
        cuts.append(cyl(hx, my1 - MPU_HOLE_IN, F - 0.8, mzb + 1, PILOT_D))
    # X arrow on the pad side (raised): points forward
    adds.append(box(mx1 + MPU_CLR + MPU_RIM_FRONT, MPU_Y - 0.6, F, mx1 + MPU_CLR + 2.6, MPU_Y + 0.6, F + 0.8))

    # ---- PCA9685 posts
    for hx in (PCA_X0 + PCA_HOLE_DX, PCA_X0 + PCA_L - PCA_HOLE_DX):
        for hy2 in (PCA_Y0 + PCA_HOLE_DY, PCA_Y0 + PCA_W - PCA_HOLE_DY):
            adds.append(cyl(hx, hy2, F - 0.1, F + PCA_POST, POST_D))
            cuts.append(cyl(hx, hy2, F - 0.8, F + PCA_POST + 1, PILOT_D))

    # ---- Buck posts: screw posts with pilot holes at all 4 corners
    for hx in (BUCK_X0 + BUCK_HOLE_DX, BUCK_X0 + BUCK_L - BUCK_HOLE_DX):
        for hy2 in (BUCK_Y0 + BUCK_HOLE_DY, BUCK_Y0 + BUCK_W - BUCK_HOLE_DY):
            adds.append(cyl(hx, hy2, F - 0.1, F + BUCK_POST, POST_D))
            cuts.append(cyl(hx, hy2, F - 0.8, F + BUCK_POST + 1, PILOT_D))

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


def _tools():
    tb = adsk.core.Point3D.create
    tmp = adsk.fusion.TemporaryBRepManager.get()
    S = 0.1

    def box(x0, y0, z0, x1, y1, z1):
        x0, x1 = min(x0, x1), max(x0, x1)
        y0, y1 = min(y0, y1), max(y0, y1)
        z0, z1 = min(z0, z1), max(z0, z1)
        ob = adsk.core.OrientedBoundingBox3D.create(
            tb((x0 + x1) / 2 * S, (y0 + y1) / 2 * S, (z0 + z1) / 2 * S),
            adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
            (x1 - x0) * S, (y1 - y0) * S, (z1 - z0) * S)
        return tmp.createBox(ob)

    def cyl(x, y, z0, z1, d):
        return tmp.createCylinderOrCone(tb(x * S, y * S, z0 * S), d / 2 * S,
                                        tb(x * S, y * S, z1 * S), d / 2 * S)
    return tmp, box, cyl


def build_rails():
    """The two dovetail rails (joined to Oreo's middle block in run())."""
    tmp, box, cyl = _tools()
    U = adsk.fusion.BooleanTypes.UnionBooleanType
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType
    S = 0.1
    tb = adsk.core.Point3D.create
    yi = TAIL_W + RAIL_CLR            # rail inner face (straight part)
    ylip = TRAY_HALF_W + RAIL_CLR     # rail lip edge at the top
    z0, z1 = DECK_Z + TAIL_H, RAIL_TOP
    out = None
    for s in (1, -1):
        r = box(RAIL_X[0], s * yi, DECK_Z - 0.2, RAIL_X[1] + RAIL_CAP, s * RAIL_OUT, RAIL_TOP)
        # lip: triangle over the tray's bevel (keep the upper-outer half of the square)
        lip = box(RAIL_X[0], s * ylip, z0, RAIL_X[1], s * yi, z1)
        yc, zc = (ylip + yi) / 2, (z0 + z1) / 2
        ny, nz = ylip - yc, z0 - zc            # towards the corner to remove (inner, low)
        ln = (ny * ny + nz * nz) ** 0.5
        ny, nz = s * ny / ln, nz / ln
        H = 10.0
        ob = adsk.core.OrientedBoundingBox3D.create(
            tb((RAIL_X[0] + RAIL_X[1]) / 2 * S, (s * yc + ny * H / 2) * S, (zc + nz * H / 2) * S),
            adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, nz, -ny),
            (RAIL_X[1] - RAIL_X[0] + 2) * S, H * S, H * S)
        tmp.booleanOperation(lip, tmp.createBox(ob), D)
        tmp.booleanOperation(r, lip, U)
        # front end cap: closes the dovetail, the tray's front stop
        tmp.booleanOperation(r, box(RAIL_X[1], s * (TRAY_HALF_W + RAIL_CLR), DECK_Z - 0.2,
                                    RAIL_X[1] + RAIL_CAP, s * RAIL_OUT, RAIL_TOP), U)
        if out is None:
            out = r
        else:
            tmp.booleanOperation(out, r, U)
    return out


def battery_hole():
    """Cutter for the battery wire opening in the middle block's back wall."""
    tmp, box, cyl = _tools()
    return box(BATT_WALL_X[0] - 1, BATT_HOLE_Y[0], DECK_Z - 20, BATT_WALL_X[1] + 1, BATT_HOLE_Y[1], BATT_HOLE_TOP)


def latch_fill():
    """Material added back to the middle block: Oreo's back screw slot (it would split the ledge)."""
    tmp, box, cyl = _tools()
    x0, x1, hw, top = LATCH_SLOT_FILL
    return [box(x0, -hw, DECK_Z - 15.7, x1, hw, top)]


def latch_pockets():
    """Cutters for the battery cover's hook pockets and snap-barb pocket in the middle block."""
    tmp, box, cyl = _tools()
    hw = LATCH_HOOK_HALF_W
    out = []
    for e0, l0, u1 in LATCH_HOOKS_X:
        out.append(box(e0, -hw, DECK_Z - 20, l0, hw, LATCH_HOOK_Z[1]))           # entry, from below
        out.append(box(l0 - 0.1, -hw, LATCH_HOOK_Z[0], u1, hw, LATCH_HOOK_Z[1]))  # undercut
    x0, x1, y0, y1, top = LATCH_BARB_POCKET
    out.append(box(x0, y0, DECK_Z - 20, x1, y1, top))
    return out


def build_clamp():
    """Clamp bar for the XIAO, in its fitted position."""
    tmp, box, cyl = _tools()
    U = adsk.fusion.BooleanTypes.UnionBooleanType
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType
    xb, xf = XIAO_BACK_X, XIAO_BACK_X + XIAO_L
    zt = F + XIAO_LIFT + XIAO_T
    zs = zt + XIAO_TOP_H
    sx0 = xf + CLR
    bd, bw = XIAO_BLOCK
    hw = XIAO_CLAMP_W / 2
    c = box(xb + 0.5, XIAO_Y - hw, zs, sx0, XIAO_Y + hw, zs + XIAO_CLAMP_T)        # bar over the board
    tmp.booleanOperation(c, box(sx0, XIAO_Y - bw / 2, zs, sx0 + bd, XIAO_Y + bw / 2, zs + XIAO_CLAMP_T), U)  # pad
    tmp.booleanOperation(c, box(xf - 1.0, XIAO_Y - hw, zt + 0.05, sx0, XIAO_Y + hw, zs), U)  # front tooth
    for dy in (-XIAO_SCREW_DY, XIAO_SCREW_DY):
        tmp.booleanOperation(c, cyl(sx0 + bd / 2, XIAO_Y + dy, zs - 1, zs + XIAO_CLAMP_T + 1, 2.4), D)
    return c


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


def _put(root, des, name, body):
    for i in range(root.bRepBodies.count - 1, -1, -1):
        if root.bRepBodies.item(i).name == name:
            root.features.removeFeatures.add(root.bRepBodies.item(i))
    if des.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = root.features.baseFeatures.add()
        bf.startEdit()
        root.bRepBodies.add(body, bf)
        bf.finishEdit()
        bf.name = name
        new = bf.bodies.item(0)
    else:
        new = root.bRepBodies.add(body)
    new.name = name
    return new


def run(context=None):
    """Builds electronics_tray, xiao_clamp and middle_block_rails (the last needs
    the body middle_block_brep: Oreo's middle_block.stl converted to a solid)."""
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    tray = _put(root, des, 'electronics_tray', build())
    _put(root, des, 'xiao_clamp', build_clamp())
    rails = build_rails()
    for i in range(root.bRepBodies.count):
        if root.bRepBodies.item(i).name == 'middle_block_brep':
            tmp = adsk.fusion.TemporaryBRepManager.get()
            m = tmp.copy(root.bRepBodies.item(i))
            tmp.booleanOperation(m, rails, adsk.fusion.BooleanTypes.UnionBooleanType)
            tmp.booleanOperation(m, battery_hole(), adsk.fusion.BooleanTypes.DifferenceBooleanType)
            for f in latch_fill():
                tmp.booleanOperation(m, f, adsk.fusion.BooleanTypes.UnionBooleanType)
            for c in latch_pockets():
                tmp.booleanOperation(m, c, adsk.fusion.BooleanTypes.DifferenceBooleanType)
            rails = m
            break
    _put(root, des, 'middle_block_rails', rails)
    return tray
