# Coconut electronics tray

A removable printed tray for Coconut's boards, so they are no longer held by loose screws. In v3 the tray slides onto two dovetail rails on the deck of Oreo's middle block, inside the top shell. To get the electronics out, take off the top shell and slide the tray out of the back in one piece.

![The tray](tray.png)

![Back view: battery lead opening low on the left of the middle block](battery_opening.png)

| File | What |
| :--- | :--- |
| `coconut_electronics_tray.stl` | The tray (print this) |
| `middle_block_rails.stl` | Oreo's middle block with the 2 slide rails on its deck and an opening in its back wall for the battery leads, and the pockets for the battery cover's hooks and snap (print this in place of `middle_block.stl`) |
| `xiao_clamp.stl` | Small clamp bar that screws down over the XIAO (print this) |
| `bottom_cover_latch.stl` | Oreo's bottom cover, made slide-on with a snap: no screws (print this in place of `bottom_cover.stl`) |
| `make_cover.py` | Fusion 360 script that builds the slide-on battery cover |
| `top_shell_usb.stl` | Oreo's top shell with a USB-C opening in the back wall (print this in place of `top_shell.stl`) |
| `make_shell.py` | Fusion 360 script that builds `top_shell_usb` (sizes at the top of the file) |
| `make_tray.py` | Fusion 360 script that builds the tray, the clamp and the railed middle block. Every size is a number at the top of the file |
| `check_and_export.py` | Rebuilds the parts in Fusion, checks the fit against Oreo's parts and writes the 3 STLs |
| `tray.png`, `battery_opening.png`, `battery_cover.png` | Pictures |

The Fusion file (`coconut_electronics_tray.f3d`, 8 MB) is not in git: run `make_tray.py` to rebuild the tray.

The STLs are in millimetres, in the robot's frame (X forward, Y left, Z up). Slicers drop them onto the bed.

## Where each board goes (seen from the top, front up)

```
            FRONT (+X)
  +---------------------------------+
  |   power lane         |  BUCK    |  front right, 4 screw posts (3 mm)
  |   ======             |  LM2596  |
  |----------------------+  ~5 mm gap for wires
  |  PCA9685 on 4 posts  |  [MPU]   |  MPU on a pad, X arrow forward
  |  servo header on the |  [blk]   |  XIAO clamp screw block
  |  LEFT (outer) edge   |  XIAO    |  back right, USB-C out the back wall
  +---------------------------------+
   rail                      rail       (along both long edges)
            BACK (-X): slide the tray in here
```

| Board | Size used (mm) | Held by |
| :--- | :--- | :--- |
| XIAO ESP32-S3 | 21 × 17.8, 9 mm above the floor | **Screw clamp (v3).** The board rests on 2 narrow ledges (8 mm wide) under the middle of its short ends, so wires soldered under the edge pins hang free. The clamp bar (`xiao_clamp.stl`) presses down on the USB-C socket and the middle of the front edge, and is held by 2 M2 screws in the block in front of the board. That block also takes the push of plugging in the cable. Small tabs behind the back corners stop it from being pulled back. There are short side guides at both USB-end corners and at the front-left corner; the front-right corner (antenna cable) stays open. If your antenna is on the left, set `XIAO_ANTENNA_SIDE = 1` |
| MPU6050 GY-521 | 21 × 16 | A pocket on a 7 mm pad with 1 mm of room on each side for wires, 2 M2 screws. The header (right) side has no wall, so wires can leave there; slot for header pins pointing down. Moved 4.5 mm back in v3, away from the buck |
| PCA9685 | 62.2 × 25.4, holes 56 × 19 | 4 posts, M2 screws |
| LM2596 | 43.2 × 21 | **4 screw posts** (v3), one per corner, so the board fits whichever diagonal its 2 holes are on. About 5.4 mm from the MPU's pocket. It can't go further forward: the shell's front wall slopes in |

The clamp height is set by `XIAO_TOP_H = 3.2` mm: the height of the USB-C socket above the XIAO's board. **Measure yours.** If the clamp leaves the board loose, stick a 1 mm foam pad under the bar. If the screws won't pull it down to the block, lower the number and reprint the tray.

These sizes are typical; clones vary. **Check your boards against these numbers before printing.** If one differs, change it at the top of `make_tray.py`, run the script again in Fusion and re-export the tray.

## Print settings

- **Tray:** PETG if you have it (the buck converter gets warm), otherwise PLA.
  - 0.2 mm layers, 3 walls, 20 % infill. Print it flat, floor down. No supports: the 45° edges and the tunnels print fine.
- **Middle block with rails:** print it as you printed Oreo's `middle_block.stl`, but the deck must face **up** so the rails print on top. The rails' lips are 45° overhangs: no support.
- **XIAO clamp:** print it upside down (flat top on the bed), 100 % infill. About 5 minutes.
- **Battery cover:** `bottom_cover_latch.stl`, bottom down, as Oreo's original. **PETG** if you can: the snap tongue bends every time you open it, and PLA can crack after many cycles. No supports: the hook lips are short (2.4 mm) overhangs.
- **Top shell:** `top_shell_usb.stl`, printed as you printed Oreo's original. Only the back wall changed: the USB-C hole is 13.5 × 8 mm with round corners and needs no support.
- **Test first (optional, 20 min):** in the slicer, cut a 20 mm slice off the back of the tray and of the middle block (x < -35 mm) and check that the tray slides on the rails without force and the XIAO and its clamp fit. The sideways gap is 0.2 mm (`RAIL_CLR`): if it's tight, raise it to 0.3.

## Fitting

1. Screw the PCA9685, MPU6050 and LM2596 onto their posts with **M2 self-tapping screws** (about 6 mm long). The pilot holes are 1.7 mm. Don't over-tighten: PLA strips.
   - **PCA9685:** servo header on the **outer (left) edge**.
   - **MPU6050:** **X arrow pointing forward** (a small raised bar in front of the pad marks the X direction). Header row on the right side.
   - **LM2596:** use the 2 posts under its holes. Keep its adjustment screw on top and reachable.
2. **XIAO:** USB-C to the back. Lay it on its 2 ledges between the guides, with the USB end against the back tabs. Put the clamp on top (the tooth over the front edge) and screw it to the block with 2 M2 screws (about 8 mm long). Tighten until the board doesn't move, no more. Route the antenna cable out of the front-right corner. The zip-tie tunnel under the board is still there as an extra if you want it.
3. Tie the wires to the 3 zip-tie bridges. Run the buck-to-PCA power wires between the two ribs (the power lane).
4. **Battery leads:** the battery sits in the middle block's bay, under the deck, closed by the bottom cover. Its main (XT30) and balance leads leave through the small opening in the block's back wall, low on the left (5.3 mm wide × 9.9 mm tall, `BATT_HOLE_Y`, `BATT_HOLE_TOP` in `make_tray.py`). It fits the wires, not the plugs: it's open at the bottom, so lay the wires in from below with the plugs already outside, then screw the bottom cover on; the cover closes it. Outside, connect the main lead to the electronics' XT30 and the LiPo alarm to the balance plug, as before.
5. **Battery cover (no screws):** it slides on and clicks.
   - **Close:** hold the cover flat under the block, about 2.4 mm further back than its closed place, so its 2 hooks go up into their pockets. Push it up and slide it forward until the tongue at the back right clicks.
   - **Open:** press the small tab that sticks out at the back right (under the block) down, slide the cover back 2.4 mm and lower it.
   - The 4 magnet pockets are still there. 5 × 2 mm magnets are optional: they help it sit tight.
   - Check once on the robot that the hip servos and legs leave room for the cover's short slide.
6. Slide the tray onto the middle block's rails **from the back**, until it stops against the rails' front end caps. Then put the top shell on: its back wall closes the rails, so the tray can't slide out. No screws go into Oreo's parts. The servo cables leave through the shell's side openings, as before.

## What was checked in Fusion

Last checked 2026-12-15 with v3 (rails, screw clamp, 4-post buck).

- No overlap (0 mm³) between the tray, the rails, the clamp, the original middle block and the top shell.
- Rough boxes around each board and its tallest parts do not hit the shell, the tray or the clamp. The only overlaps are by design:
  - the clamp's tooth and bar touching the XIAO (that's what holds it);
  - the back stop tabs, against the box's 0.6 mm allowance for the USB socket;
  - the servo plugs, below.
- One near-touch: the tops of the outer row of servo plugs come within about 0.5 mm of the shell's sloping left wall. The cables bend inward, so this should be fine. If it rubs, lower `PCA_POST` or move the PCA inward with `PCA_Y0`.
- All the STLs are watertight.
- Battery cover (2026-12-15): no overlap with the middle block when closed. During the slide only the snap barb touches the block (the tongue flexes 1.2 mm); dropping the closed cover by 0.5 mm puts both hook lips on their ledges, so the hooks carry it.

## IMU position (for the URDF `imu_link`)

MPU6050 chip centre, X arrow forward, Z up:

| From | X (forward) | Y (left) | Z (up) |
| :--- | :--- | :--- | :--- |
| Centre of the middle block (bounding box) | -12.0 mm | -10.2 mm | +18.9 mm |
| `base_link` | -12.5 mm | -10.3 mm | +18.15 mm |

URDF: `<origin xyz="-0.0125 -0.0103 0.01815" rpy="0 0 0"/>` (v3: the MPU moved 4.5 mm back). Uncertainty is about ±2 mm, because the chip is not exactly at the centre of every GY-521.

## License

The tray and the changed top shell are made to fit Oreo's housing (github.com/grim0000/oreo, `hardware/assembly_parts/`, by Sunil J and the Oreo contributors). `top_shell_usb.stl`, `middle_block_rails.stl` and `bottom_cover_latch.stl` are modified versions of Oreo's `top_shell.stl`, `middle_block.stl` and `bottom_cover.stl`. They, the tray, the clamp and the `make_*.py` scripts are released under the **CERN Open Hardware Licence v2 – Strongly Reciprocal (CERN-OHL-S-2.0)**; see [LICENSE](LICENSE) and Oreo's [NOTICE](NOTICE-oreo).

Changes to Oreo's top shell (2026-12-13, NotahumanSs): cut a 13.5 × 8 mm USB-C opening (2 mm corner radius) through the back wall, centred at y = -13.1 mm, z = 67.6 mm.

Changes to Oreo's middle block (2026-12-15, NotahumanSs): added two dovetail rails on the deck, along both long edges (x = -47 to 42.6 mm, |y| = 24.2 to 27 mm, 1.6 mm tall, 45° lip on the inner side, closed at the front end), for the sliding electronics tray; cut a battery lead opening through the back wall (y = 16.7 to 22 mm, from the bottom edge up to z = 48 mm); for the slide-on battery cover, filled the back screw slot and cut two hook pockets with ledges (front x = 43 to 50.8, back x = -52.4 to -44.6, |y| < 5.4) and a barb pocket (x = -53.6 to -51.2, y = -21.4 to -14.6).

Changes to Oreo's bottom cover (2026-12-15, NotahumanSs): filled the 4 screw holes; added two L-hooks on top (front and back, 10 mm wide) and a snap tongue with a barb and a finger tab at the back right, so the cover slides on and clicks instead of being screwed.
