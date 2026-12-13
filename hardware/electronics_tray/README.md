# Coconut electronics tray

A removable printed tray for Coconut's boards. It sits on the deck of Oreo's middle block, inside the top shell, so the boards are no longer held by loose screws. To get the electronics out, take off the top shell and lift the tray out in one piece.

![The tray](tray.png)

| File | What |
| :--- | :--- |
| `coconut_electronics_tray.stl` | The tray (print this) |
| `top_shell_usb.stl` | Oreo's top shell with a USB-C cut-out in the back wall (print this in place of `top_shell.stl`) |
| `make_tray.py` | Fusion 360 script that builds the tray. Every size is a number at the top of the file |
| `check_and_export.py` | Rebuilds the tray in Fusion, checks the fit against Oreo's parts and writes the tray STL |
| `tray.png`, `usb_cutout_back.png` | Pictures |

The Fusion file (`coconut_electronics_tray.f3d`, 8 MB) is not in git: run `make_tray.py` to rebuild the tray.

The STLs are in millimetres, in the robot's frame (X forward, Y left, Z up). Slicers drop them onto the bed.

## Where each board goes (seen from the top, front up)

```
            FRONT (+X)
  +---------------------------------+
  |  pillar   power lane |  BUCK    |  front right, on 4 posts (3 mm)
  |  (o)      ======     |  LM2596  |
  |----------------------+          |
  |  PCA9685 on 4 posts  |  [MPU]   |  MPU on a pad, X arrow forward
  |  servo header on the |    (o)   |  pillar
  |  LEFT (outer) edge   |  XIAO    |  back right, USB-C out the back wall
  +---------------------------------+
            BACK (-X)
```

| Board | Size used (mm) | Held by |
| :--- | :--- | :--- |
| XIAO ESP32-S3 | 21 × 17.8, 9 mm above the floor | Cradle v2, made for wires soldered under the edge pins: 2 narrow ledges (8 mm wide) under the middle of the short ends, a solid stop and a lip over the middle of the front edge, short guides at both USB-end corners and at the front-left corner, before the first pin (the front-right corner, where the antenna cable leaves, stays fully open; if your antenna is on the left, set `XIAO_ANTENNA_SIDE = 1`), and a zip tie around the board. Both long sides and both front corners are open for wires and the antenna cable |
| MPU6050 GY-521 | 21 × 16 | A pocket on a 7 mm pad with 1 mm of room on each side for wires, 2 M2 screws. The header (right) side has no wall, so wires can leave there; slot for header pins pointing down |
| PCA9685 | 62.2 × 25.4, holes 56 × 19 | 4 posts, M2 screws |
| LM2596 | 43.2 × 21, holes at 2 diagonal corners | 2 screw posts and 2 rests |

These sizes are typical; clones vary. **Check your boards against these numbers before printing.** If one differs, change it at the top of `make_tray.py`, run the script again in Fusion and re-export the tray.

## Print settings

- **Tray:** PETG if you have it (the buck converter gets warm), otherwise PLA.
  - 0.2 mm layers, 3 walls, 20 % infill. No supports needed: the lip and tunnels are small overhangs.
  - Print it flat, floor down. Expect roughly 1–1.5 h and 15–22 g.
- **Top shell:** print as you printed Oreo's original. Only the back wall changed. The new hole is 13.5 × 8 mm with round corners and needs no support.
- **Test first (optional, 15 min):** in the slicer, cut the tray to keep only the XIAO cradle (x < -28 mm) and check that the XIAO with its wires sits flat and slides under the lip.

## Fitting

1. Screw the PCA9685, MPU6050 and LM2596 onto their posts with **M2 self-tapping screws** (about 6 mm long). The pilot holes are 1.7 mm. Don't over-tighten: PLA strips.
   - **PCA9685:** servo header on the **outer (left) edge**.
   - **MPU6050:** **X arrow pointing forward** (a small raised bar in front of the pad marks the X direction). Header row on the right side.
   - **LM2596:** keep its adjustment screw on top and reachable.
2. **XIAO:** USB-C to the back. Slide the far end under the lip, then lower the USB end onto its ledge between the 2 short guides. Thread a small zip tie (2.5 mm wide) or a rubber band through the tunnel under the board and around the board's middle, between the wires, and pull it snug. Route the antenna cable out of a front corner.
3. Tie the wires to the 3 other zip-tie bridges. Run the buck-to-PCA power wires between the two ribs (the power lane).
4. Put the tray on the middle block and put the top shell on.
   - The shell walls stop the tray from sliding.
   - The 2 pillars press it down onto the deck: no screws go into Oreo's parts.
   - The servo cables leave through the shell's side openings, as before.
   - If the shell won't close, sand the pillar tops. If the tray rattles, put a small piece of tape on them.

## What was checked in Fusion

- No overlap between the tray and the middle block or the top shell (0 mm³). Last checked 2026-12-13 with cradle v2.
- Rough boxes around each board and its tallest parts do not hit the shell, the tray or each other. The only overlaps are by design: the XIAO's front lip (7.7 mm³) and the servo plugs below.
  - One near-touch: the tops of the outer row of servo plugs come within about 0.5 mm of the shell's sloping left wall. The cables bend inward, so this should be fine. If it rubs, lower `PCA_POST` or move the PCA inward with `PCA_Y0`.
- The tray STL is watertight.

## IMU position (for the URDF `imu_link`)

MPU6050 chip centre, X arrow forward, Z up:

| From | X (forward) | Y (left) | Z (up) |
| :--- | :--- | :--- | :--- |
| Centre of the middle block (bounding box) | -7.5 mm | -10.2 mm | +18.9 mm |
| `base_link` | -8.0 mm | -10.3 mm | +18.15 mm |

URDF: `<origin xyz="-0.0080 -0.0103 0.01815" rpy="0 0 0"/>`. Uncertainty is about ±2 mm, because the chip is not exactly at the centre of every GY-521.

## License

The tray and the changed top shell are made to fit Oreo's housing (github.com/grim0000/oreo, `hardware/assembly_parts/`, by Sunil J and the Oreo contributors). `top_shell_usb.stl` is a modified version of Oreo's `top_shell.stl`. Both, and `make_tray.py`, are released under the **CERN Open Hardware Licence v2 – Strongly Reciprocal (CERN-OHL-S-2.0)**; see [LICENSE](LICENSE) and Oreo's [NOTICE](NOTICE-oreo).

Changes to Oreo's top shell (2026-12-13, NotahumanSs): cut a 13.5 × 8 mm USB-C opening (2 mm corner radius) through the back wall, centred at y = -13.1 mm, z = 67.6 mm.
