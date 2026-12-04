# Living Map Writer: final 3D parts

The parts of the robot as built (December 2026), checked against photos of the assembled robot and
against the slicer files of the last print runs (`3D/Print Files/last update plate.3mf`, 25 Nov, and
`3D/Print Files/plates print.3mf`, 30 Nov). Copies of the originals in `3D/`, which is left unchanged.

- `STL/` printable files, grouped by function
- `SolidWorks/` the editable source (SLDPRT) of each part, same name as the STL

## 1. Chassis and body (red on the robot)

| STL | Size (mm) | Role | Evidence |
|---|---|---|---|
| `robot_base.STL` | 240 × 180 × 37 | Base plate with the motor mounts and back axle supports | Newest version (25 Nov 21:22); printed 25 and 30 Nov; red base in the photos |
| `robot level1 base.STL` | 240 × 180 × 42 | Body box (level 1) holding the electronics | Printed 25 Nov; red body in the photos; replaces `robot_main_body.STL` (Sept) |
| `robot level1 cover.STL` | 240 × 180 × 2 | Top cover, with the rectangular opening and the round cable hole; the LiDAR sits on it | Printed 25 Nov; matches the top of the robot in the photos |

## 2. Tracks and wheels (orange tracks)

| STL | Size (mm) | Role | Evidence |
|---|---|---|---|
| `chenille.stl` | 33 × 27 × 12 | Track link (many per track) | Reprinted 30 Nov (12 links on one plate, identical mesh: 1952 triangles); orange studded tracks in the photos |
| `Wheel.STL` | ⌀50 × 27 | Track wheel / sprocket | Printed 30 Nov |
| `Wheel_axe.STL` | ⌀50 × 25 | Track wheel with axle hub | Printed 30 Nov (several plates) |
| `axe wheels.STL` | ⌀8 × 180 | Wheel axle across the robot | Printed 30 Nov (also as `test axe`, same mesh) |
| `back wheels axe.STL` | ⌀26 × 62 | Back wheel stub axle | Printed 25 Nov |

## 3. Beacon magazine and deposit mechanism (inside the robot)

Report §10: a magazine of two columns of five beacons; a rack driven by a 28BYJ-48 stepper pushes
one beacon out per cycle.

| STL | Size (mm) | Role | Evidence |
|---|---|---|---|
| `beacons stack.STL` | 80 × 160 × 62 | Beacon magazine, with the exit opening | Printed 25 and 30 Nov |
| `cover beacon stack.STL` | 78 × 158 × 2 | Magazine cover | Printed 25 Nov (2 copies) |
| `Racks.STL` | 178 × 15 × 60 | Toothed rack that pushes the beacon out | Printed 30 Nov |
| `GEAR 2.STL` | 42 × 41 × 60 | Pinion on the stepper (SolidWorks source most likely `gear_beacon_deposit.SLDPRT`) | Printed 30 Nov |
| `axe for gear.STL` | 40 × 25 × 21 | Pinion shaft support | Printed 30 Nov |
| `support stepper.STL` | 90 × 50 × 41 | 28BYJ-48 stepper bracket | Printed 30 Nov |
| `support rack.STL` | 90 × 50 × 20 | Rack guide | Last printed in October, not reprinted: **check it is still on the robot** |

## 4. Beacon and PEB

| STL | Size (mm) | Role | Evidence |
|---|---|---|---|
| `beacon example size.STL` | 75 × 55 × 25 | Beacon housing (ESP + 18650 cell) | Printed 30 Nov (4 copies); yellow block on top of the robot in the photos |
| `beacons stack - PEB.STL` | 80 × 160 × 62 | Stack holding the PEB units (report §10) | Printed 25 Nov |

## Not included (superseded or not part of the robot)

- `robot_main_body.STL` (Sept): replaced by `robot level1 base` + `robot level1 cover`.
- `3D/Design/Assembly/*.SLDASM`, `robot assembly 1/2.SLDASM`, `Assem 3.SLDASM`: from early October,
  before the November parts; they do not show the final robot.
- `3D/Print Files/Print Plate/*.3mf` (October plates) and `back wheels axe.3mf`: old print layouts.
- `track1.1.stl`, `test axe.STL`, `组合体` inside `plates print.3mf`: the same meshes as `chenille.stl`
  and `axe wheels.STL` (checked: identical triangle count, size and surface area).

No SolidWorks source was found for `axe wheels.STL` and `beacon example size.STL`.
