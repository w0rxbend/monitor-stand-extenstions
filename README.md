# Monitor stand holder

A PETG collar clamps the monitor-stand column through a TPU grip liner. A turned pedestal pans on the collar's back. Two links on Hirth rosettes set reach and height, and a friction joint gives fine tilt to a head that is also the camera platform. It carries a Sony ZV-E10 with its battery door free.

![The collar on the column, the pedestal, the arm and a ZV-E10 on the head. Cycles render of the exported solids.](docs/renders/hero.png)

The pictures are Cycles renders of the solids `python -m holder` checks. They are not photographs. Nothing here has been printed yet.

The design brief is [DESIGN.md](DESIGN.md). PLAN.md is the earlier band-and-block design, kept as history.

## How it works

- **One fastener rule, M3 only.** Every joint is a spring stop built from three stock parts: an M3 × 30 countersunk screw, an 8 mm washer under its head, and M3 heat-set inserts. Three loose inserts threaded onto the screw are its shoulder. A printed TPU 95A ring round them is the spring. Two inserts pressed into the far part take the thread. Tighten until it stops. The column of loose inserts then sits on the top insert's brass face, so extra torque goes into steel and brass. The PETG and the inserts only see the ring's force, which the geometry sets and the build measures. The ring follows the PETG as it creeps, but TPU also takes a set of its own: re-tighten after the first week.
- **Pan** on the pedestal, under the collar's back. Loosen the knob under the collar about a turn, pan, and turn it until it stops. With the arm in the hero pose it pans ±30° before the arm meets the column; raise the arm for more.
- **J1, J2** are 24 tooth rosettes, 15° index. Back the knob out about 4.5 mm (nine turns), lift 2.2 mm, turn, and tighten.
- **J3** is smooth, on a TPU ring. It holds the camera within ±15° of level. Past that, move J2.
- **Horizon.** Every tilt axis stays horizontal at any pan angle, so the picture stays level on a vertical column. There is no roll joint.
- **Battery door.** The platform sits under the lens end. The door, and 30 mm of room below it for a dummy-battery plug, clear every part.

## Form

- Each part is one surface: a turned profile (pedestal, knob) or one G2 skin (collar, links, head). Milled flats, bores and the seam are crisp cuts with a 0.4 mm lead-in, as on machined camera hardware.
- Second-order curves carry the shapes. The collar wall is a 2 mm parabola, its plan has elliptic corners and a half-ellipse back. The pedestal is a ball, a circular waist, an elliptic flare and an elliptic foot. The head's platform sweeps into its J3 face through a quarter ellipse. The knob crown is an ellipse.
- Every join between those curves is G2. The build measures that on the finished part, on every edge where two faces of the outer surface meet (normal step ≤ 0.5°, curvature step ≤ 2e-3 /mm). The only creases are the 45° leads on print-bed edges.
- Nothing shows on the front. The seam stops enter from the back, under four TPU caps cut from the collar's own surface, so the back reads as one surface too. The other knobs sit on the joints' outer faces, with their rings hidden in spot faces.

| | |
| --- | --- |
| ![Side view](docs/renders/side.png) | ![Front view](docs/renders/front.png) |
| Side: pedestal, links, head and camera. | Front, from the user's side. |
| ![J2 close-up](docs/renders/detail.png) | ![Cutaway of J2 and J3](docs/renders/section.png) |
| J2: rosette, knob over its spring stack. (Renders predate the M3 stops.) | J2 and J3 cut through their axes. (Renders predate the M3 stops.) |
| ![Collar on the column](docs/renders/collar.png) | ![Top view](docs/renders/top.png) |
| The collar and liners. | Plan: the half-ellipse back. |

![Zebra on the shells](docs/renders/zebra.png)

| | |
| --- | --- |
| ![Zebra on the head](docs/renders/zebra_head.png) | ![Zebra on the pedestal](docs/renders/zebra_base.png) |

![Every printed part in its print pose](docs/renders/parts.png)

## Parts

All files in `exports/` are in print pose, bed face on Z = 0, as `.step`, `.stl`, and `.3mf`. `exports/report.json` lists every check row and a hash of `src/`.

`uv run python -m holder.plates` lays the checked exports out on Bambu Lab A1 mini plates (180 × 180 bed), each part as many times as the holder takes it, one material per plate, and writes `exports/plates/plate_<material>_<n>.3mf`. A part that does not fit starts the next plate. The coupons get their own plates (`plate_coupons_petg_1`, `plate_coupons_tpu95a_1`): print and test those first.

| Part | Qty | Material | Print pose (bed face) | Walls / top-bottom / infill | Stress vs layers |
| --- | --- | --- | --- | --- | --- |
| `collar_front` | 1 | PETG | top face down | 5 / 5 / 40 % gyroid | clamp hoop, along |
| `collar_back` | 1 | PETG | top face down | 5 / 5 / 40 % gyroid | back moment, along |
| `liner_front`, `liner_back` | 1 each | TPU 95A | axis vertical, end down | all perimeters, 25 mm/s | compression |
| `seam_cap_1` … `seam_cap_4` | 1 each | TPU 95A, collar colour | inner end down | solid | none: a 0.1 mm press fit |
| `arm_base` | 1 | PETG | foot down | 6 / 6 / 60 % | neck bending, across: checked at 1.9 MPa |
| `arm_link` | 1 | PETG | on its +X face | 6 / 5 / 50 % | waist bending, along |
| `arm_link_bore` | 1 | PETG | on its +X face | 6 / 5 / 50 % | waist bending, along |
| `arm_tip` | 1 | PETG | on its +X face | 6 / 5 / 50 % | waist bending, along |
| `arm_head` | 1 | PETG | on its +Y face | 6 / 6 / 60 % | platform and block bending, along |
| `knob` | 3 | PETG | rim down | 4 / 5 / 40 % | hand torque |
| `pivot_knob` | 1 | PETG | rim down | 4 / 5 / 40 % | hand torque; reaches 8 mm out under the collar |
| `joint_ring` | 4 | TPU 95A | flat | all perimeters, slow | the spring of J1, J2, J3 and the pivot |
| `seam_ring` | 4 | TPU 95A | flat | all perimeters, slow | the spring of each seam stop |
| `j3_ring` | 1 | TPU 95A | flat | solid | compression |
| `coupon_*` | 1 each | as parent | as parent | as parent | fit tests only |

`arm_link_bore` is an `arm_link` with a through hole at each end. The stop screw passes through and threads into an `arm_link` insert. The Hirth teeth stay, so the joint still indexes.

Every part passes an overhang check in print pose: no down-facing surface steeper than 45° unless it is a flat ceiling within 5 mm of its edge. Horizontal holes of 6.5 mm and over have a 45° teardrop roof; the M3 insert holes (4.0) stay round. Walls: 1.5 mm PETG, 1.2 mm TPU, and the insert maker's wall round every knurl (M3 1.6), measured with solid probes.

Stress rows use a 0.35 kg payload in the worst pose, both links level. The moment is a vector: bending about both section axes and twist, as von Mises. Sustained stress stays under 0.1 × UTS in the stress direction (PETG 38.5 MPa along layers, 19.0 across, Ultimaker TDS); peak (2×) under 0.25 × UTS.

## Hardware

Generated by `uv run python -m holder --bom`. A test fails if this table drifts from the code.

<!-- bom:start -->
| Qty | Part | Standard | Source |
| --- | --- | --- | --- |
| 1 | 1/4"-20 x 0.5" | ASME B18.3 | Westfield ASME B18.3 table |
| 8 | M3 countersunk socket screw, 30 mm | ISO 10642 | ISO 10642; stock to 30 mm, head 6 mm measured |
| 1 | M6 large washer | ISO 7093-1 | fasten.it ISO 7093-1 table; Keller & Kalmbach |
| 16 | M3 heat-set insert | ruthex RX-M3x5.7 | 3djake ruthex RX-M3x5.7 table |
| 24 | M3 heat-set insert (loose, the shoulder) | ruthex RX-M3x5.7 | 3djake ruthex RX-M3x5.7 table |
| 8 | M3 washer, 8 mm | stock | OD 8 measured; ID and thickness ISO 7089 M3 |
<!-- bom:end -->

The 24 loose inserts are the shoulders: three on each screw. The springs are the printed `joint_ring` and `seam_ring` parts. The only part that is not M3 is the camera's 1/4"-20 screw and its washer: the camera's thread sets them.

| Stop | Screw | Spring | Into | Force (least .. most) | It holds |
| --- | --- | --- | --- | --- | --- |
| Seam (4) | M3 × 30 countersunk, from the back, 2 mm key | `seam_ring` 8 × 5.2 × 12 TPU | 2 M3 inserts in the front shell | 20 .. 107 N | 2× tilting couple: 11 N each |
| Pan pivot (1) | M3 × 30, in `pivot_knob` under the collar | `joint_ring` 8 × 5.2 × 10.5 TPU | 2 M3 inserts in the pedestal | 70 .. 104 N | no lift-off at 2×: 66 N |
| J1, J2 (2) | M3 × 30, in a knob | `joint_ring` | 2 M3 inserts in arm_link | 70 .. 104 N | rosette at 2×: 67 N (J1) |
| J3 (1) | M3 × 30, in a knob | `joint_ring`, plus the `j3_ring` friction ring | 2 M3 inserts in arm_tip | 59 .. 103 N | ring friction at 2×, ±15°: 51 N |
| Camera (1) | 1/4"-20 × 1/2" socket head + ISO 7093 washer | — | ZV-E10 socket, 4.85–5.35 mm engaged | 787 N at 1 Nm by hand | washer bearing 3.61 MPa (limit 3.85) |

The force band covers the column length (three inserts, ±0.05 each, estimated), the printed stack (±0.15, ±0.25 at J3) and, at the seam, a column ±0.3 mm and 0.6 mm of rib crush. Forces use TPU 95A at E 20 MPa, an estimate. The limit is the ring's own pressure on its PETG seat: 3.84 MPa against 3.85 at the seam's most force. An 8 mm washer can only push an 8 mm ring, so every stop is capped near 110 N, and the payload at **0.35 kg at 2×**. A ZV-E10 with its kit lens (0.46 kg) runs at about 1.5×. The pull-out of two seated inserts is 0.65 MPa against 1.10, so the inserts are not the limit. There is no torque to set: turn each knob or key until it stops.

Tools: a 2 mm hex key (seam), a 3/16" hex key (camera), a soldering iron with an M3 insert tip (inserts, and the knob heads).

## Printed hardware

The camera is the one part that is not M3: its tripod socket is 1/4"-20. No bought camera screw? `uv run python -m holder.hardware` writes a printed one and its washer to `exports/additional-items/`, each in print pose as `.step`, `.stl` and `.3mf`, and a plate for a Bambu Lab A1 mini (180 × 180 bed) with spares. Both keep ISO size, so a bought pair drops in later.

| Item | Replaces | Used | On the plate | Material | Notes |
| --- | --- | --- | --- | --- | --- |
| `screw_camera` | 1/4"-20 × 1/2" socket head | 1 | 3 | PETG | Prints head down, thread round on every side. Snug by hand only |
| `washer_m6_large` | ISO 7093 M6 | 1 | 2 | PETG | Under the camera screw |

Plate: `plate_a1mini_petg.3mf` (5 parts), 0.12 mm layers, 100 % infill. The screw pulls across its layers (PETG 19 MPa, not 38.5). Replace it with steel when you can.

## Install

Clamp the collar so the column top is at most **181 mm** above the collar's bottom face. The hero pose reaches back over the column; a taller column hits the arm. The build measures this limit on the solids (`column top limit` row) and the renders show the column ending 100 mm above the collar.

## Assembly

Every stop uses the same M3 parts: an M3 × 30 countersunk screw, threaded to the head, an 8 mm washer, and five M3 inserts (three loose, two seated).

1. Press the seated inserts with a soldering iron, two behind one another: thread both onto a spare M3 screw first, so their threads line up, and press them in together. Two into each of `collar_front`'s four seam faces, into the `arm_base` pivot face, into each end of `arm_link` and into end B of `arm_tip`. Then unscrew the spare.
2. On each of the eight stop screws thread an 8 mm washer and three loose inserts, by hand, down to the head. Melt the head of three of them into the three `knob`s, and of one into `pivot_knob`, the hex socket toward the crown.
3. Snap the liners into both shells, behind the lips.
4. Close the shells round the column. At each seam hole on the back: a `seam_ring`, then a bare stop screw with its washer and loose inserts. Turn with a 2 mm key until it stops. Press a TPU cap into each hole, flush.
5. Set `arm_base` on the collar's back. From below: a `joint_ring`, then `pivot_knob` with its screw. Turn until it stops.
6. Build J1 (knob on the pedestal's flat side), J2 (knob on `arm_tip`) and J3 (`j3_ring` between `arm_tip` and the head, knob on the head) the same way, each with a `joint_ring`.
7. Set the camera on the platform and drive the 1/4"-20 screw and its washer from below. The key reaches it with the arm built.

## What the build checks

`uv run python -m holder` builds every part, runs every check, and exits 1 before writing anything if one fails. Then it writes STEP, STL, and 3MF, reads each one back (STEP volume within 0.5 %, 3MF within 1 %), removes exports of parts that no longer exist, and writes `exports/report.json`. The same checks run in `uv run pytest`, each with a case that must fail.

- Every part is one valid solid; overhangs and walls in print pose.
- The finished part's outer surface is G2 at every join between its own faces; plan and profile curves too.
- Every insert pair: the maker's wall round both knurls, and a blind hole deep enough (a through hole fails).
- Every stop, measured by rays on the placed solids: seat to insert top is the design length; ring deflection inside 0.15–0.95 h0 over the whole tolerance band; least force covers what the joint must hold; most force under the pull-out of the seated inserts and the ring's bearing on its PETG seat; the column of loose inserts lands on brass; thread in the last seated insert at the stop, room past the tip, and thread left when backed out to re-index.
- The camera screw: grip by rays, engagement, tip depth, washer bearing at 1 Nm; the battery door and its swing room clear.
- The hero assembly, column and bought parts included: every pair shares at most 1e-6 mm³, except a screw in its own inserts (seated and loose), an insert in its host and a screw head in its knob. Liner rib tips touch the column (0.02 ± 0.01) with the shells closed to contact.
- The rosettes mesh with 0 clash and a 0.05 to 0.15 mm flank gap; the TPU ring sits 0 to 0.03 mm off both J3 faces; every tilt axis is square to the pan axis.
- Pan and each joint swept through 360° in 15° steps: the hero and folded poses are inside the clear range (pan in the hero pose −30° to 30° and 150° to 195°, where the arm misses the column; J1 −30° to 105°; J2 300° round to 195°; J3 255° round to 120°).
- A key rod (key + 1 mm, 120 mm) from each keyed screw misses every part present at that assembly step; 10 mm of finger room round every knob.
- Section stress at the collar back, pedestal neck, link and tip waists, head block and platform root.
- The install limit: how high the column may run above the collar.

Passing CAD checks is not a printed fit. Print the coupons first, then do a 24 h hang test with the camera before trusting the arm.

## Coupons

Each coupon is a slice of the real part, so its fit is the real fit. The ring coupons are checked against the measured column, not against the part they came from.

- `coupon_collar_front`, `coupon_collar_back`, `coupon_liner_front`, `coupon_liner_back`: the ring from z 4 to 19.5 with the lower seam stops (z 10). Test the clamp on the column, the paired M3 inserts and the stop.
- `coupon_rosette_base`, `coupon_rosette_link`: the pedestal's J1 flat and arm_link's end A with its inserts. Build J1 on them with a knob and a `joint_ring`: test the teeth, the stop, the lift, and that the melted head holds when you turn hard at the stop.

After the coupons:

- Collar loose on the column: lower `column_d` by 0.5 mm. Too tight: raise it.
- Insert loose or cracking the wall: change the insert's `hole_d` in `params.py`.
- Teeth do not seat: raise `flank_fit` by 0.05 mm.
- A joint too stiff or too weak: the ring's stiffness is the unknown. Change `TPU_E` in `params.py` to what the coupon shows, or `J_TARGET` in `arm.py`; the force rows follow.

## Open items (estimated until measured)

| Item | Value used | How to close |
| --- | --- | --- |
| Column corner radius | r 12 | Collar coupon |
| Column depth band | ±0.3 | Calipers |
| Inserts in stock | ruthex M3 table: hole 4.0, knurl 4.6, length 5.7 (not measured) | Calipers on one insert |
| 8 mm washer | hole 3.2, 0.5 thick (OD 8 measured) | Calipers |
| TPU 95A stiffness | E 20 MPa (makers: 10–30) | Rosette coupon: does J1 hold at the stop |
| TPU set over time | not modelled: the force falls as the ring sets | Re-tighten after a week; check the hang test |
| Melted countersunk head in the knob | holds hand torque | Rosette coupon |
| Printed stack tolerance | ±0.15 mm (ring ±0.1) | Measure the coupons |
| Payload | 0.35 kg rated at 2× (ZV-E10 body 0.343 kg; with kit lens 0.46) | Weigh the camera and lens |
| Friction: TPU on aluminium, PETG on PETG, TPU ring on PETG | μ 0.5, 0.2, 0.5 | Coupon pull tests |
| ZV-E10 socket offset and door size | socket 13 mm toward the lens, door 36 × 24 at the grip end | Calipers |

## Commands

| Command | What it does |
| --- | --- |
| `uv sync` | Install build123d 0.11 and the dev tools (Python 3.12) |
| `uv run python -m holder` | Check, then write `exports/` and line previews in `out/` |
| `uv run python -m holder --bom` | Print the hardware table |
| `uv run python -m holder.plates` | Lay the exports out on A1 mini plates in `exports/plates/` |
| `uv run python -m holder.hardware` | Check, then write the printed camera screw, its washer and an A1 mini plate to `exports/additional-items/` |
| `uv run python -m holder.pads` | Check, then write the TPU desk pads (75 × 45, Ø50, Ø70) to `exports/desk-pads/` |
| `uv run pytest` | Every check, the negative cases, and the README BOM |
| `uv run ruff check src tests tools` | Lint |
| `uv run --with pillow python tools/render/meshes.py` | Cycles renders into `docs/renders` (needs flatpak `org.blender.Blender` 5.2) |

## Layout

`src/holder/params.py` holds every dimension, with the source of each bought part. `form.py` holds the curves: G2 corners and blends, the turtle of conics, skins and turned bodies, the curvature probe. `stops.py` is the M3 spring-stop joint: its design length, ring force band, solids and rows. `common.py` holds the checks, inserts, bearing and section probes, the surface-continuity probe and the bought solids. `collar.py` and `arm.py` build parts and return `checks()`; they never export. `assembly.py` places everything, measures the stops, loads, sweeps and the install limit. `export.py` writes files and does not repair geometry. `hardware.py` builds the printed camera screw and washer, their checks and the plate.
