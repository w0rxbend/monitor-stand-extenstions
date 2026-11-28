"""Printed stand-ins for the bought hardware, for a build without steel and brass.

Each item keeps the envelope of the part it replaces: the shoulder screws keep ISO 7379
head, shoulder and thread lengths; the threaded inserts fill the heat-set insert holes and
put their top face where the brass would sit; the washers are ISO size. So every fit the
main build checks still holds, and a bought part drops in later.

Three things change, and the README says what they cost:

- Screws print lying on a flat, so the layers run along the axis (PETG 38.5 MPa along
  layers against 19 across). The flat cuts the crests on one side and stops just short of
  the thread root.
- The M6 screw heads have no socket. They press into the knob's head pocket with epoxy,
  where the brass knurl was melted in. The flat keys the head against turning.
- The disc springs become one TPU 95A ring per stop, at the stack's compressed height plus
  a squeeze. TPU stiffness varies by brand and print, so each ring comes in three grades.

``uv run python -m holder.hardware`` builds and checks every item, then writes
exports/additional-items/: STEP, STL and 3MF per item in print pose, and two Bambu Lab
A1 mini plates (PETG and TPU) with spares.
"""

import json
import shutil
import sys
import tempfile
from collections.abc import Callable
from dataclasses import dataclass
from math import cos, pi, sin, sqrt
from pathlib import Path

from build123d import (
    Axis,
    Edge,
    Face,
    Location,
    Mesher,
    Part,
    Plane,
    Polygon,
    Solid,
    Unit,
    Vector,
    Wire,
    chamfer,
    revolve,
)

from holder import arm, collar
from holder.common import (
    Check,
    any_perpendicular,
    at_least,
    at_most,
    box_from,
    first_hit,
    hex_prism,
    one_solid,
    outside_volume,
    overhang_rows,
    plane_at,
    print_orientation,
    rod,
    within,
)
from holder.params import (
    INCH,
    INSERT_M5,
    INSERT_M6,
    INSERT_SINK,
    LEAD_IN,
    PETG_UTS,
    QUARTER_SHCS,
    SHOULDER_M5,
    SHOULDER_M6,
    WASHER_M6_LARGE,
    WASHER_M8,
    Insert,
    Params,
    ShoulderScrew,
    Washer,
)
from holder.stops import StopSpec

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "exports" / "additional-items"
SUFFIXES = (".step", ".stl", ".3mf")

# Threads. Clearances are radial and estimated: confirm on the first print.
SCREW_CLEAR = 0.08  # printed external thread under the ISO basic profile
NUT_CLEAR = 0.12  # printed internal thread over it: printed holes shrink more
ENGAGE_MIN = 0.5  # radial thread overlap, share of the basic depth (tapped holes: 50-75 %)
LINE_W = 0.4  # nozzle
FLAT_ROOT_GAP = 0.05  # flat this far outside the thread root: a cut tangent to the root
# leaves a face OCCT meshes eight times too large, and the 3MF volume off by 1 %
MESH_LIN = 0.03  # mm. The main build's 0.02 / 0.1 meshes a thread to 100k triangles and
MESH_ANG = 0.2  # rad: 5 MB of STL per screw. This keeps 3MF volume within 0.7 %

# Inserts: a slip body with six crush ribs, pressed with epoxy to the bottom of the hole.
INSERT_BODY_CLEAR = 0.05  # radial, body under the hole
RIB_PRESS = 0.10  # radial, rib tips over the hole
RIB_W = 0.6
RIBS = 6
RIB_ENTRY = 1.0  # ribs stop this far from the leading end
SEAM_TIP = 0.8  # hole past the brass insert: collar.seam_inserts
JOINT_TIP = 0.5  # arm.pivot_insert, arm.link_inserts

# TPU 95A spring rings. E is the one number that sets their force, and makers publish
# 10 to 30 MPa. estimated: 20 MPa, so the rings come in three squeezes.
TPU_E = 20.0
GRADES = ("soft", "std", "firm")
BULGE_ROOM = 0.4  # ring, bulged at the stop, to its bore
NOTCH_R = 0.5  # grade marks: one, two or three notches on the outer edge

# Bambu Lab A1 mini: 180 x 180 mm bed.
BED = 180.0
BED_MARGIN = 6.0
PLATE_GAP = 4.0

# Payload share the printed set holds: 1x, not the 2x the steel set holds.
PRINTED_LOAD = 0.5
SCREW_PEAK = 0.25 * PETG_UTS["along"]  # the main build's peak limit, along layers


@dataclass(frozen=True)
class Ring:
    """A TPU ring in place of one stop's disc-spring stack."""

    stop: StopSpec
    outer: float
    inner: float
    squeeze: tuple[float, float, float]  # free height over the stack height, per grade
    seat: float = 0.0  # seat washer the ring takes over: more height, so more travel

    @property
    def stack(self) -> float:
        """Height the ring fills at the stop."""
        return self.stop.count * self.stop.spring_height + self.seat

    @property
    def area(self) -> float:
        return pi / 4 * (self.outer**2 - self.inner**2)

    def height(self, grade: int) -> float:
        return self.stack + self.squeeze[grade]

    def strain(self, grade: int, squeeze: float | None = None) -> float:
        """Compressive strain at the stop; `squeeze` overrides the design squeeze."""
        squeeze = self.squeeze[grade] if squeeze is None else squeeze
        return squeeze / self.height(grade)

    def force(self, grade: int, squeeze: float | None = None) -> float:
        return TPU_E * self.area * max(self.strain(grade, squeeze), 0.0)

    def bulged(self, grade: int) -> tuple[float, float]:
        """(outer if all bulge goes out, inner if all goes in), volume kept at the stop."""
        keep = (self.outer**2 - self.inner**2) / (1 - self.strain(grade))
        return sqrt(self.inner**2 + keep), sqrt(max(self.outer**2 - keep, 0.0))


J_RING = Ring(arm.joint_stop("J"), 14.0, 9.0, (0.15, 0.25, 0.35))
J3_RING = Ring(arm.joint_stop("J3"), 13.0, 9.0, (0.15, 0.25, 0.35))  # 13: tells it from J
# The seam ring must keep pushing while the liner ribs crush 0.6 mm, so it takes the seat
# washer's height too, and a thin wall keeps it under the printed M5 core's limit.
SEAM_RING = Ring(collar.seam_stop(), 10.2, 8.2, (0.70, 0.85, 1.00), WASHER_M8.t)


# --- Threads -------------------------------------------------------------------------------------


def thread_section(r_major: float, r_minor: float) -> Face:
    """The thread cut square to its axis at z = 0: root arc, flank, crest arc, flank.

    ISO 68-1 basic profile, crest centred half a pitch up: root flat P/4 and crest flat P/8
    are arcs of 90 and 45 degrees, each flank an Archimedean spiral (radius linear in
    angle) through nine points. Four edges, so four helical faces: a polygon section meshes
    to ten times the triangles.
    """
    def at(radius: float, turn: float) -> Vector:
        return Vector(radius * cos(2 * pi * turn), radius * sin(2 * pi * turn), 0)

    def flank(start: float, end: float, r_start: float, r_end: float) -> Edge:
        steps = 8
        return Edge.make_spline([at(r_start + (r_end - r_start) * k / steps,
                                    start + (end - start) * k / steps) for k in range(steps + 1)])

    root, crest = 1 / 8, 1 / 16  # half flats, in turns
    return Face(Wire([
        Edge.make_three_point_arc(at(r_minor, -root), at(r_minor, 0), at(r_minor, root)),
        flank(root, 0.5 - crest, r_minor, r_major),
        Edge.make_three_point_arc(at(r_major, 0.5 - crest), at(r_major, 0.5),
                                  at(r_major, 0.5 + crest)),
        flank(0.5 + crest, 1 - root, r_major, r_minor),
    ]))


def thread_minor_r(d: float, pitch: float, clear: float) -> float:
    """Root radius of the profile `threaded_rod` cuts: basic minor diameter, less `clear`."""
    return d / 2 - clear - 5 / 8 * sqrt(3) / 2 * pitch


def threaded_rod(d: float, pitch: float, length: float, clear: float) -> Solid:
    """Right-hand ISO 68-1 thread along +Z from z = 0 to `length`, chamfered at the far end.

    The thread's cross-section, extruded with a twist of one turn per pitch: one solid, no
    helix-and-core union (OCCT returns those empty or invalid at M5 and 1/4"). `clear`
    shrinks both diameters (a screw); a negative one grows them (a tap for a nut).
    """
    r_major = d / 2 - clear
    r_minor = thread_minor_r(d, pitch, clear)
    body = Solid.extrude_linear_with_rotation(thread_section(r_major, r_minor), (0, 0, 0),
                                              (0, 0, length),
                                              360 * length / pitch)
    # The chamfer cone meets the top face just inside the root: through the root vertices
    # exactly, OCCT leaves an invalid solid at M6.
    inner, reach = r_minor - 0.05, r_major + 1
    ring = revolve(Plane.XZ.location * Polygon(
        (inner, length), (inner, length + 0.01), (reach, length + 0.01),
        (reach, length - (reach - inner)), align=None), Axis.Z)
    return body - ring


# --- Items ---------------------------------------------------------------------------------------


def socket_head(head_d: float, k: float) -> Part:
    """Head from z = -k to 0, its top edge (z = -k) chamfered."""
    head = rod(head_d, k, (0, 0, -k), (0, 0, 1))
    return chamfer(head.edges().sort_by(Axis.Z)[0], LEAD_IN)


def shoulder_screw(screw: ShoulderScrew, l1: float, head_d: float, socket: bool,
                   threads: bool = True) -> Part:
    """Axis +Z: head z -k..0, shoulder 0..l1, thread past it. The print flat faces -X and
    stops just outside the thread root, so the core the screw pulls through stays whole."""
    k = screw.head_k
    head = socket_head(head_d, k)
    if socket:  # a hex flat on +X: up in print, a 1.7 mm bridge between 60 degree sides
        head -= hex_prism(screw.key + 0.1, 0.6 * k,
                          Plane(origin=(0, 0, -k - 0.01))).rotate(Axis.Z, 30)
    shoulder = rod(screw.shoulder_d, l1, (0, 0, 0), (0, 0, 1))
    if threads:
        thread = threaded_rod(screw.d, screw.pitch, screw.thread_b, SCREW_CLEAR)
    else:
        thread = rod(screw.d - 2 * SCREW_CLEAR, screw.thread_b, (0, 0, 0), (0, 0, 1))
    body = head + shoulder + Location((0, 0, l1)) * thread
    flat = thread_minor_r(screw.d, screw.pitch, SCREW_CLEAR) + FLAT_ROOT_GAP
    return body & box_from(-flat, -20, -k - 1, 20, 20, l1 + screw.thread_b + 1)


def camera_screw(threads: bool = True) -> Part:
    """1/4"-20 x 1/2" socket head cap screw. Axis +Z, head z -k..0. Prints head down."""
    screw, length = QUARTER_SHCS, 0.5 * INCH
    k = screw.head_k
    head = socket_head(screw.head_d, k)
    head -= hex_prism(screw.key + 0.1, 0.6 * k, Plane(origin=(0, 0, -k - 0.01)))
    if threads:
        shank = threaded_rod(screw.d, screw.pitch, length, SCREW_CLEAR)
    else:
        shank = rod(screw.d - 2 * SCREW_CLEAR, length, (0, 0, 0), (0, 0, 1))
    return head + shank


def insert_length(insert: Insert, tip_room: float) -> float:
    """Top face at the brass insert's top (INSERT_SINK under the face) when it bottoms."""
    return insert.length + tip_room


def threaded_insert(insert: Insert, d: float, pitch: float, tip_room: float,
                    threads: bool = True) -> Part:
    """Axis +Z, top face (the shoulder lands on it) at z = 0. Prints top face down."""
    length = insert_length(insert, tip_room)
    body = rod(insert.hole_d - 2 * INSERT_BODY_CLEAR, length, (0, 0, 0), (0, 0, 1))
    rib_r = insert.hole_d / 2 + RIB_PRESS
    for k in range(RIBS):
        rib = box_from(0, -RIB_W / 2, 0, rib_r, RIB_W / 2, length - RIB_ENTRY)
        body += rib.rotate(Axis.Z, 360 / RIBS * k)
    if threads:
        body -= Location((0, 0, -1)) * threaded_rod(d, pitch, length + 2, -NUT_CLEAR)
    else:
        body -= rod(d + 2 * NUT_CLEAR, length + 2, (0, 0, -1), (0, 0, 1))
    lead = d / 2 + NUT_CLEAR + LEAD_IN
    body -= revolve(Plane.XZ.location * Polygon(
        (0, -0.01), (lead, -0.01), (0, lead), align=None), Axis.Z)
    return body


def washer(spec: Washer) -> Part:
    return rod(spec.outer, spec.t, (0, 0, 0), (0, 0, 1)) - rod(
        spec.inner, spec.t + 2, (0, 0, -1), (0, 0, 1))


def spring_ring(ring: Ring, grade: int) -> Part:
    height = ring.height(grade)
    body = rod(ring.outer, height, (0, 0, 0), (0, 0, 1))
    body -= rod(ring.inner, height + 2, (0, 0, -1), (0, 0, 1))
    for k in range(grade + 1):
        notch = rod(2 * NOTCH_R, height + 2, (ring.outer / 2, 0, -1), (0, 0, 1))
        body -= notch.rotate(Axis.Z, 30 * k)
    return body


# --- Checks --------------------------------------------------------------------------------------


def screw_l1(part: Part, screw: ShoulderScrew, head_d: float) -> float:
    """Head underside to shoulder end, read by rays on the +X side (away from the flat)."""
    under = (screw.shoulder_d / 2 + head_d / 2) / 2
    shoulder = (screw.d / 2 + screw.shoulder_d / 2) / 2
    head = 60 - first_hit(part, Vector(under, 0, 60), Vector(0, 0, -1))
    end = 60 - first_hit(part, Vector(shoulder, 0, 60), Vector(0, 0, -1))
    return end - head


def core_left(part: Part, screw: ShoulderScrew, l1: float) -> float:
    """Axis to the print flat, read by a ray from -X at mid thread."""
    mid = l1 + screw.thread_b / 2
    return 20 - first_hit(part, Vector(-20, 0, mid), Vector(1, 0, 0))


def screw_rows(name: str, screw: ShoulderScrew, l1: float, head_d: float) -> Callable:
    def rows(part: Part) -> list[Check]:
        return [
            within(f"{name}: shoulder length (ISO 7379 l1), measured", screw_l1(part, screw,
                   head_d), l1 - 0.01, l1 + 0.01),
            at_least(f"{name}: thread past the shoulder (ISO 7379 b)",
                     part.bounding_box().max.Z - l1, screw.thread_b - 0.01),
            at_least(f"{name}: thread core under the print flat, measured", core_left(part,
                     screw, l1), thread_minor_r(screw.d, screw.pitch, SCREW_CLEAR) - 0.01),
        ]
    return rows


def insert_rows(name: str, insert: Insert, d: float, tip_room: float) -> Callable:
    def rows(part: Part) -> list[Check]:
        wall = insert.hole_d / 2 - INSERT_BODY_CLEAR - d / 2 - NUT_CLEAR
        hole = INSERT_SINK + insert.length + tip_room
        return [
            at_least(f"{name}: wall at the thread root (one {LINE_W} line)", wall, LINE_W),
            within(f"{name}: top face under the part face when bottomed", hole
                   - part.bounding_box().size.Z, INSERT_SINK - 0.01, INSERT_SINK + 0.01),
        ]
    return rows


def ring_rows(name: str, ring: Ring, grade: int, bore: float) -> Callable:
    def rows(part: Part) -> list[Check]:
        outer, inner = ring.bulged(grade)
        return [
            within(f"{name}: free height less the stop's spring stack",
                   part.bounding_box().size.Z - ring.stack, ring.squeeze[grade] - 0.01,
                   ring.squeeze[grade] + 0.01),
            within(f"{name}: strain at the stop, share", ring.strain(grade), 0.03, 0.30, ""),
            at_least(f"{name}: bore over the ring bulged out", bore - outer, BULGE_ROOM),
            at_least(f"{name}: ring bulged in over the shoulder", inner
                     - ring.stop.screw.shoulder_d, 0.1),
        ]
    return rows


# --- Registry ------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Item:
    name: str
    material: str
    build: Callable[..., Part]  # threads=False gives the overhang-check body
    bed: tuple[float, float, float]  # bed-face normal, part frame
    used: int  # how many the holder takes
    plate: int  # how many the plate prints: used plus spares
    rows: Callable[[Part], list[Check]]


def items() -> list[Item]:
    m6_head = SHOULDER_M6.head_d - arm.HEAD_PRESS  # the knob's head pocket
    bore = Params().seam_bore_d

    def screw(screw_: ShoulderScrew, l1: float, head_d: float, socket: bool):
        return lambda threads=True: shoulder_screw(screw_, l1, head_d, socket, threads)

    def insert(insert_: Insert, d: float, pitch: float, tip: float):
        return lambda threads=True: threaded_insert(insert_, d, pitch, tip, threads)

    found = [
        Item("screw_m5_l35", "PETG", screw(SHOULDER_M5, collar.SEAM_L1, SHOULDER_M5.head_d,
             True), (-1, 0, 0), 4, 6, screw_rows("screw_m5_l35", SHOULDER_M5,
                                                 collar.SEAM_L1, SHOULDER_M5.head_d)),
        Item("screw_m6_l20", "PETG", screw(SHOULDER_M6, arm.J_L1, m6_head, False),
             (-1, 0, 0), 3, 5, screw_rows("screw_m6_l20", SHOULDER_M6, arm.J_L1, m6_head)),
        Item("screw_m6_l40", "PETG", screw(SHOULDER_M6, arm.PIVOT_L1, m6_head, False),
             (-1, 0, 0), 1, 2, screw_rows("screw_m6_l40", SHOULDER_M6, arm.PIVOT_L1,
                                          m6_head)),
        Item("screw_camera", "PETG", camera_screw, (0, 0, -1), 1, 3, lambda part: []),
        Item("insert_m5", "PETG", insert(INSERT_M5, 5.0, 0.8, SEAM_TIP), (0, 0, -1), 4, 6,
             insert_rows("insert_m5", INSERT_M5, 5.0, SEAM_TIP)),
        Item("insert_m6", "PETG", insert(INSERT_M6, 6.0, 1.0, JOINT_TIP), (0, 0, -1), 4, 6,
             insert_rows("insert_m6", INSERT_M6, 6.0, JOINT_TIP)),
        Item("washer_m8", "PETG", lambda threads=True: washer(WASHER_M8), (0, 0, -1), 8, 12,
             lambda part: []),
        Item("washer_m6_large", "PETG", lambda threads=True: washer(WASHER_M6_LARGE),
             (0, 0, -1), 1, 2, lambda part: []),
    ]
    rings = (("j", J_RING, 3, 4, arm.SPOT_D), ("j3", J3_RING, 1, 2, arm.SPOT_D),
             ("seam", SEAM_RING, 4, 5, bore))
    for key, ring, used, plate, room in rings:
        for grade, label in enumerate(GRADES):
            name = f"ring_{key}_{label}"
            found.append(Item(name, "TPU95A",
                              lambda threads=True, r=ring, g=grade: spring_ring(r, g),
                              (0, 0, -1), used, plate, ring_rows(name, ring, grade, room)))
    return found


def item_rows(item: Item, part: Part) -> list[Check]:
    """Threads are left out of the overhang check: a 60 degree thread flank prints at this
    size. The plain body (threads at their major diameter) carries the check."""
    plain = print_orientation(item.build(threads=False), item.bed)
    return [one_solid(part), *overhang_rows(plain, item.name), *item.rows(part)]


def mate_rows(built: dict[str, Part]) -> list[Check]:
    """Each screw at its stop in its insert, and each insert bottomed in its real hole."""
    spec = Params()
    mates = (("M5", SHOULDER_M5, collar.SEAM_L1, "screw_m5_l35", "insert_m5",
              collar.seam_inserts(spec)[0]),
             ("M6", SHOULDER_M6, arm.J_L1, "screw_m6_l20", "insert_m6",
              arm.link_inserts(spec, ("A",))[0]))
    rows = []
    for label, screw, l1, screw_name, insert_name, seated in mates:
        insert = built[insert_name]
        rows.append(at_most(f"{label}: screw at its stop in the insert, clash (4 slices)",
                            slice_clash(screw_in_insert(built[screw_name], screw, l1), insert,
                                        min(screw.thread_b, insert.bounding_box().size.Z)),
                            1e-4, "mm2"))
        overlap = screw.d / 2 - SCREW_CLEAR - thread_minor_r(screw.d, screw.pitch, -NUT_CLEAR)
        basic = screw.d / 2 - thread_minor_r(screw.d, screw.pitch, 0.0)
        rows.append(at_least(f"{label}: radial thread overlap, share of the basic depth",
                             overlap / basic, ENGAGE_MIN, ""))
        hole = seated.cutters()[0] + seated.cutters()[1]
        placed = plane_at(seated.top, seated.axis, any_perpendicular(seated.axis)).location
        ribs = RIBS * RIB_W * (RIB_PRESS + INSERT_BODY_CLEAR) * (insert.bounding_box().size.Z
                                                                 - RIB_ENTRY)
        rows.append(within(f"{label}: insert outside its hole (ribs only)",
                           outside_volume(placed * insert, hole), 0.1 * ribs, 1.5 * ribs, "mm3"))
    return rows


def slice_clash(left: Part, right: Part, length: float) -> float:
    """Largest shared area of two parts on four planes across z 0..length. A solid
    intersection of two twisted threads takes OCCT minutes; on a plane it takes a second,
    and a helical clash shows on every plane."""
    worst = 0.0
    for k in range(4):
        sheet = Location((0, 0, length * (k + 0.5) / 4)) * Face.make_rect(40, 40)
        hit = (left & sheet) & (right & sheet)
        worst = max(worst, sum(face.area for face in hit.faces()) if hit else 0.0)
    return worst


def screw_in_insert(part: Part, screw: ShoulderScrew, l1: float) -> Part:
    """The screw in the insert frame: shoulder end on the top face, thread in phase. The
    insert's tap starts 1 mm above its top face, so the screw turns 1 mm of lead."""
    return part.moved(Location((0, 0, -l1))).rotate(Axis.Z, 360 * (1 / screw.pitch % 1))


# --- Plates --------------------------------------------------------------------------------------


def pack(parts: list[tuple[str, Part]]) -> list[tuple[str, Part]]:
    """Shelf-pack (item name, print-pose part) onto the bed, tallest footprint first.
    Names may repeat: one per copy. Raises if the bed is full."""
    order = sorted(parts, key=lambda np: -np[1].bounding_box().size.Y)
    placed, x, y, shelf = [], BED_MARGIN, BED_MARGIN, 0.0
    for name, part in order:
        size = part.bounding_box().size
        if x + size.X > BED - BED_MARGIN:
            x, y, shelf = BED_MARGIN, y + shelf + PLATE_GAP, 0.0
        if y + size.Y > BED - BED_MARGIN or x + size.X > BED - BED_MARGIN:
            raise ValueError(f"plate full at {name}")
        low = part.bounding_box().min
        moved = part.moved(Location((x - low.X, y - low.Y, -low.Z)))
        moved.label = name
        placed.append((name, moved))
        x += size.X + PLATE_GAP
        shelf = max(shelf, size.Y)
    return placed


def plate_rows(name: str, placed: list[tuple[str, Part]]) -> list[Check]:
    boxes = [part.bounding_box() for _, part in placed]
    low = min(min(b.min.X, b.min.Y) for b in boxes)
    high = max(max(b.max.X, b.max.Y) for b in boxes)
    clash = sum(1 for i, a in enumerate(boxes) for b in boxes[i + 1:]
                if a.min.X < b.max.X and b.min.X < a.max.X and a.min.Y < b.max.Y
                and b.min.Y < a.max.Y)
    return [
        at_least(f"{name}: nearest part to the bed edge", min(low, BED - high), BED_MARGIN
                 - 0.01),
        Check(f"{name}: footprints that overlap", clash == 0, str(clash)),
        Check(f"{name}: every part on Z = 0", all(abs(b.min.Z) < 1e-6 for b in boxes),
              "yes" if all(abs(b.min.Z) < 1e-6 for b in boxes) else "no"),
    ]


def write_plate(placed: list[tuple[str, Part]], path: Path) -> None:
    """Each item meshed once; its other copies are build items that move it. Positions are
    bed coordinates, origin at a corner, as Bambu Studio reads them."""
    mesher = Mesher(unit=Unit.MM)
    first: dict[str, tuple[object, Vector]] = {}
    for name, part in placed:
        low = part.bounding_box().min
        if name not in first:
            mesher.add_shape(part, linear_deflection=MESH_LIN, angular_deflection=MESH_ANG,
                             part_number=name)
            mesher.meshes[-1].SetName(name)  # Mesher drops the label of a moved copy
            first[name] = (mesher.meshes[-1], low)
            continue
        mesh, origin = first[name]
        shift = low - origin
        mesher.model.AddBuildItem(mesh, mesher.wrapper.GetTranslationTransform(
            shift.X, shift.Y, shift.Z))
    mesher.write(path)


# --- Force estimate ------------------------------------------------------------------------------


def force_table() -> list[str]:
    """Estimated ring force per grade at TPU_E, against what the 1x load needs and the
    printed screw's core at the main build's peak limit."""
    from holder.assembly import hero, stop_needs

    spec = Params()
    needs = stop_needs(spec, hero(spec))
    rings = (("J1, J2", J_RING, max(needs["J1"][0], needs["J2"][0])),
             ("pan pivot", J_RING, needs["pivot"][0]), ("J3", J3_RING, needs["J3"][0]),
             ("seam", SEAM_RING, needs["seam"][0]))
    lines = ["| Stop | Ring OD x ID | soft | std | firm | 1x load needs | Screw core at 0.25 UTS |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for label, ring, need in rings:
        screw = ring.stop.screw
        core = pi * thread_minor_r(screw.d, screw.pitch, SCREW_CLEAR) ** 2
        forces = [f"{ring.force(g):.0f} N" for g in range(3)]
        lines.append(f"| {label} | {ring.outer:g} x {ring.inner:g} | {' | '.join(forces)} | "
                     f"{need * PRINTED_LOAD:.0f} N | {SCREW_PEAK * core:.0f} N |")
    return lines


# --- Build ---------------------------------------------------------------------------------------


def report(section: str, rows: list[Check], log: list[dict]) -> bool:
    for row in rows:
        print(f"{'PASS' if row.ok else 'FAIL'} [{section}] {row.name} - {row.measured}")
        log.append({"section": section, "name": row.name, "ok": row.ok,
                    "measured": row.measured})
    return all(row.ok for row in rows)


def plates(built: dict[str, Part], catalog: list[Item]) -> dict[str, list[tuple[str, Part]]]:
    by_material: dict[str, list[tuple[str, Part]]] = {}
    for item in catalog:
        printed = print_orientation(built[item.name], item.bed)
        by_material.setdefault(item.material, []).extend([(item.name, printed)] * item.plate)
    return {f"plate_a1mini_{material.lower()}": pack(parts)
            for material, parts in by_material.items()}


def main(argv: list[str]) -> None:
    from holder.__main__ import build_3mf_volume, round_trip_rows
    from holder.export import export_part

    catalog = items()
    built = {item.name: item.build() for item in catalog}
    log: list[dict] = []
    passed = all([report(item.name, item_rows(item, built[item.name]), log)
                  for item in catalog])
    passed = report("mates", mate_rows(built), log) and passed
    laid = plates(built, catalog)
    passed = all([report(name, plate_rows(name, placed), log)
                  for name, placed in laid.items()]) and passed
    if not passed:
        raise SystemExit("a check failed: nothing written")
    with tempfile.TemporaryDirectory() as scratch:
        staging = Path(scratch)
        for item in catalog:
            printed = print_orientation(built[item.name], item.bed)
            export_part(printed, staging / item.name, MESH_LIN, MESH_ANG)
            passed = report(f"export {item.name}", round_trip_rows(printed,
                            staging / item.name), log) and passed
        for name, placed in laid.items():
            path = staging / f"{name}.3mf"
            write_plate(placed, path)
            want = sum(part.volume for _, part in placed)
            drift = abs(build_3mf_volume(path) - want) / want
            passed = report(f"export {name}", [Check("3MF read back volume", drift <= 0.01,
                                                     f"{drift:.2e} (max 1e-2)")], log) and passed
        if not passed:
            raise SystemExit("an export failed: nothing written")
        OUT.mkdir(parents=True, exist_ok=True)
        keep = {item.name for item in catalog} | set(laid)
        for stale in OUT.iterdir():
            if stale.suffix in SUFFIXES and stale.stem not in keep:
                stale.unlink()
        for written in staging.iterdir():
            shutil.copy2(written, OUT / written.name)
    (OUT / "report.json").write_text(json.dumps(
        {"passed": True, "checks": len(log), "rows": log}, indent=1) + "\n")
    print("\n".join(force_table()))
    print(f"{len(log)} checks passed. Wrote {OUT}")


if __name__ == "__main__":
    main(sys.argv[1:])
