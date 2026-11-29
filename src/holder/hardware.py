"""Printed stand-ins for the camera's bought hardware.

Every stop runs on the M3 screws, washers and inserts in stock, and its spring is a
printed TPU ring in the main build. Only the camera needs parts that are not M3: its
tripod socket is 1/4"-20. This prints that screw and its washer, ISO size, so a bought
pair drops in later. The screw prints standing, head down: the thread is round on every
side, and it holds on PETG's across-layer strength (19 MPa, not 38.5).

``uv run python -m holder.hardware`` builds and checks both, then writes
exports/additional-items/: STEP, STL and 3MF per item in print pose, and a Bambu Lab A1
mini plate with spares.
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

from holder.common import (
    Check,
    at_least,
    hex_prism,
    one_solid,
    overhang_rows,
    print_orientation,
    rod,
)
from holder.params import (
    INCH,
    LEAD_IN,
    QUARTER_SHCS,
    WASHER_M6_LARGE,
    Washer,
)

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "exports" / "additional-items"
SUFFIXES = (".step", ".stl", ".3mf")

# Threads. The clearance is radial and estimated: confirm on the first print.
SCREW_CLEAR = 0.08  # printed external thread under the ISO basic profile
MESH_LIN = 0.03  # mm. The main build's 0.02 / 0.1 meshes a thread to 100k triangles and
MESH_ANG = 0.2  # rad: 5 MB of STL per screw. This keeps 3MF volume within 0.7 %

# Bambu Lab A1 mini: 180 x 180 mm bed.
BED = 180.0
BED_MARGIN = 6.0
PLATE_GAP = 4.0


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


def washer(spec: Washer) -> Part:
    return rod(spec.outer, spec.t, (0, 0, 0), (0, 0, 1)) - rod(
        spec.inner, spec.t + 2, (0, 0, -1), (0, 0, 1))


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
    return [
        Item("screw_camera", "PETG", camera_screw, (0, 0, -1), 1, 3, lambda part: []),
        Item("washer_m6_large", "PETG", lambda threads=True: washer(WASHER_M6_LARGE),
             (0, 0, -1), 1, 2, lambda part: []),
    ]


def item_rows(item: Item, part: Part) -> list[Check]:
    """Threads are left out of the overhang check: a 60 degree thread flank prints at this
    size. The plain body (threads at their major diameter) carries the check."""
    plain = print_orientation(item.build(threads=False), item.bed)
    return [one_solid(part), *overhang_rows(plain, item.name), *item.rows(part)]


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
    print(f"{len(log)} checks passed. Wrote {OUT}")


if __name__ == "__main__":
    main(sys.argv[1:])
