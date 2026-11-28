"""TPU desk pads: they go between the desk clamp and the desk top, so the clamp does not mark it.

Three pads: a 75 x 45 mm rectangle, and rounds of 50 mm and 70 mm. Each is one 4 mm TPU
slab split in two parts:

- ``soft``, 2.4 mm, on the desk side. Sparse infill, so it gives and grips.
- ``hard``, 1.6 mm, on the clamp side. Solid infill, so it spreads the clamp load.

The 3MF holds one object with those two parts, so a slicer sets infill per part. The STL is
one solid with no split. The desk face prints on the bed, so the pose is the use pose.

``uv run python -m holder.pads`` checks each pad, then writes exports/desk-pads/.
"""

import shutil
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

from build123d import (
    Axis,
    Box,
    Circle,
    Mesher,
    Part,
    RectangleRounded,
    Sketch,
    Unit,
    export_step,
    export_stl,
    extrude,
    fillet,
)

from holder.common import Check

OUT = Path(__file__).resolve().parents[2] / "exports" / "desk-pads"
SOFT_T = 2.4  # desk side, mm
HARD_T = 1.6  # clamp side, mm
EDGE_R = 1.0  # round on the top and bottom edges, mm
CORNER_R = 6.0  # rectangle corner, mm
MESH_LIN = 0.02  # mm
MESH_ANG = 0.1  # rad
TOL = 1e-3  # mm


@dataclass(frozen=True)
class Pad:
    name: str
    outline: Sketch
    size: tuple[float, float]  # footprint X, Y, mm


PADS = (
    Pad("pad_rect_75x45", RectangleRounded(75, 45, CORNER_R), (75, 45)),
    Pad("pad_round_d50", Circle(25), (50, 50)),
    Pad("pad_round_d70", Circle(35), (70, 70)),
)


def slab(pad: Pad) -> Part:
    body = extrude(pad.outline, SOFT_T + HARD_T)
    return fillet(body.edges().filter_by(Axis.Z, reverse=True), EDGE_R)


def split(body: Part) -> tuple[Part, Part]:
    """Soft (z below SOFT_T) and hard (z above) parts of one slab."""
    size = body.bounding_box().size
    cutter = Box(2 * size.X, 2 * size.Y, SOFT_T).translate((0, 0, SOFT_T / 2))
    return body & cutter, body - cutter


def checks(pad: Pad, body: Part, soft: Part, hard: Part) -> list[Check]:
    size = body.bounding_box().size
    parts_volume = soft.volume + hard.volume
    return [
        Check("footprint", abs(size.X - pad.size[0]) < TOL and abs(size.Y - pad.size[1]) < TOL,
              f"{size.X:.2f} x {size.Y:.2f} mm (want {pad.size[0]:g} x {pad.size[1]:g})"),
        Check("thickness", abs(size.Z - SOFT_T - HARD_T) < TOL, f"{size.Z:.2f} mm (want 4.0)"),
        Check("one valid solid each", all(len(p.solids()) == 1 and p.is_valid
                                          for p in (body, soft, hard)), "body, soft, hard"),
        Check("parts sum to slab", abs(parts_volume - body.volume) / body.volume < 1e-6,
              f"{parts_volume:.1f} vs {body.volume:.1f} mm3"),
        Check("soft layer height", abs(soft.bounding_box().size.Z - SOFT_T) < TOL,
              f"{soft.bounding_box().size.Z:.2f} mm (want {SOFT_T})"),
    ]


def write_3mf(soft: Part, hard: Part, path: Path) -> None:
    """One object with a soft and a hard part, as Bambu, Orca and Prusa read components."""
    mesher = Mesher(unit=Unit.MM)
    for name, part in (("soft_desk_side", soft), ("hard_clamp_side", hard)):
        mesher.add_shape(part, linear_deflection=MESH_LIN, angular_deflection=MESH_ANG,
                         part_number=name)
        mesher.meshes[-1].SetName(name)
    items = mesher.model.GetBuildItems()
    while items.MoveNext():
        mesher.model.RemoveBuildItem(items.GetCurrent())
    identity = mesher.wrapper.GetIdentityTransform()
    pad = mesher.model.AddComponentsObject()
    pad.SetName(path.stem)
    for mesh in mesher.meshes:
        pad.AddComponent(mesh, identity)
    mesher.model.AddBuildItem(pad, identity)
    mesher.write(path)


def export(pad: Pad, body: Part, soft: Part, hard: Part, folder: Path) -> list[Check]:
    from holder.__main__ import mesh_3mf_volume

    stem = folder / pad.name
    if not export_step(body, stem.with_suffix(".step"), unit=Unit.MM):
        raise RuntimeError(f"export failed: {stem}.step")
    if not export_stl(body, stem.with_suffix(".stl"), tolerance=MESH_LIN,
                      angular_tolerance=MESH_ANG):
        raise RuntimeError(f"export failed: {stem}.stl")
    write_3mf(soft, hard, stem.with_suffix(".3mf"))
    drift = abs(mesh_3mf_volume(stem.with_suffix(".3mf")) - body.volume) / body.volume
    return [Check("3MF read back volume", drift <= 0.01, f"{drift:.2e} (max 1e-2)")]


def report(section: str, rows: list[Check]) -> bool:
    for row in rows:
        print(f"{'PASS' if row.ok else 'FAIL'} [{section}] {row.name} - {row.measured}")
    return all(row.ok for row in rows)


def main(argv: list[str]) -> None:
    built = {}
    for pad in PADS:
        body = slab(pad)
        soft, hard = split(body)
        built[pad.name] = (pad, body, soft, hard)
    if not all([report(name, checks(*parts)) for name, parts in built.items()]):
        raise SystemExit("a check failed: nothing written")
    with tempfile.TemporaryDirectory() as scratch:
        staging = Path(scratch)
        if not all([report(f"export {name}", export(*parts, staging))
                    for name, parts in built.items()]):
            raise SystemExit("an export failed: nothing written")
        OUT.mkdir(parents=True, exist_ok=True)
        for written in staging.iterdir():
            shutil.copy2(written, OUT / written.name)
    print(f"Wrote {OUT}")


if __name__ == "__main__":
    main(sys.argv[1:])
