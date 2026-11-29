"""Print plates for a Bambu Lab A1 mini, made from the checked exports.

``uv run python -m holder`` checks every part and writes it in print pose to exports/.
``uv run python -m holder.plates`` reads those STEP files back, lays each part out as
many times as the holder takes it, one material per plate, and writes
exports/plates/plate_<material>_<n>.3mf. A part that does not fit the next plate starts
another. Coupons get their own plates, one material each. Nothing is re-checked here but
the layout.
"""

import sys

from build123d import Part, import_step

from holder.__main__ import EXPORTS, build_3mf_volume
from holder.common import Check
from holder.hardware import pack, plate_rows, report, write_plate
from holder.registry import MATERIAL

OUT = EXPORTS / "plates"
COPIES = {"knob": 3, "joint_ring": 4, "seam_ring": 4}  # every other part: one


def loaded() -> dict[str, Part]:
    """Every exported part, in print pose, by name. Fails if a part was never exported."""
    parts = {}
    for name in MATERIAL:
        path = EXPORTS / f"{name}.step"
        if not path.exists():
            raise SystemExit(f"{path} is missing: run `uv run python -m holder` first")
        parts[name] = import_step(path)
    return parts


def fill(parts: list[tuple[str, Part]]) -> list[list[tuple[str, Part]]]:
    """Plates in order, each as full as the shelf packer takes, largest parts first."""
    order = sorted(parts, key=lambda np: -np[1].bounding_box().size.Y)
    plates: list[list[tuple[str, Part]]] = [[]]
    for item in order:
        try:
            pack(plates[-1] + [item])
            plates[-1].append(item)
        except ValueError:
            pack([item])  # raises if the part is larger than the bed
            plates.append([item])
    return [pack(plate) for plate in plates]


def layouts(parts: dict[str, Part]) -> dict[str, list[tuple[str, Part]]]:
    groups: dict[str, list[tuple[str, Part]]] = {}
    for name, part in parts.items():
        material = MATERIAL[name].lower()
        key = f"coupons_{material}" if name.startswith("coupon_") else material
        groups.setdefault(key, []).extend([(name, part)] * COPIES.get(name, 1))
    found = {}
    for key, items in groups.items():
        for k, plate in enumerate(fill(items), start=1):
            found[f"plate_{key}_{k}"] = plate
    return found


def main(argv: list[str]) -> None:
    laid = layouts(loaded())
    log: list[dict] = []
    passed = all([report(name, plate_rows(name, placed), log) for name, placed in laid.items()])
    if not passed:
        raise SystemExit("a plate check failed: nothing written")
    OUT.mkdir(parents=True, exist_ok=True)
    for stale in OUT.glob("plate_*.3mf"):
        stale.unlink()
    for name, placed in laid.items():
        path = OUT / f"{name}.3mf"
        write_plate(placed, path)
        want = sum(part.volume for _, part in placed)
        drift = abs(build_3mf_volume(path) - want) / want
        passed = report(f"export {name}", [Check("3MF read back volume", drift <= 0.01,
                                                 f"{drift:.2e} (max 1e-2)")], log) and passed
        names = sorted({part_name for part_name, _ in placed})
        print(f"{name}: {len(placed)} parts: {', '.join(names)}")
    if not passed:
        raise SystemExit("a plate failed its read-back")
    print(f"Wrote {OUT}")


if __name__ == "__main__":
    main(sys.argv[1:])
