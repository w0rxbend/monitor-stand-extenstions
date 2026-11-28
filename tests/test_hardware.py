"""Printed hardware: every item passes its checks, and the checks catch a broken item."""

import re
from pathlib import Path

import pytest
from build123d import Vector

from holder import arm, hardware
from holder.common import box_from
from holder.params import SHOULDER_M6

README = Path(__file__).resolve().parents[1] / "README.md"


@pytest.fixture(scope="session")
def catalog() -> dict[str, hardware.Item]:
    return {item.name: item for item in hardware.items()}


@pytest.fixture(scope="session")
def built(catalog: dict) -> dict:
    return {name: item.build() for name, item in catalog.items()}


def _failed(rows) -> list[tuple[str, str]]:
    return [(row.name, row.measured) for row in rows if not row.ok]


@pytest.mark.parametrize("name", [item.name for item in hardware.items()])
def test_item_passes_its_checks(name: str, catalog: dict, built: dict) -> None:
    assert not _failed(hardware.item_rows(catalog[name], built[name]))


def test_thread_is_right_hand() -> None:
    rod = hardware.threaded_rod(6.0, 1.0, 10.0, 0.1)
    crest = 2.9 - 0.03
    assert rod.is_inside(Vector(0, -crest, 0.25))  # a quarter pitch up, a quarter turn on
    assert not rod.is_inside(Vector(0, crest, 0.25))


def test_short_shoulder_fails(catalog: dict) -> None:
    head = SHOULDER_M6.head_d - arm.HEAD_PRESS
    short = hardware.shoulder_screw(SHOULDER_M6, arm.J_L1 - 0.5, head, False)
    rows = hardware.screw_rows("short", SHOULDER_M6, arm.J_L1, head)(short)
    assert any("shoulder length" in name for name, _ in _failed(rows))


def test_ring_that_misses_its_stack_fails(built: dict) -> None:
    tall = built["ring_j_std"] + box_from(-1, -7, 0, 1, -4.6, 9)
    rows = hardware.ring_rows("tall", hardware.J_RING, 1, arm.SPOT_D)(tall)
    assert any("free height" in name for name, _ in _failed(rows))


def test_plates_fit_the_a1_mini(catalog: dict, built: dict) -> None:
    for name, placed in hardware.plates(built, list(catalog.values())).items():
        assert not _failed(hardware.plate_rows(name, placed))
        want = sum(item.plate for item in catalog.values()
                   if f"plate_a1mini_{item.material.lower()}" == name)
        assert len(placed) == want


def test_full_plate_raises(built: dict) -> None:
    washers = [(f"w{k}", built["washer_m8"]) for k in range(200)]
    with pytest.raises(ValueError, match="plate full"):
        hardware.pack(washers)


def test_screw_runs_in_its_insert(built: dict) -> None:
    assert not _failed(hardware.mate_rows(built))


def test_screw_out_of_phase_clashes(built: dict) -> None:
    screw = hardware.screw_in_insert(built["screw_m6_l20"], SHOULDER_M6, arm.J_L1)
    turned = screw.rotate(hardware.Axis.Z, 180)
    assert hardware.slice_clash(turned, built["insert_m6"], 11.0) > 0.1


def test_readme_force_table_matches_the_code() -> None:
    block = re.search(r"<!-- hwforce:start -->\n(.*?)\n<!-- hwforce:end -->",
                      README.read_text(), re.S)
    assert block and block.group(1) == "\n".join(hardware.force_table())
