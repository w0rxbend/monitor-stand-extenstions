"""Printed camera hardware: every item passes its checks, and the plate packs."""

import pytest
from build123d import Vector

from holder import hardware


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


def test_plates_fit_the_a1_mini(catalog: dict, built: dict) -> None:
    for name, placed in hardware.plates(built, list(catalog.values())).items():
        assert not _failed(hardware.plate_rows(name, placed))
        want = sum(item.plate for item in catalog.values()
                   if f"plate_a1mini_{item.material.lower()}" == name)
        assert len(placed) == want


def test_full_plate_raises(built: dict) -> None:
    washers = [(f"w{k}", built["washer_m6_large"]) for k in range(200)]
    with pytest.raises(ValueError, match="plate full"):
        hardware.pack(washers)
