"""Plate filling: a full plate starts another, and a part larger than the bed is refused."""

import pytest

from holder.common import box_from
from holder.hardware import BED, plate_rows
from holder.plates import fill


def test_parts_that_overflow_a_plate_start_another() -> None:
    block = box_from(0, 0, 0, 70, 70, 10)
    plates = fill([(f"b{k}", block) for k in range(6)])  # four fit a 180 bed
    assert [len(plate) for plate in plates] == [4, 2]
    assert all(all(row.ok for row in plate_rows("t", plate)) for plate in plates)


def test_part_larger_than_the_bed_is_refused() -> None:
    with pytest.raises(ValueError, match="plate full"):
        fill([("big", box_from(0, 0, 0, BED, 20, 5))])
