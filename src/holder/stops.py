"""Spring-stop joints: one fastener rule for every joint of the device, all of it M3.

An M3 countersunk screw sits on an 8 mm washer. Under the washer, loose heat-set inserts
threaded onto the screw make a brass column: the shoulder. A printed TPU 95A ring round
the column is the spring. The screw threads into heat-set inserts pressed into the far
part, two behind one another where the load needs it. Tightened, the column's end lands
on the top insert's brass face: a positive stop. Past that point any extra torque closes
a steel-and-brass loop, so the PETG and the inserts only ever see the ring's force.

The ring force is set by geometry: the column length minus the washer and the clamped
PETG gives the ring's height at the stop, and TPU_E gives the force. "Turn until it
stops" is the whole torque spec. The ring also follows PETG creep, but TPU takes a set
of its own, so the force falls over time: the rows check the day-one band.
"""

from dataclasses import dataclass

from build123d import Align, Cone, Part, Plane, Pos, Vector

from holder.common import (
    MODEL_GAP,
    Check,
    SeatedInsert,
    annulus_footprint,
    any_perpendicular,
    at_least,
    bearing_row,
    contact_area,
    first_hit,
    hex_prism,
    insert_shear_row,
    insert_solid,
    plane_at,
    rod,
    void_open,
    washer_solid,
    within,
)
from holder.params import (
    INSERT_LENGTH_TOL,
    INSERT_SINK,
    PRINT_TOL,
    TPU_E,
    Insert,
    Screw,
    TpuRing,
    Washer,
)

FLAT_MARGIN = 0.95  # past 0.95 h0 the ring presses the PETG past its bearing limit
SOFT_MARGIN = 0.15  # under 0.15 h0 the ring barely pushes


@dataclass(frozen=True)
class StopSpec:
    """The parts of one stop and the ring deflection it is designed to sit at."""

    label: str
    screw: Screw
    length: float  # screw stock length, head top to tip
    column: int  # loose inserts under the head washer: the shoulder
    ring: TpuRing
    washer: Washer  # under the head; carries the column and the ring
    insert: Insert
    seated: int  # inserts in the far part, one behind the other
    target: float  # design deflection, share of the ring's h0

    @property
    def head_k(self) -> float:
        """Head top to the washer face: a 90 degree countersink sits on the washer's bore."""
        return (self.screw.head_d - self.washer.inner) / 2

    @property
    def shoulder_d(self) -> float:
        return self.insert.outer_d

    @property
    def l1(self) -> float:
        """Head underside to the column's end: the washer and the loose inserts."""
        return self.washer.t + self.column * self.insert.length

    @property
    def l1_tol(self) -> float:
        return self.column * INSERT_LENGTH_TOL

    @property
    def thread_b(self) -> float:
        """Thread past the column's end."""
        return self.length - self.head_k - self.l1

    @property
    def ring_height(self) -> float:
        """Design height of the ring at the stop."""
        return self.ring.free_height - self.target * self.ring.h0

    @property
    def above_seat(self) -> float:
        """Ring and head washer: the stack between the PETG seat and the head."""
        return self.ring_height + self.washer.t

    @property
    def clamped(self) -> float:
        """Design distance from the seat (PETG under the ring) to the insert top."""
        return self.l1 - self.above_seat

    def deflection(self, clamped: float, l1: float) -> float:
        """Ring deflection when the column has stopped."""
        return self.ring.free_height - (l1 - clamped - self.washer.t)

    def force(self, clamped: float, l1: float) -> float:
        return self.ring.force(self.deflection(clamped, l1))

    def band(self, clamped: float, spread: float) -> tuple[float, float, float]:
        """(min, nominal, max) force. Min: longest column, thinnest stack. Max: shortest
        column, thickest stack. `spread` is the clamped-length tolerance, +-."""
        low = self.deflection(clamped - spread, self.l1 + self.l1_tol)
        high = self.deflection(clamped + spread, self.l1 - self.l1_tol)
        return (self.ring.force(max(low, 0.0)), self.force(clamped, self.l1),
                self.ring.force(min(high, self.ring.h0)))

    def backout(self, lift: float) -> float:
        """Turns of thread, in mm, to free the ring and then open the joint by `lift`."""
        return self.target * self.ring.h0 + lift + 0.5

    def seated_insert(self, label: str, face: Vector, axis: Vector, tip_room: float = 0.5,
                      tip: Vector | None = None) -> SeatedInsert:
        return SeatedInsert(label, self.insert, face, axis, tip_room, tip, self.seated)


@dataclass(frozen=True)
class Placed:
    """A stop placed on its parts. `seat` is the point on the near part's face that the
    ring sits on; `axis` points from the head toward the insert."""

    spec: StopSpec
    seat: Vector
    axis: Vector

    @property
    def insert_top(self) -> Vector:
        return self.seat + self.axis * self.spec.clamped

    @property
    def head_under(self) -> Vector:
        return self.insert_top - self.axis * (self.spec.l1 + MODEL_GAP)

    def seated_insert(self, tip_room: float = 0.5, tip: Vector | None = None) -> SeatedInsert:
        face = self.insert_top - self.axis * INSERT_SINK
        return self.spec.seated_insert(self.spec.label, face, self.axis, tip_room, tip)

    # --- Bought solids ---------------------------------------------------------------------

    def screw_solid(self) -> Part:
        """Countersunk head down to the washer face, hex socket, thread to the tip."""
        spec, axis = self.spec, self.axis
        screw = spec.screw
        plane = plane_at(self.head_under, axis, any_perpendicular(axis))
        head = Pos(0, 0, -spec.head_k) * Cone(screw.head_d / 2, spec.washer.inner / 2,
                                              spec.head_k, align=(Align.CENTER, Align.CENTER,
                                                                  Align.MIN))
        head -= hex_prism(screw.key, spec.head_k * 0.8,
                          Plane(origin=(0, 0, -spec.head_k - 0.01)))
        thread = rod(screw.d, spec.l1 + spec.thread_b, (0, 0, -0.01), (0, 0, 1))
        return plane.location * (head + thread)

    def washer_solid(self) -> Part:
        return washer_solid(self.spec.washer, self.head_under + self.axis * MODEL_GAP,
                            self.axis)

    def column_solids(self) -> list[Part]:
        """The loose inserts, end to end from the washer to the seated insert's top."""
        spec = self.spec
        start = self.head_under + self.axis * (spec.washer.t + 2 * MODEL_GAP)
        length = spec.insert.length - MODEL_GAP
        return [insert_solid(spec.insert, start + self.axis * (k * spec.insert.length),
                             self.axis, length) for k in range(spec.column)]

    def ring_solid(self) -> Part:
        """The TPU ring at its stopped height."""
        spec = self.spec
        base = self.seat - self.axis * MODEL_GAP
        height = spec.l1 - spec.clamped - spec.washer.t - 3 * MODEL_GAP
        ring = rod(spec.ring.outer, height, base, -self.axis)
        return ring - rod(spec.ring.inner, height + 2, base + self.axis, -self.axis)

    # --- Rows ------------------------------------------------------------------------------

    def measured_clamped(self, near: Part, insert: Part) -> float:
        """Seat face to insert top along the axis, read by rays on the placed solids."""
        spec = self.spec
        side = any_perpendicular(self.axis)
        reach = (spec.ring.inner + spec.ring.outer) / 4
        start = self.seat - self.axis * 30 + side * reach
        seat = start + self.axis * first_hit(near, start, self.axis)
        ring = (spec.shoulder_d / 2 + spec.insert.minor_d / 2) / 2
        probe = self.seat - self.axis * 1.0 + side * ring
        top = probe + self.axis * first_hit(insert, probe, self.axis)
        return (top - seat).dot(self.axis)

    def rows(self, near: Part, far: Part, insert: Part, spread: float = PRINT_TOL,
             need: float = 0.0, need_name: str = "") -> list[Check]:
        spec, label = self.spec, self.spec.label
        clamped = self.measured_clamped(near, insert)
        rows = [within(f"{label}: seat to insert top is the design length", clamped,
                       spec.clamped - 0.05, spec.clamped + 0.05)]
        rows += self.force_rows(near, clamped - spread, clamped + spread, need, need_name)
        rows += self.thread_rows(far)
        rows.append(self.shoulder_on_brass(far))
        return rows

    def force_rows(self, near: Part, low: float, high: float, need: float,
                   need_name: str) -> list[Check]:
        """Ring deflection and force over the band of clamped lengths [low, high]: the
        least force at the longest column and `low`, the most at the shortest and `high`."""
        spec, label = self.spec, self.spec.label
        low_s = spec.deflection(low, spec.l1 + spec.l1_tol)
        high_s = spec.deflection(high, spec.l1 - spec.l1_tol)
        h0 = spec.ring.h0
        rows = [
            within(f"{label}: ring deflection over the tolerance band, share of h0",
                   min(low_s, high_s) / h0, SOFT_MARGIN, FLAT_MARGIN, ""),
            within(f"{label}: ring deflection, other end of the band", max(low_s, high_s)
                   / h0, SOFT_MARGIN, FLAT_MARGIN, ""),
        ]
        if not all(row.ok for row in rows):
            return rows
        least, most = spec.ring.force(low_s), spec.ring.force(high_s)
        rows.append(Check(f"{label}: stop force over the band (TPU E {TPU_E:g} MPa)", True,
                          f"{least:.0f} .. {most:.0f} N"))
        if need:
            rows.append(at_least(f"{label}: least stop force covers {need_name}", least, need,
                                 "N"))
        rows.append(insert_shear_row(f"{label} at the most stop force", spec.insert, most,
                                     spec.seated))
        seat = annulus_footprint(self.seat, self.axis, spec.ring.outer, spec.ring.inner)
        rows.append(bearing_row(f"{label} ring on its seat at the most stop force", most,
                                contact_area(near, seat)))
        return rows

    def engaged(self) -> float:
        spec = self.spec
        return min(spec.thread_b, spec.seated * spec.insert.length)

    def thread_rows(self, far: Part) -> list[Check]:
        """Thread through every seated insert at the stop (the last one at least 1.5 d);
        room for the tip past it."""
        spec, label = self.spec, self.spec.label
        last = self.engaged() - (spec.seated - 1) * spec.insert.length
        floor = first_hit(far, self.insert_top + self.axis * 0.3, self.axis) + 0.3
        return [at_least(f"{label}: thread in the last seated insert at the stop", last,
                         1.5 * spec.screw.d),
                at_least(f"{label}: hole past the thread tip (measured)",
                         floor - spec.thread_b, 0.3)]

    def open_row(self, lift: float) -> Check:
        left = self.engaged() - self.spec.backout(lift)
        return at_least(f"{self.spec.label}: thread left in the inserts, backed out {lift:g} "
                        "mm past the ring", left, 0.8 * self.spec.screw.d)

    def shoulder_on_brass(self, far: Part) -> Check:
        """The column end, at the stop, meets brass only: no PETG under it."""
        spec = self.spec
        foot = annulus_footprint(self.insert_top - self.axis * 0.05, self.axis,
                                 spec.shoulder_d, spec.screw.d)
        return void_open(far, foot, f"{spec.label}: column stops on the insert, not PETG")
