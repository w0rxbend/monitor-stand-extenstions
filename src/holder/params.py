"""Every dimension the parts are built from. Bought parts carry their published source.

A value with no published source is marked `estimated:` and stays an estimate until
it is measured on a printed coupon, with calipers, or on a supplier sheet.
"""

import math
from dataclasses import dataclass, fields

MATERIALS = {
    "TPU95A": {"wall_min": 1.2, "fit": 0.25},
    "PETG": {"wall_min": 1.5, "fit": 0.30},
}
PETG_WALL = MATERIALS["PETG"]["wall_min"]
INCH = 25.4


@dataclass(frozen=True, slots=True)
class TpuRing:
    """Printed TPU 95A ring: a stop's spring. Linear at TPU_E, used up to h0.

    h0 is the deflection at RING_STRAIN_MAX, so the ring's own stress on the PETG under
    it stays near the bearing limit.
    """

    name: str
    outer: float
    inner: float
    free_height: float  # as printed

    @property
    def area(self) -> float:
        return math.pi / 4 * (self.outer**2 - self.inner**2)

    @property
    def h0(self) -> float:
        return RING_STRAIN_MAX * self.free_height

    def force(self, deflection: float) -> float:
        """Force at `deflection` (mm): E times the area times the strain."""
        if deflection < 0 or deflection > self.h0 + 1e-9:
            raise ValueError(f"{self.name}: deflection {deflection:.3f} outside 0..h0")
        return TPU_E * self.area * deflection / self.free_height


@dataclass(frozen=True, slots=True)
class Screw:
    """Socket screw: the camera's ASME B18.3 cap screw, and the M3 countersunk stop screw."""

    name: str
    standard: str
    d: float
    pitch: float
    head_d: float
    bearing_d: float
    head_k: float
    key: float
    stock: tuple[float, ...]
    length_tol: float  # estimated: ISO 4759-1 js15 band, not checked per length
    source: str

    def stock_at_least(self, length: float) -> float:
        for size in self.stock:
            if size >= length - 1e-9:
                return size
        raise ValueError(f"no stock {self.name} covers {length:.2f} mm")


@dataclass(frozen=True, slots=True)
class Washer:
    name: str
    standard: str
    inner: float
    outer: float
    t: float
    source: str


@dataclass(frozen=True, slots=True)
class Insert:
    """Heat-set brass insert: knurl diameter, the hole it is pressed into, its length."""

    name: str
    standard: str
    outer_d: float
    hole_d: float
    length: float
    wall_min: float  # maker's minimum PETG round the knurl
    minor_d: float  # internal thread minor diameter (ISO 965-1 D1); the screw overlaps it
    source: str


QUARTER_SHCS = Screw(
    "1/4\"-20 socket head cap screw", "ASME B18.3", 0.25 * INCH, INCH / 20, 0.375 * INCH,
    0.36 * INCH, 0.25 * INCH, 0.1875 * INCH,
    tuple(round(n / 16 * INCH, 3) for n in (4, 5, 6, 8, 10, 12, 16)), 0.25,
    "Westfield ASME B18.3 table",
)

# fasten.it DIN EN ISO 7093-1 table: M6 6.4 / 18 / 1.6 (Keller & Kalmbach sheet agrees).
WASHER_M6_LARGE = Washer("M6 large washer", "ISO 7093-1", 6.4, 18.0, 1.6,
                         "fasten.it ISO 7093-1 table; Keller & Kalmbach")

# The stops use only the M3 parts in stock: countersunk screws to 30 mm, 8 mm washers and
# heat-set inserts. Loose inserts threaded on under the head washer are the shoulder.
# ISO 10642 M3: k max 1.86, key 2. Head 6 mm and washer OD 8 measured with calipers; the
# screws are threaded to the head (a plain shank would stop the loose inserts).
CSK_M3 = Screw("M3 countersunk socket screw", "ISO 10642", 3.0, 0.5, 6.0, 6.0, 1.86, 2.0,
               (8, 10, 12, 16, 20, 25, 30), 0.42,
               "ISO 10642; stock to 30 mm, head 6 mm measured")
# estimated: hole 3.2 and thickness 0.5 (ISO 7089 M3); confirm with calipers.
WASHER_M3 = Washer("M3 washer, 8 mm", "stock", 3.2, 8.0, 0.5,
                   "OD 8 measured; ID and thickness ISO 7089 M3")
# 3djake ruthex table: M3 D1 4.6, D3 4.0, L 5.7, W min 1.6. D1 is read as the knurl and D3
# as the hole, as for M5 and M6. Minor diameter: ISO 965-1 D1. estimated for the inserts in
# stock (double knurl, about as long as wide): measure one and change this line.
INSERT_M3 = Insert("M3 heat-set insert", "ruthex RX-M3x5.7", 4.6, 4.0, 5.7, 1.6, 2.459,
                   "3djake ruthex RX-M3x5.7 table")
INSERT_LENGTH_TOL = 0.05  # estimated: +- per insert, so a column of k varies k times this

# TPU 95A spring rings. Makers publish E from 10 to 30 MPa. estimated: 20, confirm on the
# rosette coupon. At 0.2 strain a ring presses 4 MPa on the PETG under it.
TPU_E = 20.0
RING_STRAIN_MAX = 0.2
BULGE_ROOM = 0.4  # radial room round a ring for its bulge at the stop

SHOULDER_CLEAR = 0.4  # bore over the loose-insert column
COLUMN_BORE = INSERT_M3.outer_d + SHOULDER_CLEAR
# The head washer carries each ring, so a ring is no wider than it. The bore clears the
# column. The seam ring is taller: it follows rib crush and the column's size band.
JOINT_RING = TpuRing("joint spring ring", WASHER_M3.outer, COLUMN_BORE + 0.2, 10.5)
SEAM_RING = TpuRing("seam spring ring", WASHER_M3.outer, COLUMN_BORE + 0.2, 12.0)
QUARTER_CLEAR = 6.6
LEAD_IN = 0.4
INSERT_SINK = 0.2  # insert top below its face: the shoulder lands on brass, not on PETG
INSERT_TIP_ROOM = 0.8  # hole past the insert, for a thread longer than the insert
QUARTER_WASHER_SEAT = 18.4  # ISO 7093 washer + 0.4
PLATE_UNDER_HEAD = 6.0  # PETG under the camera washer: puts 1/2" inside the socket
PRINT_TOL = 0.15  # estimated: printed thickness of a clamped stack, +-
RING_T = 1.0  # J3 TPU friction ring
RING_TOL = 0.1  # estimated: printed TPU ring thickness, +-

PETG_UTS = {"along": 38.5, "across": 19.0}  # Ultimaker PETG TDS, XY and Z
# Sustained limits, 0.1 x UTS (DESIGN 5). Bearing is compression and closes the layers,
# so it uses the along-layer value. Insert pull-out shears the layer planes: across, /sqrt 3.
BEARING_LIMIT = 0.1 * PETG_UTS["along"]
INSERT_SHEAR_LIMIT = 0.1 * PETG_UTS["across"] / math.sqrt(3)
MU_PETG = 0.2  # estimated: PETG on PETG (rosette flanks, the pivot face)
MU_TPU = 0.5  # estimated: TPU 95A on PETG (the J3 ring). Confirm on the coupon.
NUT_FACTOR = 0.2  # estimated: K for dry zinc-plated steel
CAMERA_HAND_NM = 1.0  # estimated: a firm hand on a 3/16" key, short leg

# Sony ZV-E10 help guide: 115.2 x 64.2 x 44.8 mm (W x H x D). Tripod screw under 5.5 mm.
ZVE10_BODY = (115.2, 64.2, 44.8)
ZVE10_THREAD_MAX = 5.5
ZVE10_THREAD_MIN = 4.0  # estimated: about three 1/4"-20 threads
ZVE10_MASS = 0.343  # Sony spec sheet, with battery and card
# estimated: the tripod socket sits under the lens axis, 13 mm from the body centre toward
# the lens side, 2 mm behind mid depth. Not on Sony's pages: confirm with calipers.
ZVE10_SOCKET = (13.0, 2.0)
# estimated: battery and card door on the grip end of the bottom, 36 x 24 mm, 4 mm in from
# the end. Sony's help guide shows it there but gives no size. Confirm with calipers.
ZVE10_DOOR = (36.0, 24.0, 4.0)
ZVE10_DOOR_SWING = 30.0  # the door and a dummy-battery plug need this much room below


def preload_n(torque: float, d: float) -> float:
    return torque * 1000 / (NUT_FACTOR * d)


def ceil_to(value: float, step: float) -> float:
    return math.ceil(value / step - 1e-9) * step


@dataclass(frozen=True, slots=True)
class Params:
    # Column, measured (PLAN.md table).
    column_w: float = 40.2
    column_d: float = 55.5
    column_r: float = 12.0  # estimated: tracing corners read 9-13 mm, sides slightly bowed

    # Grip liner, TPU 95A.
    tpu_fit: float = 0.25
    rib_h: float = 0.8
    rib_pitch: float = 5.0
    liner_t: float = 2.0

    # Collar, PETG: one turned-looking body split at the seam.
    collar_h: float = 40.0
    lip_h: float = 1.2
    lip_reach: float = 1.7  # how far the lip covers the liner, radially
    seam_z: tuple[float, float] = (10.0, 28.0)  # two 16.4 counterbores, 1.6 of PETG between
    outer_half_d: float = 36.0  # front face
    front_setback: float = 16.0
    shoulder_setback: float = 12.0
    collar_bulge: float = 2.0  # the barrel: an exact parabola, visible in every view
    pivot_y: float = 52.0  # pan pivot on the collar's back: the pedestal foot clears the bore
    pivot_r: float = 22.0  # the back reaches this far behind the pivot
    seam_crush: float = 0.6  # rib crush the seam springs must follow (0.3 a side: 37 % of a rib)
    column_tol: float = 0.3  # estimated: column depth band the seam springs must cover

    # Arm.
    knuckle_r: float = 15.5
    link_t: float = 14.0  # unused: arm.link_t() derives the knuckle from the stop
    teeth: int = 24
    rosette_r_in: float = 7.7  # over the insert knurl 2.3 + maker wall 1.6, then the teeth
    rosette_r_out: float = 13.0
    tooth_trunc: float = 0.15
    flank_fit: float = 0.10
    index_lift: float = 2.2
    link_pitch: float = 70.0
    link_waist: float = 20.0
    ball_r: float = 16.6  # turned ball knuckle on arm_base
    ball_flat_x: float = 6.0  # the milled J1 flat, off the pan axis
    head_t: float = 31.0  # arm_head width along Y
    platform_reach: float = 34.0  # camera platform past the J3 friction face (toward -X)
    camera_x: float = 19.0  # camera screw past the J3 friction face: clear of arm_tip
    hero_angles: tuple[float, float, float] = (75.0, 120.0, 0.0)  # link, tip, head
    folded_angles: tuple[float, float, float] = (90.0, 300.0, 0.0)
    hero_pan: float = 0.0

    # Load case. The M3 stops cap it: a TPU ring under an 8 mm washer pushes at most 110 N
    # on the PETG. ZV-E10 343 g with battery; with the 116 g kit lens it is 0.46 kg.
    payload_kg: float = 0.35

    # Install: the column top above the collar bottom face (assembly.column_rows).
    column_top_z: float = 100.0

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        for item in fields(self):
            raw = getattr(self, item.name)
            for number in raw if isinstance(raw, tuple) else (raw,):
                if isinstance(number, bool) or not isinstance(number, (int, float)):
                    raise ValueError(f"{item.name} must be a number")
                if item.name.endswith("_angles") or item.name == "hero_pan":
                    continue
                if not math.isfinite(number) or number <= 0:
                    raise ValueError(f"{item.name} must be finite and positive, got {number}")
        if self.column_r * 2 >= min(self.column_w, self.column_d):
            raise ValueError("column_r does not fit inside the column")
        if self.liner_t < MATERIALS["TPU95A"]["wall_min"]:
            raise ValueError("liner_t is below the TPU wall minimum")
        if any(not 0 < z < self.collar_h for z in self.seam_z):
            raise ValueError("a seam screw is outside the collar height")
        if self.rosette_r_out >= self.knuckle_r:
            raise ValueError("rosette does not fit on the knuckle")
        if self.rosette_r_in < INSERT_M3.outer_d / 2 + INSERT_M3.wall_min:
            raise ValueError("rosette teeth cut into the insert's maker wall")
        if any(angle % 15 for angle in (*self.hero_angles[:2], *self.folded_angles[:2])):
            raise ValueError("rosette joint angles must sit on the 15 degree index")

    # Derived collar sizes. Kept as properties so a changed input moves every part.
    @property
    def bore_offset(self) -> float:
        return self.tpu_fit + self.rib_h + self.liner_t

    @property
    def seam_gap(self) -> float:
        """The seam closes before the ribs crush flat."""
        return 2 * self.tpu_fit + 2 * self.rib_h - 0.1

    @property
    def bore_half_w(self) -> float:
        return self.column_w / 2 + self.bore_offset

    @property
    def bore_half_d(self) -> float:
        return self.column_d / 2 + self.bore_offset

    @property
    def seam_x(self) -> float:
        """The widest of: the column bore with PETG_WALL, the insert with its maker wall, and
        the counterbore with PETG_WALL (it runs beside the column bore)."""
        shank = PETG_WALL + COLUMN_BORE / 2
        insert = INSERT_M3.wall_min + INSERT_M3.outer_d / 2
        counterbore = PETG_WALL + self.seam_bore_d / 2
        return self.bore_half_w + max(shank, insert, counterbore)

    @property
    def seam_bore_d(self) -> float:
        """Counterbore for the seam ring, its washer and the head."""
        return max(WASHER_M3.outer, SEAM_RING.outer) + 2 * BULGE_ROOM

    @property
    def outer_half_w(self) -> float:
        return ceil_to(self.seam_x + self.seam_bore_d / 2 + PETG_WALL + 0.5, 0.5)
