"""Parametric printed enclosure of the gate controller: device board with the XIAO ESP32-C6 and the relay module.

Frame: the box as it hangs on the garage wall. Origin at the outer bottom-left corner of the back face,
X to the right, Y up, Z out of the wall towards the lid. The base prints in this frame, back face on the bed;
the lid prints turned over, outer face on the bed (lid_for_print).

The device board lies with its USB-C edge in a groove of the left wall: the XIAO socket is reached through an
opening there, facing sideways. The terminals face the right wall, and each cable comes in through the right
wall straight in front of its terminal. The relay module lies above the board.

The sizes of the parts, their sources and the layout decisions are in dimensions.md. When a part is
measured, change its constant here; everything that depends on it follows.

Run:   cad run enclosure/enclosure.py                (viewer pages and the files in enclosure/out)
Tests: cad run --with-requirements enclosure/requirements.txt -m pytest enclosure -v
Check: cad model dfm "$ID" --process printing --technology fdm --material petg --build-volume 180x180x180
"""
import math
from dataclasses import dataclass
from pathlib import Path

import build123d as bd
from cad import model

Point = tuple[float, float, float]

# Printer and agreed limits: Bambu Lab A1 mini, 180 x 180 mm bed, 5 mm margin on each side (spec, "Корпус").
PRINT_LIMIT_MM = 170.0
# X and Y agreed in the spec; the depth from the wall is the executor's limit.
OUTER_LIMIT_MM = (PRINT_LIMIT_MM, PRINT_LIMIT_MM, 40.0)

# Shell
WALL = 2.0
BACK = 2.4
LID_PLATE = 2.0
CORNER_RADIUS = 3.0
BED_CHAMFER = 0.5
CUT = 1.0  # cutters overshoot the faces they open
BRIDGE_MAX = 5.0  # widest flat ceiling of a horizontal opening as printed; wider ones get 45 degree roofs
LID_WEB_MIN_MM = 1.2  # three perimeters of a 0.4 mm nozzle between openings and features of the lid

# Device board: 5 x 7 cm perfboard, docs/device-board.svg, here turned so its USB-C edge faces the left wall.
BOARD_W, BOARD_H = 50.0, 70.0
BOARD_THICKNESS = 1.6  # estimate
HOLE_PITCH = 2.54
HOLE_A1 = (3.41, 5.79)  # centre of hole A1 from the left edge and from the USB-C edge, docs/device-board.svg
HOLE_COLUMNS = "ABEFGHJKLMNPQSTUVW"
BOARD_STANDOFF_HEIGHT = 6.0
UNDERSIDE_DEPTH = 2.0  # solder, cut leads and bare wires under the board (estimate)
HEADER_PINS_BELOW = 4.4  # long ends of the header pins: 6.0 mm pin through a 1.6 mm board (estimate)
HEADER_HEIGHT = 2.5  # plastic of the pin headers (estimate)

# Parts on the board, in board coordinates (from the left edge, from the USB-C edge), docs/device-board.svg.
# Heights above the board are estimates.
KF301_BY = (55.33, 62.93)  # body; the wire entries face the edge opposite the USB-C edge
KF301_BX = {"reed_closed": (3.49, 13.49), "relay": (18.73, 28.73), "reed_open": (33.97, 43.97)}
KF301_HEIGHT = 10.0
KF301_ENTRY_HEIGHT = 4.0
TERMINAL_PINS = {
    "reed_closed": {"minus": "B22", "plus": "F22"},
    "relay": {"com": "K22", "no": "M22"},
    "reed_open": {"plus": "S22", "minus": "U22"},
}
C1_BOXES = {"reed_closed": (13.11, 19.11, 27.19, 35.19), "reed_open": (20.73, 26.73, 27.19, 35.19)}
C1_HEIGHT = 12.0
RESISTOR_BOXES = {
    "r1_reed_closed": (35.72, 42.22, 37.56, 40.06),
    "r1_reed_open": (35.72, 42.22, 42.64, 45.14),
    "r2_reed_closed": (7.24, 9.74, 30.48, 36.98),
    "r2_reed_open": (30.10, 32.60, 33.02, 39.52),
    "r3": (2.16, 4.66, 25.40, 31.90),
}
RESISTOR_HEIGHT = 2.5

# XIAO ESP32-C6 on two 7-pin headers in columns M and U, rows 1-7 (docs/wiring.md, 4.3).
XIAO_W, XIAO_L = 17.8, 21.0  # Seeed wiki
XIAO_PCB = 1.6  # stackup of the Seeed KiCad board (estimate until measured)
XIAO_PARTS_HEIGHT = 1.4  # tallest part except the USB-C socket, and the header pin tips (estimate)
# Places on the XIAO from the Seeed KiCad board (XIAO ESP32 C6 v1.0): module centre and the USB-C end.
KICAD_XIAO_CENTRE = (108.3977, 72.876)
KICAD_XIAO_USB_END = KICAD_XIAO_CENTRE[0] + XIAO_L / 2
# Courtyards as (kicad x0, x1, y0, y1).
KICAD_ANTENNA = (98.1362, 100.1362, 73.4, 78.6)  # ANT1, KH5220-A36, 5.2 x 2.0 x 1.1
KICAD_USER_LED = (114.0286, 115.0286, 78.4392, 78.9392)  # D4, GPIO15, 0402
KICAD_BOOT = (117.056, 118.656, 78.1512, 80.7512)  # K2, BOOT
KICAD_UFL = (98.0, 100.68, 67.26, 69.89)  # ANT2, U.FL
KICAD_USB_FRONT = 113.1314 + 7.3406  # USB1 body (F.Fab) front face
ANTENNA_HEIGHT = 1.1
UFL_HEIGHT = 1.25

# USB-C socket of the XIAO as soldered (estimates: measure on the finished board before printing, since
# hand-soldered headers move the XIAO by tenths of a millimetre). Defaults: the XIAO centred on its header
# rows, socket front from the Seeed KiCad body of USB1.
USB_SOCKET_ALONG_EDGE = 33.89  # socket centre from the left edge of the perfboard, along its USB-C edge
USB_SOCKET_AXIS_ABOVE_BOARD = 5.75  # socket centre above the top of the perfboard
USB_SOCKET_SETBACK = 1.34  # socket face behind the USB-C edge of the perfboard
USB_SOCKET_SIZE = (9.0, 3.3, 7.34)  # width, height, length (width and length from the Seeed footprint)
# Cable plug (estimates): overmold about 12.5 x 7 mm, 22 mm long with its boot; shell 8.4 x 2.6 mm.
# Real plugs show 6.5 to 7.3 mm of shell in front of the overmold; 6.5 mm go into the socket.
USB_PLUG = (12.5, 7.0, 22.0)
USB_PLUG_SHELL = (8.4, 2.6)
USB_MATING_DEPTH = 6.5
USB_PLUG_SHELL_RANGE = (6.5, 7.3)
USB_OPENING_CLEARANCE = 0.5  # around the overmold, each side; the plug seats on the socket, not on plastic
# The lid holds the socket: a backstop behind its shell takes the push of the plug, a pad above keeps it from
# tilting. The gaps take hand-soldering tolerance; the socket moves at most this far before it touches.
USB_BACKSTOP_GAP = 0.5
USB_BACKSTOP_THICKNESS = 2.0
USB_HOLD_DOWN_GAP = 0.5
USB_HOLDER_HALF_WIDTH = 3.3  # across the socket, inside its 9 mm width, 3 perimeters clear of the LED window
HOLDER_WIRE_CLEARANCE_MM = 3.0
# Groove in the left wall for the USB-C edge of the perfboard.
GROOVE_SKIN = 1.2
GROOVE_CLEARANCE = 0.5  # from the board edge to the bottom of the groove
GROOVE_ROOF_GAP = 0.5  # above and below the board in the groove
GROOVE_DEPTH = 1.5  # board edge past the inner face of the wall
RETENTION_MAX_DISTANCE_MM = 5.0
# Shelf for the USB cable outside the opening: a tie round plug and shelf carries the hanging cable.
USB_SUPPORT_LENGTH_MM = 12.0
USB_SUPPORT_THICKNESS = 5.0
USB_SUPPORT_GAP = 0.5
TIE_HOLE = (4.0, 2.0)  # through the shelf, beside the overmold

# Relay module, about 50 x 26 x 19 mm (estimate), lying along X above the board: header end left, screw terminals right.
RELAY_L, RELAY_W, RELAY_H = 50.0, 26.0, 19.0
RELAY_PCB = 1.6
RELAY_GAP = 4.0  # from the device board: the wires to the module run in between
# Holes of typical 50 x 26 mm modules: 44.5 x 20.5 mm pitch, 3.1 mm (estimate).
RELAY_HOLE_PITCH = (44.5, 20.5)
RELAY_HOLE_D = 3.1
RELAY_HEADER_PITCH = 2.54
RELAY_HEADER_LEADS = (3.0, 8.0, 8.5)  # pins with soldered leads and heat shrink past the module end: out, across, up
RELAY_TERMINAL_PITCH = 5.0

# Cables and wires (diameters are estimates; measure the real cable).
SIGNAL_CABLE_D = 6.0  # 4 x 0.22 mm2 or Cat5e, 4-6 mm: the largest
CORE_D = 1.4  # 0.22 mm2 core with insulation
HOOKUP_D = 1.3  # silicone 28AWG inside the box
COAX_D = 1.13  # U.FL pigtail
# Minimum bend radius as a multiple of the outer diameter: cables TIA-568 (4x),
# flexible coax NASA workmanship (6x), single cores and hookup wire 3x (estimate).
MIN_BEND_RATIO = {"cable": 4.0, "core": 3.0, "hookup": 3.0, "coax": 6.0}
MIN_SLACK_RATIO = 0.10
CUT_SLACK = 0.15  # wires are cut this much longer than their route, rounded up to 5 mm
LINE_SEPARATION_MM = 5.0
ENTRY_MARGIN_MM = 1.0
TIE_WIDTH_MM, TIE_THICKNESS_MM = 3.6, 1.3
TIE_ACCESS_MM = 6.0  # free room at each tunnel exit to thread a tie
ANCHOR_ACROSS, ANCHOR_ALONG = 6.0, 7.0
ANCHOR_GAP = 1.0  # from the right wall
ANCHOR_MAX_DISTANCE_MM = 10.0
ANCHOR_ROOF = 1.6
TUNNEL_WIDTH, TUNNEL_HEIGHT = 4.0, 2.0
JACKET_PAST_TIE = 3.0
CORE_RUN = 9.0  # from the end of the jacket to the ferrule in front of the terminal
CABLE_OUTSIDE = 15.0  # length of cable drawn outside the box

# Lid
LID_BOSS_D = 7.0
LID_BOSS_INSET = 3.0  # boss centre from the inner faces of the walls: it sinks 0.5 mm into them
LID_CLEARANCE = 0.25
PART_CLEARANCE = 1.0  # between the tallest part and the lid


@dataclass(frozen=True)
class Screw:
    """A self-tapping screw into a pilot hole in a boss or standoff of the base."""

    name: str
    diameter: float
    length: float
    clamped: float  # thickness of the part under the head
    pilot: float
    pilot_depth: float
    head: float
    clearance_hole: float  # hole in the clamped part
    top_z: float  # top of the boss or standoff
    points: tuple[tuple[float, float], ...] = ()


# Mounting
MOUNT_SCREW_HOLE_MM = 4.5  # wall screws up to 4 mm with dowels
MOUNT_PAD = (11.0, 1.6)  # diameter, height
MOUNT_TOOL_CLEARANCE_MM = 9.0  # pan head up to 8 mm and the screwdriver
BOOT_TOOL_MM = 2.0  # a toothpick or a straightened paper clip
MIN_DRAIN_MM = 3.0
DRAIN_D = 4.0
MIN_STICKER_MM = (40.0, 30.0)
# Static load rule for foam tape: 57 cm2 per kg (3M VHB 4956 data sheet). Design load 1 kg: the box
# weighs about 0.15 kg, the rest covers tape weaker than VHB and a pull on the cables (estimate).
TAPE_CM2_PER_KG = 57.0
TAPE_DESIGN_LOAD_KG = 1.0
MIN_TAPE_AREA_MM2 = TAPE_CM2_PER_KG * 100 * TAPE_DESIGN_LOAD_KG

# Labels: raised capitals on the outer face of the right wall, above each entry.
LABEL_FONT = "Arial Black"
LABEL_HEIGHT_MM = 4.0  # capital height
LABEL_FONT_SIZE = 5.6  # Arial Black capitals are about 0.72 of the font size
LABEL_GROW = 0.1  # outlines grown so every stroke is two beads of a 0.4 mm nozzle
LABEL_RELIEF_MM = 1.0
LABEL_GAP = 1.0  # from the edge of the entry hole
LABEL_MAX_DISTANCE_MM = 3.0
ENTRY_LABEL_TEXT = {"reed_closed": "CLOSED", "relay": "RELAY", "reed_open": "OPEN"}

# External antenna (only if the Wi-Fi check on site asks for it): flexible PCB antenna on the inside of the lid.
EXTERNAL_ANTENNA = False
EXTERNAL_ANTENNA_SIZE = (45.0, 12.0, 0.3)  # estimate
ANTENNA_KEEPOUT = 5.0  # below the external antenna
BUILTIN_ANTENNA_MARGIN = 1.0

PETG_DENSITY = 1.27  # g/cm3


@dataclass(frozen=True)
class Box:
    x0: float
    x1: float
    y0: float
    y1: float
    z0: float
    z1: float

    @property
    def volume(self) -> float:
        return (self.x1 - self.x0) * (self.y1 - self.y0) * (self.z1 - self.z0)

    def solid(self) -> bd.Part:
        size = (self.x1 - self.x0, self.y1 - self.y0, self.z1 - self.z0)
        return bd.Pos(self.x0, self.y0, self.z0) * bd.Box(*size, align=bd.Align.MIN)


@dataclass(frozen=True)
class Entry:
    """Round cable entry in the right wall, along X."""

    name: str
    y: float
    z: float
    diameter: float
    cable_diameter: float


@dataclass(frozen=True)
class Opening:
    """Round opening: in the back wall at (x, y), or in the bottom wall at (x, z)."""

    x: float
    y: float
    z: float
    diameter: float


@dataclass(frozen=True)
class Label:
    text: str
    box: Box


@dataclass(frozen=True)
class Wire:
    name: str
    group: str  # reed_closed, reed_open, relay_line, internal, antenna
    kind: str  # cable, core, hookup, coax
    diameter: float
    bend_radius: float
    points: tuple[Point, ...]
    cut_length: float | None = None


# Heights
STANDOFF_TOP = BACK + BOARD_STANDOFF_HEIGHT
BOARD_TOP = STANDOFF_TOP + BOARD_THICKNESS
XIAO_Z0 = BOARD_TOP + HEADER_HEIGHT
XIAO_TOP = XIAO_Z0 + XIAO_PCB
XIAO_PARTS_TOP = XIAO_TOP + XIAO_PARTS_HEIGHT
USB_AXIS_Z = BOARD_TOP + USB_SOCKET_AXIS_ABOVE_BOARD
RELAY_TOP = STANDOFF_TOP + RELAY_H
BASE_Z = math.ceil((RELAY_TOP + PART_CLEARANCE) * 2) / 2
OUTER_Z = BASE_Z + LID_PLATE
SIGNAL_AXIS_Z = BACK + 5.6 + SIGNAL_CABLE_D / 2


def hole(name: str) -> tuple[float, float]:
    """Board coordinates of a perfboard hole such as "K1"."""
    column, row = name[0], int(name[1:])
    return HOLE_A1[0] + HOLE_PITCH * HOLE_COLUMNS.index(column), HOLE_A1[1] + HOLE_PITCH * (row - 1)


# Across, from the left: the board edge in its groove, the board, the cables' run to the right wall.
BOARD_X0 = GROOVE_SKIN + GROOVE_CLEARANCE
USB_WALL = BOARD_X0 + GROOVE_DEPTH
BOARD_X1 = BOARD_X0 + BOARD_H
TERMINAL_ENTRY_X = BOARD_X0 + KF301_BY[1]
JACKET_END_X = TERMINAL_ENTRY_X + 0.5 + CORE_RUN
INNER_X1 = JACKET_END_X + JACKET_PAST_TIE + ANCHOR_ALONG + ANCHOR_GAP
OUTER_X = INNER_X1 + WALL

# Up: the lower wall screw and the lid bosses, the board, the relay module above it.
LOWER_SCREW_Y = WALL + 0.5 + MOUNT_TOOL_CLEARANCE_MM / 2
BOARD_Y0 = LOWER_SCREW_Y + MOUNT_TOOL_CLEARANCE_MM / 2 + 0.5
BOARD_Y1 = BOARD_Y0 + BOARD_W
RELAY_X0 = BOARD_X0 + 16.3
RELAY_X1 = RELAY_X0 + RELAY_L
RELAY_Y0 = BOARD_Y1 + RELAY_GAP
RELAY_Y1 = RELAY_Y0 + RELAY_W
OUTER_Y = math.ceil((RELAY_Y1 + 1.5 + WALL) * 2) / 2


def board_xy(bx: float, by: float) -> tuple[float, float]:
    """Board coordinates (from the left edge, from the USB-C edge) to the enclosure frame."""
    return BOARD_X0 + by, BOARD_Y0 + bx


def board_box(bx0: float, bx1: float, by0: float, by1: float, z0: float, z1: float) -> Box:
    x0, y0 = board_xy(bx0, by0)
    x1, y1 = board_xy(bx1, by1)
    return Box(x0, x1, y0, y1, z0, z1)


def hole_xy(name: str) -> tuple[float, float]:
    return board_xy(*hole(name))


XIAO_CENTRE_BX = (hole("M1")[0] + hole("U1")[0]) / 2
XIAO_USB_END_BY = (hole("M1")[1] + hole("M7")[1]) / 2 - XIAO_L / 2


def kicad_box(courtyard: tuple[float, float, float, float], z0: float, z1: float) -> Box:
    """A courtyard of the Seeed KiCad board placed on the device board: kicad +X is the USB end, +Y is right."""
    kx0, kx1, ky0, ky1 = courtyard
    by0 = XIAO_USB_END_BY + KICAD_XIAO_USB_END - kx1
    by1 = XIAO_USB_END_BY + KICAD_XIAO_USB_END - kx0
    bx0 = XIAO_CENTRE_BX + ky0 - KICAD_XIAO_CENTRE[1]
    bx1 = XIAO_CENTRE_BX + ky1 - KICAD_XIAO_CENTRE[1]
    return board_box(bx0, bx1, by0, by1, z0, z1)


# The socket estimate above follows from the XIAO centred on its header rows and the KiCad body of USB1.
KICAD_SOCKET_SETBACK = XIAO_USB_END_BY - (KICAD_USB_FRONT - KICAD_XIAO_USB_END)

XIAO_BOX = board_box(
    XIAO_CENTRE_BX - XIAO_W / 2, XIAO_CENTRE_BX + XIAO_W / 2,
    XIAO_USB_END_BY, XIAO_USB_END_BY + XIAO_L,
    XIAO_Z0, XIAO_PARTS_TOP,
)
XIAO_ANTENNA = kicad_box(KICAD_ANTENNA, XIAO_TOP, XIAO_TOP + ANTENNA_HEIGHT)
LED_BOX = kicad_box(KICAD_USER_LED, XIAO_TOP, XIAO_TOP + 0.5)
BOOT_BOX = kicad_box(KICAD_BOOT, XIAO_TOP, XIAO_TOP + 0.55)
UFL_BOX = kicad_box(KICAD_UFL, XIAO_TOP, XIAO_TOP + UFL_HEIGHT)
USB_SOCKET_FACE_X = BOARD_X0 + USB_SOCKET_SETBACK
USB_SOCKET_Y = BOARD_Y0 + USB_SOCKET_ALONG_EDGE
USB_SOCKET = Box(
    USB_SOCKET_FACE_X, USB_SOCKET_FACE_X + USB_SOCKET_SIZE[2],
    USB_SOCKET_Y - USB_SOCKET_SIZE[0] / 2, USB_SOCKET_Y + USB_SOCKET_SIZE[0] / 2,
    USB_AXIS_Z - USB_SOCKET_SIZE[1] / 2, USB_AXIS_Z + USB_SOCKET_SIZE[1] / 2,
)

TERMINALS = {
    name: board_box(bx0, bx1, *KF301_BY, BOARD_TOP, BOARD_TOP + KF301_HEIGHT) for name, (bx0, bx1) in KF301_BX.items()
}
ENTRY_Y = {name: (box.y0 + box.y1) / 2 for name, box in TERMINALS.items()}

RELAY_BOX = Box(RELAY_X0, RELAY_X1, RELAY_Y0, RELAY_Y1, STANDOFF_TOP, RELAY_TOP)
RELAY_PCB_TOP = STANDOFF_TOP + RELAY_PCB
RELAY_CENTRE_Y = (RELAY_Y0 + RELAY_Y1) / 2
RELAY_PIN_Y = {name: RELAY_CENTRE_Y + RELAY_HEADER_PITCH * i for i, name in ((-1, "vcc"), (0, "gnd"), (1, "in"))}
RELAY_TERMINAL_Y = {"com": RELAY_CENTRE_Y, "no": RELAY_CENTRE_Y + RELAY_TERMINAL_PITCH}
RELAY_HEADER_BOX = Box(
    RELAY_X0 - RELAY_HEADER_LEADS[0], RELAY_X0,
    RELAY_CENTRE_Y - RELAY_HEADER_LEADS[1] / 2, RELAY_CENTRE_Y + RELAY_HEADER_LEADS[1] / 2,
    RELAY_PCB_TOP, RELAY_PCB_TOP + RELAY_HEADER_LEADS[2],
)
_RELAY_CX, _RELAY_CY = (RELAY_X0 + RELAY_X1) / 2, RELAY_CENTRE_Y
RELAY_SCREWS = tuple(
    (_RELAY_CX + sx * RELAY_HOLE_PITCH[0] / 2, _RELAY_CY + sy * RELAY_HOLE_PITCH[1] / 2)
    for sx in (-1, 1) for sy in (-1, 1)
)
# Corner holes of about 2 mm, 2.5 mm from the edges, as on typical 5 x 7 boards (estimate). The two at the
# far edge take screws; the USB edge is held by the groove in the left wall.
BOARD_HOLE_INSET = 2.5
BOARD_HOLE_D = 2.0
BOARD_SCREWS = {
    corner: board_xy(bx, BOARD_H - BOARD_HOLE_INSET)
    for corner, bx in (("far_lower", BOARD_HOLE_INSET), ("far_upper", BOARD_W - BOARD_HOLE_INSET))
}
LID_SCREWS = tuple(
    (x, y)
    for x in (USB_WALL + LID_BOSS_INSET, INNER_X1 - LID_BOSS_INSET)
    for y in (WALL + LID_BOSS_INSET, OUTER_Y - WALL - LID_BOSS_INSET)
)
# Screw sizes are estimates: pick screws the stated length or shorter.
SCREWS = {
    "board": Screw("board", 2.0, 6.0, BOARD_THICKNESS, 1.6, 5.0, 3.8, BOARD_HOLE_D, STANDOFF_TOP,
                   tuple(BOARD_SCREWS.values())),
    "relay": Screw("relay", 2.9, 6.5, RELAY_PCB, 2.3, 5.5, 5.6, RELAY_HOLE_D, STANDOFF_TOP, RELAY_SCREWS),
    "lid": Screw("lid", 3.0, 12.0, LID_PLATE, 2.5, 12.0, 5.5, 3.4, BASE_Z, LID_SCREWS),
}
STANDOFF_D = {"board": 5.0, "relay": 6.5}
MOUNT_PAD_TOP = BACK + MOUNT_PAD[1]


def _cut(path_length: float) -> float:
    return 5.0 * math.ceil(path_length * (1 + CUT_SLACK) / 5.0)


# Wires. Each cable comes straight in through its entry, over its tie anchor; past the jacket its two cores
# bend into the terminal.


def _core(cable: str, pin: str) -> Wire:
    y_entry = ENTRY_Y[cable]
    _, pin_y = hole_xy(TERMINAL_PINS[cable][pin])
    y = y_entry + (1.0 if pin_y > y_entry else -1.0)
    group = "relay_line" if cable == "relay" else cable
    z = BOARD_TOP + KF301_ENTRY_HEIGHT
    end_x = TERMINAL_ENTRY_X + 0.5  # the insulation stops at the ferrule, 0.5 mm in front of the terminal
    points = (
        (JACKET_END_X, y, SIGNAL_AXIS_Z),
        (JACKET_END_X - 2.5, y, SIGNAL_AXIS_Z),
        (end_x + 3.5, pin_y, z),
        (end_x, pin_y, z),
    )
    wire = Wire(f"core_{cable}_{pin}", group, "core", CORE_D, MIN_BEND_RATIO["core"] * CORE_D, points)
    return Wire(**{**wire.__dict__, "cut_length": _cut(wire_path(wire).length)})


def _cable(name: str) -> Wire:
    y = ENTRY_Y[name]
    group = "relay_line" if name == "relay" else name
    points = ((OUTER_X + CABLE_OUTSIDE, y, SIGNAL_AXIS_Z), (JACKET_END_X, y, SIGNAL_AXIS_Z))
    return Wire(f"cable_{name}", group, "cable", SIGNAL_CABLE_D, MIN_BEND_RATIO["cable"] * SIGNAL_CABLE_D, points)


def _hookup(name: str, group: str, start_hole: str, route: tuple[Point, ...]) -> Wire:
    """A silicone 28AWG wire soldered in a board hole, rising from the board and following `route`."""
    x, y = hole_xy(start_hole)
    wire = Wire(name, group, "hookup", HOOKUP_D, MIN_BEND_RATIO["hookup"] * HOOKUP_D, ((x, y, BOARD_TOP), *route))
    return Wire(**{**wire.__dict__, "cut_length": _cut(wire_path(wire).length)})


def _internal_wires() -> tuple[Wire, ...]:
    k1, v1, s9, k20, m20 = (hole_xy(name) for name in ("K1", "V1", "S9", "K20", "M20"))
    header_x = RELAY_HEADER_BOX.x0
    # IN passes the socket holders 3 mm off and crosses the XIAO above its parts.
    in_run_x = USB_SOCKET.x1 + USB_BACKSTOP_GAP + USB_BACKSTOP_THICKNESS + HOLDER_WIRE_CLEARANCE_MM + HOOKUP_D / 2 + 0.3
    in_drop_x, gnd_drop_x = v1[0] + 1.5, v1[0] + 3.3  # left of the relay header, beside the VCC wire
    gnd_run_x = s9[0] + 8.0  # GND leaves its hole away from the chip antenna
    over_board_y = BOARD_Y1 + 1.5
    com_run_x, com_up_x = k20[0] - 8.0, RELAY_X1 + 4.5
    z_in, z_vcc, z_gnd, z_com, z_no = XIAO_PARTS_TOP + 0.5 + HOOKUP_D / 2 + 0.15, 15.4, 14.0, 14.0, 15.5
    return (
        _hookup("relay_in", "internal", "K1", (
            (k1[0], k1[1], z_in), (in_run_x, k1[1], z_in), (in_run_x, over_board_y + 0.5, z_in),
            (in_drop_x, over_board_y + 0.5, z_in), (in_drop_x, RELAY_PIN_Y["in"], z_in),
            (header_x, RELAY_PIN_Y["in"], z_in),
        )),
        _hookup("relay_vcc", "internal", "V1", (
            (v1[0], v1[1], z_vcc), (v1[0], RELAY_PIN_Y["vcc"], z_vcc), (header_x, RELAY_PIN_Y["vcc"], z_vcc),
        )),
        _hookup("relay_gnd", "internal", "S9", (
            (s9[0], s9[1], z_gnd), (gnd_run_x, s9[1], z_gnd), (gnd_run_x, over_board_y, z_gnd),
            (gnd_drop_x, over_board_y, z_gnd), (gnd_drop_x, RELAY_PIN_Y["gnd"], z_gnd),
            (header_x, RELAY_PIN_Y["gnd"], z_gnd),
        )),
        _hookup("relay_com", "relay_line", "K20", (
            # Left first, clear of the NO wire rising from M20.
            (k20[0], k20[1], z_com), (com_run_x, k20[1], z_com), (com_run_x, over_board_y, z_com),
            (com_up_x, over_board_y, z_com), (com_up_x, RELAY_TERMINAL_Y["com"], z_com),
            (RELAY_X1, RELAY_TERMINAL_Y["com"], z_com),
        )),
        _hookup("relay_no", "relay_line", "M20", (
            (m20[0], m20[1], z_no), (m20[0], over_board_y + 1.0, z_no), (com_up_x + 1.5, over_board_y + 1.0, z_no),
            (com_up_x + 1.5, RELAY_TERMINAL_Y["no"], z_no), (RELAY_X1, RELAY_TERMINAL_Y["no"], z_no),
        )),
    )


def wire_path(wire: Wire) -> bd.Wire | bd.Edge:
    if len(wire.points) == 2:
        return bd.Line(*wire.points)
    return bd.FilletPolyline(*wire.points, radius=wire.bend_radius)


def wire_envelope(wire: Wire) -> bd.Part:
    path = wire_path(wire)
    profile = bd.Plane(origin=path @ 0, z_dir=path % 0) * bd.Circle(wire.diameter / 2)
    return bd.sweep(profile, path=path)


WIRES: tuple[Wire, ...] = (
    _cable("reed_closed"), _cable("relay"), _cable("reed_open"),
    _core("reed_closed", "minus"), _core("reed_closed", "plus"),
    _core("relay", "com"), _core("relay", "no"),
    _core("reed_open", "plus"), _core("reed_open", "minus"),
    *_internal_wires(),
)

_UFL_X = (UFL_BOX.x0 + UFL_BOX.x1) / 2
_UFL_Y = (UFL_BOX.y0 + UFL_BOX.y1) / 2
EXTERNAL_ANTENNA_BOX = Box(
    _UFL_X + 8.0, _UFL_X + 8.0 + EXTERNAL_ANTENNA_SIZE[0],
    _UFL_Y - EXTERNAL_ANTENNA_SIZE[1] / 2, _UFL_Y + EXTERNAL_ANTENNA_SIZE[1] / 2,
    BASE_Z - EXTERNAL_ANTENNA_SIZE[2], BASE_Z,
)
_PIGTAIL_Z = EXTERNAL_ANTENNA_BOX.z0 - COAX_D / 2 - 0.05
ANTENNA_CABLE = Wire(
    "antenna_cable", "antenna", "coax", COAX_D, 7.0,
    ((_UFL_X, _UFL_Y, XIAO_PARTS_TOP), (_UFL_X, _UFL_Y, _PIGTAIL_Z), (EXTERNAL_ANTENNA_BOX.x0, _UFL_Y, _PIGTAIL_Z)),
)
# Parts allowed inside each antenna zone: the XIAO with its headers and, for the built-in one, the external
# antenna's own cable, which starts at the U.FL socket next to it.
ANTENNA_ZONE_OWNERS = {
    "builtin": {"xiao", "xiao_headers", "external_antenna", "wire_antenna_cable"},
    "external": {"external_antenna", "wire_antenna_cable"},
}


def _use_external(external_antenna: bool | None) -> bool:
    return EXTERNAL_ANTENNA if external_antenna is None else external_antenna


def _rod_x(y: float, z: float, x0: float, x1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, x1 - x0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Location((x0, y, z), (0, 90, 0)) * rod


def _rod_y(x: float, z: float, y0: float, y1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, y1 - y0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Location((x, y0, z), (-90, 0, 0)) * rod


def _rod_z(x: float, y: float, z0: float, z1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Pos(x, y, z0) * rod


def _prism(points: list[Point], direction: tuple[float, float, float], length: float) -> bd.Part:
    """A flat polygon given in 3D, pushed along `direction`."""
    face = bd.Face(bd.Wire.make_polygon([bd.Vector(*p) for p in points], close=True))
    return bd.extrude(face, amount=length, dir=direction)


def _gabled_profile(centre_y: float, z0: float, width: float, height: float) -> list[tuple[float, float]]:
    """(y, z) outline of an opening whose ceiling prints without support: 45 degree roofs above BRIDGE_MAX."""
    half, top = width / 2, z0 + height
    if width <= BRIDGE_MAX:
        return [(centre_y - half, z0), (centre_y + half, z0), (centre_y + half, top), (centre_y - half, top)]
    rise, flat = (width - BRIDGE_MAX) / 2, BRIDGE_MAX / 2
    return [
        (centre_y - half, z0), (centre_y + half, z0), (centre_y + half, top),
        (centre_y + flat, top + rise), (centre_y - flat, top + rise), (centre_y - half, top),
    ]


def _board_parts() -> dict[str, bd.Part]:
    grid_bx = (HOLE_A1[0] - 1.0, hole("W1")[0] + 1.0)
    grid_by = (HOLE_A1[1] - 0.9, hole("A22")[1] + 1.0)
    header_by = (hole("M1")[1] - 1.27, hole("M7")[1] + 1.27)
    header_bx = [(hole(f"{column}1")[0] - 1.27, hole(f"{column}1")[0] + 1.27) for column in ("M", "U")]
    underside = board_box(*grid_bx, *grid_by, STANDOFF_TOP - UNDERSIDE_DEPTH, STANDOFF_TOP).solid()
    for bx0, bx1 in header_bx:
        underside += board_box(bx0, bx1, *header_by, STANDOFF_TOP - HEADER_PINS_BELOW, STANDOFF_TOP).solid()
    plastic = [board_box(bx0, bx1, *header_by, BOARD_TOP, XIAO_Z0).solid() for bx0, bx1 in header_bx]
    overmold, _ = usb_plug_boxes(shell_length=USB_PLUG_SHELL_RANGE[0], socket_shift=0.0)
    board = SCREWS["board"]
    parts: dict[str, bd.Part] = {
        "board": board_box(0, BOARD_W, 0, BOARD_H, STANDOFF_TOP, BOARD_TOP).solid(),
        "board_underside": underside,
        "xiao_headers": plastic[0] + plastic[1],
        "xiao": XIAO_BOX.solid() + USB_SOCKET.solid(),
        "usb_plug": overmold.solid(),
    }
    for name, box in TERMINALS.items():
        parts[f"kf301_{name}"] = box.solid()
    for name, (bx0, bx1, by0, by1) in C1_BOXES.items():
        parts[f"c1_{name}"] = board_box(bx0, bx1, by0, by1, BOARD_TOP, BOARD_TOP + C1_HEIGHT).solid()
    for name, (bx0, bx1, by0, by1) in RESISTOR_BOXES.items():
        parts[name] = board_box(bx0, bx1, by0, by1, BOARD_TOP, BOARD_TOP + RESISTOR_HEIGHT).solid()
    for corner, (x, y) in BOARD_SCREWS.items():
        parts[f"board_screw_{corner}"] = _rod_z(x, y, BOARD_TOP, BOARD_TOP + 1.4, board.head)
    return parts


def _relay_module() -> bd.Part:
    inset = (RELAY_L - RELAY_HOLE_PITCH[0]) / 2 + STANDOFF_D["relay"] / 2 + 0.25
    underside = Box(RELAY_X0 + inset, RELAY_X1 - inset, RELAY_Y0, RELAY_Y1, STANDOFF_TOP - UNDERSIDE_DEPTH, STANDOFF_TOP)
    return RELAY_BOX.solid() + underside.solid()


def component_envelopes(external_antenna: bool | None = None) -> dict[str, bd.Shape]:
    """Every part inside the box, with the USB-C plug fully inserted and the wires between them."""
    envelopes: dict[str, bd.Shape] = {
        **_board_parts(), "relay_module": _relay_module(), "relay_header_leads": RELAY_HEADER_BOX.solid(),
    }
    wires = WIRES + ((ANTENNA_CABLE,) if _use_external(external_antenna) else ())
    for wire in wires:
        envelopes[f"wire_{wire.name}"] = wire_envelope(wire)
    if _use_external(external_antenna):
        envelopes["external_antenna"] = EXTERNAL_ANTENNA_BOX.solid()
    return envelopes


# USB-C socket in the left wall


def usb_plug_boxes(shell_length: float, socket_shift: float) -> tuple[Box, Box]:
    """Overmold and the shell outside the socket, the plug fully inserted, the socket moved back by `socket_shift`."""
    face = USB_SOCKET.x0 + socket_shift
    front = face - (shell_length - USB_MATING_DEPTH)
    width, thickness, length = USB_PLUG
    overmold = Box(
        front - length, front,
        USB_SOCKET_Y - width / 2, USB_SOCKET_Y + width / 2,
        USB_AXIS_Z - thickness / 2, USB_AXIS_Z + thickness / 2,
    )
    shell_w, shell_t = USB_PLUG_SHELL
    shell = Box(front, face, USB_SOCKET_Y - shell_w / 2, USB_SOCKET_Y + shell_w / 2,
                USB_AXIS_Z - shell_t / 2, USB_AXIS_Z + shell_t / 2)
    return overmold, shell


def usb_opening() -> Box:
    """Opening for the plug overmold right through the left wall, with clearance all round."""
    width = USB_PLUG[0] + 2 * USB_OPENING_CLEARANCE
    height = USB_PLUG[1] + 2 * USB_OPENING_CLEARANCE
    profile = _gabled_profile(USB_SOCKET_Y, USB_AXIS_Z - height / 2, width, height)
    return Box(-CUT, USB_WALL + CUT, USB_SOCKET_Y - width / 2, USB_SOCKET_Y + width / 2,
               USB_AXIS_Z - height / 2, max(z for _, z in profile))


def board_retention() -> dict[str, Box]:
    """The two stretches of the groove in the left wall that hold the USB-C edge of the board, either side of the opening."""
    opening = usb_opening()
    x0, z0, z1 = BOARD_X0 - GROOVE_CLEARANCE, STANDOFF_TOP - GROOVE_ROOF_GAP, BOARD_TOP + GROOVE_ROOF_GAP
    return {
        "lower": Box(x0, USB_WALL, BOARD_Y0 - 0.5, opening.y0, z0, z1),
        "upper": Box(x0, USB_WALL, opening.y1, BOARD_Y1 + 0.5, z0, z1),
    }


def _usb_cuts() -> list[bd.Part]:
    opening = usb_opening()
    profile = _gabled_profile(USB_SOCKET_Y, opening.z0, opening.y1 - opening.y0, USB_PLUG[1] + 2 * USB_OPENING_CLEARANCE)
    cuts = [_prism([(opening.x0, y, z) for y, z in profile], (1, 0, 0), opening.x1 - opening.x0)]
    # Groove with a 45 degree roof from the board edge up to the inner face, so it prints without support.
    x0, inner = BOARD_X0 - GROOVE_CLEARANCE, USB_WALL + CUT
    floor, roof = STANDOFF_TOP - GROOVE_ROOF_GAP, BOARD_TOP + GROOVE_ROOF_GAP
    # The deep end slopes down at 45 degrees as well, past the board edge: no flat ceiling anywhere.
    outline = [(x0, floor), (inner, floor), (inner, roof + inner - BOARD_X0), (BOARD_X0, roof), (x0, roof - (BOARD_X0 - x0))]
    y0, y1 = BOARD_Y0 - 0.5, BOARD_Y1 + 0.5
    cuts.append(_prism([(x, y0, z) for x, z in outline], (0, 1, 0), y1 - y0))
    # Under the opening the groove runs up into it: no thin sliver of wall between them.
    cuts.append(Box(x0, inner, opening.y0, opening.y1, floor, opening.z0 + 0.01).solid())
    return cuts


def usb_socket_holders() -> dict[str, Box]:
    """Lid blocks: a backstop behind the socket shell and a pad over it, both across the middle of the socket."""
    y0, y1 = USB_SOCKET_Y - USB_HOLDER_HALF_WIDTH, USB_SOCKET_Y + USB_HOLDER_HALF_WIDTH
    back_x0 = USB_SOCKET.x1 + USB_BACKSTOP_GAP
    return {
        "backstop": Box(back_x0, back_x0 + USB_BACKSTOP_THICKNESS, y0, y1, XIAO_PARTS_TOP + 0.5, BASE_Z),
        "hold_down": Box(USB_SOCKET.x0 + 1.0, back_x0, y0, y1, USB_SOCKET.z1 + USB_HOLD_DOWN_GAP, BASE_Z),
    }


@dataclass(frozen=True)
class CableSupport:
    shelf: Box
    tie_holes: tuple[Box, Box]


def usb_cable_support() -> CableSupport:
    """Shelf under the plug outside the left wall, with two holes for a tie round plug and shelf."""
    overmold, _ = usb_plug_boxes(shell_length=USB_PLUG_SHELL_RANGE[0], socket_shift=0.0)
    y1 = overmold.y0 - USB_SUPPORT_GAP
    y0 = y1 - USB_SUPPORT_THICKNESS
    hole_w, hole_h = TIE_HOLE
    x_mid = -USB_SUPPORT_LENGTH_MM / 2
    below, above = (
        Box(x_mid - hole_w / 2, x_mid + hole_w / 2, y0 - 0.1, y1 + 0.1, z0, z0 + hole_h)
        for z0 in (overmold.z0 - 0.25 - hole_h, overmold.z1 + 0.25)
    )
    shelf = Box(-USB_SUPPORT_LENGTH_MM, 0.0, y0, y1, 0.0, above.z1 + 1.5)
    return CableSupport(shelf, (below, above))


# Openings and places


def cable_entries() -> dict[str, Entry]:
    diameter = SIGNAL_CABLE_D + ENTRY_MARGIN_MM
    return {name: Entry(name, y, SIGNAL_AXIS_Z, diameter, SIGNAL_CABLE_D) for name, y in ENTRY_Y.items()}


def tie_anchors() -> dict[str, Box]:
    """A block under each cable, right inside its entry; a tie goes round the cable and through the block."""
    anchors = {}
    x1 = INNER_X1 - ANCHOR_GAP
    for name, entry in cable_entries().items():
        top = entry.z - entry.cable_diameter / 2 - 0.05
        anchors[name] = Box(x1 - ANCHOR_ALONG, x1, entry.y - ANCHOR_ACROSS / 2, entry.y + ANCHOR_ACROSS / 2, BACK, top)
    return anchors


def tie_tunnel(name: str) -> Box:
    anchor = tie_anchors()[name]
    middle = (anchor.x0 + anchor.x1) / 2
    top = anchor.z1 - ANCHOR_ROOF
    return Box(
        middle - TUNNEL_WIDTH / 2, middle + TUNNEL_WIDTH / 2,
        anchor.y0 - 0.2, anchor.y1 + 0.2,
        top - TUNNEL_HEIGHT, top,
    )


def boot_hole() -> Box:
    centre_x, centre_y = (BOOT_BOX.x0 + BOOT_BOX.x1) / 2, (BOOT_BOX.y0 + BOOT_BOX.y1) / 2
    return Box(centre_x - 1.3, centre_x + 1.3, centre_y - 1.3, centre_y + 1.3, BASE_Z, OUTER_Z)


def led_window() -> Box:
    """Opening in the lid over the user LED, stretched away from the BOOT hole."""
    centre_y = (LED_BOX.y0 + LED_BOX.y1) / 2
    return Box(boot_hole().x1 + LID_WEB_MIN_MM, LED_BOX.x1 + 2.7, centre_y - 1.2, centre_y + 1.2, BASE_Z, OUTER_Z)


def sticker_pad() -> Box:
    """Flat spot on the outer face of the lid for the Home code sticker, clear of holes."""
    x0, y0 = BOARD_X0 + 20.0, WALL + 8.0
    return Box(x0, x0 + 45.0, y0, y0 + 35.0, OUTER_Z, OUTER_Z)


def antenna_zone(external_antenna: bool | None = None) -> dict[str, Box]:
    """Space kept free of plastic, wires and the relay: around the antenna end of the XIAO from the board up to
    the lid, and under the external antenna."""
    m = BUILTIN_ANTENNA_MARGIN
    zones = {"builtin": Box(XIAO_ANTENNA.x0 - m, XIAO_BOX.x1 + m, XIAO_BOX.y0, XIAO_BOX.y1, BOARD_TOP, BASE_Z)}
    if _use_external(external_antenna):
        a = EXTERNAL_ANTENNA_BOX
        zones["external"] = Box(a.x0, a.x1, a.y0, a.y1, BASE_Z - ANTENNA_KEEPOUT, BASE_Z)
    return zones


def screw_holes() -> dict[str, Opening]:
    """Two holes for the wall screws: under the board and right of the relay, each reachable with everything in."""
    upper_x = (RELAY_X1 + 6.0 + INNER_X1) / 2 + 0.6
    return {
        "lower": Opening(BOARD_X0 + 33.0, LOWER_SCREW_Y, 0.0, MOUNT_SCREW_HOLE_MM),
        "upper": Opening(upper_x, RELAY_CENTRE_Y - 2.0, 0.0, MOUNT_SCREW_HOLE_MM),
    }


def drain_opening() -> Opening:
    """Round hole through the bottom wall, flush with the back wall, under the board."""
    return Opening(BOARD_X0 + 48.0, 0.0, BACK + DRAIN_D / 2, DRAIN_D)


def _label_solid(text: str, entry: Entry) -> bd.Part:
    # Read from the right of the box: capitals stand up along +Y and run towards the garage wall.
    grown = bd.offset(bd.Text(text, font_size=LABEL_FONT_SIZE, font=LABEL_FONT), amount=LABEL_GROW, kind=bd.Kind.ARC)
    # Grown letters may touch their neighbours: fuse them in 2D, or the base is not a valid solid.
    faces = grown.faces()
    letters = faces[0].fuse(*faces[1:]).clean()
    size = letters.bounding_box().size
    centre_y = entry.y + entry.diameter / 2 + LABEL_GAP + size.Y / 2
    plane = bd.Plane(origin=(OUTER_X, centre_y, entry.z + 2.0), x_dir=(0, 0, -1), z_dir=(1, 0, 0))
    return plane.location * bd.extrude(letters, amount=LABEL_RELIEF_MM)


def entry_labels() -> dict[str, Label]:
    """Raised English capitals on the outer face of the right wall, just above each entry."""
    labels = {}
    for name, entry in cable_entries().items():
        box = _label_solid(ENTRY_LABEL_TEXT[name], entry).bounding_box()
        labels[name] = Label(ENTRY_LABEL_TEXT[name], Box(OUTER_X, box.max.X, box.min.Y, box.max.Y, box.min.Z, box.max.Z))
    return labels


# Base


def _shell() -> bd.Part:
    outer = bd.Box(OUTER_X, OUTER_Y, BASE_Z, align=bd.Align.MIN)
    outer = bd.fillet(outer.edges().filter_by(bd.Axis.Z), CORNER_RADIUS)
    outer = bd.chamfer(outer.edges().group_by(bd.Axis.Z)[0], BED_CHAMFER)
    cavity = Box(USB_WALL, INNER_X1, WALL, OUTER_Y - WALL, BACK, BASE_Z + CUT).solid()
    return outer - cavity


def _lid_bosses() -> list[bd.Part]:
    bosses = []
    for x, y in LID_SCREWS:
        corner_x = USB_WALL if x < OUTER_X / 2 else INNER_X1
        corner_y = WALL if y < OUTER_Y / 2 else OUTER_Y - WALL
        web = Box(min(x, corner_x), max(x, corner_x), min(y, corner_y), max(y, corner_y), BACK, BASE_Z).solid()
        bosses.append(_rod_z(x, y, BACK, BASE_Z, LID_BOSS_D) + web)
    return bosses


def _standoffs() -> list[bd.Part]:
    posts = [_rod_z(x, y, BACK - 0.1, STANDOFF_TOP, STANDOFF_D["board"]) for x, y in BOARD_SCREWS.values()]
    return posts + [_rod_z(x, y, BACK - 0.1, STANDOFF_TOP, STANDOFF_D["relay"]) for x, y in RELAY_SCREWS]


def _mount_pads() -> list[bd.Part]:
    return [_rod_z(h.x, h.y, BACK - 0.1, MOUNT_PAD_TOP, MOUNT_PAD[0]) for h in screw_holes().values()]


def _cable_support() -> bd.Part:
    support = usb_cable_support()
    shelf = support.shelf
    part = Box(shelf.x0, shelf.x1 + 0.5, shelf.y0, shelf.y1, shelf.z0, shelf.z1).solid()
    for tie_hole in support.tie_holes:
        part -= tie_hole.solid()
    return part


def _base_cuts() -> list[bd.Part]:
    cuts: list[bd.Part] = _usb_cuts()
    cuts += [_rod_x(e.y, e.z, INNER_X1 - 0.2, OUTER_X + CUT, e.diameter) for e in cable_entries().values()]
    cuts += [tie_tunnel(name).solid() for name in cable_entries()]
    drain = drain_opening()
    cuts.append(_rod_y(drain.x, drain.z, -CUT, WALL + 0.2, drain.diameter))
    cuts += [_rod_z(h.x, h.y, -CUT, MOUNT_PAD_TOP + CUT, h.diameter) for h in screw_holes().values()]
    for screw in SCREWS.values():
        cuts += [_rod_z(x, y, screw.top_z - screw.pilot_depth, screw.top_z + CUT, screw.pilot) for x, y in screw.points]
    return cuts


def build_base() -> bd.Part:
    base_part = _shell()
    features = [*_lid_bosses(), *_standoffs(), *(a.solid() for a in tie_anchors().values()), *_mount_pads()]
    for feature in features:
        base_part += feature
    for cutter in _base_cuts():
        base_part -= cutter
    base_part += _cable_support()
    for name, entry in cable_entries().items():
        base_part += _label_solid(ENTRY_LABEL_TEXT[name], entry)
    return base_part


# Lid


def build_lid() -> bd.Part:
    """The lid in place on the base."""
    plate = bd.Box(OUTER_X, OUTER_Y, LID_PLATE, align=bd.Align.MIN)
    plate = bd.fillet(plate.edges().filter_by(bd.Axis.Z), CORNER_RADIUS)
    plate = bd.chamfer(plate.edges().group_by(bd.Axis.Z)[-1], BED_CHAMFER)
    lid_part = bd.Pos(0, 0, BASE_Z) * plate
    for holder in usb_socket_holders().values():
        lid_part += holder.solid()
    for x, y in LID_SCREWS:
        lid_part -= _rod_z(x, y, BASE_Z - CUT, OUTER_Z + CUT, SCREWS["lid"].clearance_hole)
    for opening in (led_window(), boot_hole()):
        lid_part -= Box(opening.x0, opening.x1, opening.y0, opening.y1, BASE_Z - CUT, OUTER_Z + CUT).solid()
    return lid_part


def lid_for_print() -> bd.Part:
    """The lid turned over, outer face on the bed at z = 0."""
    return bd.Pos(0, OUTER_Y, OUTER_Z) * (bd.Rot(180, 0, 0) * build_lid())


def back_tape_area_mm2(base_part: bd.Part | None = None) -> float:
    """Area of the flat back face of the box as built, holes and the bed chamfer taken out."""
    part = build_base() if base_part is None else base_part
    return sum(
        face.area for face in part.faces()
        if face.center().Z < 1e-6 and face.normal_at().Z < -0.999 and face.center().X > 0
    )


def printed_mass_g(part: bd.Part) -> float:
    """Upper bound: the part printed solid."""
    return part.volume / 1000 * PETG_DENSITY


# Viewer documents and files

_COLOURS = {
    "base": "#d9d4c7", "lid": "#b9c4cc", "board": "#3f7d3a", "xiao": "#2b2b2b", "relay_module": "#2a5bd7",
    "kf301": "#2f7fd1", "c1": "#e0b03c", "r": "#c9a27a", "usb_plug": "#555555", "screw": "#9a9a9a",
    "relay_header_leads": "#8c8c8c",
    "wire_reed_closed": "#fd7e14", "wire_reed_open": "#2f9e44", "wire_relay_line": "#e03131",
    "wire_internal": "#7048e8", "wire_antenna": "#868e96", "external_antenna": "#f59f00",
}
_PREFIX_COLOURS = (
    ("kf301", "kf301"), ("c1_", "c1"), ("r1_", "r"), ("r2_", "r"), ("r3", "r"),
    ("board_screw", "screw"), ("usb_plug", "usb_plug"), ("xiao", "xiao"), ("board", "board"),
)


def _colour(name: str) -> str:
    groups = {f"wire_{wire.name}": f"wire_{wire.group}" for wire in (*WIRES, ANTENNA_CABLE)}
    if name in groups:
        return _COLOURS[groups[name]]
    for prefix, colour in _PREFIX_COLOURS:
        if name.startswith(prefix):
            return _COLOURS[colour]
    return _COLOURS.get(name, "#888888")


@model
def base() -> bd.Part:
    part = build_base()
    part.label, part.color = "base", _COLOURS["base"]
    return part


@model
def lid() -> bd.Part:
    """The lid as it prints."""
    part = lid_for_print()
    part.label, part.color = "lid", _COLOURS["lid"]
    return part


@model
def assembly() -> bd.Compound:
    base_part, lid_part = build_base(), build_lid()
    base_part.label, base_part.color = "base", _COLOURS["base"]
    lid_part.label, lid_part.color = "lid", _COLOURS["lid"]
    children = [base_part, lid_part]
    for name, envelope in component_envelopes().items():
        envelope.label, envelope.color = name, _colour(name)
        children.append(envelope)
    return bd.Compound(children=children, label="gate_controller")


if __name__ == "__main__":
    out = Path(__file__).resolve().parent / "out"
    out.mkdir(exist_ok=True)
    for handle, stem in ((base(), "base"), (lid(), "lid")):
        model.export(handle, out / f"{stem}.step")
        model.export(handle, out / f"{stem}.stl", tolerance=0.02, angle=5)
    whole = assembly()
    model.export(whole, out / "assembly.step")
    model.export(whole, out / "assembly.glb")
