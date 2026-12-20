"""Geometry checks for the printed enclosure of the gate controller.

Volumes and distances are measured on the real solids, never on bounding boxes.
Run: cad run --with-requirements enclosure/requirements.txt -m pytest enclosure -v
"""
import importlib.util
import math
import re
import sys
from itertools import combinations
from pathlib import Path

import build123d as bd
import pytest

import enclosure as enc

EMPTY = 1e-3  # mm^3, below the noise of the boolean operations
BOARD_SVG = Path(__file__).resolve().parent.parent / "docs" / "device-board.svg"
DIMENSIONS_MD = Path(__file__).resolve().parent / "dimensions.md"

ENTRY_NAMES = ("reed_closed", "relay", "reed_open")
ENTRY_TEXT = {"reed_closed": "CLOSED", "relay": "RELAY", "reed_open": "OPEN"}
# Every connection of docs/wiring.md, sections 4.3 and 5.1, plus the cables that come in from outside.
WIRE_NAMES = {
    "cable_reed_closed", "cable_relay", "cable_reed_open",
    "core_reed_closed_minus", "core_reed_closed_plus",
    "core_relay_com", "core_relay_no",
    "core_reed_open_plus", "core_reed_open_minus",
    "relay_in", "relay_vcc", "relay_gnd", "relay_com", "relay_no",
}


@pytest.fixture(scope="module")
def base() -> bd.Part:
    return enc.build_base()


@pytest.fixture(scope="module")
def lid() -> bd.Part:
    return enc.build_lid()


@pytest.fixture(scope="module")
def lid_print() -> bd.Part:
    return enc.lid_for_print()


@pytest.fixture(scope="module")
def base_vented() -> bd.Part:
    return enc.build_base(vents=True)


@pytest.fixture(scope="module")
def envelopes() -> dict[str, bd.Shape]:
    return enc.component_envelopes(external_antenna=False)


@pytest.fixture(scope="module")
def envelopes_external() -> dict[str, bd.Shape]:
    return enc.component_envelopes(external_antenna=True)


def boxes_touch(a: bd.Shape, b: bd.Shape) -> bool:
    first, second = a.bounding_box(), b.bounding_box()
    return all(
        lo_a <= hi_b and lo_b <= hi_a
        for lo_a, hi_a, lo_b, hi_b in zip(first.min, first.max, second.min, second.max)
    )


def overlap(a: bd.Shape, b: bd.Shape) -> float:
    """Shared volume; the bounding boxes only rule pairs out, the verdict is the exact intersection."""
    if not boxes_touch(a, b):
        return 0.0
    common = a & b
    return common.volume if common is not None else 0.0


def solid_in(part: bd.Shape, box: enc.Box) -> float:
    return overlap(part, box.solid())


def rod_along_x(y: float, z: float, x0: float, x1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, x1 - x0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Location((x0, y, z), (0, 90, 0)) * rod


def rod_along_y(x: float, z: float, y0: float, y1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, y1 - y0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Location((x, y0, z), (-90, 0, 0)) * rod


def rod_along_z(x: float, y: float, z0: float, z1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Pos(x, y, z0) * rod


def bounds_of(part: bd.Shape, region: enc.Box) -> bd.BoundBox:
    common = part & region.solid()
    assert common is not None and common.volume > EMPTY, "no plastic in the region"
    return common.bounding_box()


# Board drawing


def test_hole_centres_match_the_board_drawing() -> None:
    svg = BOARD_SVG.read_text(encoding="utf-8")
    board = re.search(r'<rect x="([\d.]+)" y="([\d.]+)" width="([\d.]+)" height="([\d.]+)"[^>]*fill="#eef5e6"', svg)
    assert board is not None
    origin_x, origin_y, width, height = (float(board[i]) for i in range(1, 5))
    scale = width / enc.BOARD_W
    # The holes of the first board, picked by name: column by its place in the grid, row by its place from the top.
    holes = [
        (float(cx), float(cy)) for cx, cy in re.findall(r'<circle cx="([\d.]+)" cy="([\d.]+)" r="0.85"', svg)
        if origin_x <= float(cx) <= origin_x + width and origin_y <= float(cy) <= origin_y + height
    ]
    columns = sorted({round(x, 2) for x, _ in holes})
    rows = sorted({round(y, 2) for _, y in holes})
    assert len(columns) == len(enc.HOLE_COLUMNS)
    # A1 is the hole nearest the top left corner, on the USB-C edge.
    a1 = min(holes, key=lambda hole: math.dist(hole, (origin_x, origin_y)))
    assert a1 == (columns[0], rows[0])
    labels = {
        letter: float(x) for x, letter in re.findall(r'<text x="([\d.]+)" y="28.4"[^>]*>([A-Z])</text>', svg)
        if origin_x <= float(x) <= origin_x + width
    }
    for name in ("A1", "M1", "U1", "B22", "U22"):
        column, row = name[0], int(name[1:])
        drawn = (columns[enc.HOLE_COLUMNS.index(column)], rows[row - 1])
        assert drawn in {(round(x, 2), round(y, 2)) for x, y in holes}, name
        assert labels[column] == pytest.approx(drawn[0], abs=0.02), name
        bx, by = enc.hole(name)
        assert (origin_x + scale * bx, origin_y + scale * by) == pytest.approx(drawn, abs=0.02), name


# Size and printing


def test_outer_size_within_agreed_limits(base: bd.Part, lid: bd.Part) -> None:
    size = (base + lid).bounding_box().size
    limit_x, limit_y, limit_z = enc.OUTER_LIMIT_MM
    assert size.X <= limit_x + 1e-6
    assert size.Y <= limit_y + 1e-6
    assert size.Z <= limit_z + 1e-6


@pytest.mark.parametrize("name", ["base", "lid_print"])
def test_printed_part_fits_170_by_170(name: str, request: pytest.FixtureRequest) -> None:
    part: bd.Part = request.getfixturevalue(name)
    box = part.bounding_box()
    assert box.size.X <= enc.PRINT_LIMIT_MM <= 170.0
    assert box.size.Y <= enc.PRINT_LIMIT_MM
    # Printed outer side down: the part stands on the bed at z = 0 with a flat face.
    assert box.min.Z == pytest.approx(0.0, abs=1e-6)
    bed_faces = [face for face in part.faces() if face.center().Z < 1e-6 and face.normal_at().Z < -0.999]
    assert sum(face.area for face in bed_faces) >= 0.5 * enc.OUTER_X * enc.OUTER_Y


@pytest.mark.parametrize("name", ["base", "lid", "lid_print"])
def test_printed_part_is_one_valid_solid(name: str, request: pytest.FixtureRequest) -> None:
    part: bd.Part = request.getfixturevalue(name)
    assert len(part.solids()) == 1
    assert part.is_valid


def test_lid_closes_without_colliding_with_base(base: bd.Part, lid: bd.Part) -> None:
    assert overlap(base, lid) < EMPTY
    # The lid plate rests on the rim of the base and covers the whole opening.
    assert base.bounding_box().max.Z == pytest.approx(enc.BASE_Z)
    plate = enc.Box(0, enc.OUTER_X, 0, enc.OUTER_Y, enc.BASE_Z, enc.OUTER_Z)
    assert solid_in(lid, plate) >= 0.95 * plate.volume
    # Lid screws line up with the pilot holes of the corner bosses.
    for x, y in enc.LID_SCREWS:
        screw = rod_along_z(x, y, enc.BASE_Z - enc.SCREWS["lid"].pilot_depth, enc.OUTER_Z + 1, enc.SCREWS["lid"].pilot)
        assert overlap(base, screw) < EMPTY
        assert overlap(lid, screw) < EMPTY


def test_lid_lip_keeps_the_lid_in_place(base: bd.Part, lid: bd.Part) -> None:
    clearance = enc.LID_CLEARANCE
    # Measured: the lid slides no further than its clearance in any direction across the box.
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        free = bd.Pos(dx * (clearance - 0.05), dy * (clearance - 0.05), 0) * lid
        stopped = bd.Pos(dx * (clearance + 0.15), dy * (clearance + 0.15), 0) * lid
        assert overlap(base, free) < EMPTY, (dx, dy)
        assert overlap(base, stopped) > EMPTY, (dx, dy)
    # The lip reaches down inside the walls all round, so water on the seam meets a wall.
    depth = enc.LID_LIP_DEPTH
    for side in enc.lid_lip().values():
        assert solid_in(lid, side) == pytest.approx(side.volume, rel=1e-3)
        assert side.z0 == pytest.approx(enc.BASE_Z - depth)
        assert side.x1 - side.x0 >= enc.LID_WEB_MIN_MM - 1e-6 and side.y1 - side.y0 >= enc.LID_WEB_MIN_MM - 1e-6
    assert {name.split("_")[0] for name in enc.lid_lip()} == {"bottom", "top", "left", "right"}
    # On the left it runs round the BOOT hole and the LED window in one piece, clear of both by three perimeters.
    left = [box.solid() for name, box in enc.lid_lip().items() if name.startswith("left")]
    joined = left[0]
    for piece in left[1:]:
        joined = joined + piece
    assert len(joined.solids()) == 1
    for opening in (enc.boot_hole(), enc.led_window()):
        hole = enc.Box(opening.x0, opening.x1, opening.y0, opening.y1, enc.BASE_Z - enc.LID_LIP_DEPTH, enc.BASE_Z)
        assert joined.distance_to(hole.solid()) >= enc.LID_WEB_MIN_MM - 1e-6


# Parts, wires and plastic


def test_component_fits_without_touching_plastic(
    base: bd.Part, lid: bd.Part, envelopes_external: dict[str, bd.Shape]
) -> None:
    # Envelopes of every part, the USB-C plug and every wire, the external antenna included.
    hits = {
        f"{name}/{part_name}": round(volume, 3)
        for name, envelope in envelopes_external.items()
        for part_name, part in (("base", base), ("lid", lid))
        if (volume := overlap(envelope, part)) >= EMPTY
    }
    assert hits == {}


def test_components_do_not_collide(envelopes_external: dict[str, bd.Shape]) -> None:
    collisions = {
        (first, second): round(volume, 3)
        for first, second in combinations(sorted(envelopes_external), 2)
        if (volume := overlap(envelopes_external[first], envelopes_external[second])) >= EMPTY
    }
    assert collisions == {}


def test_every_connection_has_a_wire() -> None:
    assert {wire.name for wire in enc.WIRES} == WIRE_NAMES


def test_envelopes_include_parts_plug_and_wires(envelopes: dict[str, bd.Shape], envelopes_external: dict[str, bd.Shape]) -> None:
    for name in ("board", "xiao", "usb_plug", "relay_module", "relay_header_leads",
                 "kf301_reed_closed", "kf301_relay", "kf301_reed_open"):
        assert name in envelopes
    assert {f"wire_{name}" for name in WIRE_NAMES} <= envelopes.keys()
    assert "external_antenna" not in envelopes
    assert {"external_antenna", "wire_antenna_cable"} <= envelopes_external.keys()


# Cable entries and wiring


def entry_hole(base: bd.Part, terminal: bd.BoundBox) -> bd.BoundBox:
    """The hole in the right wall level with a terminal, measured inside the wall, behind the labels."""
    slab = enc.Box(enc.INNER_X1 + 0.1, enc.OUTER_X - enc.LABEL_DEPTH_MM - 0.1,
                   terminal.min.Y - 1.0, terminal.max.Y + 1.0, enc.BACK + 0.1, enc.BASE_Z - 0.5)
    hole = slab.solid() - base
    assert hole is not None and hole.volume > EMPTY
    return hole.bounding_box()


def test_cable_entry_size_follows_the_measured_cable() -> None:
    measured = enc.SIGNAL_CABLE_D_MEASURED
    expected = enc.UNMEASURED_ENTRY_D if measured is None else measured + enc.ENTRY_MARGIN_MM
    assert enc.CABLE_ENTRY_D == pytest.approx(expected)
    assert enc.ENTRY_MARGIN_MM == pytest.approx(0.5)
    assert enc.UNMEASURED_ENTRY_D == pytest.approx(7.0)


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_cable_entry_not_smaller_than_cable_with_margin(name: str, base: bd.Part, lid: bd.Part) -> None:
    entry = enc.cable_entries()[name]
    needed = entry.cable_diameter + enc.ENTRY_MARGIN_MM
    passage = rod_along_x(entry.y, entry.z, enc.INNER_X1 - 1.0, enc.OUTER_X + 1.0, needed)
    assert overlap(base, passage) < EMPTY
    assert overlap(lid, passage) < EMPTY


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_entry_straight_in_front_of_its_terminal(name: str, base: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    terminal = envelopes[f"kf301_{name}"].bounding_box()
    hole = entry_hole(base, terminal)
    # Measured in the wall: the hole is level with the middle of its own terminal and as wide as the entry.
    centre_y = (hole.min.Y + hole.max.Y) / 2
    assert centre_y == pytest.approx((terminal.min.Y + terminal.max.Y) / 2, abs=0.05)
    assert hole.size.Y == pytest.approx(enc.CABLE_ENTRY_D, abs=0.05)
    assert hole.size.Z == pytest.approx(enc.CABLE_ENTRY_D, abs=0.05)
    # The cable runs straight along X from outside the wall to past its tie, level with the hole.
    cable = envelopes[f"wire_cable_{name}"].bounding_box()
    assert cable.size.Y == pytest.approx(enc.SIGNAL_CABLE_D, abs=0.01)
    assert cable.size.Z == pytest.approx(enc.SIGNAL_CABLE_D, abs=0.01)
    assert (cable.min.Y + cable.max.Y) / 2 == pytest.approx(centre_y, abs=0.05)
    assert (cable.min.Z + cable.max.Z) / 2 == pytest.approx((hole.min.Z + hole.max.Z) / 2, abs=0.05)
    assert cable.max.X > enc.OUTER_X and cable.min.X > terminal.max.X


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_each_entry_has_a_tie_anchor_inside(name: str, base: bd.Part) -> None:
    entry = enc.cable_entries()[name]
    anchor = enc.tie_anchors()[name]
    # Right inside the entry, under the cable.
    assert anchor.x1 <= enc.INNER_X1 + 1e-6
    assert anchor.x0 >= enc.INNER_X1 - enc.ANCHOR_MAX_DISTANCE_MM
    assert anchor.y0 < entry.y < anchor.y1
    assert anchor.z0 == pytest.approx(enc.BACK)
    cable_bottom = entry.z - entry.cable_diameter / 2
    assert 0.0 <= cable_bottom - anchor.z1 <= 0.5
    # The block is printed, and the tunnel for the tie goes right through it.
    tunnel = enc.tie_tunnel(name)
    assert solid_in(base, anchor) >= 0.5 * anchor.volume
    assert solid_in(base, tunnel) < EMPTY
    assert tunnel.y0 <= anchor.y0 and tunnel.y1 >= anchor.y1
    assert tunnel.x1 - tunnel.x0 >= enc.TIE_WIDTH_MM + 0.4
    assert tunnel.z1 - tunnel.z0 >= enc.TIE_THICKNESS_MM + 0.4


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_tie_tunnel_has_room_to_thread_a_tie(name: str, base: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    tunnel = enc.tie_tunnel(name)
    room = enc.TIE_ACCESS_MM
    for exit_box in (
        enc.Box(tunnel.x0, tunnel.x1, tunnel.y0 - room, tunnel.y0, tunnel.z0, tunnel.z1),
        enc.Box(tunnel.x0, tunnel.x1, tunnel.y1, tunnel.y1 + room, tunnel.z0, tunnel.z1),
    ):
        assert solid_in(base, exit_box) < EMPTY
        assert {n for n, e in envelopes.items() if overlap(e, exit_box.solid()) >= EMPTY} == set()


def test_reed_lines_kept_apart_from_relay_line(envelopes: dict[str, bd.Shape]) -> None:
    reed = [wire.name for wire in enc.WIRES if wire.group.startswith("reed")]
    relay = [wire.name for wire in enc.WIRES if wire.group == "relay_line"]
    assert len(reed) == 6 and len(relay) == 5
    too_close = {
        (first, second): round(distance, 2)
        for first in reed
        for second in relay
        if (distance := envelopes[f"wire_{first}"].distance_to(envelopes[f"wire_{second}"])) < enc.LINE_SEPARATION_MM
    }
    assert too_close == {}


@pytest.mark.parametrize("wire", enc.WIRES, ids=lambda wire: wire.name)
def test_wire_bend_radius_not_below_minimum(wire: enc.Wire) -> None:
    # Measured on the built path: every arc is at least the minimum radius for this kind of wire.
    minimum = enc.MIN_BEND_RATIO[wire.kind] * wire.diameter
    arcs = [edge for edge in enc.wire_path(wire).edges() if edge.geom_type == bd.GeomType.CIRCLE]
    assert all(arc.radius >= minimum - 1e-6 for arc in arcs)


def routed_length(envelope: bd.Shape, wire: enc.Wire) -> float:
    """Length of a wire measured on its swept envelope: volume over cross-section."""
    return envelope.volume / (math.pi * wire.diameter ** 2 / 4)


def test_cut_table_covers_the_measured_routes(envelopes: dict[str, bd.Shape]) -> None:
    # The table in dimensions.md is what gets cut: each length covers the route measured in the model plus 10 %.
    text = DIMENSIONS_MD.read_text(encoding="utf-8")
    table = {name: float(cut) for name, cut in re.findall(r"^\| `(relay_\w+)` \|[^|\n]*\|[^|\n]*\| (\d+) \|", text, re.M)}
    hookups = [wire for wire in enc.WIRES if wire.kind == "hookup"]
    assert set(table) == {wire.name for wire in hookups}
    short = {
        wire.name: (table[wire.name], round(route, 1))
        for wire in hookups
        if table[wire.name] < (route := routed_length(envelopes[f"wire_{wire.name}"], wire)) * (1 + enc.MIN_SLACK_RATIO)
    }
    assert short == {}
    assert all(table[wire.name] == wire.cut_length for wire in hookups)
    # Cores: the jacket comes off far enough for the longest core route with slack, its ferrule and barrel.
    strip = re.search(r"Оболонку зняти на (\d+) мм", text)
    assert strip is not None and float(strip[1]) == enc.JACKET_STRIP_MM
    longest = max(routed_length(envelopes[f"wire_{w.name}"], w) for w in enc.WIRES if w.kind == "core")
    assert enc.JACKET_STRIP_MM >= longest * (1 + enc.MIN_SLACK_RATIO) + enc.FERRULE_COLLAR + enc.FERRULE_BARREL
    core = re.search(r"жили зачистити на (\d+) мм", text)
    assert core is not None and float(core[1]) == enc.CORE_STRIP_MM == enc.FERRULE_BARREL


@pytest.mark.parametrize("wire", [w for w in enc.WIRES if w.kind == "core"], ids=lambda wire: wire.name)
def test_core_ends_in_a_ferrule_straight_out_of_its_terminal(wire: enc.Wire, envelopes: dict[str, bd.Shape]) -> None:
    cable, pin = wire.name.removeprefix("core_").rsplit("_", 1)
    terminal = envelopes[f"kf301_{cable}"].bounding_box()
    ferrule = envelopes[f"ferrule_{cable}_{pin}"].bounding_box()
    # The rigid collar stands straight out of the terminal at its own screw.
    assert ferrule.min.X == pytest.approx(terminal.max.X, abs=0.05)
    assert ferrule.size.X == pytest.approx(enc.FERRULE_COLLAR, abs=0.05)
    assert (ferrule.min.Y + ferrule.max.Y) / 2 == pytest.approx(enc.hole_xy(enc.TERMINAL_PINS[cable][pin])[1], abs=0.05)
    # The core enters the collar along its axis, and bends only before it.
    path = enc.wire_path(wire)
    end, tangent = path @ 1, path % 1
    assert abs(end.X - ferrule.max.X) <= 0.1
    assert abs(tangent.X) > 0.999
    assert enc.CORE_RUN >= 15.0


@pytest.mark.parametrize("pin", ["com", "no"])
def test_relay_wire_ends_in_a_ferrule_straight_out_of_the_module_terminal(pin: str, envelopes: dict[str, bd.Shape]) -> None:
    # COM and NO go under the screw of the module's terminal: a core as thick as the signal cable's, crimped into
    # the same ferrule, not 28AWG.
    wire = next(w for w in enc.WIRES if w.name == f"relay_{pin}")
    assert wire.diameter == enc.RELAY_LINE_D == enc.CORE_D
    ferrule = envelopes[f"ferrule_module_{pin}"].bounding_box()
    assert ferrule.min.X == pytest.approx(enc.RELAY_X1, abs=0.05)
    assert ferrule.size.X == pytest.approx(enc.FERRULE_COLLAR, abs=0.05)
    assert (ferrule.min.Y + ferrule.max.Y) / 2 == pytest.approx(enc.RELAY_TERMINAL_Y[pin], abs=0.05)
    # The wire enters the collar along its axis and bends only before it.
    path = enc.wire_path(wire)
    end, tangent = path @ 1, path % 1
    assert abs(end.X - ferrule.max.X) <= 0.1
    assert abs(tangent.X) > 0.999
    assert wire.points[-2][0] - wire.bend_radius >= ferrule.max.X - 0.01


def test_every_hookup_wire_has_a_cut_length() -> None:
    assert all(wire.cut_length is not None for wire in enc.WIRES if wire.kind == "hookup")


# USB-C socket in the wall


@pytest.mark.parametrize("shell", enc.USB_PLUG_SHELL_RANGE, ids=["short_shell", "long_shell"])
@pytest.mark.parametrize("shift", [0.0, enc.USB_BACKSTOP_GAP], ids=["socket_in_place", "socket_on_backstop"])
def test_usb_plug_seats_on_the_socket_not_on_plastic(shell: float, shift: float, base: bd.Part, lid: bd.Part) -> None:
    overmold, metal = enc.usb_plug_boxes(shell_length=shell, socket_shift=shift)
    # Fully inserted: the shell goes the mating depth into the socket, wherever the socket sits.
    face = enc.USB_SOCKET.x0 + shift
    assert metal.x1 == pytest.approx(face)
    assert shell - (metal.x1 - metal.x0) == pytest.approx(enc.USB_MATING_DEPTH)
    # The overmold never touches the plastic, so the plug seats on the socket.
    # With the shortest shell no metal shows outside the socket.
    plug = overmold.solid() if metal.x1 - metal.x0 < 1e-6 else overmold.solid() + metal.solid()
    assert overlap(base, plug) < EMPTY
    assert overlap(lid, plug) < EMPTY
    # A margin for overmolds a little larger than the estimate.
    assert base.distance_to(overmold.solid()) >= 0.3


def test_usb_opening_lets_larger_overmolds_through() -> None:
    assert enc.USB_OPENING_CLEARANCE >= 1.0


def test_usb_opening_centred_on_socket(base: bd.Part) -> None:
    # Measured in the outer skin of the left wall, where only the opening goes through.
    skin = enc.Box(0.1, enc.GROOVE_SKIN - 0.1, enc.USB_SOCKET.y0 - 10, enc.USB_SOCKET.y1 + 10, enc.BACK, enc.BASE_Z - 0.5)
    hole = skin.solid() - base
    assert hole is not None and hole.volume > EMPTY
    box = hole.bounding_box()
    socket_y = (enc.USB_SOCKET.y0 + enc.USB_SOCKET.y1) / 2
    socket_z = (enc.USB_SOCKET.z0 + enc.USB_SOCKET.z1) / 2
    width, thickness, _ = enc.USB_PLUG
    clearance = enc.USB_OPENING_CLEARANCE
    assert (box.min.Y + box.max.Y) / 2 == pytest.approx(socket_y, abs=0.05)
    assert box.min.Z + thickness / 2 + clearance == pytest.approx(socket_z, abs=0.05)
    assert box.size.Y == pytest.approx(width + 2 * clearance, abs=0.05)
    assert box.size.Z >= thickness + 2 * clearance
    # It opens in the left wall, sideways as the box hangs.
    opening = enc.usb_opening()
    assert opening.x0 < 0 < opening.x1


def test_board_held_near_usb_edge(base: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    board = envelopes["board"].bounding_box()
    assert board.min.X < enc.USB_WALL
    held = enc.board_retention()
    assert len(held) == 2
    for groove in held.values():
        # The USB-C edge sits in the groove, within the set distance of that edge.
        assert groove.x0 - board.min.X <= enc.RETENTION_MAX_DISTANCE_MM
        assert board.min.X - groove.x0 == pytest.approx(enc.GROOVE_CLEARANCE)
        # Plastic above and below the edge: it can neither lift nor drop.
        # (over the clearance the roof peaks to half the clearance higher, so that no ceiling prints flat)
        above = enc.Box(groove.x0, board.min.X, groove.y0, groove.y1,
                        enc.BOARD_TOP + enc.GROOVE_ROOF_GAP + enc.GROOVE_CLEARANCE / 2, enc.BOARD_TOP + 2.0)
        below = enc.Box(groove.x0, enc.USB_WALL, groove.y0, groove.y1, enc.STANDOFF_TOP - 1.5, enc.STANDOFF_TOP - enc.GROOVE_ROOF_GAP)
        assert solid_in(base, above) == pytest.approx(above.volume, rel=1e-3)
        assert solid_in(base, below) == pytest.approx(below.volume, rel=1e-3)
    # Together the two stretches hold most of the edge; the opening takes the rest.
    assert sum(g.y1 - g.y0 for g in held.values()) >= 0.6 * enc.BOARD_W


def test_board_goes_in_beside_its_place_and_sits_on_its_screws(base: bd.Part) -> None:
    parts = enc.board_assembly()
    offset = enc.BOARD_INSERT_OFFSET_MM
    # Lowered from the open front beside its place: nothing of the base in the way down to the standoffs.
    for name, part in parts.items():
        box = part.bounding_box()
        drop = enc.Box(box.min.X + offset, box.max.X + offset, box.min.Y, box.max.Y, box.min.Z, enc.BASE_Z + 1.0)
        assert solid_in(base, drop) < EMPTY, name
    # Slid left, it is placed by its two screws, not by the groove: across the play of the screws in their
    # holes the edge moves freely, with the full roof gap, up to the groove clearance.
    screw = enc.SCREWS["board"]
    play = (screw.clearance_hole - screw.diameter) / 2
    assert 0.0 < play < enc.GROOVE_CLEARANCE
    plate = parts["board"]
    for shift in (offset, 0.0, -play, -enc.GROOVE_CLEARANCE + 0.02):
        assert overlap(base, bd.Pos(shift, 0, 0) * plate) < EMPTY, shift
    # Measured: wherever the screws put it, the edge in the groove keeps the full roof gap on every side.
    edge = plate & enc.Box(-1.0, enc.USB_WALL, enc.BOARD_Y0 - 1.0, enc.BOARD_Y1 + 1.0, 0.0, enc.BASE_Z).solid()
    for shift in (0.0, -play):
        assert (bd.Pos(shift, 0, 0) * edge).distance_to(base) >= enc.GROOVE_ROOF_GAP - 0.01, shift
    # Pushed on, it would meet the bottom of the groove: that is a stop, not the place.
    assert overlap(base, bd.Pos(-(enc.GROOVE_CLEARANCE + enc.GROOVE_TAPER) - 0.1, 0, 0) * plate) > EMPTY


def test_socket_led_and_boot_follow_the_xiao() -> None:
    xiao, socket = enc.XIAO_BOX, enc.USB_SOCKET
    # Measuring the XIAO on its headers moves the socket, the LED and BOOT with it: offsets from the Seeed board.
    assert (socket.y0 + socket.y1) / 2 - (xiao.y0 + xiao.y1) / 2 == pytest.approx(enc.KICAD_USB_Y - enc.KICAD_XIAO_CENTRE[1])
    assert xiao.x0 - socket.x0 == pytest.approx(enc.USB_SOCKET_OVERHANG)
    assert enc.USB_SOCKET_OVERHANG == pytest.approx(enc.KICAD_USB_FRONT - enc.KICAD_XIAO_USB_END)
    assert socket.z0 == pytest.approx(enc.XIAO_TOP)
    for box in (enc.LED_BOX, enc.BOOT_BOX, enc.XIAO_ANTENNA):
        assert box.z0 == pytest.approx(enc.XIAO_TOP)
        assert xiao.x0 <= box.x0 and box.x1 <= xiao.x1 and xiao.y0 <= box.y0 and box.y1 <= xiao.y1
    if not enc.XIAO_MEASURED:
        # Unmeasured: the XIAO centred on its header rows M and U, rows 1 to 7.
        assert enc.XIAO_CENTRE_BX == pytest.approx((enc.hole("M1")[0] + enc.hole("U1")[0]) / 2, abs=0.005)
        assert enc.XIAO_USB_END_BY == pytest.approx((enc.hole("M1")[1] + enc.hole("M7")[1]) / 2 - enc.XIAO_L / 2, abs=0.005)


def test_usb_backstop_and_hold_down_present_and_clear(lid: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    socket = enc.USB_SOCKET
    holders = enc.usb_socket_holders()
    # Measured on the lid: the backstop stands behind the socket shell, the pad above it, each across a gap.
    behind = enc.Box(socket.x1, socket.x1 + 5.0, socket.y0, socket.y1, socket.z0, socket.z1)
    over = enc.Box(socket.x0 + 1.0, socket.x1, socket.y0, socket.y1, socket.z1, socket.z1 + 3.0)
    assert bounds_of(lid, behind).min.X - socket.x1 == pytest.approx(enc.USB_BACKSTOP_GAP, abs=0.01)
    assert bounds_of(lid, over).min.Z - socket.z1 == pytest.approx(enc.USB_HOLD_DOWN_GAP, abs=0.01)
    # The backstop allows the play of the lid and of the board screws, plus the uncertainty of the socket's place:
    # none once the XIAO is measured, 0.3 mm for a build that is not. The pad above needs no play: the lid sits
    # on the rim and the board on its standoffs.
    screw = enc.SCREWS["board"]
    play = enc.LID_CLEARANCE + (screw.clearance_hole - screw.diameter) / 2
    assert enc.HOLDER_FIT_PLAY == pytest.approx(play)
    tolerance = 0.0 if enc.XIAO_MEASURED else 0.3
    assert enc.SOCKET_PLACE_TOLERANCE == pytest.approx(tolerance)
    assert enc.USB_BACKSTOP_GAP == pytest.approx(play + tolerance)
    assert enc.USB_HOLD_DOWN_GAP == pytest.approx(0.2 + tolerance)
    for box in holders.values():
        assert solid_in(lid, box) >= 0.9 * box.volume
    # Clear of the antenna zone, the LED light and the BOOT pin; the lid web to the openings is 3 perimeters.
    led, button = enc.LED_BOX, enc.BOOT_BOX
    keep_clear = {
        "antenna": enc.antenna_zone(external_antenna=True)["builtin"].solid(),
        "led_light": enc.Box(led.x0, led.x1, led.y0, led.y1, led.z1, enc.OUTER_Z).solid(),
        "boot_pin": rod_along_z(
            (button.x0 + button.x1) / 2, (button.y0 + button.y1) / 2, button.z1, enc.OUTER_Z, enc.BOOT_TOOL_MM
        ),
    }
    hits = {
        (holder, zone)
        for holder, box in holders.items()
        for zone, shape in keep_clear.items()
        if overlap(box.solid(), shape) >= EMPTY
    }
    assert hits == set()
    for holder in holders.values():
        for opening in (enc.led_window(), enc.boot_hole()):
            assert holder.solid().distance_to(opening.solid()) >= enc.LID_WEB_MIN_MM - 1e-6
    # They do not press on any part but the socket they hold.
    touching = {name for name, envelope in envelopes.items() for box in holders.values() if overlap(envelope, box.solid()) >= EMPTY}
    assert touching == set()


@pytest.mark.parametrize("dx", [-1, 0, 1])
@pytest.mark.parametrize("dy", [-1, 0, 1])
def test_lid_shifted_by_its_play_closes_without_touching_the_socket(dx: int, dy: int, lid: bd.Part) -> None:
    # The lid shifted by the full play of the lid and the board screws, lowered from above onto the rim.
    play = enc.HOLDER_FIT_PLAY
    socket = enc.USB_SOCKET.solid()
    for lift in (6.0, 3.0, 1.0, 0.0):
        moved = bd.Pos(dx * play, dy * play, lift) * lid
        assert overlap(moved, socket) < EMPTY, (dx, dy, lift)


def test_holders_have_a_lead_in(lid: bd.Part) -> None:
    # The lower edges of both blocks are chamfered, so a lid that comes down off centre slides into place.
    lead = enc.HOLDER_LEAD_IN
    assert lead >= 0.5
    for name, box in enc.usb_socket_holders().items():
        corner = enc.Box(box.x0, box.x0 + lead / 2, box.y0, box.y1, box.z0, box.z0 + lead / 2)
        assert solid_in(lid, corner) < 0.2 * corner.volume, name


VARIANT_SOURCE = Path(enc.__file__).read_text(encoding="utf-8")


def variant(xiao_pcb: float):
    """The model with another XIAO board thickness, loaded as a separate module."""
    source = VARIANT_SOURCE.replace("\nXIAO_PCB = 1.6", f"\nXIAO_PCB = {xiao_pcb}", 1)
    assert f"XIAO_PCB = {xiao_pcb}" in source
    name = f"enclosure_pcb_{str(xiao_pcb).replace('.', '_')}"
    spec = importlib.util.spec_from_loader(name, loader=None, origin=enc.__file__)
    module = importlib.util.module_from_spec(spec)
    module.__file__ = enc.__file__
    sys.modules[name] = module
    exec(compile(source, enc.__file__, "exec"), module.__dict__)
    return module


@pytest.mark.parametrize("xiao_pcb", [1.2, 1.6])
def test_usb_fits_for_either_xiao_board_thickness(xiao_pcb: float) -> None:
    m = variant(xiao_pcb)
    assert m.XIAO_PCB == xiao_pcb
    base_part, lid_part = m.build_base(), m.build_lid()
    socket = m.USB_SOCKET
    for shell in m.USB_PLUG_SHELL_RANGE:
        for shift in (0.0, m.USB_BACKSTOP_GAP):
            overmold, metal = m.usb_plug_boxes(shell_length=shell, socket_shift=shift)
            assert base_part.distance_to(overmold.solid()) >= 0.3, (shell, shift)
            assert overlap(lid_part, overmold.solid()) < EMPTY
    # The backstop face below its lead-in covers 0.8 mm of the socket's back, the pad sits above it, neither touches it.
    backstop, hold_down = m.usb_socket_holders()["backstop"], m.usb_socket_holders()["hold_down"]
    assert min(backstop.z1, socket.z1) - max(backstop.z0 + m.HOLDER_LEAD_IN, socket.z0) >= 0.8
    assert hold_down.z0 - socket.z1 == pytest.approx(m.USB_HOLD_DOWN_GAP)
    assert overlap(lid_part, socket.solid()) < EMPTY


def test_hookup_wires_keep_away_from_lid_holders(envelopes: dict[str, bd.Shape]) -> None:
    holders = [box.solid() for box in enc.usb_socket_holders().values()]
    too_close = {
        wire.name: round(min(envelopes[f"wire_{wire.name}"].distance_to(h) for h in holders), 2)
        for wire in enc.WIRES
        if wire.kind == "hookup"
        and min(envelopes[f"wire_{wire.name}"].distance_to(h) for h in holders) < enc.HOLDER_WIRE_CLEARANCE_MM
    }
    assert too_close == {}


def test_relay_leads_clear_the_xiao_and_the_terminals(envelopes: dict[str, bd.Shape]) -> None:
    # IN crosses the XIAO 1.5 mm above its tallest part, room for header pins up to 1.8 mm above the board.
    xiao = enc.XIAO_BOX
    over_xiao = envelopes["wire_relay_in"] & enc.Box(xiao.x0, xiao.x1, xiao.y0, xiao.y1, 0.0, enc.BASE_Z).solid()
    assert over_xiao is not None and over_xiao.volume > EMPTY
    assert over_xiao.bounding_box().min.Z >= enc.XIAO_PARTS_TOP + 1.5 - 1e-6
    assert enc.XIAO_PARTS_TOP + 1.5 >= enc.XIAO_TOP + 1.8
    # NO keeps 1.5 mm off the OPEN terminal; COM and NO arrive at the module at one height.
    assert envelopes["wire_relay_no"].distance_to(envelopes["kf301_reed_open"]) >= 1.5
    wires = {wire.name: wire for wire in enc.WIRES}
    assert wires["relay_com"].points[-1][2] == pytest.approx(wires["relay_no"].points[-1][2])
    # GND comes off the board at S12, about 10 mm from the chip antenna.
    gnd = wires["relay_gnd"].points[0]
    assert (gnd[0], gnd[1]) == pytest.approx(enc.hole_xy("S12"))
    assert envelopes["wire_relay_gnd"].distance_to(enc.XIAO_ANTENNA.solid()) >= 9.0


@pytest.mark.parametrize("shell", enc.USB_PLUG_SHELL_RANGE, ids=["short_shell", "long_shell"])
@pytest.mark.parametrize("shift", [0.0, enc.USB_BACKSTOP_GAP], ids=["socket_in_place", "socket_on_backstop"])
def test_usb_cable_tied_behind_the_plug_never_round_it(shell: float, shift: float, base: bd.Part) -> None:
    # Floors for the two design clearances: a millimetre off the overmold, 3 mm of free cable before the tie.
    assert enc.USB_ARM_CLEARANCE >= 1.0 and enc.USB_CABLE_FREE_MM >= 3.0
    overmold, _ = enc.usb_plug_boxes(shell_length=shell, socket_shift=shift)
    plug = overmold.solid()
    saddle = enc.usb_cable_saddle()
    # Nothing outside the left wall presses on the plug: all plastic there keeps clear of the overmold.
    outside = base & enc.Box(-80.0, -0.01, -20.0, enc.OUTER_Y + 20.0, -1.0, enc.BASE_Z + 1.0).solid()
    assert outside is not None and outside.volume > EMPTY
    assert outside.distance_to(plug) >= enc.USB_ARM_CLEARANCE - 0.01
    # The tie and the saddle hold the flexible cable past the boot, with free cable in between.
    at_cable = outside & enc.Box(-80.0, 0.0, overmold.y0, overmold.y1, overmold.z0, overmold.z1).solid()
    assert at_cable is not None and at_cable.distance_to(plug) >= enc.USB_CABLE_FREE_MM - 0.01
    assert saddle.tie_loop.solid().distance_to(plug) >= enc.USB_CABLE_FREE_MM - 0.01
    assert overlap(saddle.tie_loop.solid(), plug) < EMPTY
    # A plug with its boot up to USB_PLUG_MAX_LENGTH long also fits before the saddle.
    assert enc.USB_PLUG_MAX_LENGTH >= 32.0
    long_plug, _ = enc.usb_plug_boxes(shell_length=shell, socket_shift=shift, length=enc.USB_PLUG_MAX_LENGTH)
    assert at_cable.distance_to(long_plug.solid()) >= enc.USB_CABLE_FREE_MM - 0.01
    assert saddle.tie_loop.solid().distance_to(long_plug.solid()) >= enc.USB_CABLE_FREE_MM - 0.01


def test_usb_cable_saddle_carries_the_cable(base: bd.Part) -> None:
    saddle = enc.usb_cable_saddle()
    cable_y, cable_z = enc.USB_SOCKET_Y, enc.USB_AXIS_Z
    bottom = cable_y - enc.USB_CABLE_D / 2
    # The cable lies on the cradle as it hangs: the cradle top meets its underside, and does not lift it.
    probe = enc.Box(saddle.cradle.x0 + 0.1, saddle.cradle.x1 - 0.1, bottom - 3.0, bottom + 3.0, cable_z - 1.0, cable_z + 1.0)
    top = bounds_of(base, probe).max.Y
    assert 0.0 <= bottom - top <= 0.3
    # The cable passes from the boot over the cradle without touching plastic.
    overmold, _ = enc.usb_plug_boxes(shell_length=enc.USB_PLUG_SHELL_RANGE[1], socket_shift=0.0)
    cable = rod_along_x(cable_y, cable_z, saddle.cradle.x0 - 5.0, overmold.x0, enc.USB_CABLE_D)
    assert overlap(base, cable) < EMPTY
    # Two open holes through the cradle, one each side of the cable, for a tie round cable and cradle.
    for tie_hole in saddle.tie_holes:
        assert solid_in(base, tie_hole) < EMPTY
        assert tie_hole.y0 <= saddle.cradle.y0 and tie_hole.y1 >= saddle.cradle.y1
        assert saddle.cradle.x0 < tie_hole.x0 and tie_hole.x1 < saddle.cradle.x1
        assert tie_hole.x1 - tie_hole.x0 >= enc.TIE_WIDTH_MM + 0.4
        assert tie_hole.z1 - tie_hole.z0 >= enc.TIE_THICKNESS_MM + 0.4
    below, above = sorted(saddle.tie_holes, key=lambda h: h.z0)
    assert below.z1 <= cable_z - enc.USB_CABLE_D / 2 and above.z0 >= cable_z + enc.USB_CABLE_D / 2
    assert solid_in(base, saddle.cradle) >= 0.7 * saddle.cradle.volume


# Access from outside and with the lid off


@pytest.mark.parametrize("name", list(ENTRY_TEXT))
def test_terminals_reachable_from_above_without_lid(
    name: str, base: bd.Part, envelopes: dict[str, bd.Shape]
) -> None:
    terminal = enc.TERMINALS[name]
    column = enc.Box(terminal.x0, terminal.x1, terminal.y0, terminal.y1, terminal.z1, enc.BASE_Z + 20.0)
    assert solid_in(base, column) < EMPTY
    hits = {other for other, envelope in envelopes.items() if overlap(envelope, column.solid()) >= EMPTY}
    assert hits == set()


def test_led_window_above_led(base: bd.Part, lid: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    led, window = enc.LED_BOX, enc.led_window()
    assert window.x0 <= led.x0 and led.x1 <= window.x1
    assert window.y0 <= led.y0 and led.y1 <= window.y1
    light = enc.Box(led.x0, led.x1, led.y0, led.y1, led.z1, enc.OUTER_Z + 1.0)
    assert solid_in(lid, light) < EMPTY
    assert solid_in(base, light) < EMPTY
    hits = {name for name, envelope in envelopes.items() if name != "xiao" and overlap(envelope, light.solid()) >= EMPTY}
    assert hits == set()
    # Three perimeters of lid between the window and the BOOT hole.
    assert window.solid().distance_to(enc.boot_hole().solid()) >= enc.LID_WEB_MIN_MM - 1e-6


def test_boot_hole_above_button(base: bd.Part, lid: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    button, hole = enc.BOOT_BOX, enc.boot_hole()
    centre_x, centre_y = (button.x0 + button.x1) / 2, (button.y0 + button.y1) / 2
    assert hole.x0 < centre_x < hole.x1 and hole.y0 < centre_y < hole.y1
    tool = enc.BOOT_TOOL_MM
    assert hole.x1 - hole.x0 >= tool and hole.y1 - hole.y0 >= tool
    # A pin of the tool's diameter reaches the button straight down through the closed lid.
    pin = rod_along_z(centre_x, centre_y, button.z1, enc.OUTER_Z + 1.0, tool)
    assert overlap(lid, pin) < EMPTY
    assert overlap(base, pin) < EMPTY
    hits = {name for name, envelope in envelopes.items() if name != "xiao" and overlap(envelope, pin) >= EMPTY}
    assert hits == set()


def test_boot_cap_plugs_the_boot_hole(lid: bd.Part) -> None:
    cap = enc.boot_cap_in_place()
    hole = enc.boot_hole()
    # The stem goes into the hole with a little clearance and does not reach the button; the flange covers it.
    assert overlap(cap, lid) < EMPTY
    stem = cap & enc.Box(hole.x0 - 1, hole.x1 + 1, hole.y0 - 1, hole.y1 + 1, enc.BASE_Z - 5.0, enc.OUTER_Z).solid()
    box = stem.bounding_box()
    assert 0.05 <= box.min.X - hole.x0 <= 0.2 and 0.05 <= hole.x1 - box.max.X <= 0.2
    assert box.min.Z > enc.BOOT_BOX.z1 + 5.0
    flange = (cap & enc.Box(hole.x0 - 5, hole.x1 + 5, hole.y0 - 5, hole.y1 + 5, enc.OUTER_Z, enc.OUTER_Z + 5).solid()).bounding_box()
    assert flange.min.Z == pytest.approx(enc.OUTER_Z)
    assert flange.size.X >= (hole.x1 - hole.x0) + 2.0 and flange.size.Y >= (hole.y1 - hole.y0) + 2.0


def test_sticker_pad_is_flat_and_large_enough(lid: bd.Part) -> None:
    pad = enc.sticker_pad()
    min_x, min_y = enc.MIN_STICKER_MM
    assert pad.x1 - pad.x0 >= min_x
    assert pad.y1 - pad.y0 >= min_y
    assert pad.z1 == pytest.approx(enc.OUTER_Z)
    skin = enc.Box(pad.x0, pad.x1, pad.y0, pad.y1, enc.OUTER_Z - enc.LID_PLATE, enc.OUTER_Z)
    assert solid_in(lid, skin) == pytest.approx(skin.volume, rel=1e-4)
    above = enc.Box(pad.x0, pad.x1, pad.y0, pad.y1, enc.OUTER_Z, enc.OUTER_Z + 5.0)
    assert solid_in(lid, above) < EMPTY


def test_entry_labels_debossed_next_to_their_entries(base: bd.Part) -> None:
    labels = enc.entry_labels()
    entries = enc.cable_entries()
    assert {name: label.text for name, label in labels.items()} == ENTRY_TEXT
    assert enc.LABEL_FONT_PATH.is_file()
    # Cut into the outer face of the right wall: nothing stands out of it.
    assert base.bounding_box().max.X <= enc.OUTER_X + 1e-6
    voids = {}
    for name, label in labels.items():
        box = label.box
        skin = enc.Box(enc.OUTER_X - 1.0, enc.OUTER_X - 0.01, box.y0 - 0.5, box.y1 + 0.5, box.z0 - 0.5, box.z1 + 0.5)
        void = skin.solid() - base
        assert void is not None and void.volume > EMPTY
        found = voids[name] = void.bounding_box()
        assert 0.4 <= enc.OUTER_X - found.min.X <= 0.6
        # Letters about 5 mm high, beside their own entry and nearer to it than to any other.
        assert found.size.Y >= enc.LABEL_HEIGHT_MM - 0.3
        centre_y = (found.min.Y + found.max.Y) / 2
        assert min(entries, key=lambda other: abs(entries[other].y - centre_y)) == name
        hole_edge = entries[name].y + entries[name].diameter / 2
        assert 0.0 < found.min.Y - hole_edge <= enc.LABEL_MAX_DISTANCE_MM
        assert 0.0 < found.min.Z and found.max.Z < enc.BASE_Z
    for first, second in combinations(voids.values(), 2):
        assert first.max.Y < second.min.Y or second.max.Y < first.min.Y
    # Nothing raised on the floor of the base: no up-facing face just above it but the bottoms of pilot holes.
    floor = enc.Box(enc.USB_WALL, enc.INNER_X1, enc.WALL, enc.OUTER_Y - enc.WALL, enc.BACK, enc.BACK + 0.5)
    pilots = [(x, y) for screw in enc.SCREWS.values() for x, y in screw.points]
    raised = [
        f for f in base.faces()
        if f.normal_at().Z > 0.999 and enc.BACK + 0.1 < f.center().Z < enc.BACK + 1.5
        and floor.x0 < f.center().X < floor.x1 and floor.y0 < f.center().Y < floor.y1
        and min(math.dist((f.center().X, f.center().Y), p) for p in pilots) > 0.5
    ]
    assert raised == []


# Mounting, screws, drain, antenna


def test_back_tape_area_not_below_minimum(base: bd.Part) -> None:
    assert enc.back_tape_area_mm2(base) >= enc.MIN_TAPE_AREA_MM2


@pytest.mark.parametrize("external", [False, True], ids=["builtin", "external"])
def test_two_screw_holes_in_back_wall_clear_of_parts(external: bool, base: bd.Part, request: pytest.FixtureRequest) -> None:
    envelopes: dict[str, bd.Shape] = request.getfixturevalue("envelopes_external" if external else "envelopes")
    if external:
        envelopes = {**envelopes, "pigtail_coil": enc.pigtail_coil_zone().solid()}
    holes = enc.screw_holes()
    assert len(holes) == 2
    for hole in holes.values():
        assert hole.diameter >= enc.MOUNT_SCREW_HOLE_MM
        assert overlap(base, rod_along_z(hole.x, hole.y, -1.0, enc.MOUNT_PAD_TOP + 1.0, hole.diameter)) < EMPTY
        # Room for the head and a screwdriver from the open front down to the pad.
        column = rod_along_z(hole.x, hole.y, enc.MOUNT_PAD_TOP, enc.BASE_Z + 20.0, enc.MOUNT_TOOL_CLEARANCE_MM)
        assert overlap(base, column) < EMPTY
        hits = {other for other, envelope in envelopes.items() if overlap(envelope, column) >= EMPTY}
        assert hits == set()
    first, second = holes.values()
    assert math.dist((first.x, first.y), (second.x, second.y)) >= 0.5 * enc.OUTER_Y


@pytest.mark.parametrize("kind", ["board", "relay", "lid"])
def test_screw_shank_passes_its_hole_and_the_head_does_not(kind: str) -> None:
    screw = enc.SCREWS[kind]
    assert screw.diameter < screw.clearance_hole < screw.head


@pytest.mark.parametrize("kind", ["board", "relay"])
def test_screw_heads_and_screwdriver_have_room(kind: str, base: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    screw = enc.SCREWS[kind]
    own = f"{kind}_screw_"
    assert sum(name.startswith(own) for name in envelopes) == len(screw.points)
    for x, y in screw.points:
        # From the clamped part up past the open front: room for the head and a screwdriver no wider than it.
        column = rod_along_z(x, y, screw.top_z + screw.clamped + 0.01, enc.BASE_Z + 20.0, screw.head + enc.SCREWDRIVER_EXTRA_MM)
        assert overlap(base, column) < EMPTY
        hits = {name for name, envelope in envelopes.items() if not name.startswith(own) and overlap(envelope, column) >= EMPTY}
        assert hits == set(), (x, y)


def test_lid_screw_pilot_is_stepped_and_chamfered(base: bd.Part) -> None:
    screw = enc.SCREWS["lid"]
    # 2.2 to 2.3 mm for a 3 mm screw, with a lead-in at the top of the boss so the first layers do not split.
    assert 2.2 <= screw.pilot <= 2.3
    assert screw.entry > screw.diameter and screw.entry_depth >= 1.0
    for x, y in screw.points:
        top = screw.top_z
        lead_in = rod_along_z(x, y, top - screw.entry_depth + 0.05, top + 0.5, screw.entry)
        assert overlap(base, lead_in) < EMPTY
        ring = rod_along_z(x, y, top - screw.pilot_depth + 0.5, top - screw.entry_depth - 0.6, screw.entry) - rod_along_z(
            x, y, top - screw.pilot_depth, top, screw.pilot + 0.05
        )
        assert overlap(base, ring) == pytest.approx(ring.volume, rel=1e-3)
        # The chamfer opens the lead-in wider still at the very top.
        assert overlap(base, rod_along_z(x, y, top - 0.1, top + 0.5, screw.entry + 0.6)) < EMPTY


@pytest.mark.parametrize("kind", ["board", "relay", "lid"])
def test_screws_do_not_bottom_out_or_pull_through(kind: str, base: bd.Part) -> None:
    screw = enc.SCREWS[kind]
    # The thread past the clamped part fits the pilot hole with room to spare.
    assert screw.length - screw.clamped <= screw.pilot_depth - 0.5
    # The head is wider than the hole in the clamped part.
    assert screw.head > screw.clearance_hole
    for x, y in screw.points:
        top = screw.top_z
        pilot = rod_along_z(x, y, top - screw.pilot_depth, top + 0.5, screw.pilot)
        assert overlap(base, pilot) < EMPTY
        # Solid plastic under the pilot, so the tip never pushes on the taped back.
        under = rod_along_z(x, y, enc.BACK, top - screw.pilot_depth - 0.05, screw.pilot)
        assert overlap(base, under) == pytest.approx(under.volume, rel=1e-3)


def test_every_stretch_of_the_floor_edge_drains(base: bd.Part) -> None:
    drains = enc.drain_openings()
    for drain in drains.values():
        assert drain.diameter >= enc.MIN_DRAIN_MM
        assert overlap(base, rod_along_y(drain.x, drain.z, -1.0, enc.WALL, drain.diameter)) < EMPTY
        # Through the bottom wall, its lower edge flush with the back wall, where water running down collects.
        assert drain.z - drain.diameter / 2 == pytest.approx(enc.BACK, abs=0.05)
    # Along the whole inner edge of the bottom wall: every stretch between bosses and pads that dam it has a drain.
    strip = enc.Box(enc.USB_WALL, enc.INNER_X1, enc.WALL + 0.05, enc.WALL + 1.0, enc.BACK + 0.05, enc.BACK + 1.0)
    dams = base & strip.solid()
    blocked = sorted((solid.bounding_box().min.X, solid.bounding_box().max.X) for solid in dams.solids()) if dams else []
    stretches, x = [], strip.x0
    for x0, x1 in blocked:
        if x0 - x > 0.5:
            stretches.append((x, x0))
        x = max(x, x1)
    if strip.x1 - x > 0.5:
        stretches.append((x, strip.x1))
    assert stretches
    undrained = [(round(a, 1), round(b, 1)) for a, b in stretches if not any(a < d.x < b for d in drains.values())]
    assert undrained == []


@pytest.mark.parametrize("external", [False, True], ids=["builtin", "external"])
def test_antenna_zone_is_clear(external: bool, base: bd.Part, lid: bd.Part) -> None:
    zones = enc.antenna_zone(external_antenna=external)
    assert set(zones) == ({"builtin", "external"} if external else {"builtin"})
    # The zone covers the ceramic antenna of the XIAO with a margin, and reaches down to the board,
    # so a wire beside the antenna and below its top counts too.
    builtin, antenna = zones["builtin"], enc.XIAO_ANTENNA
    margin = enc.BUILTIN_ANTENNA_MARGIN
    assert builtin.x0 <= antenna.x0 - margin and antenna.x1 + margin <= builtin.x1
    assert builtin.y0 <= antenna.y0 - margin and antenna.y1 + margin <= builtin.y1
    assert builtin.z0 <= enc.BOARD_TOP + 1e-6
    envelopes = enc.component_envelopes(external_antenna=external)
    for zone_name, zone in zones.items():
        allowed = enc.ANTENNA_ZONE_OWNERS[zone_name]
        hits = {
            name: round(volume, 3)
            for name, shape in {"base": base, "lid": lid, **envelopes}.items()
            if name not in allowed and (volume := overlap(shape, zone.solid())) >= EMPTY
        }
        assert hits == {}, zone_name
    if external:
        # Room under the lid for the spare length of a 100-150 mm pigtail, outside both keep-outs.
        coil = enc.pigtail_coil_zone()
        loop = 2 * enc.MIN_BEND_RATIO["coax"] * enc.COAX_D + 2 * enc.COAX_D
        assert min(coil.x1 - coil.x0, coil.y1 - coil.y0) >= loop
        assert coil.z1 - coil.z0 >= 2 * enc.COAX_D
        assert all(overlap(coil.solid(), zone.solid()) < EMPTY for zone in zones.values())
        hits = {
            name for name, shape in {"base": base, "lid": lid, **envelopes}.items()
            if name != "wire_antenna_cable" and overlap(shape, coil.solid()) >= EMPTY
        }
        assert hits == set()


# Vents (model option)


def test_vents_open_low_and_high_and_keep_water_out(base: bd.Part, base_vented: bd.Part) -> None:
    assert enc.VENTS is False
    assert len(base_vented.solids()) == 1 and base_vented.is_valid
    vents = enc.vent_slots()
    assert {vent.kind for vent in vents.values()} == {"low", "high"}
    keep_away = {
        **{f"entry_{n}": rod_along_x(e.y, e.z, enc.INNER_X1 - 1, enc.OUTER_X + 1, e.diameter) for n, e in enc.cable_entries().items()},
        "usb_opening": enc.usb_opening().solid(),
        "antenna": enc.antenna_zone(external_antenna=True)["builtin"].solid(),
    }
    for name, vent in vents.items():
        slot = vent.solid()
        assert overlap(base_vented, slot) < EMPTY, name
        assert overlap(base, slot) > EMPTY, name
        assert all(slot.distance_to(shape) >= enc.VENT_KEEP_AWAY_MM - 1e-6 for shape in keep_away.values()), name
        box = slot.bounding_box()
        assert box.max.Z <= enc.BASE_Z - enc.LID_LIP_DEPTH - 0.5
        if vent.kind == "low":
            # Through the bottom wall, facing down: water from above cannot reach it; 3 mm of wall to each drain.
            assert box.min.Y < 0.0 and box.max.Y <= enc.WALL + 0.5
            for drain in enc.drain_openings().values():
                hole = rod_along_y(drain.x, drain.z, -1.0, enc.WALL + 0.2, drain.diameter)
                assert slot.distance_to(hole) >= 3.0, name
        else:
            # High in the right wall, rising inwards: no level or falling line passes through the wall.
            assert box.min.Y > enc.OUTER_Y / 2 and box.min.X < enc.OUTER_X and box.max.X > enc.INNER_X1
            z = (box.min.Z + box.max.Z) / 2
            for i in range(11):
                y = box.min.Y + (box.max.Y - box.min.Y) * i / 10
                ray = rod_along_x(y, z, enc.INNER_X1 - 0.5, enc.OUTER_X + 0.5, 0.05)
                assert overlap(base_vented, ray) > 0.0, (name, y)
