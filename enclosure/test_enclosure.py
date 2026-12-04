"""Geometry checks for the printed enclosure of the gate controller.

Volumes and distances are measured on the real solids, never on bounding boxes.
Run: cad run --with-requirements enclosure/requirements.txt -m pytest enclosure -v
"""
import math
import re
from itertools import combinations
from pathlib import Path

import build123d as bd
import pytest

import enclosure as enc

EMPTY = 1e-3  # mm^3, below the noise of the boolean operations
BOARD_SVG = Path(__file__).resolve().parent.parent / "docs" / "device-board.svg"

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
    origin_x, origin_y, width = float(board[1]), float(board[2]), float(board[3])
    scale = width / enc.BOARD_W
    circles = [(float(cx), float(cy)) for cx, cy in re.findall(r'<circle cx="([\d.]+)" cy="([\d.]+)"', svg)]
    for name in ("A1", "M1", "U1", "B22", "U22"):
        bx, by = enc.hole(name)
        expected = (origin_x + scale * bx, origin_y + scale * by)
        assert min(math.dist(expected, circle) for circle in circles) < 0.02, name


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


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_cable_entry_not_smaller_than_cable_with_margin(name: str, base: bd.Part, lid: bd.Part) -> None:
    entry = enc.cable_entries()[name]
    needed = entry.cable_diameter + enc.ENTRY_MARGIN_MM
    passage = rod_along_x(entry.y, entry.z, enc.INNER_X1, enc.OUTER_X + 1.0, needed)
    assert overlap(base, passage) < EMPTY
    assert overlap(lid, passage) < EMPTY
    # The hole as built is at least that wide: plastic starts just outside the needed circle.
    ring = rod_along_x(entry.y, entry.z, enc.INNER_X1 + 0.1, enc.OUTER_X - 0.1, needed + 4.0)
    assert overlap(base, ring) > EMPTY


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_entry_straight_in_front_of_its_terminal(name: str) -> None:
    entry = enc.cable_entries()[name]
    terminal = enc.TERMINALS[name]
    # In the right wall, level with the middle of its own terminal, so the cable runs straight in.
    assert entry.y == pytest.approx((terminal.y0 + terminal.y1) / 2)
    cable = {wire.name: wire for wire in enc.WIRES}[f"cable_{name}"]
    assert all(point[1] == pytest.approx(entry.y) for point in cable.points)
    assert cable.points[0][0] > enc.OUTER_X > enc.INNER_X1 > cable.points[-1][0] > terminal.x1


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


@pytest.mark.parametrize("wire", [w for w in enc.WIRES if w.cut_length is not None], ids=lambda wire: wire.name)
def test_wire_cut_length_has_slack(wire: enc.Wire) -> None:
    # The wire is cut longer than its route, so no terminal, pin or solder joint takes a pull.
    assert wire.cut_length >= enc.wire_path(wire).length * (1 + enc.MIN_SLACK_RATIO)


def test_every_core_and_hookup_wire_has_a_cut_length() -> None:
    assert all(wire.cut_length is not None for wire in enc.WIRES if wire.kind in ("core", "hookup"))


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
        above = enc.Box(groove.x0, board.min.X, groove.y0, groove.y1, enc.BOARD_TOP + enc.GROOVE_ROOF_GAP, enc.BOARD_TOP + 2.0)
        below = enc.Box(groove.x0, enc.USB_WALL, groove.y0, groove.y1, enc.STANDOFF_TOP - 1.5, enc.STANDOFF_TOP - enc.GROOVE_ROOF_GAP)
        assert solid_in(base, above) == pytest.approx(above.volume, rel=1e-3)
        assert solid_in(base, below) == pytest.approx(below.volume, rel=1e-3)
    # Together the two stretches hold most of the edge; the opening takes the rest.
    assert sum(g.y1 - g.y0 for g in held.values()) >= 0.6 * enc.BOARD_W


def test_usb_backstop_and_hold_down_present_and_clear(lid: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    socket = enc.USB_SOCKET
    holders = enc.usb_socket_holders()
    # Measured on the lid: the backstop stands behind the socket shell, the pad above it, each across a gap.
    behind = enc.Box(socket.x1, socket.x1 + 5.0, socket.y0, socket.y1, socket.z0, socket.z1)
    over = enc.Box(socket.x0 + 1.0, socket.x1, socket.y0, socket.y1, socket.z1, socket.z1 + 3.0)
    assert bounds_of(lid, behind).min.X - socket.x1 == pytest.approx(enc.USB_BACKSTOP_GAP, abs=0.01)
    assert bounds_of(lid, over).min.Z - socket.z1 == pytest.approx(enc.USB_HOLD_DOWN_GAP, abs=0.01)
    assert enc.USB_BACKSTOP_GAP >= 0.5 and enc.USB_HOLD_DOWN_GAP >= 0.5
    for box in holders.values():
        assert solid_in(lid, box) == pytest.approx(box.volume, rel=1e-3)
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


def test_hookup_wires_keep_away_from_lid_holders(envelopes: dict[str, bd.Shape]) -> None:
    holders = [box.solid() for box in enc.usb_socket_holders().values()]
    too_close = {
        wire.name: round(min(envelopes[f"wire_{wire.name}"].distance_to(h) for h in holders), 2)
        for wire in enc.WIRES
        if wire.kind == "hookup"
        and min(envelopes[f"wire_{wire.name}"].distance_to(h) for h in holders) < enc.HOLDER_WIRE_CLEARANCE_MM
    }
    assert too_close == {}


def test_usb_cable_tie_point_outside_opening(base: bd.Part) -> None:
    support = enc.usb_cable_support()
    shelf = support.shelf
    overmold, _ = enc.usb_plug_boxes(shell_length=enc.USB_PLUG_SHELL_RANGE[0], socket_shift=0.0)
    # A shelf outside the left wall, right under the plug, long enough for a tie round plug and shelf.
    assert shelf.x1 <= 0.0 + 1e-6 and shelf.x1 - shelf.x0 >= enc.USB_SUPPORT_LENGTH_MM
    assert shelf.z0 <= overmold.z0 and shelf.z1 >= overmold.z1
    assert 0.0 < overmold.y0 - shelf.y1 <= 1.0
    assert solid_in(base, shelf) >= 0.7 * shelf.volume
    for tie_hole in support.tie_holes:
        assert solid_in(base, tie_hole) < EMPTY
        assert tie_hole.y0 <= shelf.y0 and tie_hole.y1 >= shelf.y1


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


def test_entry_labels_on_outer_wall_next_to_their_entries(base: bd.Part) -> None:
    labels = enc.entry_labels()
    entries = enc.cable_entries()
    assert {name: label.text for name, label in labels.items()} == ENTRY_TEXT
    for name, label in labels.items():
        box = label.box
        # Raised on the outer face of the right wall, where the cables come in.
        assert box.x0 == pytest.approx(enc.OUTER_X)
        assert box.x1 - box.x0 >= enc.LABEL_RELIEF_MM - 1e-6
        assert solid_in(base, box) >= 0.15 * box.volume
        # Letters about 4 mm high, beside its own entry and nearer to it than to any other.
        assert box.y1 - box.y0 >= enc.LABEL_HEIGHT_MM - 0.3
        centre_y = (box.y0 + box.y1) / 2
        nearest = min(entries, key=lambda other: abs(entries[other].y - centre_y))
        assert nearest == name
        hole_edge = entries[name].y + entries[name].diameter / 2
        assert 0.0 < box.y0 - hole_edge <= enc.LABEL_MAX_DISTANCE_MM
        assert 0.0 < box.z0 and box.z1 < enc.BASE_Z
    for first, second in combinations(labels.values(), 2):
        assert overlap(first.box.solid(), second.box.solid()) < EMPTY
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


def test_two_screw_holes_in_back_wall_clear_of_parts(base: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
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


def test_drain_opening_at_the_lowest_point(base: bd.Part) -> None:
    drain = enc.drain_opening()
    assert drain.diameter >= enc.MIN_DRAIN_MM
    assert overlap(base, rod_along_y(drain.x, drain.z, -1.0, enc.WALL, drain.diameter)) < EMPTY
    # Through the bottom wall, its lower edge flush with the back wall, where water running down collects.
    assert drain.z - drain.diameter / 2 == pytest.approx(enc.BACK, abs=0.05)
    # No plastic on the floor around it that would hold water back.
    sill = enc.Box(drain.x - drain.diameter, drain.x + drain.diameter, enc.WALL, enc.WALL + 3.0, enc.BACK, drain.z)
    assert solid_in(base, sill) < EMPTY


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
