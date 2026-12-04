"""Geometry checks for the printed enclosure of the gate controller.

Volumes and distances are measured on the real solids, never on bounding boxes.
Run: cad run --with-requirements enclosure/requirements.txt -m pytest enclosure -v
"""
import math
from itertools import combinations

import build123d as bd
import pytest

import enclosure as enc

EMPTY = 1e-3  # mm^3, below the noise of the boolean operations

ENTRY_NAMES = ("reed_closed", "relay", "reed_open")
TERMINAL_TEXT = {"reed_closed": "ЗАКРЫТО", "relay": "РЕЛЕ", "reed_open": "ОТКРЫТО"}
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


def rod_along_y(x: float, z: float, y0: float, y1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, y1 - y0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Location((x, y0, z), (-90, 0, 0)) * rod


def rod_along_z(x: float, y: float, z0: float, z1: float, diameter: float) -> bd.Part:
    rod = bd.Cylinder(diameter / 2, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Pos(x, y, z0) * rod


def wires_by_name() -> dict[str, enc.Wire]:
    return {wire.name: wire for wire in enc.WIRES}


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
    assert enc.PRINT_LIMIT_MM <= 170.0
    assert box.size.X <= enc.PRINT_LIMIT_MM
    assert box.size.Y <= enc.PRINT_LIMIT_MM
    # Printed outer side down: the part stands on the bed at z = 0 with a flat face.
    assert box.min.Z == pytest.approx(0.0, abs=1e-6)
    bed_faces = [face for face in part.faces() if face.center().Z < 1e-6 and face.normal_at().Z < -0.999]
    assert sum(face.area for face in bed_faces) >= 0.5 * box.size.X * box.size.Y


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
        screw = rod_along_z(x, y, enc.BASE_Z - enc.LID_SCREW_DEPTH, enc.OUTER_Z + 1, enc.LID_SCREW_PILOT)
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
    for name in ("board", "xiao", "usb_plug", "relay_module", "kf301_reed_closed", "kf301_relay", "kf301_reed_open"):
        assert name in envelopes
    assert {f"wire_{name}" for name in WIRE_NAMES} <= envelopes.keys()
    assert "external_antenna" not in envelopes
    assert {"external_antenna", "wire_antenna_cable"} <= envelopes_external.keys()


# Cable entries and wiring


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_cable_entry_not_smaller_than_cable_with_margin(name: str, base: bd.Part, lid: bd.Part) -> None:
    entry = enc.cable_entries()[name]
    needed = entry.cable_diameter + enc.ENTRY_MARGIN_MM
    assert entry.diameter >= needed
    # The entries are in the bottom wall, the lowest one as the box hangs.
    passage = rod_along_y(entry.x, entry.z, -1.0, enc.WALL, needed)
    assert overlap(base, passage) < EMPTY
    assert overlap(lid, passage) < EMPTY


def test_cable_entries_are_all_in_the_bottom_wall() -> None:
    assert set(enc.cable_entries()) == set(ENTRY_NAMES)
    for entry in enc.cable_entries().values():
        assert enc.WALL < entry.x < enc.OUTER_X - enc.WALL
        assert enc.BACK < entry.z < enc.BASE_Z


@pytest.mark.parametrize("name", ENTRY_NAMES)
def test_each_entry_has_a_tie_anchor_inside(name: str, base: bd.Part) -> None:
    entry = enc.cable_entries()[name]
    anchor = enc.tie_anchors()[name]
    # Right inside the entry, under the cable.
    assert anchor.y0 >= enc.WALL - 1e-6
    assert anchor.y1 <= enc.WALL + enc.ANCHOR_MAX_DISTANCE_MM
    assert anchor.x0 < entry.x < anchor.x1
    assert anchor.z0 == pytest.approx(enc.BACK)
    cable_bottom = entry.z - entry.cable_diameter / 2
    assert 0.0 <= cable_bottom - anchor.z1 <= 0.5
    # The block is printed, and the tunnel for the tie goes right through it.
    tunnel = enc.tie_tunnel(name)
    assert solid_in(base, anchor) >= 0.5 * anchor.volume
    assert solid_in(base, tunnel) < EMPTY
    assert tunnel.x0 <= anchor.x0 and tunnel.x1 >= anchor.x1
    assert tunnel.y1 - tunnel.y0 >= enc.TIE_WIDTH_MM + 0.4
    assert tunnel.z1 - tunnel.z0 >= enc.TIE_THICKNESS_MM + 0.4


# USB-C socket in the wall


def test_usb_plug_reaches_full_insertion_without_hitting_plastic(base: bd.Part, lid: bd.Part) -> None:
    overmold, shell = enc.usb_plug_boxes()
    # The plug as fully inserted: its shell goes the mating depth into the socket.
    assert shell.x1 == pytest.approx(enc.USB_SOCKET_FACE_X)
    inside = enc.USB_PLUG_SHELL_LENGTH - (shell.x1 - shell.x0)
    assert inside >= enc.USB_MATING_DEPTH - 1e-9
    plug = overmold.solid() + shell.solid()
    assert overlap(base, plug) < EMPTY
    assert overlap(lid, plug) < EMPTY
    # The plug body stops on plastic within 0.5-1 mm of the socket face, just short of full insertion.
    stop_gap = enc.USB_SOCKET_FACE_X - enc.USB_STOP_X
    assert 0.5 <= stop_gap <= 1.0
    assert overmold.x1 <= enc.USB_STOP_X
    stop = enc.Box(enc.USB_STOP_X, enc.USB_STOP_X + 0.5, overmold.y0, overmold.y1, overmold.z0, overmold.z1)
    assert solid_in(base, stop) >= 0.25 * stop.volume


def test_usb_opening_centred_on_socket() -> None:
    opening = enc.usb_opening()
    socket = enc.USB_SOCKET
    socket_y, socket_z = (socket.y0 + socket.y1) / 2, (socket.z0 + socket.z1) / 2
    clearance = enc.USB_OPENING_CLEARANCE
    assert abs((opening.y0 + opening.y1) / 2 - socket_y) <= clearance
    assert abs(opening.z0 + (enc.USB_PLUG[1] + 2 * clearance) / 2 - socket_z) <= clearance
    # Sized from the plug overmold with the clearance on each side.
    assert opening.y1 - opening.y0 == pytest.approx(enc.USB_PLUG[0] + 2 * clearance)
    assert opening.z1 - opening.z0 >= enc.USB_PLUG[1] + 2 * clearance
    # It opens in the left wall, sideways as the box hangs.
    assert opening.x0 < 0 < opening.x1 <= enc.USB_WALL


def test_board_held_near_usb_edge(base: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    groove = enc.board_retention()["groove"]
    board = envelopes["board"].bounding_box()
    # The USB edge of the perfboard sits in a groove of the wall, within the set distance of that edge.
    assert groove.x0 - board.min.X <= enc.RETENTION_MAX_DISTANCE_MM
    assert board.min.X < enc.USB_WALL
    assert groove.y0 <= board.min.Y and board.max.Y <= groove.y1
    # Plastic above and below the edge: it can neither lift nor drop.
    above = enc.Box(groove.x0, board.min.X, board.min.Y, board.max.Y, enc.BOARD_TOP + 0.3, enc.BOARD_TOP + 1.0)
    below = enc.Box(groove.x0, enc.USB_WALL, board.min.Y, board.max.Y, enc.STANDOFF_TOP - 0.8, enc.STANDOFF_TOP - 0.1)
    assert solid_in(base, above) == pytest.approx(above.volume, rel=1e-3)
    assert solid_in(base, below) == pytest.approx(below.volume, rel=1e-3)


def test_usb_backstop_and_hold_down_present_and_clear(lid: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    socket = enc.USB_SOCKET
    holders = enc.usb_socket_holders()
    backstop, hold_down = holders["backstop"], holders["hold_down"]
    # Both are part of the lid.
    for box in (backstop, hold_down):
        assert solid_in(lid, box) == pytest.approx(box.volume, rel=1e-3)
    # The backstop faces the back of the socket shell across a small gap; the hold-down lies over it.
    assert backstop.x0 - socket.x1 == pytest.approx(enc.USB_BACKSTOP_GAP)
    assert backstop.z0 < socket.z1 and backstop.y0 >= socket.y0 and backstop.y1 <= socket.y1
    assert hold_down.z0 - socket.z1 == pytest.approx(enc.USB_HOLD_DOWN_GAP)
    assert hold_down.x0 <= socket.x0 + 1.0 and hold_down.x1 >= socket.x1
    # Clear of the antenna zone, the LED window and light, and the BOOT hole and its pin.
    led, button = enc.LED_BOX, enc.BOOT_BOX
    keep_clear = {
        "antenna": enc.antenna_zone(external_antenna=True)["builtin"].solid(),
        "led_window": enc.led_window().solid(),
        "led_light": enc.Box(led.x0, led.x1, led.y0, led.y1, led.z1, enc.OUTER_Z).solid(),
        "boot_hole": enc.boot_hole().solid(),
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
    # They do not press on any part but the socket they hold.
    touching = {name for name, envelope in envelopes.items() for box in holders.values() if overlap(envelope, box.solid()) >= EMPTY}
    assert touching == set()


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
    assert wire.bend_radius >= enc.MIN_BEND_RATIO[wire.kind] * wire.diameter
    # The path is built with that radius at every corner; a corner too tight for it does not build.
    assert enc.wire_path(wire).length > 0


@pytest.mark.parametrize(
    "wire", [wire for wire in enc.WIRES if wire.kind in ("core", "hookup")], ids=lambda wire: wire.name
)
def test_wire_has_slack(wire: enc.Wire) -> None:
    # A wire longer than the straight line between its ends puts no pull on a terminal or a pin.
    straight = math.dist(wire.points[0], wire.points[-1])
    assert enc.wire_path(wire).length >= straight * (1 + enc.MIN_SLACK_RATIO)


# Access from outside and with the lid off


@pytest.mark.parametrize("name", list(TERMINAL_TEXT))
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


def test_terminal_labels_present(base: bd.Part) -> None:
    labels = enc.terminal_labels()
    assert {name: label.text for name, label in labels.items()} == TERMINAL_TEXT

    def centre(box: enc.Box) -> tuple[float, float]:
        return (box.x0 + box.x1) / 2, (box.y0 + box.y1) / 2

    for name, label in labels.items():
        terminal = enc.TERMINALS[name]
        label_x, label_y = centre(label.box)
        # Level with its terminal along the terminal row, on the side the cables come from.
        assert terminal.y0 <= label_y <= terminal.y1
        assert 0 < label.box.x0 - terminal.x1 <= enc.LABEL_MAX_DISTANCE_MM
        nearest = min(enc.TERMINALS, key=lambda other: math.dist(centre(enc.TERMINALS[other]), (label_x, label_y)))
        assert nearest == name
        # Raised on the back wall, seen with the lid off.
        assert label.box.z0 == pytest.approx(enc.BACK)
        assert label.box.z1 - label.box.z0 >= enc.LABEL_RELIEF_MM
        assert solid_in(base, label.box) >= 0.05 * label.box.volume
    for first, second in combinations(labels.values(), 2):
        assert overlap(first.box.solid(), second.box.solid()) < EMPTY


# Mounting, drain, antenna


def test_back_tape_area_not_below_minimum(base: bd.Part) -> None:
    area = enc.back_tape_area_mm2()
    assert area >= enc.MIN_TAPE_AREA_MM2
    # The area is that of the flat back face as built, holes taken out.
    back = sum(face.area for face in base.faces() if face.center().Z < 1e-6 and face.normal_at().Z < -0.999)
    assert area == pytest.approx(back, rel=1e-6)


def test_two_screw_holes_in_back_wall_clear_of_parts(base: bd.Part, envelopes: dict[str, bd.Shape]) -> None:
    holes = enc.screw_holes()
    assert len(holes) == 2
    for name, hole in holes.items():
        assert hole.diameter >= enc.MOUNT_SCREW_HOLE_MM
        assert enc.WALL + hole.diameter / 2 < hole.x < enc.OUTER_X - enc.WALL - hole.diameter / 2
        assert enc.WALL + hole.diameter / 2 < hole.y < enc.OUTER_Y - enc.WALL - hole.diameter / 2
        assert overlap(base, rod_along_z(hole.x, hole.y, -1.0, enc.MOUNT_PAD_TOP + 1.0, hole.diameter)) < EMPTY
        # Room for the head and a screwdriver from the open front down to the pad.
        column = rod_along_z(hole.x, hole.y, enc.MOUNT_PAD_TOP, enc.BASE_Z + 20.0, enc.MOUNT_TOOL_CLEARANCE_MM)
        assert overlap(base, column) < EMPTY
        hits = {other for other, envelope in envelopes.items() if overlap(envelope, column) >= EMPTY}
        assert hits == set()
    first, second = holes.values()
    assert math.dist((first.x, first.y), (second.x, second.y)) >= 0.5 * enc.OUTER_Y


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
    # The zone covers the ceramic antenna of the XIAO, placed from the Seeed board files.
    builtin, antenna = zones["builtin"], enc.XIAO_ANTENNA
    assert builtin.x0 <= antenna.x0 and antenna.x1 <= builtin.x1
    assert builtin.y0 <= antenna.y0 and antenna.y1 <= builtin.y1
    envelopes = enc.component_envelopes(external_antenna=external)
    for zone_name, zone in zones.items():
        allowed = enc.ANTENNA_ZONE_OWNERS[zone_name]
        hits = {
            name: round(volume, 3)
            for name, shape in {"base": base, "lid": lid, **envelopes}.items()
            if name not in allowed and (volume := overlap(shape, zone.solid())) >= EMPTY
        }
        assert hits == {}, zone_name
