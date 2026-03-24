#!/usr/bin/env python3
"""Place components on the KVM carrier board PCB via KiCad IPC API.

Board: 100mm x 80mm, 4-layer
Connectors on edges, ICs in center, passives near their ICs.

Requires: KiCad running with PCB open and API enabled.
"""
from kipy import KiCad
from kipy.board_types import (BoardRectangle, BoardSegment, BoardLayer, BoardText,
                               Zone, PolygonWithHoles, PolyLineNode, from_mm)
from kipy.common_types import Vector2
from kipy.geometry import Angle


# Board offset — centers the 100x80mm board on an A4 page (297x210mm)
BOARD_ORIGIN_X = 98   # (297 - 100) / 2 ≈ 98
BOARD_ORIGIN_Y = 55   # (210 - 80) / 2 - some margin for title block ≈ 55


def place(board, ref, x, y, angle=0):
    """Move a footprint to (x,y) mm with optional rotation in degrees.

    Coordinates are relative to the board origin (top-left of outline).
    """
    for fp in board.get_footprints():
        r = fp.reference_field.text.value if fp.reference_field else ''
        if r == ref:
            fp.position = Vector2.from_xy_mm(
                BOARD_ORIGIN_X + x, BOARD_ORIGIN_Y + y)
            fp.orientation = Angle.from_degrees(angle)
            board.update_items([fp])
            return True
    print(f"  WARNING: {ref} not found")
    return False


def create_board_outline(board, width_mm=100, height_mm=80):
    """Create a rectangular board outline on Edge.Cuts layer."""
    # Remove any existing Edge.Cuts shapes first
    existing = [s for s in board.get_shapes()
                if s.layer == BoardLayer.Value('BL_Edge_Cuts')]
    if existing:
        board.remove_items(existing)
        print(f"  Removed {len(existing)} existing Edge.Cuts shape(s)")

    rect = BoardRectangle()
    rect.layer = BoardLayer.Value('BL_Edge_Cuts')
    rect.top_left = Vector2.from_xy_mm(BOARD_ORIGIN_X, BOARD_ORIGIN_Y)
    rect.bottom_right = Vector2.from_xy_mm(
        BOARD_ORIGIN_X + width_mm, BOARD_ORIGIN_Y + height_mm)
    board.create_items([rect])
    print(f"  Board outline: {width_mm}x{height_mm}mm")


def main():
    kicad = KiCad()
    board = kicad.get_board()
    print(f"Connected. {len(board.get_footprints())} footprints.")

    print("\n=== Creating board outline (100x80mm) ===")
    create_board_outline(board)

    # Board is 100mm x 80mm. KiCad Y increases downward.
    #
    # Zone map (actual footprint bounding boxes):
    #
    #   J3 (ESP32 outer):  x=1-7,   y=4-56
    #   J4 (ESP32 inner):  x=26-32, y=4-56
    #   J2 (DuoS inner):   x=66-72, y=23-57
    #   J1 (DuoS outer):   x=91-97, y=23-57
    #
    # Usable zones:
    #   A: Between ESP32 headers   x=8-25,  y=4-56  (17x52mm)  → Power supply
    #   B: Center corridor         x=33-65, y=0-80  (32x80mm)  → TC358743, connectors
    #   C: Between DuoS headers    x=73-90, y=23-57 (17x34mm)  → USB2514B hub
    #   D: Above DuoS right        x=66-97, y=0-22  (31x22mm)  → RJ45 area
    #   E: Below all headers       x=33-65, y=58-80 (32x22mm)  → ATX, CSI, J5
    #   F: Right of DuoS outer     x=91-97 margins
    #   G: Below ESP32             x=0-32,  y=57-80 (32x23mm)  → spare
    #

    # ── Module headers ──────────────────────────────────────────
    print("\n=== Placing module headers ===")
    place(board, "J3",   3, 28)   # ESP32 outer (left edge)
    place(board, "J4",  28, 28)   # ESP32 inner
    place(board, "J1",  93, 28)   # Duo S outer (right edge, shifted up)
    place(board, "J2",  68, 28)   # Duo S inner

    # ── Edge connectors (top) ───────────────────────────────────
    print("\n=== Placing connectors (board edges) ===")
    # Connectors on top edge — positioned so pads start 0.3mm inside board,
    # body overhangs outward past Edge.Cuts
    place(board, "J6",  15, 3.5, 180) # HDMI-A (PCB Edge at y=3.5 in footprint, aligned to board edge)
    place(board, "J8",  38, 4, 180)  # USB-C (body overhangs ~2mm)
    place(board, "J7",  62, 12, 180) # USB-A (moved right + down, body overhangs edge)
    place(board, "J9",  82, 9)       # RJ45 (fully on board, port at edge)

    # Bottom edge
    place(board, "J10", 55, 76)     # CSI FPC (center-right bottom)
    place(board, "J5",  42, 62)     # ATX header (6x14mm)

    # ── Power supply (under ESP32 module, x=8-25, y=8-54) ─────────
    print("\n=== Placing power supply ===")
    # USB-C bias resistors — shifted down to clear HDMI connector
    place(board, "R1",  10, 14)      # CC1 5.1k
    place(board, "R2",  13, 14)      # CC2 5.1k
    place(board, "C1",  16, 14)      # 47uF bulk input
    place(board, "D1",  20, 14)      # Power LED
    place(board, "R3",  23, 14)      # LED resistor

    # LDOs and caps tucked under the ESP32 module (between headers)
    # AMS1117-3.3V
    place(board, "U1",  16, 20)
    place(board, "C2",  10, 20)      # Input 10u
    place(board, "C3",  22, 20)      # Output 10u
    place(board, "C4",  22, 23)      # Output bypass 100n

    # AMS1117-1.8V
    place(board, "U2",  16, 28)
    place(board, "C5",  10, 28)      # Input 10u
    place(board, "C8",  22, 28)      # Output 10u
    place(board, "C9",  22, 31)      # Output 10u

    # AMS1117-1.2V
    place(board, "U3",  16, 32)
    place(board, "C10", 10, 32)      # Input 100n
    place(board, "C11", 22, 32)      # Output 10u
    place(board, "C12", 22, 35)      # Output 10u

    # AMS1117-2.5V
    place(board, "U4",  16, 42)
    place(board, "C13", 10, 42)      # Input 100n
    place(board, "C14", 22, 42)      # Output 100n
    place(board, "C15", 22, 45)      # Output 100n

    # Extra power caps
    place(board, "C6",  10, 48)      # 10u
    place(board, "C7",  13, 48)      # 100n

    # ── TC358743 HDMI capture (center, zone B: x=35-60) ────────
    print("\n=== Placing TC358743 HDMI capture ===")
    place(board, "U5",  47, 35)      # TC358743 BGA (7x7mm)
    place(board, "X1",  47, 27)      # 27MHz crystal (above IC)
    place(board, "C26", 44, 27)      # Crystal load cap
    place(board, "C27", 50, 27)      # Crystal load cap

    place(board, "R4",  40, 32)      # I2C pull-up SCL
    place(board, "R5",  40, 34)      # I2C pull-up SDA
    place(board, "R6",  54, 32)      # Reset pull-up
    place(board, "C19", 54, 34)      # Reset cap
    place(board, "R7",  40, 40)      # REXT 2k bias
    place(board, "FB1", 38, 32)      # Ferrite bead analog 3.3V
    place(board, "FB2", 38, 40)      # Ferrite bead analog 1.2V

    # TC358743 decoupling caps (around BGA)
    place(board, "C16", 42, 30)      # 100n
    place(board, "C17", 44, 30)      # 100n
    place(board, "C18", 50, 30)      # 100n
    place(board, "C20", 52, 30)      # 1u
    place(board, "C21", 42, 42)      # 1u
    place(board, "C22", 44, 42)      # 1u
    place(board, "C33", 50, 42)      # 100n
    place(board, "C34", 52, 42)      # 100n
    place(board, "C35", 54, 38)      # 100n
    place(board, "C36", 54, 36)      # 100n
    place(board, "C37", 42, 44)      # 1u AVDD33

    # ── USB2514B hub (between DuoS headers, zone C: x=73-90) ───
    print("\n=== Placing USB2514B hub ===")
    # USB hub — shifted down to clear RJ45 (which extends to y~17)
    place(board, "U6",  80, 24)      # USB2514B QFN (8x7mm)
    place(board, "X2",  80, 19)      # 24MHz crystal
    place(board, "C38", 77, 19)      # Crystal load cap
    place(board, "C39", 83, 19)      # Crystal load cap

    # Passives under DuoS module
    place(board, "R8",  75, 28)      # RBIAS 12k
    place(board, "R9",  75, 30)      # Reset pull-up
    place(board, "C40", 75, 32)      # Reset cap
    place(board, "C28", 86, 28)      # Decoupling 100n
    place(board, "C29", 86, 30)      # Decoupling 100n
    place(board, "C30", 86, 32)      # Decoupling 100n
    place(board, "C31", 75, 36)      # CRFILT 10n
    place(board, "C32", 77, 36)      # PLLFILT 10n
    place(board, "C23", 86, 36)      # 10u bulk
    place(board, "C24", 75, 40)      # 1u
    place(board, "C25", 77, 40)      # 1u

    # ── ATX optocouplers (center-bottom, zone E: x=33-50) ───────
    print("\n=== Placing ATX optocouplers ===")
    place(board, "U7",  37, 50)      # PWR switch
    place(board, "R10", 34, 50)      # 330R
    place(board, "U8",  37, 54)      # RST switch
    place(board, "R11", 34, 54)      # 330R
    place(board, "U9",  37, 58)      # PWR LED sense
    place(board, "R12", 34, 58)      # 330R
    place(board, "R13", 41, 58)      # 10k pull-up
    place(board, "U10", 37, 62)      # HDD LED sense

    # ── Silkscreen text ───────────────────────────────────────────
    print("\n=== Adding silkscreen text ===")

    # Remove any existing board-level text and lines on silkscreen
    silk_layers = (BoardLayer.Value('BL_F_SilkS'),
                   BoardLayer.Value('BL_B_SilkS'))
    existing_text = [s for s in board.get_text() if s.layer in silk_layers]
    existing_shapes = [s for s in board.get_shapes() if s.layer in silk_layers]
    to_remove = existing_text + existing_shapes
    if to_remove:
        board.remove_items(to_remove)
        print(f"  Removed {len(to_remove)} existing silkscreen item(s)")

    def silk(text, x, y, size_mm=1.5, bold=False, layer='BL_F_SilkS'):
        t = BoardText()
        t.layer = BoardLayer.Value(layer)
        t.position = Vector2.from_xy_mm(BOARD_ORIGIN_X + x, BOARD_ORIGIN_Y + y)
        t.value = text
        t.attributes.size = Vector2.from_xy_mm(size_mm, size_mm)
        t.attributes.stroke_width = int(size_mm * 0.15 * 1e6)
        t.attributes.bold = bold
        t.attributes.font_name = 'JetBrains Mono'
        board.create_items([t])

    # ── USGC aesthetic: uppercase tracked labels, JetBrains Mono ──

    def silk_line(x1, y1, x2, y2, width_mm=0.15, layer='BL_F_SilkS'):
        s = BoardSegment()
        s.layer = BoardLayer.Value(layer)
        s.start = Vector2.from_xy_mm(BOARD_ORIGIN_X + x1, BOARD_ORIGIN_Y + y1)
        s.end = Vector2.from_xy_mm(BOARD_ORIGIN_X + x2, BOARD_ORIGIN_Y + y2)
        s.attributes.stroke_width = int(width_mm * 1e6)
        board.create_items([s])

    # ── Engineering cartouche (bottom-right, USGC style) ────────
    # Title block: x=62-99, y=65-79 (clear of DuoS headers ending ~y=45)
    # Outer box
    silk_line(62, 65, 99, 65, 0.2)   # top
    silk_line(62, 79, 99, 79, 0.2)   # bottom
    silk_line(62, 65, 62, 79, 0.2)   # left
    silk_line(99, 65, 99, 79, 0.2)   # right

    # Horizontal dividers
    silk_line(62, 71, 99, 71, 0.12)  # below title row
    silk_line(62, 75, 99, 75, 0.12)  # below description row
    # Vertical dividers in bottom cells
    silk_line(80, 75, 80, 79, 0.12)  # REV | DATE

    # Title row — kehVM large centered
    silk('kehVM',                     80, 68, size_mm=2.5, bold=True)

    # Description row
    silk('KVM-OVER-IP CARRIER',      72, 72.5, size_mm=0.8)
    silk('KVM.DBA.WTF',              92, 72.5, size_mm=0.8)

    # Bottom cells: REV | DATE
    silk('REV',                       64, 76, size_mm=0.6)
    silk('0.1',                       72, 77.5, size_mm=1.0, bold=True)
    silk('DATE',                      82, 76, size_mm=0.6)
    silk('2026-03',                   90, 77.5, size_mm=1.0, bold=True)

    # ── Connector labels (USGC part-number style) ───────────────
    silk('KV-01  HDMI IN',   15, 15, size_mm=0.8)
    silk('KV-02  PWR',       38, 12, size_mm=0.8)
    silk('KV-03  TARGET',    55, 15, size_mm=0.8)
    silk('KV-04  ETH',       82, 10, size_mm=0.8)
    silk('KV-05  CSI',       48, 72, size_mm=0.8)
    silk('KV-06  ATX',       48, 55, size_mm=0.8)

    # Module zone labels (below headers, visible with modules seated)
    silk('ESP32-S3',         15, 58, size_mm=0.8)

    # ── Back silkscreen ─────────────────────────────────────────
    silk('kehVM',            50, 36, size_mm=2.0, bold=True, layer='BL_B_SilkS')
    silk('KVM.DBA.WTF',      50, 40, size_mm=1.0, layer='BL_B_SilkS')
    silk('OPEN HARDWARE',    50, 44, size_mm=0.8, layer='BL_B_SilkS')

    # ── Copper zones (ground and power planes) ─────────────────
    print("\n=== Creating copper zones ===")

    # Remove existing zones from previous runs
    existing_zones = board.get_zones()
    if existing_zones:
        board.remove_items(existing_zones)
        print(f"  Removed {len(existing_zones)} existing zone(s)")

    nets = board.get_nets()
    gnd_net = next(n for n in nets if n.name == 'GND')
    v33_net = next(n for n in nets if n.name == '+3V3')

    def make_zone(net, layer_name):
        """Create a zone covering the full board on the given layer."""
        z = Zone()
        z.net = net
        z.layers = [BoardLayer.Value(layer_name)]
        outline = PolygonWithHoles()
        for x, y in [(0, 0), (100, 0), (100, 80), (0, 80)]:
            node = PolyLineNode.from_xy(
                int((BOARD_ORIGIN_X + x) * 1e6),
                int((BOARD_ORIGIN_Y + y) * 1e6))
            outline.outline.append(node)
        z.outline = outline
        return z

    # GND plane on In1.Cu (solid ground reference)
    board.create_items([make_zone(gnd_net, 'BL_In1_Cu')])
    print("  GND plane on In1.Cu")

    # +3V3 plane on In2.Cu (dominant power rail)
    board.create_items([make_zone(v33_net, 'BL_In2_Cu')])
    print("  +3V3 plane on In2.Cu")

    # GND pour on F.Cu and B.Cu (fills unused space, improves EMC)
    board.create_items([make_zone(gnd_net, 'BL_F_Cu')])
    board.create_items([make_zone(gnd_net, 'BL_B_Cu')])
    print("  GND pour on F.Cu and B.Cu")

    # Fill all zones
    print("\n=== Filling zones ===")
    board.refill_zones()
    print("  Zones filled")

    print("\n=== Placement complete! ===")
    print("Save in KiCad (Ctrl+S), then: mise run kicad:route")


if __name__ == "__main__":
    main()
