#!/usr/bin/env python3
"""Place components on the KVM carrier board PCB via KiCad IPC API.

Board: 100mm x 80mm, 4-layer
Connectors on edges, ICs in center, passives near their ICs.

Requires: KiCad running with PCB open and API enabled.
"""
from kipy import KiCad
from kipy.common_types import Vector2

# All coordinates in mm, converted to nm for the API
def mm(x, y):
    return Vector2(x=int(x * 1e6), y=int(y * 1e6))

def place(board, ref, x, y, angle=0):
    """Move a footprint to (x,y) mm with optional rotation in degrees."""
    for fp in board.get_footprints():
        r = fp.reference_field.text.value if fp.reference_field else ''
        if r == ref:
            fp.position = mm(x, y)
            if angle:
                fp.orientation = angle * 10  # KiCad uses decidegrees
            board.update_footprint(fp)
            return True
    print(f"  WARNING: {ref} not found")
    return False

def main():
    kicad = KiCad()
    board = kicad.get_board()
    print(f"Connected. {len(board.get_footprints())} footprints.")

    # Board is 100mm x 80mm. Origin at (0,0), bottom-right at (100,80).
    # KiCad Y increases downward.
    #
    # Layout plan (following design aesthetic — utilitarian, dense, functional):
    #
    # TOP EDGE (y=0-5): Connectors — HDMI, USB-A, USB-C, RJ45
    # LEFT SIDE (x=0-25): ESP32-S3 module headers
    # RIGHT SIDE (x=75-100): Milk-V Duo S module headers
    # CENTER-LEFT (x=25-50): Power supply (4 LDOs + caps)
    # CENTER (x=40-65): TC358743 BGA + HDMI support circuits
    # CENTER-RIGHT (x=55-80): USB2514B + USB support circuits
    # BOTTOM-LEFT (x=0-30): ATX optocouplers + header
    # BOTTOM-CENTER: CSI FPC connector
    # BOTTOM-RIGHT: ATX header, misc

    print("\n=== Placing connectors (board edges) ===")
    # Top edge connectors — left to right
    place(board, "J6",  15, 3)      # HDMI-A (large, leftish)
    place(board, "J8",  38, 3)      # USB-C power input
    place(board, "J7",  55, 3)      # USB-A to target
    place(board, "J9",  80, 3)      # RJ45 Ethernet

    # Bottom edge
    place(board, "J10", 50, 77)     # CSI FPC connector (center bottom)
    place(board, "J5",  15, 75)     # ATX header (bottom left)

    print("\n=== Placing module headers ===")
    # ESP32-S3 — left side, vertical
    place(board, "J3",   5, 25, 90)  # ESP32 Header 1
    place(board, "J4",   5, 55, 90)  # ESP32 Header 2

    # Milk-V Duo S — right side, vertical
    place(board, "J1",  95, 25, 90)  # Duo S Header 1
    place(board, "J2",  95, 55, 90)  # Duo S Header 2

    print("\n=== Placing power supply (center-left) ===")
    # 4 LDOs stacked vertically with their caps nearby
    # C1 = 47uF bulk input cap
    place(board, "C1",  28, 15)      # Bulk cap near USB-C
    place(board, "R1",  34, 10)      # CC1 resistor near USB-C
    place(board, "R2",  34, 13)      # CC2 resistor near USB-C
    place(board, "D1",  22, 15)      # Power LED

    # AMS1117-3.3V
    place(board, "U1",  25, 25)
    place(board, "C2",  20, 25)      # Input cap
    place(board, "C3",  30, 22)      # Output cap
    place(board, "C4",  30, 25)      # Output bypass
    place(board, "R3",  20, 22)      # LED resistor

    # AMS1117-1.8V
    place(board, "U2",  25, 35)
    place(board, "C5",  20, 35)      # Input cap
    place(board, "C8",  30, 32)      # Output cap
    place(board, "C9",  30, 35)      # Output bypass

    # AMS1117-1.2V
    place(board, "U3",  25, 45)
    place(board, "C10", 20, 45)      # Input cap
    place(board, "C11", 30, 42)      # Output cap
    place(board, "C12", 30, 45)      # Output bypass

    # AMS1117-2.5V
    place(board, "U4",  25, 55)
    place(board, "C13", 20, 55)      # Input cap
    place(board, "C14", 30, 52)      # Output cap
    place(board, "C15", 30, 55)      # Output bypass

    print("\n=== Placing TC358743 HDMI capture (center) ===")
    place(board, "U5",  50, 35)      # TC358743 BGA
    place(board, "X1",  58, 35)      # 27MHz crystal near IC
    place(board, "C26", 60, 33)      # Crystal load cap
    place(board, "C27", 60, 37)      # Crystal load cap
    place(board, "R4",  45, 30)      # I2C pull-up SCL
    place(board, "R5",  45, 32)      # I2C pull-up SDA
    place(board, "R6",  58, 30)      # Reset pull-up
    place(board, "C19", 58, 32)      # Reset cap
    place(board, "R7",  45, 38)      # REXT 2k bias
    place(board, "FB1", 42, 30)      # Ferrite bead analog 3.3V
    place(board, "FB2", 42, 40)      # Ferrite bead analog 1.2V

    # TC358743 decoupling caps (close to BGA)
    place(board, "C16", 47, 30)      # 100n
    place(board, "C17", 49, 30)      # 100n
    place(board, "C18", 51, 30)      # 100n
    place(board, "C20", 53, 30)      # 1u
    place(board, "C21", 47, 40)      # 1u
    place(board, "C22", 49, 40)      # 1u
    place(board, "C33", 51, 40)      # 100n (extra bypass)
    place(board, "C34", 53, 40)      # 100n
    place(board, "C35", 55, 40)      # 100n
    place(board, "C36", 47, 42)      # 100n
    place(board, "C37", 49, 42)      # 1u AVDD33

    print("\n=== Placing USB2514B hub (center-right) ===")
    place(board, "U6",  70, 45)      # USB2514B QFN
    place(board, "X2",  78, 45)      # 24MHz crystal near IC
    place(board, "C38", 80, 43)      # Crystal load cap
    place(board, "C39", 80, 47)      # Crystal load cap
    place(board, "R8",  65, 42)      # RBIAS 12k
    place(board, "R9",  78, 42)      # Reset pull-up
    place(board, "C40", 78, 48)      # Reset cap
    place(board, "C28", 65, 48)      # Decoupling
    place(board, "C29", 67, 42)      # Decoupling
    place(board, "C30", 69, 42)      # Decoupling
    place(board, "C31", 73, 42)      # CRFILT 10n
    place(board, "C32", 75, 42)      # PLLFILT 10n
    place(board, "C23", 67, 48)      # 10u bulk
    place(board, "C24", 73, 48)      # 1u
    place(board, "C25", 75, 48)      # 1u

    print("\n=== Placing ATX optocouplers (bottom-left) ===")
    # 4 optocouplers in a row with resistors
    place(board, "U7",  15, 60)      # PWR switch
    place(board, "R10", 12, 60)      # 330R
    place(board, "U8",  15, 65)      # RST switch
    place(board, "R11", 12, 65)      # 330R
    place(board, "U9",  15, 70)      # PWR LED sense
    place(board, "R12", 12, 70)      # 330R (input from ATX)
    place(board, "R13", 19, 70)      # 10k pull-up (sense output)
    place(board, "U10", 15, 75, 180) # HDD LED sense (near ATX header)

    # Remaining capacitors
    place(board, "C5",  20, 32)
    place(board, "C6",  20, 28)
    place(board, "C7",  30, 28)

    print("\n=== Placement complete! ===")
    print("Review in KiCad, then run OrthoRoute for autorouting.")


if __name__ == "__main__":
    main()
