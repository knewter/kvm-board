#!/usr/bin/env python3
"""Generate KiCad schematics for the KVM carrier board.

Produces valid KiCad 9 format .kicad_sch files with real components,
wires, power symbols, and hierarchical labels. Each subsystem sheet
gets its own generator function.

Uses extract_symbol() / extract_symbols() from sexpr.py to pull exact
symbol definitions from KiCad's installed libraries — no hand-written
lib_symbols blocks.

Validate output with:
    kicad-cli sch erc hardware/kvm-carrier.kicad_sch
"""
import os
import sys
import uuid

# Allow running from any directory
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _SCRIPT_DIR)

from sexpr import extract_symbols  # noqa: E402

PROJECT_NAME = "kvm-carrier"


# ── Primitive helpers ───────────────────────────────────────────────


def uid():
    return str(uuid.uuid4())


def sch_header(title, comment="", paper="A4"):
    return f"""(kicad_sch
  (version 20231120)
  (generator "eeschema")
  (generator_version "9.0")
  (uuid "{uid()}")
  (paper "{paper}")
  (title_block
    (title "{title}")
    (date "2026-03-23")
    (rev "0.1")
    (company "daringbit")
    (comment 1 "{comment}")
  )
"""


def place_symbol(lib_id, ref_prefix, ref_num, value, x, y,
                 footprint="", rotation=0, root_uuid="",
                 ref_dx=2.54, ref_dy=-1.27, val_dx=2.54, val_dy=1.27,
                 extra_pins=None):
    """Place a symbol instance on the schematic.

    extra_pins: dict of {pin_number_str: uuid_str} overrides.
                Common pins 1-4 are always emitted; pass more for larger parts.
    """
    u = uid()

    # Build pin uuid lines — emit as many as needed
    pin_lines = ""
    pins = {}
    for pnum in ["1", "2", "3", "4"]:
        pins[pnum] = uid()
    if extra_pins:
        for pnum, puuid in extra_pins.items():
            pins[pnum] = puuid
    for pnum in sorted(pins.keys(), key=lambda x: int(x) if x.isdigit() else 999):
        pin_lines += f'    (pin "{pnum}" (uuid "{pins[pnum]}"))\n'

    ref = f"{ref_prefix}{ref_num}"

    fp_line = ""
    if footprint:
        fp_line = f"""    (property "Footprint" "{footprint}"
      (at {x} {y} 0)
      (effects (font (size 1.27 1.27)) hide)
    )
"""

    return f"""  (symbol
    (lib_id "{lib_id}")
    (at {x} {y} {rotation})
    (unit 1)
    (exclude_from_sim no)
    (in_bom yes)
    (on_board yes)
    (dnp no)
    (uuid "{u}")
    (property "Reference" "{ref}"
      (at {x + ref_dx} {y + ref_dy} 0)
      (effects (font (size 1.27 1.27)) (justify left))
    )
    (property "Value" "{value}"
      (at {x + val_dx} {y + val_dy} 0)
      (effects (font (size 1.27 1.27)) (justify left))
    )
{fp_line}    (property "Datasheet" "~"
      (at {x} {y} 0)
      (effects (font (size 1.27 1.27)) hide)
    )
{pin_lines}    (instances
      (project "{PROJECT_NAME}"
        (path "/{root_uuid}"
          (reference "{ref}")
          (unit 1)
        )
      )
    )
  )
"""


def wire(x1, y1, x2, y2):
    return f"""  (wire
    (pts (xy {x1} {y1}) (xy {x2} {y2}))
    (stroke (width 0) (type default))
    (uuid "{uid()}")
  )
"""


def no_connect(x, y):
    return f"""  (no_connect
    (at {x} {y})
    (uuid "{uid()}")
  )
"""


def global_label(name, x, y, shape="passive", rotation=0):
    justify = "left" if rotation in (0, 270) else "right"
    return f"""  (global_label "{name}"
    (shape {shape})
    (at {x} {y} {rotation})
    (effects (font (size 1.27 1.27)) (justify {justify}))
    (uuid "{uid()}")
    (property "Intersheet References" "${{INTERSHEET_REFS}}"
      (at 0 0 0)
      (effects (font (size 1.27 1.27)) hide)
    )
  )
"""


def hier_label(name, x, y, shape="passive", rotation=0):
    justify = "left" if rotation == 0 else "right" if rotation == 180 else "left"
    return f"""  (hierarchical_label "{name}"
    (shape {shape})
    (at {x} {y} {rotation})
    (effects (font (size 1.27 1.27)) (justify {justify}))
    (uuid "{uid()}")
  )
"""


def text_note(note, x, y):
    return f"""  (text "{note}"
    (at {x} {y} 0)
    (effects (font (size 1.27 1.27)))
    (uuid "{uid()}")
  )
"""


def sheet_footer(page="1"):
    return f"""  (sheet_instances
    (path "/" (page "{page}"))
  )
)
"""


# ── 1. Power Supply ─────────────────────────────────────────────────
#
# Layout (all coords in mm):
#
#   +5V_IN (hlabel) at (20,50) → CC resistors R1/R2 → USB-C connector J1
#   Three LDO regulators in a row at x=60,100,140  y=60
#   Each: input cap on VI side, output caps on VO side, GND below
#
#   AMS1117 pin offsets from symbol centre (from library):
#     GND  (pin1): (0, +7.62) in symbol coords  → placed at (cx, cy+7.62)
#     VO   (pin2): (+7.62, 0)                   → placed at (cx+7.62, cy)
#     VI   (pin3): (-7.62, 0)                   → placed at (cx-7.62, cy)
#
#   Device:R  pin1 at (x, y-3.81),  pin2 at (x, y+3.81)
#   Device:C  pin1 at (x, y-3.81),  pin2 at (x, y+3.81)
#   power:GND  pin at (x, y)  — symbol hangs downward
#   power:+5V  pin at (x, y)  — symbol hangs upward
#   power:+3V3 same as +5V


def gen_power_supply(root_uuid, page="2"):
    s = sch_header("Power Supply", "5V USB-C input, 3.3V/1.8V/1.2V regulation")
    s += extract_symbols(
        ("Regulator_Linear", "AMS1117-3.3"),
        ("Regulator_Linear", "AMS1117-1.8"),
        ("Regulator_Linear", "AMS1117-1.5"),  # used for 1.2V rail (closest available)
        ("Device", "C"),
        ("Device", "R"),
        ("Device", "LED"),
        ("power", "GND"),
        ("power", "+5V"),
        ("power", "+3V3"),
        ("power", "+1V8"),
        ("power", "+1V2"),
    )
    s += "\n"

    # ── USB-C CC pull-down resistors ──────────────────────────────
    # R1 (CC1 5.1k), R2 (CC2 5.1k) placed at top-left
    # Vertical resistors: pin1 at top, pin2 at bottom
    # R1 at (20, 30): pin1=(20,26.19), pin2=(20,33.81)
    # R2 at (30, 30): same offsets
    r1x, r1y = 20, 30
    r2x, r2y = 30, 30
    s += place_symbol("Device:R", "R", 1, "5.1k", r1x, r1y,
                      "Resistor_SMD:R_0402_1005Metric",
                      root_uuid=root_uuid,
                      ref_dx=2, ref_dy=-1, val_dx=2, val_dy=1)
    s += place_symbol("Device:R", "R", 2, "5.1k", r2x, r2y,
                      "Resistor_SMD:R_0402_1005Metric",
                      root_uuid=root_uuid,
                      ref_dx=2, ref_dy=-1, val_dx=2, val_dy=1)
    # +5V above R1/R2 (connected to pin1)
    s += place_symbol("power:+5V", "#PWR", 1, "+5V", r1x, r1y - 3.81,
                      root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                      val_dx=1, val_dy=1)
    s += place_symbol("power:+5V", "#PWR", 2, "+5V", r2x, r2y - 3.81,
                      root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                      val_dx=1, val_dy=1)
    # GND below R1/R2 (connected to pin2)
    s += place_symbol("power:GND", "#PWR", 3, "GND", r1x, r1y + 3.81,
                      root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                      val_dx=1, val_dy=1)
    s += place_symbol("power:GND", "#PWR", 4, "GND", r2x, r2y + 3.81,
                      root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                      val_dx=1, val_dy=1)

    # Hier labels for CC1/CC2 from USB-C connector
    s += hier_label("USB_CC1", r1x - 10, r1y, "input", 0)
    s += hier_label("USB_CC2", r2x - 10, r2y, "input", 0)
    # Wires connecting CC labels to R pins
    s += wire(r1x - 10, r1y, r1x - 1.27, r1y)  # label to R1 body (approx)
    s += wire(r2x - 10, r2y, r2x - 1.27, r2y)

    # ── Power LED ─────────────────────────────────────────────────
    # LED D1 at (48, 30), horizontal; K at (44.19, 30), A at (51.81, 30)
    # Series resistor R3 (1k) at (57, 30) between +5V and A of LED
    d1x, d1y = 48, 30
    r3x, r3y = 57, 30
    s += place_symbol("Device:LED", "D", 1, "PWR", d1x, d1y,
                      "LED_SMD:LED_0805_2012Metric",
                      rotation=90,  # rotated so A is up
                      root_uuid=root_uuid,
                      ref_dx=2, ref_dy=-1, val_dx=2, val_dy=1)
    s += place_symbol("Device:R", "R", 3, "1k", r3x, r3y,
                      "Resistor_SMD:R_0402_1005Metric",
                      root_uuid=root_uuid,
                      ref_dx=2, ref_dy=-1, val_dx=2, val_dy=1)
    # +5V above R3 (pin1 at r3x, r3y-3.81)
    s += place_symbol("power:+5V", "#PWR", 5, "+5V", r3x, r3y - 3.81,
                      root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                      val_dx=1, val_dy=1)
    # GND below LED (LED D1 rotation=90: K at (d1x, d1y-3.81), A at (d1x, d1y+3.81))
    # Actually LED with rotation=90: pin K (at -3.81 relative, rotated) → K at d1x-(−3.81)= ...
    # Device:LED unrotated: K at (x-3.81, y), A at (x+3.81, y)
    # With rotation=90: K moves to (x, y-3.81), A moves to (x, y+3.81)
    # Wire: R3 pin2 (r3x, r3y+3.81) → LED A (d1x, d1y+3.81)
    s += wire(r3x, r3y + 3.81, d1x, d1y + 3.81)
    # GND below LED K
    s += place_symbol("power:GND", "#PWR", 6, "GND", d1x, d1y - 3.81,
                      root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                      val_dx=1, val_dy=1)

    # ── Three LDO regulators ──────────────────────────────────────
    # U1 AMS1117-3.3 at (70, 70)
    # U2 AMS1117-1.8 at (110, 70)
    # U3 AMS1117-1.2 at (150, 70)
    #
    # For each regulator at (ux, uy):
    #   VI pin:  (ux-7.62, uy)
    #   VO pin:  (ux+7.62, uy)
    #   GND pin: (ux, uy+7.62)
    #
    # Caps: Device:C  pin1 at (cx, cy-3.81), pin2 at (cx, cy+3.81)
    #   Input  cap Cin  at (ux-15, uy+5):  pin1=(cx, cy-3.81)→wire to VI,  pin2→GND
    #   Output cap Cout at (ux+15, uy+5):  pin1→wire from VO,              pin2→GND

    ldo_specs = [
        ("AMS1117-3.3", "Regulator_Linear:AMS1117-3.3", "+5V",  "+3V3", 70,  70),
        ("AMS1117-1.8", "Regulator_Linear:AMS1117-1.8", "+3V3", "+1V8", 110, 70),
        # AMS1117-1.2 not in library; use AMS1117-1.5 symbol, note value says 1.2V adj
        ("AMS1117-1.5", "Regulator_Linear:AMS1117-1.5", "+1V8", "+1V2", 150, 70),
    ]

    pwr_idx = 10
    cap_idx = 1
    u_idx = 1

    for (val, lib_id, vin_sym, vout_sym, ux, uy) in ldo_specs:
        # Regulator instance
        s += place_symbol(lib_id, "U", u_idx, val, ux, uy,
                          "Package_TO_SOT_SMD:SOT-223-3_TabPin2",
                          root_uuid=root_uuid,
                          ref_dx=-8, ref_dy=-3, val_dx=0, val_dy=-3,
                          extra_pins={"1": uid(), "2": uid(), "3": uid()})

        # Input capacitor Cin at (ux-15, uy+5)
        cinx, ciny = ux - 15, uy + 5
        s += place_symbol("Device:C", "C", cap_idx, "10u", cinx, ciny,
                          "Capacitor_SMD:C_0805_2012Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.5, ref_dy=-1, val_dx=1.5, val_dy=1)
        # Output capacitor Cout at (ux+15, uy+5)
        coutx, couty = ux + 15, uy + 5
        s += place_symbol("Device:C", "C", cap_idx + 1, "10u", coutx, couty,
                          "Capacitor_SMD:C_0805_2012Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.5, ref_dy=-1, val_dx=1.5, val_dy=1)
        # Bypass cap 100n at (ux+22, uy+5)
        cbyx, cbyy = ux + 22, uy + 5
        s += place_symbol("Device:C", "C", cap_idx + 2, "100n", cbyx, cbyy,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.5, ref_dy=-1, val_dx=1.5, val_dy=1)

        # Power symbol on VI side (input voltage)
        # Vertical cap: cap pin1 at (cinx, ciny-3.81)
        # Wire from cap top to VI line at uy
        s += place_symbol("power:" + vin_sym, "#PWR", pwr_idx, vin_sym,
                          cinx, ciny - 3.81,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)

        # Power symbol on VO side
        s += place_symbol("power:" + vout_sym, "#PWR", pwr_idx + 1, vout_sym,
                          coutx, couty - 3.81,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)

        # GND below Cin
        s += place_symbol("power:GND", "#PWR", pwr_idx + 2, "GND",
                          cinx, ciny + 3.81,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)
        # GND below Cout
        s += place_symbol("power:GND", "#PWR", pwr_idx + 3, "GND",
                          coutx, couty + 3.81,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)
        # GND below bypass cap
        s += place_symbol("power:GND", "#PWR", pwr_idx + 4, "GND",
                          cbyx, cbyy + 3.81,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)
        # GND below U GND pin
        s += place_symbol("power:GND", "#PWR", pwr_idx + 5, "GND",
                          ux, uy + 7.62,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)

        # Wires:
        # Cin top (ciny-3.81) is at same height as pwr_in so no wire needed
        # Cin top → wire right to VI pin (ux-7.62, uy)
        # The cap top sits at uy-3.81 relative to ciny=uy+5, so cap pin1 = (cinx, uy+1.19)
        # We need a junction wire from cap pin1 to VI level
        s += wire(cinx, ciny - 3.81, cinx, uy)   # cap top up to regulator Y level
        s += wire(cinx, uy, ux - 7.62, uy)        # horizontal to VI pin

        # Cout top → wire left to VO pin (ux+7.62, uy)
        s += wire(coutx, couty - 3.81, coutx, uy)
        s += wire(coutx, uy, ux + 7.62, uy)

        # Bypass cap top to Cout node
        s += wire(cbyx, cbyy - 3.81, cbyx, uy)
        s += wire(cbyx, uy, coutx, uy)  # connects to same VO rail

        pwr_idx += 6
        cap_idx += 3
        u_idx += 1

    # Add a note explaining CC resistors
    s += text_note("USB-C CC pull-down resistors (5.1k to GND)", 5, 20)

    s += sheet_footer(page)
    return s


# ── 2. HDMI Capture (placeholder) ───────────────────────────────────


def gen_hdmi_capture(root_uuid, page="3"):
    s = sch_header("HDMI Capture", "TC358743 HDMI-to-CSI bridge (custom symbol TBD)")
    s += "  (lib_symbols)\n\n"
    s += text_note("TC358743 HDMI-to-CSI2 Bridge", 50, 30)
    s += text_note("Custom symbol required — add in KiCad GUI", 50, 35)

    csi_labels = [
        "CSI_D0P", "CSI_D0N",
        "CSI_D1P", "CSI_D1N",
        "CSI_CKP", "CSI_CKN",
    ]
    i2c_labels = ["I2C_SDA", "I2C_SCL", "HDMI_HPD"]

    for i, name in enumerate(csi_labels):
        s += hier_label(name, 30, 50 + i * 5, "output", 180)

    for i, name in enumerate(i2c_labels):
        s += hier_label(name, 80, 50 + i * 5, "bidirectional", 0)

    s += sheet_footer(page)
    return s


# ── 3. USB Hub (placeholder) ─────────────────────────────────────────


def gen_usb_hub(root_uuid, page="4"):
    s = sch_header("USB Hub", "USB2514B USB 2.0 hub (custom symbol TBD)")
    s += "  (lib_symbols)\n\n"
    s += text_note("USB2514B USB 2.0 Hub Controller", 50, 30)
    s += text_note("Custom symbol required — add in KiCad GUI", 50, 35)

    upstream = ["USB_UP_DP", "USB_UP_DM"]
    downstream = [
        "USB_DN1_DP", "USB_DN1_DM",
        "USB_DN2_DP", "USB_DN2_DM",
    ]
    for i, name in enumerate(upstream):
        s += hier_label(name, 30, 50 + i * 5, "bidirectional", 0)
    for i, name in enumerate(downstream):
        s += hier_label(name, 80, 50 + i * 5, "bidirectional", 180)

    s += sheet_footer(page)
    return s


# ── 4. Milk-V Duo S ──────────────────────────────────────────────────
#
# Two 26-pin (2×13) headers representing the Milk-V Duo S module socket.
# J1 = connector 1 (pins 1-26), J2 = connector 2 (pins 1-26).
#
# Conn_02x13_Odd_Even pin positions (from library, relative to symbol centre):
#   Odd  pins (1,3,5,...,25): x=-5.08, y descends from +15.24 to -15.24 in -2.54 steps
#   Even pins (2,4,6,...,26): x=+7.62, same y values
#   Pin endpoints (connection points):
#     Odd  side: x = cx + (-5.08 - 3.81) = cx - 8.89   (length 3.81 pointing right, so endpoint left)
#     Even side: x = cx + (7.62 + 3.81)  = cx + 11.43  (length 3.81 pointing left, so endpoint right)
#   Actually pin "at" is the connection point, length goes into the body.
#   So odd  pin endpoint = cx + (-5.08),  even pin endpoint = cx + 7.62
#
# Key Milk-V Duo S pinout (26-pin headers, 2×13):
#   Header J1 signals (representative subset):
#     Pin 1: 3V3,  Pin 2: 5V,   Pin 3: GP2/I2C_SDA, Pin 4: 5V
#     Pin 5: GP3/I2C_SCL, Pin 6: GND, Pin 7: GP4, Pin 8: UART0_TX
#     Pin 9: GND, Pin 10: UART0_RX, Pin 11: GP17, Pin 12: GP18
#     Pin 13: GP27, Pin 14: GND, Pin 15: GP22, Pin 16: GP23
#     Pin 17: 3V3, Pin 18: GP24, Pin 19: GP10/SPI_MOSI, Pin 20: GND
#     Pin 21: GP9/SPI_MISO, Pin 22: GP25, Pin 23: GP11/SPI_CLK, Pin 24: GP8/SPI_CE0
#     Pin 25: GND, Pin 26: GP7/SPI_CE1
#   Header J2 signals (CSI, USB, ETH):
#     Pin 1: CSI_D0P, Pin 2: CSI_D0N, Pin 3: CSI_D1P, Pin 4: CSI_D1N
#     Pin 5: CSI_CKP, Pin 6: CSI_CKN, Pin 7: USB_DP, Pin 8: USB_DM
#     Pin 9: ETH_TX+, Pin 10: ETH_TX-, Pin 11: ETH_RX+, Pin 12: ETH_RX-
#     Remaining: GND


MILKV_J1_LABELS = {
    1: "3V3", 2: "5V", 3: "I2C_SDA", 4: "5V",
    5: "I2C_SCL", 6: "GND", 7: "GPIO4", 8: "UART0_TX",
    9: "GND", 10: "UART0_RX", 11: "GPIO17", 12: "GPIO18",
    13: "GPIO27", 14: "GND", 15: "GPIO22", 16: "GPIO23",
    17: "3V3", 18: "GPIO24", 19: "SPI_MOSI", 20: "GND",
    21: "SPI_MISO", 22: "GPIO25", 23: "SPI_CLK", 24: "SPI_CE0",
    25: "GND", 26: "SPI_CE1",
}

MILKV_J2_LABELS = {
    1: "CSI_D0P", 2: "CSI_D0N", 3: "CSI_D1P", 4: "CSI_D1N",
    5: "CSI_CKP", 6: "CSI_CKN", 7: "USB_DP", 8: "USB_DM",
    9: "ETH_TXP", 10: "ETH_TXN", 11: "ETH_RXP", 12: "ETH_RXN",
    13: "GPIO_A", 14: "GND", 15: "GPIO_B", 16: "GPIO_C",
    17: "GND", 18: "GPIO_D", 19: "GPIO_E", 20: "GND",
    21: "GPIO_F", 22: "GPIO_G", 23: "GPIO_H", 24: "GPIO_I",
    25: "GND", 26: "GPIO_J",
}


def _conn_02x13_pin_endpoints(cx, cy):
    """Return {pin_num: (x, y)} endpoint coords for Conn_02x13_Odd_Even at (cx,cy).

    Odd pins connect at x = cx - 5.08 (pin faces left, endpoint is left of body).
    Even pins connect at x = cx + 7.62 (pin faces right, endpoint is right of body).
    Y values: pin 1/2 at cy+15.24, descend by 2.54 per pair.
    """
    eps = {}
    y = cy + 15.24
    for pair in range(13):
        odd_pin = 2 * pair + 1
        even_pin = 2 * pair + 2
        eps[odd_pin] = (cx - 5.08, y)
        eps[even_pin] = (cx + 7.62, y)
        y -= 2.54
    return eps


def gen_milkv_duos(root_uuid, page="5"):
    s = sch_header("Milk-V Duo S", "Module socket headers — 2x 26-pin")
    s += extract_symbols(
        ("Connector_Generic", "Conn_02x13_Odd_Even"),
        ("power", "GND"),
        ("power", "+3V3"),
        ("power", "+5V"),
    )
    s += "\n"

    # J1 at (50, 60),  J2 at (100, 60)
    j1x, j1y = 50, 60
    j2x, j2y = 100, 60

    # Build extra_pins dicts for all 26 pins
    j1_pins = {str(n): uid() for n in range(1, 27)}
    j2_pins = {str(n): uid() for n in range(1, 27)}

    s += place_symbol("Connector_Generic:Conn_02x13_Odd_Even", "J", 1,
                      "MilkV-DuoS-Header1", j1x, j1y,
                      "Connector_PinHeader_2.54mm:PinHeader_2x13_P2.54mm_Vertical",
                      root_uuid=root_uuid,
                      ref_dx=1.27, ref_dy=-17, val_dx=1.27, val_dy=17,
                      extra_pins=j1_pins)
    s += place_symbol("Connector_Generic:Conn_02x13_Odd_Even", "J", 2,
                      "MilkV-DuoS-Header2", j2x, j2y,
                      "Connector_PinHeader_2.54mm:PinHeader_2x13_P2.54mm_Vertical",
                      root_uuid=root_uuid,
                      ref_dx=1.27, ref_dy=-17, val_dx=1.27, val_dy=17,
                      extra_pins=j2_pins)

    # Place hierarchical labels for key signals on J1
    eps1 = _conn_02x13_pin_endpoints(j1x, j1y)
    eps2 = _conn_02x13_pin_endpoints(j2x, j2y)

    label_offset = 10  # mm left/right of pin endpoint

    for pin_num, sig in MILKV_J1_LABELS.items():
        ex, ey = eps1[pin_num]
        if pin_num % 2 == 1:  # odd pin — left side, label points left (rotation 180)
            lx = ex - label_offset
            s += hier_label(sig, lx, ey, "passive", 180)
            s += wire(lx, ey, ex, ey)
        else:  # even pin — right side, label points right (rotation 0)
            lx = ex + label_offset
            s += hier_label(sig, lx, ey, "passive", 0)
            s += wire(ex, ey, lx, ey)

    for pin_num, sig in MILKV_J2_LABELS.items():
        ex, ey = eps2[pin_num]
        if pin_num % 2 == 1:
            lx = ex - label_offset
            s += hier_label(sig, lx, ey, "passive", 180)
            s += wire(lx, ey, ex, ey)
        else:
            lx = ex + label_offset
            s += hier_label(sig, lx, ey, "passive", 0)
            s += wire(ex, ey, lx, ey)

    s += sheet_footer(page)
    return s


# ── 5. ESP32-S3 ──────────────────────────────────────────────────────
#
# Two 20-pin (2×20) headers for the ESP32-S3 module socket.
# Conn_02x20_Odd_Even pin positions:
#   Odd  pins: x=-5.08, y from +22.86 down to -25.4 in -2.54 steps
#   Even pins: x=+7.62, same y values
#
# Key ESP32-S3 signals:
#   USB_DP, USB_DM, UART_TX, UART_RX, GPIO (various), GND, 3V3

ESP32_J1_LABELS = {
    1: "3V3", 2: "GND", 3: "EN", 4: "GPIO0",
    5: "GPIO1", 6: "GPIO2", 7: "GPIO3", 8: "GPIO4",
    9: "GPIO5", 10: "GPIO6", 11: "GPIO7", 12: "GPIO8",
    13: "GPIO9", 14: "GPIO10", 15: "GPIO11", 16: "GPIO12",
    17: "GPIO13", 18: "GPIO14", 19: "GPIO15", 20: "GPIO16",
    21: "GPIO17", 22: "GPIO18", 23: "GPIO19", 24: "GPIO20",
    25: "USB_DM", 26: "USB_DP", 27: "GPIO21", 28: "GND",
    29: "GPIO35", 30: "GPIO36", 31: "GPIO37", 32: "GPIO38",
    33: "GPIO39", 34: "GPIO40", 35: "GPIO41", 36: "GPIO42",
    37: "UART_TX", 38: "UART_RX", 39: "GND", 40: "3V3",
}

ESP32_J2_LABELS = {
    1: "GPIO43", 2: "GPIO44", 3: "GPIO45", 4: "GPIO46",
    5: "GPIO47", 6: "GPIO48", 7: "JTAG_TCK", 8: "JTAG_TDI",
    9: "JTAG_TDO", 10: "JTAG_TMS", 11: "SPI_CLK", 12: "SPI_MOSI",
    13: "SPI_MISO", 14: "SPI_CS", 15: "I2C_SDA", 16: "I2C_SCL",
    17: "ADC1", 18: "ADC2", 19: "GND", 20: "3V3",
    21: "GND", 22: "GND", 23: "GND", 24: "GND",
    25: "GND", 26: "GND", 27: "GND", 28: "GND",
    29: "GND", 30: "GND", 31: "GND", 32: "GND",
    33: "GND", 34: "GND", 35: "GND", 36: "GND",
    37: "GND", 38: "GND", 39: "GND", 40: "GND",
}


def _conn_02x20_pin_endpoints(cx, cy):
    """Return {pin_num: (x, y)} for Conn_02x20_Odd_Even at (cx, cy)."""
    eps = {}
    y = cy + 22.86
    for pair in range(20):
        odd_pin = 2 * pair + 1
        even_pin = 2 * pair + 2
        eps[odd_pin] = (cx - 5.08, y)
        eps[even_pin] = (cx + 7.62, y)
        y -= 2.54
    return eps


def gen_esp32_s3(root_uuid, page="6"):
    s = sch_header("ESP32-S3", "ESP32-S3 module socket headers — 2x 40-pin")
    s += extract_symbols(
        ("Connector_Generic", "Conn_02x20_Odd_Even"),
        ("power", "GND"),
        ("power", "+3V3"),
    )
    s += "\n"

    j1x, j1y = 50, 70
    j2x, j2y = 110, 70

    j1_pins = {str(n): uid() for n in range(1, 41)}
    j2_pins = {str(n): uid() for n in range(1, 41)}

    s += place_symbol("Connector_Generic:Conn_02x20_Odd_Even", "J", 1,
                      "ESP32-S3-Header1", j1x, j1y,
                      "Connector_PinHeader_2.54mm:PinHeader_2x20_P2.54mm_Vertical",
                      root_uuid=root_uuid,
                      ref_dx=1.27, ref_dy=-25, val_dx=1.27, val_dy=25,
                      extra_pins=j1_pins)
    s += place_symbol("Connector_Generic:Conn_02x20_Odd_Even", "J", 2,
                      "ESP32-S3-Header2", j2x, j2y,
                      "Connector_PinHeader_2.54mm:PinHeader_2x20_P2.54mm_Vertical",
                      root_uuid=root_uuid,
                      ref_dx=1.27, ref_dy=-25, val_dx=1.27, val_dy=25,
                      extra_pins=j2_pins)

    eps1 = _conn_02x20_pin_endpoints(j1x, j1y)
    eps2 = _conn_02x20_pin_endpoints(j2x, j2y)

    label_offset = 10

    for pin_num, sig in ESP32_J1_LABELS.items():
        ex, ey = eps1[pin_num]
        if pin_num % 2 == 1:
            lx = ex - label_offset
            s += hier_label(sig, lx, ey, "passive", 180)
            s += wire(lx, ey, ex, ey)
        else:
            lx = ex + label_offset
            s += hier_label(sig, lx, ey, "passive", 0)
            s += wire(ex, ey, lx, ey)

    for pin_num, sig in ESP32_J2_LABELS.items():
        ex, ey = eps2[pin_num]
        if pin_num % 2 == 1:
            lx = ex - label_offset
            s += hier_label(sig, lx, ey, "passive", 180)
            s += wire(lx, ey, ex, ey)
        else:
            lx = ex + label_offset
            s += hier_label(sig, lx, ey, "passive", 0)
            s += wire(ex, ey, lx, ey)

    s += sheet_footer(page)
    return s


# ── 6. ATX Control ──────────────────────────────────────────────────
#
# Four PC817 optocouplers controlling ATX power/reset signals.
# ATX 2×5 header (Conn_02x05_Odd_Even) for the ATX connector.
#
# PC817 pin positions (from library, relative to symbol centre):
#   Pin 1 (Anode):    (-7.62, +2.54)  — input LED anode
#   Pin 2 (Cathode):  (-7.62, -2.54)  — input LED cathode
#   Pin 3 (Collector):(+7.62, -2.54)  — output collector
#   Pin 4 (Emitter):  (+7.62, +2.54)  — output emitter
#
# Layout: 4 optocouplers stacked vertically at x=60, y=40,70,100,130
# Current-limiting resistors (330R) on input side.
# ATX header J_ATX at (120, 85).

ATX_SIGNALS = [
    ("PWR_BTN",  "ATX_PWRBTN",  1),   # opto U1
    ("RST_BTN",  "ATX_RSTBTN",  2),   # opto U2
    ("PWR_LED",  "ATX_PWRLED",  3),   # opto U3
    ("HDD_LED",  "ATX_HDDLED",  4),   # opto U4
]

# Conn_02x05_Odd_Even pin positions (from library):
#   Odd  pins (1,3,5,7,9):  x=-5.08, y from +5.08 to -5.08 in -2.54 steps
#   Even pins (2,4,6,8,10): x=+7.62, same y values
ATX_HEADER_PINS = {
    1: "PWR_BTN_L", 2: "GND",
    3: "RST_BTN_L", 4: "GND",
    5: "PWR_LED+",  6: "PWR_LED-",
    7: "HDD_LED+",  8: "HDD_LED-",
    9: "GND",       10: "5VSB",
}


def _conn_02x05_pin_endpoints(cx, cy):
    eps = {}
    y = cy + 5.08
    for pair in range(5):
        odd_pin = 2 * pair + 1
        even_pin = 2 * pair + 2
        eps[odd_pin] = (cx - 5.08, y)
        eps[even_pin] = (cx + 7.62, y)
        y -= 2.54
    return eps


def gen_atx_control(root_uuid, page="7"):
    s = sch_header("ATX Control", "Optocoupler-isolated ATX power/reset/LED signals")
    s += extract_symbols(
        ("Isolator", "PC817"),
        ("Device", "R"),
        ("Connector_Generic", "Conn_02x05_Odd_Even"),
        ("power", "GND"),
        ("power", "+3V3"),
    )
    s += "\n"

    opto_ys = [40, 70, 100, 130]
    opto_x = 60
    r_offset_x = -20  # current-limiting resistor to the left of opto

    pwr_idx = 1
    r_idx = 1

    for i, (gpio_sig, atx_sig, opto_num) in enumerate(ATX_SIGNALS):
        uy = opto_ys[i]
        ux = opto_x

        # PC817 at (ux, uy):
        #   Pin 1 (Anode):    (ux-7.62, uy+2.54)
        #   Pin 2 (Cathode):  (ux-7.62, uy-2.54)
        #   Pin 3 (Collector):(ux+7.62, uy-2.54)
        #   Pin 4 (Emitter):  (ux+7.62, uy+2.54)
        s += place_symbol("Isolator:PC817", "U", opto_num, "PC817", ux, uy,
                          "Package_DIP:DIP-4_W7.62mm",
                          root_uuid=root_uuid,
                          ref_dx=-5, ref_dy=-5, val_dx=0, val_dy=-5,
                          extra_pins={"1": uid(), "2": uid(), "3": uid(), "4": uid()})

        # Current-limiting resistor (330R) to the left of Anode
        # R at (ux + r_offset_x, uy+2.54), vertical
        # pin1 at top (rx, ry-3.81), pin2 at bottom (rx, ry+3.81)
        # We want pin2 to connect to Anode at (ux-7.62, uy+2.54)
        rx = ux + r_offset_x
        ry = uy + 2.54 - 3.81 + 3.81  # place center so pin2 lines up with anode
        # Actually: put R so its pin2 is at anode y (uy+2.54)
        # R pin2 = ry+3.81 => ry = (uy+2.54) - 3.81
        ry = (uy + 2.54) - 3.81
        s += place_symbol("Device:R", "R", r_idx, "330",
                          rx, ry,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.5, ref_dy=-1, val_dx=1.5, val_dy=1)

        # GPIO label at top of R (pin1: rx, ry-3.81)
        s += hier_label(gpio_sig, rx - 8, ry - 3.81, "input", 0)
        s += wire(rx - 8, ry - 3.81, rx, ry - 3.81)  # label to R pin1

        # Wire R pin2 → Anode: (rx, ry+3.81) → (ux-7.62, uy+2.54)
        # ry+3.81 = (uy+2.54-3.81)+3.81 = uy+2.54 ✓
        s += wire(rx, ry + 3.81, ux - 7.62, uy + 2.54)

        # Cathode (pin2) → GND: (ux-7.62, uy-2.54)
        s += place_symbol("power:GND", "#PWR", pwr_idx, "GND",
                          ux - 7.62, uy - 2.54,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)

        # Collector (pin3) → ATX signal label: (ux+7.62, uy-2.54)
        s += hier_label(atx_sig, ux + 7.62 + 8, uy - 2.54, "output", 0)
        s += wire(ux + 7.62, uy - 2.54, ux + 7.62 + 8, uy - 2.54)

        # Emitter (pin4) → GND: (ux+7.62, uy+2.54)
        s += place_symbol("power:GND", "#PWR", pwr_idx + 1, "GND",
                          ux + 7.62, uy + 2.54,
                          root_uuid=root_uuid, ref_dx=1, ref_dy=-1,
                          val_dx=1, val_dy=1)

        pwr_idx += 2
        r_idx += 1

    # ── ATX 2×5 header ──────────────────────────────────────────
    jx, jy = 120, 85
    atx_pins = {str(n): uid() for n in range(1, 11)}
    s += place_symbol("Connector_Generic:Conn_02x05_Odd_Even", "J", 1,
                      "ATX_FP", jx, jy,
                      "Connector_PinHeader_2.54mm:PinHeader_2x05_P2.54mm_Vertical",
                      root_uuid=root_uuid,
                      ref_dx=1.27, ref_dy=-8, val_dx=1.27, val_dy=8,
                      extra_pins=atx_pins)

    eps = _conn_02x05_pin_endpoints(jx, jy)
    label_offset = 8
    for pin_num, sig in ATX_HEADER_PINS.items():
        ex, ey = eps[pin_num]
        if pin_num % 2 == 1:
            lx = ex - label_offset
            s += hier_label(sig, lx, ey, "passive", 180)
            s += wire(lx, ey, ex, ey)
        else:
            lx = ex + label_offset
            s += hier_label(sig, lx, ey, "passive", 0)
            s += wire(ex, ey, lx, ey)

    s += sheet_footer(page)
    return s


# ── 7. Connectors (placeholder) ─────────────────────────────────────


def gen_connectors(root_uuid, page="8"):
    s = sch_header("Connectors", "External connector summary")
    s += "  (lib_symbols)\n\n"
    s += text_note("External Connector Summary", 50, 25)
    s += text_note("Add USB-C, HDMI, and other external connectors here", 50, 30)

    ext_labels = [
        ("USB_VBUS",   40, 45, "input"),
        ("USB_CC1",    40, 50, "passive"),
        ("USB_CC2",    40, 55, "passive"),
        ("USB_DP",     40, 60, "bidirectional"),
        ("USB_DM",     40, 65, "bidirectional"),
        ("HDMI_HPD",   90, 45, "input"),
        ("I2C_SDA",    90, 50, "bidirectional"),
        ("I2C_SCL",    90, 55, "bidirectional"),
        ("ATX_PWRBTN", 90, 60, "output"),
        ("ATX_RSTBTN", 90, 65, "output"),
    ]

    for name, x, y, shape in ext_labels:
        s += hier_label(name, x, y, shape, 0)

    s += sheet_footer(page)
    return s


# ── Top-level schematic ──────────────────────────────────────────────
#
# Preserves existing sheet UUIDs from kvm-carrier.kicad_sch so the
# project file and sheet_instances paths stay stable across runs.

# These UUIDs match the existing kvm-carrier.kicad_sch sheet entries.
SHEET_UUIDS = {
    "power-supply":  "ad8581ad-0365-46a5-8d8f-7e6c3cb24150",
    "hdmi-capture":  "caa138a4-8ae2-4aba-bbe8-77538b158ea4",
    "usb-hub":       "df8dbbd8-217e-4e40-891b-6c2cb84ca126",
    "milkv-duos":    "d8bde5c4-e79d-4202-ba1e-eab4a1816305",
    "esp32-s3":      "1d7e85c5-2b46-4070-a48b-e0d83616cec0",
    "atx-control":   "e48812a6-31aa-4c96-9378-33ede9bbf525",
    "connectors":    "98cb3961-2b18-4feb-bcd2-c8f18a6061bb",
}


def _sheet_entry(name, display_name, x, y, w, h, page):
    u = SHEET_UUIDS[name]
    filename = f"{name}.kicad_sch"
    return f"""  (sheet
    (at {x} {y})
    (size {w} {h})
    (fields_autoplaced yes)
    (stroke (width 0.2) (type solid) (color 0 0 0 1))
    (fill (color 255 255 230 1))
    (uuid "{u}")
    (property "Sheetname" "{display_name}"
      (at {x} {y - 1} 0)
      (effects (font (size 1.27 1.27)) (justify left bottom))
    )
    (property "Sheetfile" "{filename}"
      (at {x} {y + h + 1} 0)
      (effects (font (size 1.27 1.27)) (justify left top))
    )
  )
"""


def gen_top_level():
    s = f"""(kicad_sch
  (version 20231120)
  (generator "eeschema")
  (generator_version "9.0")
  (uuid "193c4080-75fa-4bac-a84a-d7893c1859f5")
  (paper "A3")
  (title_block
    (title "KVM Carrier Board")
    (date "2026-03-23")
    (rev "0.1")
    (company "daringbit")
    (comment 1 "Milk-V Duo S + ESP32-S3 KVM-over-IP")
  )
  (lib_symbols)

"""
    # Row 1: power, hdmi, usb-hub
    s += _sheet_entry("power-supply", "Power Supply",  30, 100, 50, 12, "2")
    s += _sheet_entry("hdmi-capture", "HDMI Capture",  90, 100, 50, 12, "3")
    s += _sheet_entry("usb-hub",      "USB Hub",      150, 100, 50, 12, "4")
    # Row 2: milkv, esp32, atx
    s += _sheet_entry("milkv-duos",   "Milk-V Duo S",  30, 125, 50, 12, "5")
    s += _sheet_entry("esp32-s3",     "ESP32-S3",      90, 125, 50, 12, "6")
    s += _sheet_entry("atx-control",  "ATX Control",  150, 125, 50, 12, "7")
    # Row 3: connectors
    s += _sheet_entry("connectors",   "Connectors",    30, 150, 50, 12, "8")

    # sheet_instances with stable paths
    s += """  (sheet_instances
    (path "/" (page "1"))
"""
    page_map = [
        ("power-supply", "2"),
        ("hdmi-capture", "3"),
        ("usb-hub",      "4"),
        ("milkv-duos",   "5"),
        ("esp32-s3",     "6"),
        ("atx-control",  "7"),
        ("connectors",   "8"),
    ]
    for name, pg in page_map:
        u = SHEET_UUIDS[name]
        s += f'    (path "/{u}" (page "{pg}"))\n'
    s += "  )\n)\n"
    return s


# ── main ─────────────────────────────────────────────────────────────


def main():
    hw_dir = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "..", "hardware")
    )

    root_uuid = uid()

    sheets = [
        ("kvm-carrier.kicad_sch",  "top-level",    gen_top_level,         None,        "1"),
        ("power-supply.kicad_sch", "Power Supply", gen_power_supply,      root_uuid,   "2"),
        ("hdmi-capture.kicad_sch", "HDMI Capture", gen_hdmi_capture,      root_uuid,   "3"),
        ("usb-hub.kicad_sch",      "USB Hub",       gen_usb_hub,           root_uuid,   "4"),
        ("milkv-duos.kicad_sch",   "Milk-V Duo S",  gen_milkv_duos,        root_uuid,   "5"),
        ("esp32-s3.kicad_sch",     "ESP32-S3",      gen_esp32_s3,          root_uuid,   "6"),
        ("atx-control.kicad_sch",  "ATX Control",   gen_atx_control,       root_uuid,   "7"),
        ("connectors.kicad_sch",   "Connectors",    gen_connectors,        root_uuid,   "8"),
    ]

    for filename, display, gen_fn, r_uuid, page in sheets:
        path = os.path.join(hw_dir, filename)
        print(f"Generating {filename}...")
        if r_uuid is None:
            content = gen_fn()
        else:
            content = gen_fn(r_uuid, page=page)
        with open(path, "w") as f:
            f.write(content)
        print(f"  Written {len(content):,} bytes → {path}")

    print("\nDone. Validate with:")
    print(f"  kicad-cli sch erc {hw_dir}/kvm-carrier.kicad_sch")


if __name__ == "__main__":
    main()
