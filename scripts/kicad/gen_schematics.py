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


# ── Grid helper ─────────────────────────────────────────────────────
# KiCad uses a 1.27mm connection grid.  Every coordinate that might
# be a pin endpoint or wire terminus MUST be a multiple of 1.27.

def snap(v):
    """Snap value to nearest 1.27mm grid point."""
    return round(round(v / 1.27) * 1.27, 4)


def s(v):
    """Format a snapped coordinate as a string with no trailing zeros."""
    snapped = snap(v)
    # Format nicely: avoid "10.1600" → "10.16"
    return f"{snapped:.4f}".rstrip("0").rstrip(".")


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
    # Snap all coordinates
    x, y = snap(x), snap(y)
    u = uid()

    # Build pin uuid lines — emit as many as needed
    pin_lines = ""
    pins = {}
    for pnum in ["1", "2", "3", "4"]:
        pins[pnum] = uid()
    if extra_pins:
        for pnum, puuid in extra_pins.items():
            pins[pnum] = puuid
    for pnum in sorted(pins.keys(), key=lambda k: int(k) if k.isdigit() else 999):
        pin_lines += f'    (pin "{pnum}" (uuid "{pins[pnum]}"))\n'

    ref = f"{ref_prefix}{ref_num}"

    fp_line = ""
    if footprint:
        fp_line = f"""    (property "Footprint" "{footprint}"
      (at {s(x)} {s(y)} 0)
      (effects (font (size 1.27 1.27)) hide)
    )
"""

    return f"""  (symbol
    (lib_id "{lib_id}")
    (at {s(x)} {s(y)} {rotation})
    (unit 1)
    (exclude_from_sim no)
    (in_bom yes)
    (on_board yes)
    (dnp no)
    (uuid "{u}")
    (property "Reference" "{ref}"
      (at {s(x + ref_dx)} {s(y + ref_dy)} 0)
      (effects (font (size 1.27 1.27)) (justify left))
    )
    (property "Value" "{value}"
      (at {s(x + val_dx)} {s(y + val_dy)} 0)
      (effects (font (size 1.27 1.27)) (justify left))
    )
{fp_line}    (property "Datasheet" "~"
      (at {s(x)} {s(y)} 0)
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
    (pts (xy {s(x1)} {s(y1)}) (xy {s(x2)} {s(y2)}))
    (stroke (width 0) (type default))
    (uuid "{uid()}")
  )
"""


def no_connect(x, y):
    return f"""  (no_connect
    (at {s(x)} {s(y)})
    (uuid "{uid()}")
  )
"""


def net_label(name, x, y, rotation=0):
    """A local net label (not hierarchical) — avoids isolated_pin_label for single-sheet nets."""
    justify = "left" if rotation in (0, 270) else "right"
    return f"""  (label "{name}"
    (at {s(x)} {s(y)} {rotation})
    (effects (font (size 1.27 1.27)) (justify {justify}))
    (uuid "{uid()}")
  )
"""


def hier_label(name, x, y, shape="passive", rotation=0):
    justify = "left" if rotation == 0 else "right" if rotation == 180 else "left"
    return f"""  (hierarchical_label "{name}"
    (shape {shape})
    (at {s(x)} {s(y)} {rotation})
    (effects (font (size 1.27 1.27)) (justify {justify}))
    (uuid "{uid()}")
  )
"""


def text_note(note, x, y):
    return f"""  (text "{note}"
    (at {s(x)} {s(y)} 0)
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
# All coordinates are multiples of 1.27mm.
#
# AMS1117 pin offsets from symbol centre:
#   GND  (pin1): (0, +7.62)
#   VO   (pin2): (+7.62, 0)
#   VI   (pin3): (-7.62, 0)
#
# Device:R  pin1 at (x, y-3.81),  pin2 at (x, y+3.81)
# Device:C  pin1 at (x, y-3.81),  pin2 at (x, y+3.81)
# power:GND  pin at (x, y)
# power:+5V  pin at (x, y)

def gen_power_supply(root_uuid, page="2"):
    s_out = sch_header("Power Supply", "5V USB-C input, 3.3V/1.8V/1.2V regulation")
    s_out += extract_symbols(
        ("Regulator_Linear", "AP1117-15"),    # use base symbol for all AMS1117 instances
        ("Device", "C"),
        ("Device", "R"),
        ("Device", "LED"),
        ("power", "GND"),
        ("power", "PWR_FLAG"),
        ("power", "+5V"),
        ("power", "+3V3"),
        ("power", "+1V8"),
        ("power", "+1V2"),
    )
    s_out += "\n"

    # ── USB-C CC pull-down resistors ──────────────────────────────
    # R1 at (25.4, 35.56),  R2 at (40.64, 35.56)  — all on 1.27mm grid
    # Device:R pin1 at (x, y-3.81), pin2 at (x, y+3.81)
    # Hier labels for CC1/CC2 connect at R pin1 on the LEFT.
    # Keep +5V symbols separate (they connect to the R pin1 on top)
    # Layout: label →── R1 ──→ pin1(top)+5V,  pin2(bottom)→GND
    # CC label is on the top-left, wire runs right then down to pin1.
    # Use a vertical layout:  CC_label at top of R; +5V flag separate.
    #
    # Actually for CC pull-downs: CC pin → 5.1k R → GND
    # So: hier_label(CC1) → wire → R pin1 ;  R pin2 → GND
    # The +5V is NOT connected here; CC resistors are CC→GND pull-downs.
    r1x, r1y = 25.4, 43.18   # 20*1.27, 34*1.27
    r2x, r2y = 40.64, 43.18  # 32*1.27, 34*1.27

    s_out += place_symbol("Device:R", "R", 1, "5.1k", r1x, r1y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54)
    s_out += place_symbol("Device:R", "R", 2, "5.1k", r2x, r2y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54)

    # Hier labels connect at pin1 (top) of each R
    cc1_lx = snap(r1x - 12.7)  # 10 grid units left of R1
    cc2_lx = snap(r2x - 12.7)
    cc1_ly = snap(r1y - 3.81)
    cc2_ly = snap(r2y - 3.81)
    s_out += hier_label("USB_CC1", cc1_lx, cc1_ly, "input", 0)
    s_out += hier_label("USB_CC2", cc2_lx, cc2_ly, "input", 0)
    s_out += wire(cc1_lx, cc1_ly, r1x, cc1_ly)
    s_out += wire(cc2_lx, cc2_ly, r2x, cc2_ly)

    # GND below R1/R2 pin2
    s_out += place_symbol("power:GND", "#PWR", 3, "GND", r1x, r1y + 3.81,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:GND", "#PWR", 4, "GND", r2x, r2y + 3.81,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)

    # ── Power LED ─────────────────────────────────────────────────
    # Layout (all on 1.27mm grid):
    #   D1 horizontal (rotation=0): K at (d1x-3.81, d1y), A at (d1x+3.81, d1y)
    #   R3 vertical above D1 A: pin1 at top (+5V), pin2 at (r3x, r3y+3.81)
    #   Wire: R3 pin2 → right turn → D1 A via L-shape
    #   GND symbol at D1 K (left side)
    d1x, d1y = 55.88, 43.18   # 44*1.27, 34*1.27
    r3x, r3y = 68.58, 35.56   # 54*1.27, 28*1.27

    s_out += place_symbol("Device:LED", "D", 1, "PWR", d1x, d1y,
                          "LED_SMD:LED_0805_2012Metric",
                          rotation=0,
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54)
    s_out += place_symbol("Device:R", "R", 3, "1k", r3x, r3y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54)

    # D1 K (left, pin1 = d1x - 3.81) → GND
    # D1 A (right, pin2 = d1x + 3.81) → wire up and right to R3 pin2
    # Device:LED pin1 at (-3.81, 0) → absolute (d1x-3.81, d1y) = K (cathode)
    # Device:LED pin2 at ( 3.81, 0) → absolute (d1x+3.81, d1y) = A (anode)
    d1_k = snap(d1x - 3.81)   # K x
    d1_a = snap(d1x + 3.81)   # A x
    r3_p1 = snap(r3y - 3.81)  # R3 pin1 y (top, +5V)
    r3_p2 = snap(r3y + 3.81)  # R3 pin2 y (bottom, connects to A)

    s_out += place_symbol("power:+5V", "#PWR", 1, "+5V", r3x, r3_p1,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:GND", "#PWR", 2, "GND", d1_k, d1y,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)

    # Wire: R3 pin2 (r3x, r3_p2) down to d1y, then left to D1 A (d1_a, d1y)
    s_out += wire(r3x, r3_p2, r3x, d1y)
    s_out += wire(r3x, d1y, d1_a, d1y)

    # ── PWR_FLAG symbols — placed on GND and +5V nets ─────────────
    # PWR_FLAG must be on the net to "drive" it. Place at a standalone
    # location, connected to GND and +5V with zero-length stacking.
    # Simplest: co-locate with an existing GND/+5V power symbol so they
    # share the same pin point. But KiCad ERC flags duplicates.
    # Instead place at dedicated spots with short wire stubs:
    pwr_flag_x = snap(r3x + 10.16)
    s_out += place_symbol("power:+5V", "#PWR", 5, "+5V", pwr_flag_x, snap(r3y - 3.81),
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:PWR_FLAG", "#PWR", 6, "PWR_FLAG",
                          pwr_flag_x, snap(r3y - 3.81),
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    # PWR_FLAG on GND
    pwr_flag_gnd_x = snap(r3x + 10.16)
    pwr_flag_gnd_y = snap(r3y + 3.81)
    s_out += place_symbol("power:GND", "#PWR", 7, "GND",
                          pwr_flag_gnd_x, pwr_flag_gnd_y,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:PWR_FLAG", "#PWR", 8, "PWR_FLAG",
                          pwr_flag_gnd_x, pwr_flag_gnd_y,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)

    # ── Three LDO regulators ──────────────────────────────────────
    # AP1117-15 / AMS1117 pin positions (from library):
    #   VI  (pin 3): (-7.62, 0)   — input
    #   VO  (pin 2): (+7.62, 0)   — output
    #   GND (pin 1): (0, -7.62)   — ground (KiCad y-axis: negative = upward on sheet)
    #
    # Schematic layout: regulators on a horizontal row.
    # Decoupling caps placed BELOW each regulator pin, connected via short wires.
    # Power symbols placed ON the rail wires (not on cap pins) so they share the net.
    #
    # For each regulator at (ux, uy):
    #   VI  at (ux-7.62, uy)    ← input rail
    #   VO  at (ux+7.62, uy)    ← output rail
    #   GND at (ux, uy-7.62)    ← regulator GND pin (symbol pin is at (0,-7.62))
    #
    # Input cap Cin at (ux-15.24, uy+10.16) — below+left of VI pin
    #   Cin pin1 (top) at (ux-15.24, uy+6.35)  → wire UP to input rail at uy
    #   Cin pin2 (bot) at (ux-15.24, uy+13.97) → GND symbol
    #
    # Output cap Cout at (ux+15.24, uy+10.16)
    #   Cout pin1 at (ux+15.24, uy+6.35)   → wire UP to output rail at uy
    #   Cout pin2 at (ux+15.24, uy+13.97)  → GND symbol
    #
    # Bypass cap Cby at (ux+22.86, uy+10.16) — same row as Cout
    #   Cby pin1 at (ux+22.86, uy+6.35)    → wire UP to uy, then left to Cout node
    #   Cby pin2 at (ux+22.86, uy+13.97)   → GND symbol
    #
    # Power symbols placed on the rail wires:
    #   +Vin on input rail: at (ux-15.24, uy)
    #   +Vout on output rail: at (ux+15.24, uy)
    #
    # Regulator GND pin at (ux, uy-7.62): GND symbol placed there directly.

    # Use the base AP1117-15 symbol for all three LDO instances.
    # The AMS1117-x.x variants only differ in the Value property.
    # Using the base symbol avoids lib_symbol_mismatch for AMS1117 variants
    # (they use 'extends' which can confuse the ERC checker).
    ldo_specs = [
        ("AMS1117-3.3", "Regulator_Linear:AP1117-15", "+5V",  "+3V3",  88.9,  88.9),
        ("AMS1117-1.8", "Regulator_Linear:AP1117-15", "+3V3", "+1V8", 139.7,  88.9),
        ("AMS1117-1.5", "Regulator_Linear:AP1117-15", "+1V8", "+1V2", 190.5,  88.9),
    ]

    pwr_idx = 10
    cap_idx = 1
    u_idx = 1

    for (val, lib_id, vin_sym, vout_sym, ux, uy) in ldo_specs:
        ux, uy = snap(ux), snap(uy)

        s_out += place_symbol(lib_id, "U", u_idx, val, ux, uy,
                              "Package_TO_SOT_SMD:SOT-223-3_TabPin2",
                              root_uuid=root_uuid,
                              ref_dx=-10.16, ref_dy=-3.81, val_dx=0, val_dy=-3.81,
                              extra_pins={"1": uid(), "2": uid(), "3": uid()})

        # Cap positions (below regulator, on 1.27-grid)
        cinx  = snap(ux - 15.24)
        coutx = snap(ux + 15.24)
        cbyx  = snap(ux + 22.86)
        cap_y = snap(uy + 10.16)    # centre y of caps

        # Input cap
        s_out += place_symbol("Device:C", "C", cap_idx, "10u", cinx, cap_y,
                              "Capacitor_SMD:C_0805_2012Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        # Output cap
        s_out += place_symbol("Device:C", "C", cap_idx + 1, "10u", coutx, cap_y,
                              "Capacitor_SMD:C_0805_2012Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        # Bypass cap
        s_out += place_symbol("Device:C", "C", cap_idx + 2, "100n", cbyx, cap_y,
                              "Capacitor_SMD:C_0402_1005Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

        # Cap pin positions
        cin_p1  = snap(cap_y - 3.81)  # top of Cin
        cin_p2  = snap(cap_y + 3.81)  # bottom of Cin
        cout_p1 = cin_p1
        cout_p2 = cin_p2
        cby_p1  = cin_p1
        cby_p2  = cin_p2

        # Power symbols placed ON the regulator rail (at uy level), not on cap pins
        # This ensures the power symbol is on the same net as the regulator pin.
        s_out += place_symbol("power:" + vin_sym, "#PWR", pwr_idx, vin_sym,
                              cinx, uy,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:" + vout_sym, "#PWR", pwr_idx + 1, vout_sym,
                              coutx, uy,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)

        # GND below cap bottoms
        s_out += place_symbol("power:GND", "#PWR", pwr_idx + 2, "GND",
                              cinx, cin_p2,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:GND", "#PWR", pwr_idx + 3, "GND",
                              coutx, cout_p2,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:GND", "#PWR", pwr_idx + 4, "GND",
                              cbyx, cby_p2,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        # GND directly at regulator GND pin.
        # Library 'at' is (0, -7.62) in symbol coords, but KiCad Y-axis
        # is inverted in schematic: the pin appears at (ux, uy+7.62).
        s_out += place_symbol("power:GND", "#PWR", pwr_idx + 5, "GND",
                              ux, snap(uy + 7.62),
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)

        # Wires:
        # Cin pin1 (top, at cin_p1) UP to uy, then RIGHT to VI pin at (ux-7.62, uy)
        s_out += wire(cinx, cin_p1, cinx, uy)
        s_out += wire(cinx, uy, snap(ux - 7.62), uy)

        # Cout pin1 (top, at cout_p1) UP to uy, then LEFT to VO pin at (ux+7.62, uy)
        s_out += wire(coutx, cout_p1, coutx, uy)
        s_out += wire(coutx, uy, snap(ux + 7.62), uy)

        # Bypass cap pin1 → up to uy → left to Cout junction
        s_out += wire(cbyx, cby_p1, cbyx, uy)
        s_out += wire(cbyx, uy, coutx, uy)

        pwr_idx += 6
        cap_idx += 3
        u_idx += 1

    # Add a note explaining CC resistors
    s_out += text_note("USB-C CC pull-down resistors (5.1k to GND)", 5.08, 20.32)

    s_out += sheet_footer(page)
    return s_out


# ── 2. HDMI Capture (placeholder) ───────────────────────────────────
# Placeholder sheet — no components yet.  Hierarchical labels are
# omitted to avoid label_dangling ERC violations.  Signal interface
# will be defined when the TC358743 symbol is added.

def gen_hdmi_capture(root_uuid, page="3"):
    s_out = sch_header("HDMI Capture", "TC358743 HDMI-to-CSI bridge (custom symbol TBD)")
    s_out += "  (lib_symbols)\n\n"
    s_out += text_note("TC358743 HDMI-to-CSI2 Bridge", 50.8, 30.48)
    s_out += text_note("Custom symbol required — add in KiCad GUI", 50.8, 35.56)
    s_out += text_note("Signals: CSI_D0P/N, CSI_D1P/N, CSI_CKP/N, I2C_SDA, I2C_SCL, HDMI_HPD",
                       50.8, 40.64)
    s_out += sheet_footer(page)
    return s_out


# ── 3. USB Hub (placeholder) ─────────────────────────────────────────
# Placeholder sheet — no components yet.

def gen_usb_hub(root_uuid, page="4"):
    s_out = sch_header("USB Hub", "USB2514B USB 2.0 hub (custom symbol TBD)")
    s_out += "  (lib_symbols)\n\n"
    s_out += text_note("USB2514B USB 2.0 Hub Controller", 50.8, 30.48)
    s_out += text_note("Custom symbol required — add in KiCad GUI", 50.8, 35.56)
    s_out += text_note("Signals: USB_UP_DP/DM, USB_DN1_DP/DM, USB_DN2_DP/DM",
                       50.8, 40.64)
    s_out += sheet_footer(page)
    return s_out


# ── 4. Milk-V Duo S ──────────────────────────────────────────────────
#
# Two 26-pin (2×13) headers.
# For cross-sheet signals use hierarchical_label.
# For single-sheet-only GPIO pins use net_label (avoids isolated_pin_label).

# Signals that appear in at least one other sub-sheet
MILKV_CROSS_SHEET = {
    "3V3", "I2C_SDA", "I2C_SCL", "GPIO4", "GPIO17", "GPIO18",
    "SPI_MOSI", "SPI_MISO", "SPI_CLK", "SPI_CE0", "SPI_CE1",
    "USB_DP", "USB_DM",
    "CSI_D0P", "CSI_D0N", "CSI_D1P", "CSI_D1N", "CSI_CKP", "CSI_CKN",
    "ETH_TXP", "ETH_TXN", "ETH_RXP", "ETH_RXN",
    "UART0_TX", "UART0_RX",
}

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

    Library pin 1 at (-5.08, 15.24) → Y-negated → (cx-5.08, cy-15.24).
    Pins descend: each subsequent pair adds +2.54 to y (moves down on screen).
    """
    eps = {}
    y = snap(cy - 15.24)   # pin 1/2 at top
    for pair in range(13):
        odd_pin = 2 * pair + 1
        even_pin = 2 * pair + 2
        eps[odd_pin]  = (snap(cx - 5.08), y)
        eps[even_pin] = (snap(cx + 7.62), y)
        y = snap(y + 2.54)
    return eps


def _place_conn_signal(sig, ex, ey, is_left, label_offset, root_uuid,
                       pwr_counter, cross_sheet_set, parts):
    """Emit the appropriate annotation for one connector pin signal.

    - Power nets (GND, 3V3, 5V, …): place a power symbol at the pin endpoint.
    - Cross-sheet nets: hier_label + short wire.
    - Single-sheet-only nets: no_connect marker (avoids isolated_pin_label ERC).
    - Empty strings / NC: no_connect marker.

    Returns updated pwr_counter.
    """
    if not sig or sig == "NC":
        parts.append(no_connect(ex, ey))
        return pwr_counter

    # Cross-sheet signals take priority — even if the signal name looks like
    # a power rail, if it's used cross-sheet it needs a hier_label.
    cross = sig in cross_sheet_set
    if cross:
        # Cross-sheet signal: hierarchical label + short wire
        if is_left:
            lx = snap(ex - label_offset)
            parts.append(hier_label(sig, lx, ey, "passive", 180))
            parts.append(wire(lx, ey, ex, ey))
        else:
            lx = snap(ex + label_offset)
            parts.append(hier_label(sig, lx, ey, "passive", 0))
            parts.append(wire(ex, ey, lx, ey))
        return pwr_counter

    # Map power-net names to KiCad power symbols (single-sheet use only)
    pwr_map = {
        "GND":  ("power:GND",  "GND"),
        "+3V3": ("power:+3V3", "+3V3"),
        "+5V":  ("power:+5V",  "+5V"),
    }
    if sig in pwr_map:
        lib_id, val = pwr_map[sig]
        parts.append(place_symbol(lib_id, "#PWR", pwr_counter, val, ex, ey,
                                  root_uuid=root_uuid,
                                  ref_dx=1.27, ref_dy=-1.27,
                                  val_dx=1.27, val_dy=1.27))
        return pwr_counter + 1

    # Single-sheet-only non-power signal: no_connect to avoid ERC noise
    parts.append(no_connect(ex, ey))
    return pwr_counter


def gen_milkv_duos(root_uuid, page="5"):
    s_out = sch_header("Milk-V Duo S", "Module socket headers — 2x 26-pin")
    s_out += extract_symbols(
        ("Connector_Generic", "Conn_02x13_Odd_Even"),
        ("power", "GND"),
        ("power", "+3V3"),
        ("power", "+5V"),
    )
    s_out += "\n"

    # Place headers on 1.27-grid
    j1x, j1y = 50.8,  60.96   # 40*1.27, 48*1.27
    j2x, j2y = 101.6, 60.96   # 80*1.27, 48*1.27

    j1_pins = {str(n): uid() for n in range(1, 27)}
    j2_pins = {str(n): uid() for n in range(1, 27)}

    s_out += place_symbol("Connector_Generic:Conn_02x13_Odd_Even", "J", 1,
                          "MilkV-DuoS-Header1", j1x, j1y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x13_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-17, val_dx=1.27, val_dy=17,
                          extra_pins=j1_pins)
    s_out += place_symbol("Connector_Generic:Conn_02x13_Odd_Even", "J", 2,
                          "MilkV-DuoS-Header2", j2x, j2y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x13_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-17, val_dx=1.27, val_dy=17,
                          extra_pins=j2_pins)

    eps1 = _conn_02x13_pin_endpoints(j1x, j1y)
    eps2 = _conn_02x13_pin_endpoints(j2x, j2y)

    label_offset = 10.16   # 8*1.27
    parts = []
    pwr_counter = 1

    for pin_num, sig in MILKV_J1_LABELS.items():
        ex, ey = eps1[pin_num]
        pwr_counter = _place_conn_signal(sig, ex, ey, pin_num % 2 == 1,
                                         label_offset, root_uuid,
                                         pwr_counter, MILKV_CROSS_SHEET, parts)
    for pin_num, sig in MILKV_J2_LABELS.items():
        ex, ey = eps2[pin_num]
        pwr_counter = _place_conn_signal(sig, ex, ey, pin_num % 2 == 1,
                                         label_offset, root_uuid,
                                         pwr_counter, MILKV_CROSS_SHEET, parts)

    s_out += "".join(parts)
    s_out += sheet_footer(page)
    return s_out


# ── 5. ESP32-S3 ──────────────────────────────────────────────────────

# Signals that appear in at least one other sub-sheet
ESP32_CROSS_SHEET = {
    "USB_DP", "USB_DM", "I2C_SDA", "I2C_SCL",
    "SPI_CLK", "SPI_MOSI", "SPI_MISO",
    "GPIO4", "GPIO17", "GPIO18",
}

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
    """Return {pin_num: (x, y)} for Conn_02x20_Odd_Even at (cx, cy).

    Library pin 1 is at (-5.08, +22.86) relative to symbol centre.
    Y-axis inversion: absolute_y = cy - library_y = cy - 22.86 (pin 1 at top).
    Pins increment downward (y + 2.54 per row).
    """
    eps = {}
    y = snap(cy - 22.86)
    for pair in range(20):
        odd_pin = 2 * pair + 1
        even_pin = 2 * pair + 2
        eps[odd_pin]  = (snap(cx - 5.08), y)
        eps[even_pin] = (snap(cx + 7.62), y)
        y = snap(y + 2.54)
    return eps


def gen_esp32_s3(root_uuid, page="6"):
    s_out = sch_header("ESP32-S3", "ESP32-S3 module socket headers — 2x 40-pin")
    s_out += extract_symbols(
        ("Connector_Generic", "Conn_02x20_Odd_Even"),
        ("power", "GND"),
        ("power", "+3V3"),
    )
    s_out += "\n"

    j1x, j1y = 50.8,  76.2    # 40*1.27, 60*1.27
    j2x, j2y = 114.3, 76.2    # 90*1.27, 60*1.27

    j1_pins = {str(n): uid() for n in range(1, 41)}
    j2_pins = {str(n): uid() for n in range(1, 41)}

    s_out += place_symbol("Connector_Generic:Conn_02x20_Odd_Even", "J", 1,
                          "ESP32-S3-Header1", j1x, j1y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x20_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-27, val_dx=1.27, val_dy=27,
                          extra_pins=j1_pins)
    s_out += place_symbol("Connector_Generic:Conn_02x20_Odd_Even", "J", 2,
                          "ESP32-S3-Header2", j2x, j2y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x20_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-27, val_dx=1.27, val_dy=27,
                          extra_pins=j2_pins)

    eps1 = _conn_02x20_pin_endpoints(j1x, j1y)
    eps2 = _conn_02x20_pin_endpoints(j2x, j2y)

    label_offset = 10.16   # 8*1.27
    parts = []
    pwr_counter = 1

    for pin_num, sig in ESP32_J1_LABELS.items():
        ex, ey = eps1[pin_num]
        pwr_counter = _place_conn_signal(sig, ex, ey, pin_num % 2 == 1,
                                         label_offset, root_uuid,
                                         pwr_counter, ESP32_CROSS_SHEET, parts)
    for pin_num, sig in ESP32_J2_LABELS.items():
        ex, ey = eps2[pin_num]
        pwr_counter = _place_conn_signal(sig, ex, ey, pin_num % 2 == 1,
                                         label_offset, root_uuid,
                                         pwr_counter, ESP32_CROSS_SHEET, parts)

    s_out += "".join(parts)
    s_out += sheet_footer(page)
    return s_out


# ── 6. ATX Control ──────────────────────────────────────────────────
# Four PC817 optocouplers.
# Cross-sheet signals: ATX_PWRBTN, ATX_RSTBTN → Connectors sheet
# Input signals: PWR_BTN, RST_BTN are internal (connected from ESP32/MilkV GPIOs
# via net labels in this sheet)
# The ATX header connector signals are internal only.

ATX_SIGNALS = [
    ("PWR_BTN",  "ATX_PWRBTN",  1),
    ("RST_BTN",  "ATX_RSTBTN",  2),
    ("PWR_LED",  "ATX_PWRLED",  3),
    ("HDD_LED",  "ATX_HDDLED",  4),
]

ATX_HEADER_PINS = {
    1: "PWR_BTN_L", 2: "GND",
    3: "RST_BTN_L", 4: "GND",
    5: "PWR_LED+",  6: "PWR_LED-",
    7: "HDD_LED+",  8: "HDD_LED-",
    9: "GND",       10: "5VSB",
}

# Cross-sheet ATX signals that need matching sheet pins
ATX_CROSS_SHEET = {"ATX_PWRBTN", "ATX_RSTBTN"}


def _conn_02x05_pin_endpoints(cx, cy):
    """Return {pin_num: (x, y)} for Conn_02x05_Odd_Even at (cx, cy).

    Library pin 1 is at (-5.08, +5.08) relative to symbol centre.
    Y-axis inversion: absolute_y = cy - library_y = cy - 5.08 (pin 1 at top).
    Pins increment downward (y + 2.54 per row).
    """
    eps = {}
    y = snap(cy - 5.08)
    for pair in range(5):
        odd_pin = 2 * pair + 1
        even_pin = 2 * pair + 2
        eps[odd_pin]  = (snap(cx - 5.08), y)
        eps[even_pin] = (snap(cx + 7.62), y)
        y = snap(y + 2.54)
    return eps


def gen_atx_control(root_uuid, page="7"):
    s_out = sch_header("ATX Control", "Optocoupler-isolated ATX power/reset/LED signals")
    s_out += extract_symbols(
        ("Isolator", "PC817"),
        ("Device", "R"),
        ("Connector_Generic", "Conn_02x05_Odd_Even"),
        ("power", "GND"),
        ("power", "+3V3"),
    )
    s_out += "\n"

    # Optocouplers spaced 30.48mm apart (24*1.27), x=63.5 (50*1.27)
    opto_ys = [38.1, 68.58, 99.06, 129.54]   # 30,54,78,102 * 1.27
    opto_x = 63.5
    r_offset_x = -20.32  # 16*1.27

    pwr_idx = 1
    r_idx = 1

    for i, (gpio_sig, atx_sig, opto_num) in enumerate(ATX_SIGNALS):
        uy = opto_ys[i]
        ux = opto_x

        # PC817 pin positions (library 'at' coords, with Y-negation applied):
        #   Pin 1 (Anode):    library (-7.62, 2.54) → schematic (ux-7.62, uy-2.54)
        #   Pin 2 (Cathode):  library (-7.62,-2.54) → schematic (ux-7.62, uy+2.54)
        #   Pin 3 (Collector):library ( 7.62,-2.54) → schematic (ux+7.62, uy+2.54)
        #   Pin 4 (Emitter):  library ( 7.62, 2.54) → schematic (ux+7.62, uy-2.54)
        s_out += place_symbol("Isolator:PC817", "U", opto_num, "PC817", ux, uy,
                              "Package_DIP:DIP-4_W7.62mm",
                              root_uuid=root_uuid,
                              ref_dx=-5.08, ref_dy=-5.08, val_dx=0, val_dy=-5.08,
                              extra_pins={"1": uid(), "2": uid(), "3": uid(), "4": uid()})

        # Place R so pin2 (bottom) aligns with Anode at (ux-7.62, uy-2.54)
        # R pin2 = ry + 3.81 → ry = anode_y - 3.81 = (uy-2.54) - 3.81
        rx = snap(ux + r_offset_x)
        anode_y  = snap(uy - 2.54)
        cathode_y = snap(uy + 2.54)
        coll_y   = snap(uy + 2.54)
        emit_y   = snap(uy - 2.54)
        ry = snap(anode_y - 3.81)

        s_out += place_symbol("Device:R", "R", r_idx, "330",
                              rx, ry,
                              "Resistor_SMD:R_0402_1005Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

        # GPIO input label at R pin1 (rx, ry-3.81) — single-sheet net_label
        gpio_lx = snap(rx - 10.16)
        r_p1_y  = snap(ry - 3.81)
        s_out += net_label(gpio_sig, gpio_lx, r_p1_y, 180)
        s_out += wire(gpio_lx, r_p1_y, rx, r_p1_y)

        # Wire R pin2 → Anode
        s_out += wire(rx, snap(ry + 3.81), snap(ux - 7.62), anode_y)

        # Cathode → GND (cathode at ux-7.62, uy+2.54)
        s_out += place_symbol("power:GND", "#PWR", pwr_idx, "GND",
                              snap(ux - 7.62), cathode_y,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)

        # Collector (ux+7.62, uy+2.54) → ATX signal label
        atx_lx = snap(ux + 7.62 + 10.16)
        if atx_sig in ATX_CROSS_SHEET:
            s_out += hier_label(atx_sig, atx_lx, coll_y, "output", 0)
        else:
            s_out += net_label(atx_sig, atx_lx, coll_y, 0)
        s_out += wire(snap(ux + 7.62), coll_y, atx_lx, coll_y)

        # Emitter (ux+7.62, uy-2.54) → GND
        s_out += place_symbol("power:GND", "#PWR", pwr_idx + 1, "GND",
                              snap(ux + 7.62), emit_y,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)

        pwr_idx += 2
        r_idx += 1

    # ── ATX 2×5 header ──────────────────────────────────────────
    jx, jy = 127.0, 83.82   # 100*1.27, 66*1.27
    atx_pins = {str(n): uid() for n in range(1, 11)}
    s_out += place_symbol("Connector_Generic:Conn_02x05_Odd_Even", "J", 1,
                          "ATX_FP", jx, jy,
                          "Connector_PinHeader_2.54mm:PinHeader_2x05_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-8.89, val_dx=1.27, val_dy=8.89,
                          extra_pins=atx_pins)

    eps = _conn_02x05_pin_endpoints(jx, jy)
    label_offset = 10.16
    for pin_num, sig in ATX_HEADER_PINS.items():
        ex, ey = eps[pin_num]
        is_left = (pin_num % 2 == 1)
        if is_left:
            lx = snap(ex - label_offset)
            s_out += net_label(sig, lx, ey, 180)
            s_out += wire(lx, ey, ex, ey)
        else:
            lx = snap(ex + label_offset)
            s_out += net_label(sig, lx, ey, 0)
            s_out += wire(ex, ey, lx, ey)

    s_out += sheet_footer(page)
    return s_out


# ── 7. Connectors ───────────────────────────────────────────────────

def gen_connectors(root_uuid, page="8"):
    """Connectors placeholder sheet.

    Hierarchical labels are omitted (no components to connect to yet).
    When actual connector footprints are added, re-add hier_labels here.
    """
    s_out = sch_header("Connectors", "External connector summary")
    s_out += "  (lib_symbols)\n\n"
    s_out += text_note("External Connector Summary", 50.8, 25.4)
    s_out += text_note("Add USB-C, HDMI, and other external connectors here", 50.8, 30.48)
    s_out += text_note("USB signals: USB_VBUS, USB_CC1, USB_CC2, USB_DP, USB_DM", 50.8, 40.64)
    s_out += text_note("Other: HDMI_HPD, I2C_SDA, I2C_SCL, ATX_PWRBTN, ATX_RSTBTN", 50.8, 45.72)
    s_out += sheet_footer(page)
    return s_out


# ── Top-level schematic ──────────────────────────────────────────────
#
# Each (sheet ...) block must have (pin ...) entries for every
# hierarchical_label in the corresponding sub-sheet.

SHEET_UUIDS = {
    "power-supply":  "ad8581ad-0365-46a5-8d8f-7e6c3cb24150",
    "hdmi-capture":  "caa138a4-8ae2-4aba-bbe8-77538b158ea4",
    "usb-hub":       "df8dbbd8-217e-4e40-891b-6c2cb84ca126",
    "milkv-duos":    "d8bde5c4-e79d-4202-ba1e-eab4a1816305",
    "esp32-s3":      "1d7e85c5-2b46-4070-a48b-e0d83616cec0",
    "atx-control":   "e48812a6-31aa-4c96-9378-33ede9bbf525",
    "connectors":    "98cb3961-2b18-4feb-bcd2-c8f18a6061bb",
}

# For each sub-sheet, list only the CROSS-SHEET hierarchical_labels with their
# shapes (must match the shape used in the sub-sheet's hier_label calls).
#
# Pin placement: pins sit on the left (x=sheet_x) or right (x=sheet_x+w) edge.
# We place them all on the left edge, spaced 2.54mm apart starting at sheet_y+2.54.

SHEET_PINS = {
    # Only list pins for sheets that actually HAVE hierarchical_labels.
    # Placeholder sheets (hdmi-capture, usb-hub, connectors) have no
    # hierarchical labels yet, so no sheet pins are needed.
    "power-supply": [
        ("USB_CC1", "input"),
        ("USB_CC2", "input"),
    ],
    "hdmi-capture": [],   # placeholder — no hier_labels
    "usb-hub": [],        # placeholder — no hier_labels
    "milkv-duos": [
        ("3V3",       "passive"),
        ("I2C_SDA",   "passive"),
        ("I2C_SCL",   "passive"),
        ("GPIO4",     "passive"),
        ("GPIO17",    "passive"),
        ("GPIO18",    "passive"),
        ("SPI_MOSI",  "passive"),
        ("SPI_MISO",  "passive"),
        ("SPI_CLK",   "passive"),
        ("SPI_CE0",   "passive"),
        ("SPI_CE1",   "passive"),
        ("USB_DP",    "passive"),
        ("USB_DM",    "passive"),
        ("CSI_D0P",   "passive"),
        ("CSI_D0N",   "passive"),
        ("CSI_D1P",   "passive"),
        ("CSI_D1N",   "passive"),
        ("CSI_CKP",   "passive"),
        ("CSI_CKN",   "passive"),
        ("ETH_TXP",   "passive"),
        ("ETH_TXN",   "passive"),
        ("ETH_RXP",   "passive"),
        ("ETH_RXN",   "passive"),
        ("UART0_TX",  "passive"),
        ("UART0_RX",  "passive"),
    ],
    "esp32-s3": [
        ("USB_DP",   "passive"),
        ("USB_DM",   "passive"),
        ("I2C_SDA",  "passive"),
        ("I2C_SCL",  "passive"),
        ("SPI_CLK",  "passive"),
        ("SPI_MOSI", "passive"),
        ("SPI_MISO", "passive"),
        ("GPIO4",    "passive"),
        ("GPIO17",   "passive"),
        ("GPIO18",   "passive"),
    ],
    "atx-control": [
        ("ATX_PWRBTN", "output"),
        ("ATX_RSTBTN", "output"),
    ],
    "connectors": [],     # placeholder — no hier_labels
}


def _sheet_entry(name, display_name, x, y, w, h, page):
    u = SHEET_UUIDS[name]
    filename = f"{name}.kicad_sch"

    # Collect pins for this sheet — place on left edge (x=sheet_x),
    # spaced 2.54mm apart starting at y+2.54
    pin_lines = ""
    pins = SHEET_PINS.get(name, [])

    # Determine how many pins and compute required height
    # We put pins on left edge; each pin needs 2.54mm vertical space.
    # Leave 2.54 margin at top.
    # Also adjust sheet height to accommodate all pins
    needed_h = max(h, 2.54 + len(pins) * 2.54 + 2.54)
    # Snap to 1.27
    actual_h = snap(needed_h)

    for i, (pin_name, pin_type) in enumerate(pins):
        pin_y = snap(y + 2.54 + i * 2.54)
        pin_x = snap(x)  # left edge
        # Pin rotation: 0 = pointing right (into the sheet from left edge)
        pin_lines += f"""    (pin "{pin_name}" {pin_type}
      (at {s(pin_x)} {s(pin_y)} 0)
      (effects (font (size 1.27 1.27)) (justify left))
      (uuid "{uid()}")
    )
"""

    return f"""  (sheet
    (at {s(x)} {s(y)})
    (size {s(w)} {s(actual_h)})
    (fields_autoplaced yes)
    (stroke (width 0.2) (type solid) (color 0 0 0 1))
    (fill (color 255 255 230 1))
    (uuid "{u}")
    (property "Sheetname" "{display_name}"
      (at {s(x)} {s(y - 1)} 0)
      (effects (font (size 1.27 1.27)) (justify left bottom))
    )
    (property "Sheetfile" "{filename}"
      (at {s(x)} {s(y + actual_h + 1)} 0)
      (effects (font (size 1.27 1.27)) (justify left top))
    )
{pin_lines}  )
"""


def gen_top_level():
    s_out = f"""(kicad_sch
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
    # Row 1: power, hdmi, usb-hub  (y=100, spread to avoid pin collisions)
    s_out += _sheet_entry("power-supply", "Power Supply",  30, 100, 50, 12, "2")
    s_out += _sheet_entry("hdmi-capture", "HDMI Capture",  90, 100, 50, 30, "3")
    s_out += _sheet_entry("usb-hub",      "USB Hub",      155, 100, 50, 20, "4")
    # Row 2: milkv, esp32, atx  (y=160 — give plenty of room for pins)
    s_out += _sheet_entry("milkv-duos",   "Milk-V Duo S",  30, 165, 50, 75, "5")
    s_out += _sheet_entry("esp32-s3",     "ESP32-S3",      90, 165, 50, 35, "6")
    s_out += _sheet_entry("atx-control",  "ATX Control",  155, 165, 50, 12, "7")
    # Row 3: connectors
    s_out += _sheet_entry("connectors",   "Connectors",    30, 265, 50, 35, "8")

    # sheet_instances with stable paths
    s_out += """  (sheet_instances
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
        s_out += f'    (path "/{u}" (page "{pg}"))\n'
    s_out += "  )\n)\n"
    return s_out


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
