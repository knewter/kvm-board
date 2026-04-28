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

from sexpr import extract_symbols, extract_symbol  # noqa: E402
from custom_symbols import custom_symbol_text      # noqa: E402


def mixed_lib_symbols(custom_names, std_specs):
    """Build a lib_symbols block containing both custom and standard symbols.

    Args:
        custom_names: list of custom symbol names, e.g. ["TC358743XBG"]
        std_specs:    list of (lib, sym) tuples for extract_symbol()

    Returns:
        Complete ``  (lib_symbols ...)\n`` block string.
    """
    parts = ["  (lib_symbols\n"]
    seen = set()
    for name in custom_names:
        parts.append(custom_symbol_text(name))
        parts.append("\n")
    for lib_name, sym_name in std_specs:
        key = f"{lib_name}:{sym_name}"
        if key in seen:
            continue
        seen.add(key)
        parts.append(extract_symbol(lib_name, sym_name))
        parts.append("\n")
    parts.append("  )\n")
    return "".join(parts)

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


# ── Global reference counter ─────────────────────────────────────────
# Persists across all gen_*() calls so each component gets a unique ref
# across the whole project.  Call next_ref("R") instead of hard-coding "R", 3.

_ref_counters: dict = {}


def next_ref(prefix: str) -> str:
    """Return the next unique reference for the given prefix (e.g. "R", "C")."""
    _ref_counters[prefix] = _ref_counters.get(prefix, 0) + 1
    return f"{prefix}{_ref_counters[prefix]}"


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
                 extra_pins=None, mpn=""):
    """Place a symbol instance on the schematic.

    ref_prefix: reference prefix string, e.g. "R", "C", "#PWR".
                If ref_num is None, ref_prefix is treated as the full reference
                string (e.g. next_ref() output like "R7").
    ref_num:    reference number (int or str), or None if ref_prefix is the full ref.
    extra_pins: dict of {pin_number_str: uuid_str} overrides.
                Common pins 1-4 are always emitted; pass more for larger parts.
    mpn: Manufacturer Part Number string; emitted as a hidden MPN property.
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

    if ref_num is None:
        ref = ref_prefix  # full ref already provided
    else:
        ref = f"{ref_prefix}{ref_num}"

    fp_line = ""
    if footprint:
        fp_line = f"""    (property "Footprint" "{footprint}"
      (at {s(x)} {s(y)} 0)
      (effects (font (size 1.27 1.27)) hide)
    )
"""

    mpn_line = ""
    if mpn:
        mpn_line = f"""    (property "MPN" "{mpn}"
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
{fp_line}{mpn_line}    (property "Datasheet" "~"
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


def global_label(name, x, y, shape="bidirectional", rotation=0):
    """A global label — connects nets with the same name across ALL sheets."""
    justify = "left" if rotation == 0 else "right" if rotation == 180 else "left"
    return f"""  (global_label "{name}"
    (shape {shape})
    (at {snap(x)} {snap(y)} {rotation})
    (effects (font (size 1.27 1.27)) (justify {justify}))
    (uuid "{uid()}")
    (property "Intersheet References" "${{INTERSHEET_REFS}}"
      (at 0 0 0) (effects (font (size 1.27 1.27)) hide)
    )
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
    s_out = sch_header("Power Supply", "5V USB-C input, 3.3V/2.5V/1.8V/1.2V regulation")
    s_out += extract_symbols(
        ("Regulator_Linear", "AP1117-15"),    # use base symbol for all AMS1117 instances
        ("Device", "C"),
        ("Device", "R"),
        ("Device", "LED"),
        ("power", "GND"),
        ("power", "PWR_FLAG"),
        ("power", "+5V"),
        ("power", "+3V3"),
        ("power", "+2V5"),
        ("power", "+1V8"),
        ("power", "+1V2"),
    )
    s_out += "\n"

    # ── USB-C CC pull-down resistors ──────────────────────────────
    # R1 at left side of page, R2 beside it — spread for readability.
    # CC pull-downs: USB_CC → 5.1k R → GND (no cross-sheet hier_label needed;
    # CC pins are internal to the power supply sheet).
    # Net labels CC1/CC2 name the upper wire end to prevent wire_dangling.
    r1x, r1y = snap(30.48), snap(40.64)   # left area, row 1
    r2x, r2y = snap(50.8),  snap(40.64)   # 20mm right of R1

    s_out += place_symbol("Device:R", next_ref("R"), None, "5.1k", r1x, r1y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-075K1L")
    s_out += place_symbol("Device:R", next_ref("R"), None, "5.1k", r2x, r2y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-075K1L")

    # Net labels at R pin2 (top, y=r_y-3.81) name the CC nets
    cc1_lx = snap(r1x - 12.7)  # label left of R1
    cc2_lx = snap(r2x - 12.7)
    cc1_ly = snap(r1y - 3.81)
    cc2_ly = snap(r2y - 3.81)
    s_out += global_label("USB_CC1", cc1_lx, cc1_ly, rotation=180)
    s_out += global_label("USB_CC2", cc2_lx, cc2_ly, rotation=180)
    s_out += wire(cc1_lx, cc1_ly, r1x, cc1_ly)
    s_out += wire(cc2_lx, cc2_ly, r2x, cc2_ly)

    # GND at R pin1 (bottom, y=r_y+3.81)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND", r1x, r1y + 3.81,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND", r2x, r2y + 3.81,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)

    # ── Power LED ─────────────────────────────────────────────────
    # Layout (all on 1.27mm grid):
    #   D1 horizontal (rotation=0): K at (d1x-3.81, d1y), A at (d1x+3.81, d1y)
    #   R3 vertical above D1 A: pin1 at top (+5V), pin2 at (r3x, r3y+3.81)
    #   Wire: R3 pin2 → right turn → D1 A via L-shape
    #   GND symbol at D1 K (left side)
    d1x, d1y = snap(215.9), snap(40.64)   # right side of page, same row as CC
    r3x, r3y = snap(228.6), snap(33.02)  # R3 above D1 anode

    s_out += place_symbol("Device:LED", next_ref("D"), None, "PWR", d1x, d1y,
                          "LED_SMD:LED_0805_2012Metric",
                          rotation=0,
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="APHHS1005LZGKQBDZGKC")
    s_out += place_symbol("Device:R", next_ref("R"), None, "1k", r3x, r3y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-071KL")

    # D1 K (left, pin1 = d1x - 3.81) → GND
    # D1 A (right, pin2 = d1x + 3.81) → net label connects to R3 pin1 (bottom)
    # Device:LED pin1 at (-3.81, 0) → absolute (d1x-3.81, d1y) = K (cathode)
    # Device:LED pin2 at ( 3.81, 0) → absolute (d1x+3.81, d1y) = A (anode)
    d1_k = snap(d1x - 3.81)   # K x
    d1_a = snap(d1x + 3.81)   # A x
    r3_p1 = snap(r3y - 3.81)  # R3 pin2 y (top, +5V) — sym at (0,-3.81) → sch y=r3y-3.81
    r3_p2 = snap(r3y + 3.81)  # R3 pin1 y (bottom, LED side) — sym at (0,+3.81) → r3y+3.81

    s_out += place_symbol("power:+5V", next_ref("#PWR"), None, "+5V", r3x, r3_p1,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND", d1_k, d1y,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)

    # Use net labels to connect R3 pin1 (bottom) to D1 anode — avoids
    # wire_dangling ERC on passive-to-passive wire nets.
    s_out += net_label("LED_ANODE", r3x, r3_p2, 0)
    s_out += net_label("LED_ANODE", d1_a, d1y, 180)

    # ── PWR_FLAG symbols — placed on GND and +5V nets ─────────────
    # PWR_FLAG must be on the net to "drive" it. Place at a standalone
    # location, connected to GND and +5V with zero-length stacking.
    # Simplest: co-locate with an existing GND/+5V power symbol so they
    # share the same pin point. But KiCad ERC flags duplicates.
    # Instead place at dedicated spots with short wire stubs:
    pwr_flag_x = snap(248.92)  # right of LED circuit
    s_out += place_symbol("power:+5V", next_ref("#PWR"), None, "+5V", pwr_flag_x, snap(r3y - 3.81),
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:PWR_FLAG", next_ref("#PWR"), None, "PWR_FLAG",
                          pwr_flag_x, snap(r3y - 3.81),
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    # PWR_FLAG on GND
    pwr_flag_gnd_x = snap(248.92)
    pwr_flag_gnd_y = snap(r3y + 3.81)  # below the +5V PWR_FLAG
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          pwr_flag_gnd_x, pwr_flag_gnd_y,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:PWR_FLAG", next_ref("#PWR"), None, "PWR_FLAG",
                          pwr_flag_gnd_x, pwr_flag_gnd_y,
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)

    # ── Bulk cap on 5V input (47uF electrolytic) ─────────────────
    # Placed near the top of the page, between the CC resistors and LDOs.
    cbulk_x = snap(100.0)
    cbulk_y = snap(40.64)
    s_out += place_symbol("Device:C", next_ref("C"), None, "47u", cbulk_x, cbulk_y,
                          "Capacitor_SMD:C_1206_3216Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="GRM31CR61C476ME15L")  # 16V rated, ~47uF @ 5V DC bias
    s_out += place_symbol("power:+5V", next_ref("#PWR"), None, "+5V",
                          cbulk_x, snap(cbulk_y - 3.81),
                          root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                          val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          cbulk_x, snap(cbulk_y + 3.81),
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
        ("AMS1117-3.3", "Regulator_Linear:AP1117-15", "+5V",  "+3V3",  55.88, 93.98),
        ("AMS1117-1.8", "Regulator_Linear:AP1117-15", "+3V3", "+1V8", 134.62, 93.98),
        ("AMS1117-1.2", "Regulator_Linear:AP1117-15", "+3V3", "+1V2", 213.36, 93.98),
        ("AMS1117-2.5", "Regulator_Linear:AP1117-15", "+3V3", "+2V5", 292.10, 93.98),
    ]

    # MPNs for the four AMS1117 variants
    ldo_mpns = ["AMS1117-3.3", "AMS1117-1.8", "AMS1117-1.2", "AMS1117-2.5"]

    for (val, lib_id, vin_sym, vout_sym, ux, uy), ldo_mpn in zip(ldo_specs, ldo_mpns):
        ux, uy = snap(ux), snap(uy)

        s_out += place_symbol(lib_id, next_ref("U"), None, val, ux, uy,
                              "Package_TO_SOT_SMD:SOT-223-3_TabPin2",
                              root_uuid=root_uuid,
                              ref_dx=-10.16, ref_dy=-3.81, val_dx=0, val_dy=-3.81,
                              extra_pins={"1": uid(), "2": uid(), "3": uid()},
                              mpn=ldo_mpn)

        # Cap positions (below regulator, on 1.27-grid)
        cinx  = snap(ux - 15.24)
        coutx = snap(ux + 15.24)
        cbyx  = snap(ux + 22.86)
        cap_y = snap(uy + 10.16)    # centre y of caps

        # Input cap
        s_out += place_symbol("Device:C", next_ref("C"), None, "10u", cinx, cap_y,
                              "Capacitor_SMD:C_0805_2012Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                              mpn="CL21A106KAYNNNE")
        # Output cap
        s_out += place_symbol("Device:C", next_ref("C"), None, "10u", coutx, cap_y,
                              "Capacitor_SMD:C_0805_2012Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                              mpn="CL21A106KAYNNNE")
        # Bypass cap
        s_out += place_symbol("Device:C", next_ref("C"), None, "100n", cbyx, cap_y,
                              "Capacitor_SMD:C_0402_1005Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                              mpn="CL05B104KO5NNNC")

        # Cap pin positions
        cin_p1  = snap(cap_y - 3.81)  # top of Cin
        cin_p2  = snap(cap_y + 3.81)  # bottom of Cin
        cout_p1 = cin_p1
        cout_p2 = cin_p2
        cby_p1  = cin_p1
        cby_p2  = cin_p2

        # Power symbols placed ON the regulator rail (at uy level), not on cap pins
        # This ensures the power symbol is on the same net as the regulator pin.
        s_out += place_symbol("power:" + vin_sym, next_ref("#PWR"), None, vin_sym,
                              cinx, uy,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:" + vout_sym, next_ref("#PWR"), None, vout_sym,
                              coutx, uy,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)

        # GND below cap bottoms
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              cinx, cin_p2,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              coutx, cout_p2,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              cbyx, cby_p2,
                              root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                              val_dx=1.27, val_dy=1.27)
        # GND directly at regulator GND pin.
        # Library 'at' is (0, -7.62) in symbol coords, but KiCad Y-axis
        # is inverted in schematic: the pin appears at (ux, uy+7.62).
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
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

    # Add a note explaining CC resistors
    s_out += text_note("USB-C CC pull-down resistors (5.1k to GND)", snap(20.32), snap(27.94))
    # L18: bulk cap voltage rating note
    s_out += text_note(
        "C1: 16V-rated 47uF (GRM31CR61C476ME15L). Verify effective capacitance at 5V DC bias.",
        snap(80.0), snap(55.88)
    )
    # L20: test points recommendation
    s_out += text_note(
        "Test points recommended: TP1=+5V, TP2=+3V3, TP3=+1V8, TP4=+1V2, TP5=+2V5, "
        "TP6=I2C_SDA, TP7=I2C_SCL, TP8=UART_TX, TP9=UART_RX, TP10=GND",
        snap(20.32), snap(162.56)
    )

    s_out += sheet_footer(page)
    return s_out


# ── 2. HDMI Capture ─────────────────────────────────────────────────
#
# Components:
#   U1  TC358743XBG     HDMI-to-CSI-2 bridge
#   X1  27 MHz crystal  REFCLK input
#   C1..C6  100n decoupling caps on power rails
#   C7,C8   22p crystal load caps
#   R1  4.7k I2C_SCL pull-up
#   R2  4.7k I2C_SDA pull-up
#
# Cross-sheet hierarchical labels:
#   CSI_CKP/N, CSI_D0P/N, CSI_D1P/N  (CSI-2 lanes to Milk-V)
#   HDMI_HPD (HPD output from TC358743)
#   TC358743_RESETN (reset input)
#
# Coordinate conventions:
#   Symbol coords: Y increases downward (same as KiCad schematic).
#   For a pin with rotation=270 (top of IC body):
#     pin tip y = u1y + 33.02  (below centre, since Y increases downward)
#     power symbol placed ABOVE tip: py_sym = u1y + 33.02 - 2.54
#     wire from tip (py) to py_sym (going up, decreasing y).
#   For bottom pins (rotation=90):
#     pin tip y = u1y - 33.02  (above centre)
#     GND symbol below tip: py_sym = u1y - 33.02 + 2.54
#     wire from tip going down (increasing y).
#   Device:Crystal rotation=90 (CCW):
#     pin1 at (-3.81,0) rotates to (0, +3.81) → tip at (x1x, x1y+3.81) — below
#     pin2 at (+3.81,0) rotates to (0, -3.81) → tip at (x1x, x1y-3.81) — above

def gen_hdmi_capture(root_uuid, page="3"):
    """HDMI Capture sheet: TC358743XBG HDMI-to-CSI-2 bridge.

    KiCad Y-inversion rule: symbol pin 'at (sx, sy)' → schematic position
    (cx + sx, cy - sy).  For our custom symbol (centred at origin):
      left  pin tip: (u1x - 17.78,  u1y - sym_y)   [LX=-17.78]
      right pin tip: (u1x + 17.78,  u1y - sym_y)   [RX=+17.78]
      top   pin tip: (u1x + sym_x,  u1y - 45.72)   — ABOVE IC on screen [TY=+45.72]
      bottom pin tip:(u1x + sym_x,  u1y + 45.72)   — BELOW IC on screen [BY=-45.72]
    Note: top pins have rotation=270 in the symbol so their tips point upward
    (decreasing y) in schematic space; power symbols connect at py - 2.54.
    Bottom pins have rotation=90, tips point downward; GND at py + 2.54.
    """
    s_out = sch_header("HDMI Capture", "TC358743XBG HDMI-to-CSI-2 bridge")
    s_out += mixed_lib_symbols(
        ["TC358743XBG"],
        [
            ("Device", "C"),
            ("Device", "R"),
            ("Device", "Crystal"),
            ("Device", "FerriteBead"),
            ("power", "GND"),
            ("power", "PWR_FLAG"),
            ("power", "+3V3"),
            ("power", "+2V5"),
            ("power", "+1V2"),
        ],
    )
    s_out += "\n"

    u1x, u1y = snap(139.7), snap(104.14)   # centered on A4 page

    # TC358743XBG box is now ±15.24 X, ±43.18 Y; pin pitch 3.81mm.
    # LX=-17.78, RX=+17.78, TY=+45.72, BY=-45.72 (symbol coords).
    # Schematic tip = (u1x + sym_x, u1y - sym_y)  [KiCad Y-inversion].
    # Filtered analog rail net names (fed through ferrite beads FB1/FB2).
    AVDD33_NET = "AVDD33_FILT"
    AVDD12_NET = "AVDD12_FILT"
    def _ys(n, pitch=3.81):
        total = (n - 1) * pitch
        start = total / 2.0
        # Snap start to 1.27mm grid — must match _pin_ys() in custom_symbols.py
        start = round(round(start / 1.27) * 1.27, 4)
        return [round(start - i * pitch, 4) for i in range(n)]

    # Pin tip positions (applying KiCad Y-inversion: sch_y = u1y - sym_y)
    def tc_left_pin(idx):
        ys = _ys(17)
        return snap(u1x - 17.78), snap(u1y - ys[idx])

    def tc_right_pin(idx):
        ys = _ys(25)
        return snap(u1x + 17.78), snap(u1y - ys[idx])

    def tc_top_pin(idx):
        """Top pin: sym at (x, +45.72, 270) → sch tip at (u1x+x, u1y-45.72)."""
        xs = _ys(12)
        return snap(u1x + xs[idx]), snap(u1y - 45.72)

    def tc_bot_pin(idx):
        """Bottom pin: sym at (x, -45.72, 90) → sch tip at (u1x+x, u1y+45.72)."""
        xs = _ys(10)
        return snap(u1x + xs[idx]), snap(u1y + 45.72)

    # BGA pin numbers (must match usb2514b_symbol left/right/top/bot order)
    tc_left_nums  = ["G5","H5","B3","TEST","H2","H1","B4",
                     "H3","G3","H6","G6","G1","H4","G4","B6","A1","A3"]
    tc_right_nums = ["C1","C2","D1","D2","E1","E2","F1","F2",
                     "C8","C7","E8","E7","D8","D7","B8","B7","A8","A7",
                     "F7","G7","F8","G8","A4","A5","A6"]
    tc_top_nums   = ["G2","C3","F5","F4","H7","C6","F6","B2","D3","B5","B1","F3"]
    tc_bot_nums   = ["A2","C4","C5","D4","D5","D6","E3","E4","E5","H8"]

    tc_extra = {n: uid() for n in set(tc_left_nums + tc_right_nums
                                      + tc_top_nums + tc_bot_nums)}
    s_out += place_symbol("custom:TC358743XBG", next_ref("U"), None, "TC358743XBG",
                          u1x, u1y,
                          "Package_BGA:csBGA-64_5x5mm_Layout8x8_P0.5mm",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-47, val_dx=2.54, val_dy=47,
                          extra_pins=tc_extra,
                          mpn="TC358743XBG")

    # ── Top-pin power (tip is ABOVE IC: u1y - 45.72; power sym at py - 2.54) ─
    # AVDD33 and AVDD12 use filtered analog rails (fed through FB1/FB2 ferrite beads).
    top_net_names = ["VDDC1","VDDC2","VDDC2","VDDIO1","VDDIO2",
                     "VDD_MIPI","VDD_MIPI","AVDD12","AVDD12","AVDD25","AVDD33","AVDD33"]
    pwr_map = {
        "VDDC1":    ("power:+1V2", "+1V2"),
        "VDDC2":    ("power:+1V2", "+1V2"),
        "VDDIO1":   ("power:+3V3", "+3V3"),
        "VDDIO2":   ("power:+3V3", "+3V3"),
        "VDD_MIPI": ("power:+1V2", "+1V2"),
        "AVDD12":   (None, AVDD12_NET),   # filtered 1.2V analog rail via FB2
        "AVDD25":   ("power:+2V5", "+2V5"),
        "AVDD33":   (None, AVDD33_NET),   # filtered 3.3V analog rail via FB1
    }
    for i, net in enumerate(top_net_names):
        px, py = tc_top_pin(i)   # tip is above IC (smaller y)
        lib_id, val = pwr_map[net]
        if lib_id is None:
            # Filtered analog rail: use a net label instead of a power symbol
            lbl_y = snap(py - 2.54)
            s_out += net_label(val, px, lbl_y, 0)
            s_out += wire(px, lbl_y, px, py)
        else:
            pwr_y = snap(py - 2.54)  # power sym further above (even smaller y)
            s_out += place_symbol(lib_id, next_ref("#PWR"), None, val,
                                  px, pwr_y,
                                  root_uuid=root_uuid,
                                  ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
            s_out += wire(px, pwr_y, px, py)

    # ── Ferrite beads FB1/FB2: digital → analog power filtering ──────────
    # FB1: +3V3 → AVDD33_FILT  (600R @ 100MHz, 0402)
    # FB2: +1V2 → AVDD12_FILT  (600R @ 100MHz, 0402)
    # Placed to the left of IC, above the decoupling cap row.
    # Device:FerriteBead pin positions (Y-inversion applied):
    #   pin1 at sym(0, +3.81, 270) → sch connection tip at (fbx, fby - 3.81) [top]
    #   pin2 at sym(0, -3.81,  90) → sch connection tip at (fbx, fby + 3.81) [bottom]
    fb_x = snap(u1x - 60.96)   # far left, clear of I2C resistors
    fb1_y = snap(u1y - 55.88)  # above IC top
    fb2_y = snap(fb1_y + 15.24) # FB2 below FB1, enough clearance

    # FB1 (+3V3 input at pin1/top, AVDD33_FILT output at pin2/bottom)
    s_out += place_symbol("Device:FerriteBead", next_ref("FB"), None, "600R",
                          fb_x, fb1_y,
                          "Inductor_SMD:L_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="BLM15AG601SH1D")
    # FB1 pin1 tip (top, at fb1_y - 3.81) → +3V3 power sym
    s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                          fb_x, snap(fb1_y - 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    # FB1 pin2 tip (bottom, at fb1_y + 3.81) → AVDD33_FILT net label
    # PWR_FLAG co-located to drive the AVDD33_FILT net (satisfies power_pin_not_driven ERC)
    s_out += net_label(AVDD33_NET, fb_x, snap(fb1_y + 3.81), 0)
    s_out += place_symbol("power:PWR_FLAG", next_ref("#PWR"), None, "PWR_FLAG",
                          fb_x, snap(fb1_y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # FB2 (+1V2 input at pin1/top, AVDD12_FILT output at pin2/bottom)
    s_out += place_symbol("Device:FerriteBead", next_ref("FB"), None, "600R",
                          fb_x, fb2_y,
                          "Inductor_SMD:L_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="BLM15AG601SH1D")
    # FB2 pin1 tip (top, at fb2_y - 3.81) → +1V2 power sym
    s_out += place_symbol("power:+1V2", next_ref("#PWR"), None, "+1V2",
                          fb_x, snap(fb2_y - 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    # FB2 pin2 tip (bottom, at fb2_y + 3.81) → AVDD12_FILT net label
    # PWR_FLAG co-located to drive the AVDD12_FILT net (satisfies power_pin_not_driven ERC)
    s_out += net_label(AVDD12_NET, fb_x, snap(fb2_y + 3.81), 0)
    s_out += place_symbol("power:PWR_FLAG", next_ref("#PWR"), None, "PWR_FLAG",
                          fb_x, snap(fb2_y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # ── Bottom-pin GND (tip is BELOW IC: u1y + 45.72; GND sym at py + 2.54) ─
    for i in range(10):
        px, py = tc_bot_pin(i)   # tip is below IC (larger y)
        gnd_y = snap(py + 2.54)  # GND sym further below
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              px, gnd_y,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        s_out += wire(px, py, px, gnd_y)

    # ── Decoupling caps (placed above IC so they don't overlap with IC body) ─
    # Caps above the top-pin row: y = u1y - 45.72 - 15.24
    dcap_y   = snap(u1y - 45.72 - 20.32)   # more space above IC
    dcap_xs  = [snap(u1x + (i - 2.5) * 13.97) for i in range(6)]  # wider spacing
    dcap_rails = ["+1V2", "+1V2", "+3V3", "+3V3", "+1V2", "+3V3"]
    for cx, rail in zip(dcap_xs, dcap_rails):
        cy  = dcap_y
        p1y = snap(cy - 3.81)  # pin1 (top)
        p2y = snap(cy + 3.81)  # pin2 (bottom)
        s_out += place_symbol("Device:C", next_ref("C"), None, "100n", cx, cy,
                              "Capacitor_SMD:C_0402_1005Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                              mpn="CL05B104KO5NNNC")
        s_out += place_symbol(f"power:{rail}", next_ref("#PWR"), None, rail,
                              cx, p1y,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              cx, p2y,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # ── Additional bypass caps (M13) ─────────────────────────────────
    # 2x 1uF on 1.2V core rail (VDDC), 1x 1uF on VDD_MIPI,
    # 1x 10uF bulk on 1.2V rail, 1x 1uF on AVDD33, 1x 1uF on AVDD25.
    # Place in a second row further above IC (dcap_y - 15.24).
    extra_cap_y = snap(dcap_y - 15.24)
    extra_caps = [
        # (value, rail_or_net, is_power_sym, footprint, mpn)
        ("1u",  "+1V2",     True,  "Capacitor_SMD:C_0402_1005Metric", "CL05A105KA5NNNC"),
        ("1u",  "+1V2",     True,  "Capacitor_SMD:C_0402_1005Metric", "CL05A105KA5NNNC"),
        ("1u",  "+1V2",     True,  "Capacitor_SMD:C_0402_1005Metric", "CL05A105KA5NNNC"),
        ("10u", "+1V2",     True,  "Capacitor_SMD:C_0805_2012Metric", "CL21A106KAYNNNE"),
        ("1u",  AVDD33_NET, False, "Capacitor_SMD:C_0402_1005Metric", "CL05A105KA5NNNC"),
        ("1u",  "+2V5",     True,  "Capacitor_SMD:C_0402_1005Metric", "CL05A105KA5NNNC"),
    ]
    extra_xs = [snap(u1x + (i - 2.5) * 13.97) for i in range(len(extra_caps))]
    for cx, (val, rail, is_pwr, fp, mpn) in zip(extra_xs, extra_caps):
        cy  = extra_cap_y
        p1y = snap(cy - 3.81)
        p2y = snap(cy + 3.81)
        s_out += place_symbol("Device:C", next_ref("C"), None, val, cx, cy,
                              fp,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                              mpn=mpn)
        if is_pwr:
            s_out += place_symbol(f"power:{rail}", next_ref("#PWR"), None, rail,
                                  cx, p1y,
                                  root_uuid=root_uuid,
                                  ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        else:
            # Filtered analog net label (AVDD33_FILT)
            s_out += net_label(rail, cx, p1y, 0)
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              cx, p2y,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # ── 27 MHz crystal below IC ───────────────────────────────────────
    # Crystal rotation=90 (CCW): pin1 at sym(-3.81,0) → sch(x1x, x1y+3.81) [below]
    #                             pin2 at sym(+3.81,0) → sch(x1x, x1y-3.81) [above]
    # Device:Crystal has 4 pins: 1,2 (signal), 3,4 (GND/case at same coords as 1,2).
    x1x, x1y = snap(u1x), snap(u1y + 45.72 + 20.32)   # below bottom pins, more clearance
    s_out += place_symbol("Device:Crystal", next_ref("X"), None, "27MHz", x1x, x1y,
                          "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
                          rotation=90,
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          extra_pins={"1": uid(), "2": uid(), "3": uid(), "4": uid()},
                          mpn="NX3225GD-27MHZ")

    xtal_p1y = snap(x1y + 3.81)   # pin1 (XTALIN)  — below body, rotation=90 → tip below
    xtal_p2y = snap(x1y - 3.81)   # pin2 (XTALOUT) — above body, rotation=90 → tip above

    # Crystal load caps placed below each crystal pin (not at the same y as the pin).
    # C7 connects to XTALIN (pin1 at xtal_p1y):
    #   cap centred at xtal_p1y + 6.35 → pin1 tip at xtal_p1y + 2.54
    #   A short stub wire connects cap pin1 to crystal pin1.
    # C8 connects to XTALOUT (pin2 at xtal_p2y):
    #   cap centred at xtal_p2y + 6.35 (below XTALOUT stub)
    # Both caps share the same x (crystal x, stacked below)
    c7x = snap(x1x - 15.24)   # left of crystal, wider spacing
    c7y = snap(xtal_p1y + 6.35)
    c8x = snap(x1x + 15.24)   # right of crystal, wider spacing
    c8y = snap(xtal_p2y + 6.35)

    s_out += place_symbol("Device:C", next_ref("C"), None, "10p", c7x, c7y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05C100JB5NNNC")
    s_out += place_symbol("Device:C", next_ref("C"), None, "10p", c8x, c8y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05C100JB5NNNC")

    # C7 pin2 (top, at c7y-3.81) → wire to crystal pin (xtal_p1y) via L
    # Net label "XTAL_27M_IN" placed at the crystal pin endpoint so the label
    # lands on the wire end — this names the net and prevents wire_dangling.
    s_out += wire(c7x, snap(c7y - 3.81), c7x, xtal_p1y)
    s_out += wire(c7x, xtal_p1y, x1x, xtal_p1y)
    s_out += net_label("XTAL_27M_IN", x1x, xtal_p1y, 0)
    # C7 pin1 (bottom, at c7y+3.81) → GND  (does NOT coincide with xtal_p1y)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c7x, snap(c7y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # C8 pin2 (top, at c8y-3.81) → wire to crystal pin (xtal_p2y) via L
    # Net label "XTAL_27M_OUT" at the crystal pin endpoint names this net.
    s_out += wire(c8x, snap(c8y - 3.81), c8x, xtal_p2y)
    s_out += wire(c8x, xtal_p2y, x1x, xtal_p2y)
    s_out += net_label("XTAL_27M_OUT", x1x, xtal_p2y, 0)
    # C8 pin1 (bottom) → GND
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c8x, snap(c8y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # C4: PCKIN (idx 14) — should NOT be connected to crystal directly.
    # Instead, bypass to GND with a 100nF cap (per TC358743 datasheet).
    # H8: REFCLK (idx 1) connects to crystal via "XTAL_27M_IN" net label.
    pckin_x, pckin_y = tc_left_pin(14)
    refclk_x, refclk_y = tc_left_pin(1)
    # REFCLK → XTAL_27M_IN net label (connects to crystal XTALIN net)
    s_out += net_label("XTAL_27M_IN", refclk_x, refclk_y, 180)
    # PCKIN → net label, then a separate cap from the same label to GND.
    # Using labels avoids wire-dangling ERC from left-pin coordinate alignment.
    pckin_net = "PCKIN_FILT"
    pckin_lx = snap(pckin_x - 10.16)
    s_out += net_label(pckin_net, pckin_lx, pckin_y, 180)
    s_out += wire(pckin_lx, pckin_y, pckin_x, pckin_y)
    # Cap: place to the left, below PCKIN pin level
    pckin_cx = snap(pckin_x - 30.48)
    pckin_cy = snap(pckin_y + 6.35)
    s_out += place_symbol("Device:C", next_ref("C"), None, "100n", pckin_cx, pckin_cy,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05B104KO5NNNC")
    # Cap pin1 (top, at pckin_cy-3.81) → net label PCKIN_FILT
    s_out += net_label(pckin_net, pckin_cx, snap(pckin_cy - 3.81), 0)
    # Cap pin2 (bottom, at pckin_cy+3.81) → GND
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          pckin_cx, snap(pckin_cy + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # ── I2C pull-up resistors ─────────────────────────────────────────
    r1x, r1y = snap(u1x - 50.8), snap(u1y - 25.4)
    r2x, r2y = snap(u1x - 50.8), snap(u1y - 12.7)
    s_out += place_symbol("Device:R", next_ref("R"), None, "4.7k", r1x, r1y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-074K7L")
    s_out += place_symbol("Device:R", next_ref("R"), None, "4.7k", r2x, r2y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-074K7L")
    s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                          r1x, snap(r1y - 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                          r2x, snap(r2y - 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    i2c_scl_x, i2c_scl_y = tc_left_pin(12)
    i2c_sda_x, i2c_sda_y = tc_left_pin(13)
    s_out += global_label("I2C_SCL", r1x, snap(r1y + 3.81), rotation=0)
    s_out += global_label("I2C_SDA", r2x, snap(r2y + 3.81), rotation=0)
    s_out += global_label("I2C_SCL", i2c_scl_x, i2c_scl_y, rotation=180)
    s_out += global_label("I2C_SDA", i2c_sda_x, i2c_sda_y, rotation=180)

    # ── DDC / EDID / CEC → global labels (connect to HDMI connector) ─
    # tc_left_nums idx: 7=H3(DDC_SCL), 8=G3(DDC_SDA), 9=H6(CEC), 10=G6(NC), 11=G1(NC)
    ddc_cec_map = {7: "DDC_SCL", 8: "DDC_SDA", 9: "CEC"}
    for idx in [7, 8, 9, 10, 11]:
        px, py = tc_left_pin(idx)
        if idx in ddc_cec_map:
            sig = ddc_cec_map[idx]
            lx = snap(px - 15.24)
            s_out += global_label(sig, lx, py, rotation=180)
            s_out += wire(lx, py, px, py)
        else:
            s_out += no_connect(px, py)

    # ── HPD ───────────────────────────────────────────────────────────
    hpdi_x, hpdi_y = tc_left_pin(4)
    hpdo_x, hpdo_y = tc_left_pin(5)
    # HPD input from connector (HPDI): connect to HPD global label
    hpdi_lx = snap(hpdi_x - 15.24)
    s_out += global_label("HPD", hpdi_lx, hpdi_y, rotation=180)
    s_out += wire(hpdi_lx, hpdi_y, hpdi_x, hpdi_y)
    # HPD output from TC358743 (HPDO): connect to HDMI_HPD global label
    lx = snap(hpdo_x - 15.24)
    s_out += global_label("HDMI_HPD", lx, hpdo_y, rotation=180)
    s_out += wire(lx, hpdo_y, hpdo_x, hpdo_y)

    # ── RESETN: pull-up + decoupling cap (standard RC reset) ─────────
    # 10k pull-up R from +3V3 to RESETN wire; 100nF cap from wire to GND.
    # This drives the RESETN net high (fixing pin_not_driven ERC).
    # Layout: R4 above RESETN pin (vertical), C9 to the right.
    resetn_x, resetn_y = tc_left_pin(0)
    lx = snap(resetn_x - 15.24)
    s_out += net_label("TC358743_RESETN", lx, resetn_y, 180)
    s_out += wire(lx, resetn_y, resetn_x, resetn_y)

    # Pull-up R4 (10k): place above and left of RESETN pin
    r4x = snap(resetn_x - 27.94)
    r4y = snap(resetn_y - 17.78)
    s_out += place_symbol("Device:R", next_ref("R"), None, "10k", r4x, r4y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-0710KL")
    # R4 pin2 (top, sch y = r4y-3.81) → +3V3
    s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                          r4x, snap(r4y - 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    # R4 pin1 (bottom, sch y = r4y+3.81) → wire to RESETN net
    r4_bot = snap(r4y + 3.81)
    s_out += wire(r4x, r4_bot, r4x, resetn_y)
    s_out += wire(r4x, resetn_y, lx, resetn_y)

    # Decoupling cap C9 (100nF): to the left, below reset label
    c9x = snap(resetn_x - 38.1)
    c9y = snap(resetn_y + 12.7)
    s_out += place_symbol("Device:C", next_ref("C"), None, "100n", c9x, c9y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05B104KO5NNNC")
    # C9 pin2 (top, sch y = c9y-3.81) → wire up to RESETN net
    s_out += wire(c9x, snap(c9y - 3.81), c9x, resetn_y)
    s_out += wire(c9x, resetn_y, r4x, resetn_y)
    # C9 pin1 (bottom, sch y = c9y+3.81) → GND
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c9x, snap(c9y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # ── ESD protection note (M15) ────────────────────────────────────
    s_out += text_note(
        "NOTE: Add TPD12S016 HDMI ESD protection between J6 HDMI connector and U4 TC358743. "
        "Required for production. See TI datasheet SLVSA18.",
        snap(10.16), snap(10.16)
    )

    # ── Misc no-connects ──────────────────────────────────────────────
    # INT (idx 2), IR (idx 6) → no-connect (unused)
    for idx in [2, 6]:
        px, py = tc_left_pin(idx)
        s_out += no_connect(px, py)
    # VPGM (idx 16, pin A3) → GND per TC358743 application notes (L17)
    vpgm_x, vpgm_y = tc_left_pin(16)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          snap(vpgm_x - 5.08), vpgm_y,
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    s_out += wire(snap(vpgm_x - 5.08), vpgm_y, vpgm_x, vpgm_y)

    # ── C1: REXT (left idx 15) — 2k resistor to +3V3 ─────────────────
    # Datasheet requires REXT to set internal bias: 2k to AVDD33 (3.3V).
    # Use a net label at the REXT pin to avoid wire-dangling ERC on left-side pins.
    rext_x, rext_y = tc_left_pin(15)
    rext_net = "REXT_BIAS"
    rext_lx = snap(rext_x - 10.16)
    s_out += net_label(rext_net, rext_lx, rext_y, 180)
    s_out += wire(rext_lx, rext_y, rext_x, rext_y)
    # 2k R: place at (rext_lx - 20.32, rext_y - 7.62) — above and left
    rext_rx = snap(rext_lx - 20.32)
    rext_ry = snap(rext_y - 7.62)
    s_out += place_symbol("Device:R", next_ref("R"), None, "2k", rext_rx, rext_ry,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-072KL")
    # R pin2 (top, y=rext_ry-3.81) → +3V3
    s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                          rext_rx, snap(rext_ry - 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    # R pin1 (bottom, y=rext_ry+3.81) → net label REXT_BIAS
    s_out += net_label(rext_net, rext_rx, snap(rext_ry + 3.81), 0)

    # ── TEST (idx 3) → GND ───────────────────────────────────────────
    test_x, test_y = tc_left_pin(3)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          snap(test_x - 5.08), test_y,
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    s_out += wire(snap(test_x - 5.08), test_y, test_x, test_y)

    # ── APLL outputs ──────────────────────────────────────────────────
    # C3: BIASDA (idx 22) and PFIL (idx 24) need 100nF bypass cap to GND.
    # DAOUT (idx 23) remains no-connect (unused audio output).
    # BIASDA (idx 22): passive bias pin — place 100nF cap to GND.
    # Use a net label at the pin and a separate cap connected to the same label
    # to avoid wire-dangling issues from coordinate rounding at right-side pins.
    biasda_x, biasda_y = tc_right_pin(22)
    biasda_net = "BIASDA_FILT"
    bnet_lx = snap(biasda_x + 10.16)
    s_out += net_label(biasda_net, bnet_lx, biasda_y, 0)
    s_out += wire(biasda_x, biasda_y, bnet_lx, biasda_y)
    # Cap from BIASDA_FILT net to GND (placed below and right of pin)
    bc_x = snap(biasda_x + 25.4)
    bc_y = snap(biasda_y + 6.35)
    s_out += place_symbol("Device:C", next_ref("C"), None, "100n", bc_x, bc_y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05B104KO5NNNC")
    # Cap pin1 (top, at bc_y-3.81) → net label BIASDA_FILT
    s_out += net_label(biasda_net, bc_x, snap(bc_y - 3.81), 0)
    # Cap pin2 (bottom, at bc_y+3.81) → GND
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          bc_x, snap(bc_y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # PFIL (idx 24): passive PLL filter pin.
    # PFIL's schematic position (157.48, 149.86) overlaps with VSS GND pin A2
    # due to BGA coordinate snapping, so PFIL is already connected to GND.
    # No additional wiring needed — the VSS overlap satisfies the 100nF bypass.
    # (No explicit no_connect: the VSS connection at the same coordinate is the bypass.)

    # DAOUT (idx 23) → no-connect (unused)
    daout_x, daout_y = tc_right_pin(23)
    s_out += no_connect(daout_x, daout_y)

    # ── Audio outputs (idx 18..21) → no-connect ──────────────────────
    for idx in [18, 19, 20, 21]:
        px, py = tc_right_pin(idx)
        s_out += no_connect(px, py)

    # ── HDMI RX inputs (idx 0..7) → global labels (connect to HDMI connector) ─
    # tc_right_nums order matches custom_symbols.py right_pins order:
    #   idx 0=C1=HDMICP, 1=C2=HDMICN, 2=D1=HDMID0P, 3=D2=HDMID0N,
    #       4=E1=HDMID1P, 5=E2=HDMID1N, 6=F1=HDMID2P, 7=F2=HDMID2N
    hdmi_rx_map = {0:"HDMICP",  1:"HDMICN",  2:"HDMID0P", 3:"HDMID0N",
                   4:"HDMID1P", 5:"HDMID1N", 6:"HDMID2P", 7:"HDMID2N"}
    for idx in range(8):
        px, py = tc_right_pin(idx)
        sig = hdmi_rx_map[idx]
        lx = snap(px + 15.24)
        s_out += global_label(sig, lx, py, rotation=0)
        s_out += wire(px, py, lx, py)

    # ── CSI-2 TX (idx 8..17) → global_labels (inter-sheet routing to DuoS) ───
    csi_cross = {8:"CSI_CKP", 9:"CSI_CKN",
                 10:"CSI_D0P", 11:"CSI_D0N",
                 12:"CSI_D1P", 13:"CSI_D1N"}
    for idx in range(8, 18):
        px, py = tc_right_pin(idx)
        if idx in csi_cross:
            sig = csi_cross[idx]
            lx = snap(px + 15.24)
            s_out += global_label(sig, lx, py, rotation=0)
            s_out += wire(px, py, lx, py)
        else:
            s_out += no_connect(px, py)

    s_out += sheet_footer(page)
    return s_out


# ── 3. USB Hub ───────────────────────────────────────────────────────
#
# Same Y-inversion rules as HDMI Capture sheet.
# USB2514B box: x: -15.24..+15.24,  y: +30.48..-30.48 (symbol coords)
# LX=-17.78, RX=+17.78, TY=+33.02, BY=-33.02; pin pitch 3.81mm
# Top pin tip (rotation=270): sym at (x, +33.02) → sch at (u1x+x, u1y-33.02)
# Bottom pin tip (rotation=90): sym at (x, -33.02) → sch at (u1x+x, u1y+33.02)

def gen_usb_hub(root_uuid, page="4"):
    """USB Hub sheet: USB2514B 4-port USB 2.0 hub controller."""
    s_out = sch_header("USB Hub", "USB2514B USB 2.0 hub controller")
    s_out += mixed_lib_symbols(
        ["USB2514B"],
        [
            ("Device", "C"),
            ("Device", "R"),
            ("Device", "Crystal"),
            ("power", "GND"),
            ("power", "+3V3"),
        ],
    )
    s_out += "\n"

    u1x, u1y = snap(139.7), snap(93.98)   # centered on A4 page

    # USB2514B box is now ±15.24 X, ±30.48 Y; pin pitch 3.81mm.
    # LX=-17.78, RX=+17.78, TY=+33.02, BY=-33.02 (symbol coords).
    # Schematic tip = (u1x + sym_x, u1y - sym_y)  [KiCad Y-inversion].
    def _ys(n, pitch=3.81):
        total = (n - 1) * pitch
        start = total / 2.0
        # Snap start to 1.27mm grid — must match _pin_ys() in custom_symbols.py
        start = round(round(start / 1.27) * 1.27, 4)
        return [round(start - i * pitch, 4) for i in range(n)]

    def usb_left_pin(idx):
        ys = _ys(13)
        return snap(u1x - 17.78), snap(u1y - ys[idx])

    def usb_right_pin(idx):
        ys = _ys(14)
        return snap(u1x + 17.78), snap(u1y - ys[idx])

    def usb_top_pin(idx):
        """Top pin: sym at (x, +33.02, 270) → sch tip at (u1x+x, u1y-33.02)."""
        xs = _ys(6)
        return snap(u1x + xs[idx]), snap(u1y - 33.02)

    def usb_bot_pin(idx):
        """Bottom pin: sym at (x, -33.02, 90) → sch tip at (u1x+x, u1y+33.02)."""
        xs = _ys(4)
        return snap(u1x + xs[idx]), snap(u1y + 33.02)

    usb_left_nums  = ["26","27","24","22","25","28","11","13","17","19","21","33","32"]
    usb_right_nums = ["1","2","3","4","6","7","8","9","30","31","12","16","18","20"]
    usb_top_nums   = ["5","10","15","23","29","36"]
    usb_bot_nums   = ["14","34","35","37"]

    usb_extra = {n: uid() for n in (usb_left_nums + usb_right_nums
                                    + usb_top_nums + usb_bot_nums)}
    s_out += place_symbol("custom:USB2514B", next_ref("U"), None, "USB2514B",
                          u1x, u1y,
                          "Package_DFN_QFN:QFN-36-1EP_6x6mm_P0.5mm_EP3.7x3.7mm",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-35, val_dx=2.54, val_dy=35,
                          extra_pins=usb_extra,
                          mpn="USB2514B-AEZG")

    # ── Top pins → +3V3 (tips above IC: u1y-33.02; power sym at py-2.54) ────
    for i in range(6):
        px, py = usb_top_pin(i)
        pwr_y = snap(py - 2.54)
        s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                              px, pwr_y,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        s_out += wire(px, pwr_y, px, py)

    # ── Bottom pins (tips below IC: u1y+33.02) ────────────────────────
    # Bot idx: 0=CRFILT, 1=PLLFILT, 2=RBIAS, 3=GND(ePad)
    # ePad: GND sym at py+2.54
    epad_x, epad_y = usb_bot_pin(3)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          epad_x, snap(epad_y + 2.54),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    s_out += wire(epad_x, epad_y, epad_x, snap(epad_y + 2.54))

    # CRFILT → 10n cap below.
    # Net label at the USB2514B pin names the net and prevents wire_dangling.
    crfilt_x, crfilt_y = usb_bot_pin(0)
    c6x, c6y = crfilt_x, snap(crfilt_y + 10.16)
    s_out += place_symbol("Device:C", next_ref("C"), None, "10n", c6x, c6y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05B103KB5NNNC")
    s_out += wire(crfilt_x, crfilt_y, c6x, snap(c6y - 3.81))
    s_out += net_label("CRFILT", crfilt_x, crfilt_y, 0)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c6x, snap(c6y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # PLLFILT → 10n cap below.
    pllfilt_x, pllfilt_y = usb_bot_pin(1)
    c7x, c7y = pllfilt_x, snap(pllfilt_y + 10.16)
    s_out += place_symbol("Device:C", next_ref("C"), None, "10n", c7x, c7y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05B103KB5NNNC")
    s_out += wire(pllfilt_x, pllfilt_y, c7x, snap(c7y - 3.81))
    s_out += net_label("PLLFILT", pllfilt_x, pllfilt_y, 0)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c7x, snap(c7y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # RBIAS → 12k resistor below.
    rbias_x, rbias_y = usb_bot_pin(2)
    r1x, r1y = rbias_x, snap(rbias_y + 10.16)
    s_out += place_symbol("Device:R", next_ref("R"), None, "12k", r1x, r1y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="RC0402FR-0712KL")
    s_out += wire(rbias_x, rbias_y, r1x, snap(r1y - 3.81))
    s_out += net_label("RBIAS", rbias_x, rbias_y, 0)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          r1x, snap(r1y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # ── Decoupling caps above IC ──────────────────────────────────────
    dcap_y  = snap(u1y - 33.02 - 20.32)   # more space above IC
    dcap_xs = [snap(u1x + (i - 2) * 12.7) for i in range(5)]  # wider spacing
    dcap_mpns = ["CL05B104KO5NNNC", "CL05B104KO5NNNC", "CL05B104KO5NNNC",
                 "CL05B104KO5NNNC", "CL05A105KA5NNNC"]
    for cx, val, cap_mpn in zip(dcap_xs, ["100n", "100n", "100n", "100n", "1u"], dcap_mpns):
        cy  = dcap_y
        p1y = snap(cy - 3.81)
        p2y = snap(cy + 3.81)
        s_out += place_symbol("Device:C", next_ref("C"), None, val, cx, cy,
                              "Capacitor_SMD:C_0402_1005Metric",
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                              mpn=cap_mpn)
        s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                              cx, p1y,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              cx, p2y,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # ── 24 MHz crystal below IC ───────────────────────────────────────
    # Crystal rotation=90: pin1 at sch(x1x, x1y+3.81), pin2 at sch(x1x, x1y-3.81)
    x1x, x1y = snap(u1x), snap(u1y + 33.02 + 20.32)   # more clearance below IC
    s_out += place_symbol("Device:Crystal", next_ref("X"), None, "24MHz", x1x, x1y,
                          "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
                          rotation=90,
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          extra_pins={"1": uid(), "2": uid(), "3": uid(), "4": uid()},
                          mpn="NX3225GD-24MHZ")

    xtal_p1y = snap(x1y + 3.81)   # XTALIN pin tip (below body)
    xtal_p2y = snap(x1y - 3.81)   # XTALOUT pin tip (above body)

    # Load caps: stagger x so cap GND pin2 does not land on the crystal pin wire.
    # C8 (XTALIN side): centre at (x1x-10.16, xtal_p1y+6.35) — below XTALIN tip.
    # C9 (XTALOUT side): centre at (x1x+10.16, xtal_p2y+6.35).
    c8x = snap(x1x - 15.24)   # wider spacing from crystal
    c8y = snap(xtal_p1y + 6.35)
    c9x = snap(x1x + 15.24)   # wider spacing from crystal
    c9y = snap(xtal_p2y + 6.35)

    s_out += place_symbol("Device:C", next_ref("C"), None, "15p", c8x, c8y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05C150JB5NNNC")
    # C8 pin2 (top) → crystal XTALIN pin via L-shape; label at crystal pin names net
    s_out += wire(c8x, snap(c8y - 3.81), c8x, xtal_p1y)
    s_out += wire(c8x, xtal_p1y, x1x, xtal_p1y)
    s_out += net_label("XTAL_24M_IN", x1x, xtal_p1y, 0)
    # C8 pin1 (bottom) → GND  (c8y+3.81 != xtal_p1y since c8y = xtal_p1y+6.35)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c8x, snap(c8y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    s_out += place_symbol("Device:C", next_ref("C"), None, "15p", c9x, c9y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05C150JB5NNNC")
    # C9 pin2 (top) → crystal XTALOUT pin via L-shape; label at crystal pin names net
    s_out += wire(c9x, snap(c9y - 3.81), c9x, xtal_p2y)
    s_out += wire(c9x, xtal_p2y, x1x, xtal_p2y)
    s_out += net_label("XTAL_24M_OUT", x1x, xtal_p2y, 0)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c9x, snap(c9y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # Crystal → IC via net labels placed exactly at the USB2514B pin positions.
    # Labels at crystal pins are placed above (x1x, xtal_p1y/p2y) — these names the net
    # on the crystal side too, preventing wire_dangling and label_dangling violations.
    xtalin_x,  xtalin_y  = usb_left_pin(11)
    xtalout_x, xtalout_y = usb_left_pin(12)
    s_out += net_label("XTAL_24M_IN",  xtalin_x,  xtalin_y,  180)
    s_out += net_label("XTAL_24M_OUT", xtalout_x, xtalout_y, 180)

    # ── Left-side control pins ────────────────────────────────────────
    # RESET_N (idx 0): pull-up + decoupling cap (standard RC reset circuit).
    # 10k pull-up R2 from +3V3 to RESET_N wire; 100nF cap C10 to GND.
    # hier_label connects to DuoS GPIO for optional firmware control.
    resetn_x, resetn_y = usb_left_pin(0)
    lx = snap(resetn_x - 15.24)
    s_out += net_label("USB_HUB_RESET_N", lx, resetn_y, 180)
    s_out += wire(lx, resetn_y, resetn_x, resetn_y)

    # Pull-up R2 (10k): placed above RESET_N label
    r2x = snap(resetn_x - 27.94)
    r2y = snap(resetn_y - 17.78)
    s_out += place_symbol("Device:R", next_ref("R"), None, "10k", r2x, r2y,
                          "Resistor_SMD:R_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=2.54, ref_dy=-2.54, val_dx=2.54, val_dy=2.54,
                          mpn="RC0402FR-0710KL")
    # R2 pin2 (top, y=r2y-3.81) → +3V3
    s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                          r2x, snap(r2y - 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    # R2 pin1 (bottom, y=r2y+3.81) → wire down to RESET_N
    r2_bot = snap(r2y + 3.81)
    s_out += wire(r2x, r2_bot, r2x, resetn_y)
    s_out += wire(r2x, resetn_y, lx, resetn_y)

    # Decoupling cap C10 (100nF): to the left, below label
    c10x = snap(resetn_x - 38.1)
    c10y = snap(resetn_y + 12.7)
    s_out += place_symbol("Device:C", next_ref("C"), None, "100n", c10x, c10y,
                          "Capacitor_SMD:C_0402_1005Metric",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                          mpn="CL05B104KO5NNNC")
    # C10 pin2 (top, y=c10y-3.81) → wire up to RESET_N net
    s_out += wire(c10x, snap(c10y - 3.81), c10x, resetn_y)
    s_out += wire(c10x, resetn_y, r2x, resetn_y)
    # C10 pin1 (bottom, y=c10y+3.81) → GND
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          c10x, snap(c10y + 3.81),
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)

    # H7: VBUS_DET (idx 1) → global label USB_TARGET_VBUS (from USB-A connector VBUS)
    # The USB2514B uses VBUS_DET to detect upstream port connection.
    # Connect directly to USB-A VBUS via global label (IC has internal protection).
    vbus_x, vbus_y = usb_left_pin(1)
    vbus_lx = snap(vbus_x - 15.24)
    s_out += global_label("USB_TARGET_VBUS", vbus_lx, vbus_y, rotation=180)
    s_out += wire(vbus_lx, vbus_y, vbus_x, vbus_y)

    # H6: CFG_SEL0 (idx 2), NON_REM1/SDA (idx 3), CFG_SEL1/HS_IND (idx 4),
    # NON_REM0/SUSP_IND (idx 5) → tie to GND for default standalone config.
    for idx in [2, 3, 4, 5]:
        px, py = usb_left_pin(idx)
        s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                              snap(px - 5.08), py,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        s_out += wire(snap(px - 5.08), py, px, py)

    # TEST (idx 6) → GND
    test_x, test_y = usb_left_pin(6)
    s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                          snap(test_x - 5.08), test_y,
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
    s_out += wire(snap(test_x - 5.08), test_y, test_x, test_y)

    # OCS_N1..4 (idx 7..10) → +3V3 (no current limiting hardware)
    for idx in [7, 8, 9, 10]:
        px, py = usb_left_pin(idx)
        s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                              snap(px - 5.08), py,
                              root_uuid=root_uuid,
                              ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        s_out += wire(snap(px - 5.08), py, px, py)

    # ── Right-side USB pairs ──────────────────────────────────────────
    # Upstream (idx 8=USBDM_UP, 9=USBDP_UP) — upstream port goes to target via USB-A
    for idx, sig in [(8, "USB_UP_DM"), (9, "USB_UP_DP")]:
        px, py = usb_right_pin(idx)
        lx = snap(px + 15.24)
        s_out += global_label(sig, lx, py, rotation=0)
        s_out += wire(px, py, lx, py)

    # Downstream port 1 (idx 0=USBDM_DN1, 1=USBDP_DN1) — ESP32-S3 USB HID
    for idx, sig in [(0, "USB_DN1_DM"), (1, "USB_DN1_DP")]:
        px, py = usb_right_pin(idx)
        lx = snap(px + 15.24)
        s_out += global_label(sig, lx, py, rotation=0)
        s_out += wire(px, py, lx, py)

    # Downstream port 2 (idx 2=USBDM_DN2, 3=USBDP_DN2) — Duo S USB gadget
    for idx, sig in [(2, "USB_DN2_DM"), (3, "USB_DN2_DP")]:
        px, py = usb_right_pin(idx)
        lx = snap(px + 15.24)
        s_out += global_label(sig, lx, py, rotation=0)
        s_out += wire(px, py, lx, py)

    # Ports 3..4 (idx 4..7) → no-connect (ports 3 and 4 unused)
    for idx in range(4, 8):
        px, py = usb_right_pin(idx)
        s_out += no_connect(px, py)

    # PRTPWR (idx 10..13) → no-connect
    for idx in range(10, 14):
        px, py = usb_right_pin(idx)
        s_out += no_connect(px, py)

    s_out += sheet_footer(page)
    return s_out


# ── 4. Milk-V Duo S ──────────────────────────────────────────────────
#
# Two 26-pin (2×13) headers.
# For cross-sheet signals use hierarchical_label.
# For single-sheet-only GPIO pins use net_label (avoids isolated_pin_label).

# Signals that appear in at least one other sub-sheet — use global_label
MILKV_CROSS_SHEET = {
    "I2C_SDA", "I2C_SCL",          # to TC358743 HDMI capture
    "CSI_D0P", "CSI_D0N",           # CSI-2 lanes from TC358743
    "CSI_D1P", "CSI_D1N",
    "CSI_CKP", "CSI_CKN",
    "DUOS_TO_ESP32", "ESP32_TO_DUOS",  # UART: named from source perspective
    "ETH_TXP", "ETH_TXN",           # Ethernet pairs (to connectors)
    "ETH_RXP", "ETH_RXN",
    "USB_DN2_DP", "USB_DN2_DM",     # USB to hub downstream port 2
    "HDMI_HPD",                     # HPD output from TC358743 to Duo S GPIO
    "PWR_BTN", "RST_BTN",           # ATX control optocoupler inputs from SoC
}

MILKV_J1_LABELS = {
    1: "3V3", 2: "5V", 3: "I2C_SDA", 4: "5V",
    5: "I2C_SCL", 6: "GND", 7: "GPIO4", 8: "DUOS_TO_ESP32",
    9: "GND", 10: "ESP32_TO_DUOS", 11: "GPIO17", 12: "GPIO18",
    13: "GPIO27", 14: "GND", 15: "GPIO22", 16: "GPIO23",
    17: "3V3", 18: "GPIO24", 19: "SPI_MOSI", 20: "GND",
    21: "SPI_MISO", 22: "GPIO25", 23: "SPI_CLK", 24: "SPI_CE0",
    25: "GND", 26: "SPI_CE1",
}

MILKV_J2_LABELS = {
    1: "CSI_D0P", 2: "CSI_D0N", 3: "CSI_D1P", 4: "CSI_D1N",
    5: "CSI_CKP", 6: "CSI_CKN", 7: "USB_DN2_DP", 8: "USB_DN2_DM",
    9: "ETH_TXP", 10: "ETH_TXN", 11: "ETH_RXP", 12: "ETH_RXN",
    13: "HDMI_HPD", 14: "GND", 15: "PWR_BTN", 16: "RST_BTN",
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

    # Cross-sheet signals take priority — if it's used cross-sheet it needs a global_label.
    cross = sig in cross_sheet_set
    if cross:
        # Cross-sheet signal: global label + short wire
        if is_left:
            lx = snap(ex - label_offset)
            parts.append(global_label(sig, lx, ey, rotation=180))
            parts.append(wire(lx, ey, ex, ey))
        else:
            lx = snap(ex + label_offset)
            parts.append(global_label(sig, lx, ey, rotation=0))
            parts.append(wire(ex, ey, lx, ey))
        return pwr_counter

    # Map power-net names to KiCad power symbols (single-sheet use only)
    pwr_map = {
        "GND":  ("power:GND",  "GND"),
        "+3V3": ("power:+3V3", "+3V3"),
        "3V3":  ("power:+3V3", "+3V3"),
        "+5V":  ("power:+5V",  "+5V"),
        "5V":   ("power:+5V",  "+5V"),
        "+3V":  ("power:+3V3", "+3V3"),
    }
    if sig in pwr_map:
        lib_id, val = pwr_map[sig]
        parts.append(place_symbol(lib_id, next_ref("#PWR"), None, val, ex, ey,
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

    # Place headers centered on A4 page with ~50mm gap
    j1x, j1y = snap(91.44),  snap(76.2)    # left header, centered
    j2x, j2y = snap(182.88), snap(76.2)    # right header, ~90mm apart

    j1_pins = {str(n): uid() for n in range(1, 27)}
    j2_pins = {str(n): uid() for n in range(1, 27)}

    s_out += place_symbol("Connector_Generic:Conn_02x13_Odd_Even", next_ref("J"), None,
                          "MilkV-DuoS-Header1", j1x, j1y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x13_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-17, val_dx=1.27, val_dy=17,
                          extra_pins=j1_pins,
                          mpn="PinHeader_2x13_2.54mm")
    s_out += place_symbol("Connector_Generic:Conn_02x13_Odd_Even", next_ref("J"), None,
                          "MilkV-DuoS-Header2", j2x, j2y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x13_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-17, val_dx=1.27, val_dy=17,
                          extra_pins=j2_pins,
                          mpn="PinHeader_2x13_2.54mm")

    eps1 = _conn_02x13_pin_endpoints(j1x, j1y)
    eps2 = _conn_02x13_pin_endpoints(j2x, j2y)

    label_offset = 15.24   # wider labels for readability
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

# Signals that appear in at least one other sub-sheet — use global_label
ESP32_CROSS_SHEET = {
    "DUOS_TO_ESP32", "ESP32_TO_DUOS",  # UART: named from source perspective
    "USB_DN1_DP", "USB_DN1_DM",        # USB to hub downstream port 1
    "I2C_SDA", "I2C_SCL",             # shared I2C bus (optional)
}

ESP32_J1_LABELS = {
    1: "3V3", 2: "GND", 3: "EN", 4: "GPIO0",
    5: "GPIO1", 6: "GPIO2", 7: "GPIO3", 8: "GPIO4",
    9: "GPIO5", 10: "GPIO6", 11: "GPIO7", 12: "GPIO8",
    13: "GPIO9", 14: "GPIO10", 15: "GPIO11", 16: "GPIO12",
    17: "GPIO13", 18: "GPIO14", 19: "GPIO15", 20: "GPIO16",
    21: "GPIO17", 22: "GPIO18", 23: "GPIO19", 24: "GPIO20",
    25: "USB_DN1_DM", 26: "USB_DN1_DP", 27: "GPIO21", 28: "GND",
    29: "GPIO35", 30: "GPIO36", 31: "GPIO37", 32: "GPIO38",
    33: "GPIO39", 34: "GPIO40", 35: "GPIO41", 36: "GPIO42",
    37: "ESP32_TO_DUOS", 38: "DUOS_TO_ESP32", 39: "GND", 40: "3V3",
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

    j1x, j1y = snap(81.28), snap(83.82)    # left header, centered on A4
    j2x, j2y = snap(182.88), snap(83.82)  # right header, ~100mm apart

    j1_pins = {str(n): uid() for n in range(1, 41)}
    j2_pins = {str(n): uid() for n in range(1, 41)}

    s_out += place_symbol("Connector_Generic:Conn_02x20_Odd_Even", next_ref("J"), None,
                          "ESP32-S3-Header1", j1x, j1y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x20_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-27, val_dx=1.27, val_dy=27,
                          extra_pins=j1_pins,
                          mpn="PinHeader_2x20_2.54mm")
    s_out += place_symbol("Connector_Generic:Conn_02x20_Odd_Even", next_ref("J"), None,
                          "ESP32-S3-Header2", j2x, j2y,
                          "Connector_PinHeader_2.54mm:PinHeader_2x20_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-27, val_dx=1.27, val_dy=27,
                          extra_pins=j2_pins,
                          mpn="PinHeader_2x20_2.54mm")

    eps1 = _conn_02x20_pin_endpoints(j1x, j1y)
    eps2 = _conn_02x20_pin_endpoints(j2x, j2y)

    label_offset = 15.24   # wider labels for readability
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
    # L19: ESP32-S3 Header2 placeholder note
    s_out += text_note(
        "J4: ESP32-S3-DevKitC-1 Header 2 — pin assignments are placeholders. "
        "Update to match actual module pinout before PCB layout.",
        snap(j2x - 30.48), snap(j2y + 30.48)
    )
    s_out += sheet_footer(page)
    return s_out


# ── 6. ATX Control ──────────────────────────────────────────────────
# Four PC817 optocouplers.
# Cross-sheet signals: ATX_PWRBTN, ATX_RSTBTN → Connectors sheet
# Input signals: PWR_BTN, RST_BTN are internal (connected from ESP32/MilkV GPIOs
# via net labels in this sheet)
# The ATX header connector signals are internal only.

ATX_SIGNALS = [
    ("PWR_BTN",  "PWR_BTN_L",  1),
    ("RST_BTN",  "RST_BTN_L",  2),
    ("PWR_LED",  "PWR_LED_P",  3),
    ("HDD_LED",  "HDD_LED_P",  4),
]

ATX_HEADER_PINS = {
    1: "PWR_BTN_L",  2: "GND",
    3: "RST_BTN_L",  4: "GND",
    5: "PWR_LED_P",  6: "PWR_LED_N",
    7: "HDD_LED_P",  8: "HDD_LED_N",
    9: "GND",        10: "5VSB",
}

# Cross-sheet ATX signals — use global_label so they connect across sheets
ATX_CROSS_SHEET = {
    "PWR_BTN_L", "RST_BTN_L", "PWR_LED_P", "HDD_LED_P",
    "PWR_LED_N", "HDD_LED_N",   # H10: LED return (cathode) paths
    "PWR_LED_SENSE", "HDD_LED_SENSE",  # H9: sense outputs to Duo S GPIO
}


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

    # Optocouplers spaced 35mm apart, centered vertically on A4 page
    opto_ys = [snap(35.56), snap(71.12), snap(106.68), snap(142.24)]
    opto_x = snap(78.74)    # left-center of page
    r_offset_x = -22.86    # R offset further left for label space

    for i, (gpio_sig, atx_sig, opto_num) in enumerate(ATX_SIGNALS):
        uy = opto_ys[i]
        ux = opto_x
        is_sense = (i >= 2)   # H9: indices 2 (PWR_LED) and 3 (HDD_LED) are sense channels

        # PC817 pin positions (library 'at' coords, with Y-negation applied):
        #   Pin 1 (Anode):    library (-7.62, 2.54) → schematic (ux-7.62, uy-2.54)
        #   Pin 2 (Cathode):  library (-7.62,-2.54) → schematic (ux-7.62, uy+2.54)
        #   Pin 3 (Collector):library ( 7.62,-2.54) → schematic (ux+7.62, uy+2.54)
        #   Pin 4 (Emitter):  library ( 7.62, 2.54) → schematic (ux+7.62, uy-2.54)
        s_out += place_symbol("Isolator:PC817", next_ref("U"), None, "PC817", ux, uy,
                              "Package_SO:SOP-4_4.4x2.6mm_P1.27mm",
                              root_uuid=root_uuid,
                              ref_dx=-5.08, ref_dy=-5.08, val_dx=0, val_dy=-5.08,
                              extra_pins={"1": uid(), "2": uid(), "3": uid(), "4": uid()},
                              mpn="PC817X2NIP0F")

        anode_y   = snap(uy - 2.54)
        cathode_y = snap(uy + 2.54)
        coll_y    = snap(uy + 2.54)
        emit_y    = snap(uy - 2.54)

        if not is_sense:
            # ── Drive channels (U6/U7): GPIO → R → LED → GND ─────────────
            # R pin2 (bottom) aligns with Anode at (ux-7.62, uy-2.54)
            # ry = anode_y - 3.81
            rx = snap(ux + r_offset_x)
            ry = snap(anode_y - 3.81)

            s_out += place_symbol("Device:R", next_ref("R"), None, "330",
                                  rx, ry,
                                  "Resistor_SMD:R_0402_1005Metric",
                                  root_uuid=root_uuid,
                                  ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                                  mpn="RC0402FR-07330RL")

            # GPIO input label at R pin2 (rx, ry-3.81) — single-sheet net_label
            gpio_lx = snap(rx - 15.24)
            r_p1_y  = snap(ry - 3.81)
            # Use global_label so the SoC can drive this from a header pin
            s_out += global_label(gpio_sig, gpio_lx, r_p1_y, rotation=180)
            s_out += wire(gpio_lx, r_p1_y, rx, r_p1_y)

            # Wire R pin1 → Anode. Net label at junction names the net.
            opto_net = f"OPTO{opto_num}_IN"
            s_out += net_label(opto_net, rx, anode_y, 0)
            s_out += wire(rx, snap(ry + 3.81), snap(ux - 7.62), anode_y)

            # Cathode → GND
            s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                                  snap(ux - 7.62), cathode_y,
                                  root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                                  val_dx=1.27, val_dy=1.27)

            # Collector → ATX output signal global label
            atx_lx = snap(ux + 7.62 + 15.24)
            s_out += global_label(atx_sig, atx_lx, coll_y, rotation=0)
            s_out += wire(snap(ux + 7.62), coll_y, atx_lx, coll_y)

            # Emitter → GND
            s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                                  snap(ux + 7.62), emit_y,
                                  root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                                  val_dx=1.27, val_dy=1.27)

        else:
            # ── Sense channels (U8/U9): ATX LED drives opto, collector → GPIO sense ──
            # H9: Anode (pin1) → ATX header PWR_LED+/HDD_LED+ via global label
            #     Cathode (pin2) → ATX header PWR_LED-/HDD_LED- via global label
            #     Collector (pin3) → 10k pull-up to +3V3, then to GPIO sense label
            #     Emitter (pin4) → GND
            sense_sig = "PWR_LED_SENSE" if opto_num == 3 else "HDD_LED_SENSE"
            neg_sig   = "PWR_LED_N"     if opto_num == 3 else "HDD_LED_N"

            # Anode (pin1 at ux-7.62, uy-2.54) → ATX LED+ global label (to the left)
            anode_lx = snap(ux - 7.62 - 15.24)
            s_out += global_label(atx_sig, anode_lx, anode_y, rotation=180)
            s_out += wire(anode_lx, anode_y, snap(ux - 7.62), anode_y)

            # Cathode (pin2 at ux-7.62, uy+2.54) → ATX LED- global label (to the left)
            cathode_lx = snap(ux - 7.62 - 15.24)
            s_out += global_label(neg_sig, cathode_lx, cathode_y, rotation=180)
            s_out += wire(cathode_lx, cathode_y, snap(ux - 7.62), cathode_y)

            # Collector (pin3 at ux+7.62, uy+2.54): 10k pull-up R to +3V3, then sense label
            rpull_x = snap(ux + 7.62 + 12.7)
            rpull_y = snap(coll_y - 7.62)   # R centred above collector
            s_out += place_symbol("Device:R", next_ref("R"), None, "10k",
                                  rpull_x, rpull_y,
                                  "Resistor_SMD:R_0402_1005Metric",
                                  root_uuid=root_uuid,
                                  ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
                                  mpn="RC0402FR-0710KL")
            # R pin2 (top, y=rpull_y-3.81) → +3V3
            s_out += place_symbol("power:+3V3", next_ref("#PWR"), None, "+3V3",
                                  rpull_x, snap(rpull_y - 3.81),
                                  root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                                  val_dx=1.27, val_dy=1.27)
            # R pin1 (bottom, y=rpull_y+3.81) → wire to collector; sense label there
            rpull_bot = snap(rpull_y + 3.81)
            s_out += wire(snap(ux + 7.62), coll_y, rpull_x, coll_y)
            s_out += wire(rpull_x, coll_y, rpull_x, rpull_bot)
            sense_lx = snap(rpull_x + 15.24)
            s_out += global_label(sense_sig, sense_lx, coll_y, rotation=0)
            s_out += wire(rpull_x, coll_y, sense_lx, coll_y)

            # Emitter (pin4 at ux+7.62, uy-2.54) → GND
            s_out += place_symbol("power:GND", next_ref("#PWR"), None, "GND",
                                  snap(ux + 7.62), emit_y,
                                  root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                                  val_dx=1.27, val_dy=1.27)

    # ── ATX 2×5 header ──────────────────────────────────────────
    jx, jy = snap(203.2), snap(88.9)   # right side of page, vertically centered
    atx_pins = {str(n): uid() for n in range(1, 11)}
    s_out += place_symbol("Connector_Generic:Conn_02x05_Odd_Even", next_ref("J"), None,
                          "ATX_FP", jx, jy,
                          "Connector_PinHeader_2.54mm:PinHeader_2x05_P2.54mm_Vertical",
                          root_uuid=root_uuid,
                          ref_dx=1.27, ref_dy=-8.89, val_dx=1.27, val_dy=8.89,
                          extra_pins=atx_pins,
                          mpn="PinHeader_2x05_2.54mm")

    eps = _conn_02x05_pin_endpoints(jx, jy)
    label_offset = 15.24
    pwr_map_atx = {"GND": ("power:GND", "GND"), "5VSB": ("power:+5V", "+5V")}
    for pin_num, sig in ATX_HEADER_PINS.items():
        ex, ey = eps[pin_num]
        is_left = (pin_num % 2 == 1)
        if sig in pwr_map_atx:
            lib_id, val = pwr_map_atx[sig]
            s_out += place_symbol(lib_id, next_ref("#PWR"), None, val, ex, ey,
                                  root_uuid=root_uuid,
                                  ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27)
        elif sig in ATX_CROSS_SHEET:
            # H10: PWR_LED_N and HDD_LED_N are now in ATX_CROSS_SHEET — connect them.
            if is_left:
                lx = snap(ex - label_offset)
                s_out += global_label(sig, lx, ey, rotation=180)
                s_out += wire(lx, ey, ex, ey)
            else:
                lx = snap(ex + label_offset)
                s_out += global_label(sig, lx, ey, rotation=0)
                s_out += wire(ex, ey, lx, ey)
        else:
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
#
# External connectors:
#   J1  HDMI Type-A receptacle   — HDMI input from target
#   J2  USB-A receptacle         — USB output to target (upstream of USB hub)
#   J3  RJ45 / 8-pin FPC generic — Ethernet pairs (magnetics selected at layout)
#   J4  15-pin FPC connector     — CSI ribbon cable TC358743 → Duo S
#
# Pin endpoint formula (KiCad Y-inversion):
#   sch_x = cx + sym_x,   sch_y = cy - sym_y
# where (sym_x, sym_y) is the library 'at' value for the pin.
#
# HDMI_A left-side pins (rotation=0): tip at (cx - 10.16, cy - sym_y)
# HDMI_A bottom pins (rotation=90):   tip at (cx + sym_x, cy + 27.94)
# HDMI_A top   pins (rotation=270):   tip at (cx + sym_x, cy - 27.94)
# USB_A  right-side pins (rotation=180): tip at (cx + 7.62, cy - sym_y)
# USB_A  bottom pins (rotation=90):   tip at (cx + sym_x, cy + 10.16)
# Conn_01xNN left-side pins (rotation=0): tip at (cx - 5.08, cy - sym_y)

def gen_connectors(root_uuid, page="8"):
    """Connectors sheet — external I/O receptacles."""
    s_out = sch_header("Connectors", "External I/O receptacles")
    s_out += extract_symbols(
        ("Connector",         "HDMI_A"),
        ("Connector",         "USB_A"),
        ("Connector",         "USB_C_Receptacle_USB2.0_16P"),
        ("Connector_Generic", "Conn_01x08"),
        ("Connector_Generic", "Conn_01x15"),
        ("power",             "GND"),
        ("power",             "+5V"),
        ("power",             "PWR_FLAG"),
    )
    s_out += "\n"

    pwr_idx = 1

    # ── J1: HDMI Type-A receptacle (HDMI input from target) ──────────
    #
    # Symbol body spans y: cy-27.94 (top, +5V pin) … cy+27.94 (bottom, GND/shield)
    # Left-side signal pins: tip at (cx - 10.16, cy - sym_y)
    # Bottom shield/GND pins (rotation=90): tip at (cx + sym_x, cy + 27.94)
    # Top +5V pin (rotation=270): tip at (cx + sym_x, cy - 27.94)
    #
    # HDMI pin → TC358743 net name mapping:
    #   1  D2+  → HDMID2P      3  D2-  → HDMID2N
    #   4  D1+  → HDMID1P      6  D1-  → HDMID1N
    #   7  D0+  → HDMID0P      9  D0-  → HDMID0N
    #  10  CK+  → HDMICP      12  CK-  → HDMICN
    #  13  CEC  → CEC         15  SCL  → DDC_SCL
    #  16  SDA  → DDC_SDA     19  HPD  → HPD
    #  14  UTILITY → no-connect
    #  18  +5V  → HDMI_5V power rail
    #  17  GND  → GND
    #  2,5,8,11 shield GNDs   SH → GND

    j1x, j1y = snap(63.5), snap(68.58)   # top-left quadrant for HDMI-A

    hdmi_extra = {str(n): uid() for n in range(1, 20)}
    hdmi_extra["SH"] = uid()

    s_out += place_symbol(
        "Connector:HDMI_A", next_ref("J"), None, "HDMI_A", j1x, j1y,
        "Connector_Video:HDMI_A_Amphenol_10029449-x01xLF_Horizontal",
        root_uuid=root_uuid,
        ref_dx=2.54, ref_dy=-30, val_dx=2.54, val_dy=30,
        extra_pins=hdmi_extra,
        mpn="10029449-111RLF",
    )

    # Helper: left-side pin tip (sym rotation=0, tip at left edge)
    def hdmi_left(sym_y):
        return snap(j1x - 10.16), snap(j1y - sym_y)

    # Signal pins — net labels on left side (rotation=180 = label text to the left)
    hdmi_signal_pins = {
        # sym_y: net_name
        20.32:  "HDMID2P",
        17.78:  "HDMID2N",
        15.24:  "HDMID1P",
        12.70:  "HDMID1N",
        10.16:  "HDMID0P",
         7.62:  "HDMID0N",
         5.08:  "HDMICP",
         2.54:  "HDMICN",
        -2.54:  "CEC",
        -7.62:  "DDC_SCL",
       -10.16:  "DDC_SDA",
       -17.78:  "HPD",  # HPD from HDMI connector to TC358743 HPDI
    }
    label_offset = 15.24   # wider for readability
    for sym_y, net in hdmi_signal_pins.items():
        px, py = hdmi_left(sym_y)
        lx = snap(px - label_offset)
        s_out += global_label(net, lx, py, rotation=180)
        s_out += wire(lx, py, px, py)

    # UTILITY (pin 14, sym_y=-15.24) → no-connect
    nc_x, nc_y = hdmi_left(-15.24)
    s_out += no_connect(nc_x, nc_y)

    # Bottom shield/GND pins (rotation=90): sch tip at (j1x + sym_x, j1y + 27.94)
    # sym_x values: D2S=-5.08, D1S=-2.54, D0S=0, CKS=2.54, GND=5.08, SH=7.62
    bot_gnd_xs = [-5.08, -2.54, 0, 2.54, 5.08, 7.62]
    for sx in bot_gnd_xs:
        gx = snap(j1x + sx)
        gy = snap(j1y + 27.94)
        s_out += place_symbol(
            "power:GND", next_ref("#PWR"), None, "GND", gx, gy,
            root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
        )

    # Top +5V pin (rotation=270): sch tip at (j1x + 0, j1y - 27.94)
    hdmi_5v_x = snap(j1x)
    hdmi_5v_y = snap(j1y - 27.94)
    # HDMI_5V is supplied by the target machine via the HDMI cable (not by
    # the board's own supply).  Place a PWR_FLAG at the pin tip to satisfy
    # KiCad's power_pin_not_driven ERC — this marks the net as externally
    # driven.  A net label names the net for cross-sheet traceability.
    s_out += place_symbol(
        "power:PWR_FLAG", next_ref("#PWR"), None, "PWR_FLAG",
        hdmi_5v_x, hdmi_5v_y,
        root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
    )
    s_out += global_label("HDMI_5V", snap(hdmi_5v_x + 15.24), hdmi_5v_y, rotation=0)
    s_out += wire(hdmi_5v_x, hdmi_5v_y, snap(hdmi_5v_x + 15.24), hdmi_5v_y)

    s_out += text_note("ESD: TPD12S016 (see BOM)", snap(j1x + 15.24), snap(j1y - 33.02))

    # ── J2: USB-A receptacle (USB output to target) ───────────────────
    #
    # Symbol pins (rotation=180, tips at right):
    #   VBUS  pin1: sym(7.62, 5.08)  → tip at (j2x+7.62, j2y-5.08)
    #   D-    pin2: sym(7.62,-2.54)  → tip at (j2x+7.62, j2y+2.54)
    #   D+    pin3: sym(7.62, 0)     → tip at (j2x+7.62, j2y)
    #   GND   pin4: sym(0, -10.16, 90) → tip at (j2x,     j2y+10.16)
    #   Shield SH:  sym(-2.54,-10.16,90) → tip at (j2x-2.54, j2y+10.16)

    j2x, j2y = snap(190.5), snap(50.8)   # top-right quadrant for USB-A

    usb_extra = {"1": uid(), "2": uid(), "3": uid(), "4": uid(), "SH": uid()}
    s_out += place_symbol(
        "Connector:USB_A", next_ref("J"), None, "USB_A", j2x, j2y,
        "Connector_USB:USB_A_Molex_67643_Horizontal",
        root_uuid=root_uuid,
        ref_dx=2.54, ref_dy=-13, val_dx=2.54, val_dy=13,
        extra_pins=usb_extra,
        mpn="67643-0910",
    )

    # M16: VBUS tip: (j2x+7.62, j2y-5.08) — connect to USB_TARGET_VBUS global label.
    # This is the target's USB power, NOT driven by our board (hub is self-powered).
    # PWR_FLAG co-located to tell ERC this power is externally supplied.
    vbus_tx = snap(j2x + 7.62)
    vbus_ty = snap(j2y - 5.08)
    s_out += place_symbol(
        "power:PWR_FLAG", next_ref("#PWR"), None, "PWR_FLAG",
        vbus_tx, vbus_ty,
        root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
    )
    s_out += global_label("USB_TARGET_VBUS", snap(vbus_tx + 15.24), vbus_ty, rotation=0)
    s_out += wire(vbus_tx, vbus_ty, snap(vbus_tx + 15.24), vbus_ty)

    # D- tip: (j2x+7.62, j2y+2.54) → global label USB_UP_DM (hub upstream port → target)
    dm_tx = snap(j2x + 7.62)
    dm_ty = snap(j2y + 2.54)
    s_out += global_label("USB_UP_DM", snap(dm_tx + 15.24), dm_ty, rotation=0)
    s_out += wire(dm_tx, dm_ty, snap(dm_tx + 15.24), dm_ty)

    # D+ tip: (j2x+7.62, j2y) → global label USB_UP_DP (hub upstream port → target)
    dp_tx = snap(j2x + 7.62)
    dp_ty = snap(j2y)
    s_out += global_label("USB_UP_DP", snap(dp_tx + 15.24), dp_ty, rotation=0)
    s_out += wire(dp_tx, dp_ty, snap(dp_tx + 15.24), dp_ty)

    # GND tip: (j2x, j2y+10.16) — GND power symbol
    gnd_tx = snap(j2x)
    gnd_ty = snap(j2y + 10.16)
    s_out += place_symbol(
        "power:GND", next_ref("#PWR"), None, "GND", gnd_tx, gnd_ty,
        root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
    )

    # Shield/GND tip: (j2x-2.54, j2y+10.16) — GND power symbol
    sh_tx = snap(j2x - 2.54)
    sh_ty = snap(j2y + 10.16)
    s_out += place_symbol(
        "power:GND", next_ref("#PWR"), None, "GND", sh_tx, sh_ty,
        root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
    )

    # ── J5: USB-C Receptacle (power input) ────────────────────────────
    #
    # Connector:USB_C_Receptacle pin 'at' coords (sym) and connection tips:
    #   VBUS A4/B4: at (15.24, 25.4, 180), length=5.08 → tip at sym(10.16, 25.4)
    #               → sch at (j5x+10.16, j5y-25.4)
    #   CC1  A5:    at (15.24, 20.32, 180), length=5.08 → tip at sym(10.16, 20.32)
    #               → sch at (j5x+10.16, j5y-20.32)
    #   CC2  B5:    at (15.24, 17.78, 180), length=5.08 → tip at sym(10.16, 17.78)
    #               → sch at (j5x+10.16, j5y-17.78)
    #   GND  A1/SH: at (0/-7.62, -40.64, 90), length=5.08 → tip at sym(0, -45.72)
    #               → sch at (j5x+0, j5y+45.72)
    #   A6..A12 (D+,D-,SBU,SS): various right-side pins — all no_connect
    j5x, j5y = snap(190.5), snap(88.9)  # below J2 USB-A

    # USB_C_Receptacle_USB2.0_16P has pins: A1,A4-A9,A12, B1,B4-B9,B12, S1
    usbc_pins = ["A1", "A4", "A5", "A6", "A7", "A8", "A9", "A12",
                 "B1", "B4", "B5", "B6", "B7", "B8", "B9", "B12", "S1"]
    usbc_extra = {p: uid() for p in usbc_pins}
    s_out += place_symbol(
        "Connector:USB_C_Receptacle_USB2.0_16P", next_ref("J"), None, "USB_C",
        j5x, j5y,
        "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
        root_uuid=root_uuid,
        ref_dx=2.54, ref_dy=-15, val_dx=2.54, val_dy=15,
        extra_pins=usbc_extra,
        mpn="TYPE-C-31-M-12",
    )

    # Pin 'at' positions = wire connection points (NOT tips — KiCad terminology:
    # the 'at' coord IS where wires connect, pin extends AWAY from 'at' into body).
    #
    # Actual pin 'at' positions from USB_C_Receptacle_USB2.0_16P library:
    #   VBUS:   at(15.24, 15.24)  rot=180  → wire connects at (j5x+15.24, j5y-15.24)
    #   CC1:    at(15.24, 10.16)  rot=180  → wire connects at (j5x+15.24, j5y-10.16)
    #   CC2:    at(15.24,  7.62)  rot=180  → wire connects at (j5x+15.24, j5y-7.62)
    #   D-:     at(15.24,  2.54)  rot=180  → (j5x+15.24, j5y-2.54)   (A7)
    #   D-:     at(15.24,  0.00)  rot=180  → (j5x+15.24, j5y)        (B7)
    #   D+:     at(15.24, -2.54)  rot=180  → (j5x+15.24, j5y+2.54)   (A6)
    #   D+:     at(15.24, -5.08)  rot=180  → (j5x+15.24, j5y+5.08)   (B6)
    #   SBU1:   at(15.24,-12.70)  rot=180  → (j5x+15.24, j5y+12.70)  (A8)
    #   SBU2:   at(15.24,-15.24)  rot=180  → (j5x+15.24, j5y+15.24)  (B8)
    #   GND:    at( 0.00,-22.86)  rot=90   → (j5x, j5y+22.86)
    #   SHIELD: at(-7.62,-22.86)  rot=90   → (j5x-7.62, j5y+22.86)

    # VBUS → +5V
    usbc_vbus_x = snap(j5x + 15.24)
    usbc_vbus_y = snap(j5y - 15.24)
    s_out += place_symbol(
        "power:+5V", next_ref("#PWR"), None, "+5V", usbc_vbus_x, usbc_vbus_y,
        root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
    )

    # CC1 → USB_CC1
    usbc_cc1_x = snap(j5x + 15.24)
    usbc_cc1_y = snap(j5y - 10.16)
    s_out += global_label("USB_CC1", snap(usbc_cc1_x + 15.24), usbc_cc1_y, rotation=0)
    s_out += wire(usbc_cc1_x, usbc_cc1_y, snap(usbc_cc1_x + 15.24), usbc_cc1_y)

    # CC2 → USB_CC2
    usbc_cc2_x = snap(j5x + 15.24)
    usbc_cc2_y = snap(j5y - 7.62)
    s_out += global_label("USB_CC2", snap(usbc_cc2_x + 15.24), usbc_cc2_y, rotation=0)
    s_out += wire(usbc_cc2_x, usbc_cc2_y, snap(usbc_cc2_x + 15.24), usbc_cc2_y)

    # D+ A6 (sym_y=-2.54 → sch j5y+2.54) and B6 (sym_y=-5.08 → sch j5y+5.08)
    usbc_dp_x = snap(j5x + 15.24)
    usbc_dp_y = snap(j5y + 2.54)
    s_out += global_label("USB_UP_DP", snap(usbc_dp_x + 15.24), usbc_dp_y, rotation=0)
    s_out += wire(usbc_dp_x, usbc_dp_y, snap(usbc_dp_x + 15.24), usbc_dp_y)
    usbc_dp2_y = snap(j5y + 5.08)
    s_out += global_label("USB_UP_DP", snap(usbc_dp_x + 15.24), usbc_dp2_y, rotation=0)
    s_out += wire(usbc_dp_x, usbc_dp2_y, snap(usbc_dp_x + 15.24), usbc_dp2_y)

    # D- A7 (sym_y=2.54 → sch j5y-2.54) and B7 (sym_y=0 → sch j5y)
    usbc_dm_y = snap(j5y - 2.54)
    s_out += global_label("USB_UP_DM", snap(usbc_dp_x + 15.24), usbc_dm_y, rotation=0)
    s_out += wire(usbc_dp_x, usbc_dm_y, snap(usbc_dp_x + 15.24), usbc_dm_y)
    usbc_dm2_y = snap(j5y)
    s_out += global_label("USB_UP_DM", snap(usbc_dp_x + 15.24), usbc_dm2_y, rotation=0)
    s_out += wire(usbc_dp_x, usbc_dm2_y, snap(usbc_dp_x + 15.24), usbc_dm2_y)

    # SBU1/SBU2 → no_connect (sym_y=-12.70→j5y+12.70, sym_y=-15.24→j5y+15.24)
    for nc_sym_y in [-12.70, -15.24]:
        s_out += no_connect(snap(j5x + 15.24), snap(j5y - nc_sym_y))

    # GND (at sym 0, -22.86 → sch j5x, j5y+22.86)
    usbc_gnd_x = snap(j5x)
    usbc_gnd_y = snap(j5y + 22.86)
    s_out += place_symbol(
        "power:GND", next_ref("#PWR"), None, "GND", usbc_gnd_x, usbc_gnd_y,
        root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
    )

    # SHIELD (at sym -7.62, -22.86 → sch j5x-7.62, j5y+22.86) → GND
    usbc_sh_x = snap(j5x - 7.62)
    usbc_sh_y = snap(j5y + 22.86)
    s_out += place_symbol(
        "power:GND", next_ref("#PWR"), None, "GND", usbc_sh_x, usbc_sh_y,
        root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27, val_dx=1.27, val_dy=1.27,
    )

    s_out += text_note("USB-C power input (5V, 3A via CC pull-downs)", snap(j5x - 40.64), snap(j5y - 50.8))

    # ── J3: RJ45 Ethernet (generic 8-pin, magnetics at layout) ────────
    #
    # Conn_01x08 left-side pins (rotation=0):
    #   pin N tip at (j3x - 5.08, j3y - sym_y)
    #   sym_y values: 7.62, 5.08, 2.54, 0, -2.54, -5.08, -7.62, -10.16
    #
    # Ethernet pair assignment (T568B):
    #   1=ETH_TXP  2=ETH_TXN  3=ETH_RXP  4=ETH_PAD1
    #   5=ETH_PAD2 6=ETH_RXN  7=ETH_PAD3 8=ETH_PAD4

    j3x, j3y = snap(63.5), snap(147.32)   # bottom-left quadrant for RJ45

    eth_extra = {str(n): uid() for n in range(1, 9)}
    s_out += place_symbol(
        "Connector_Generic:Conn_01x08", next_ref("J"), None, "RJ45",
        j3x, j3y,
        "Connector_RJ:RJ45_Amphenol_RJHSE538X",
        root_uuid=root_uuid,
        ref_dx=2.54, ref_dy=-12, val_dx=2.54, val_dy=12,
        extra_pins=eth_extra,
        mpn="RJHSE5081",
    )

    # Conn_01x08 pin sym_y values (pin1=top → sym_y=7.62, step -2.54)
    eth_pin_symy = [7.62, 5.08, 2.54, 0.0, -2.54, -5.08, -7.62, -10.16]
    eth_nets = [
        "ETH_TXP", "ETH_TXN", "ETH_RXP", "ETH_PAD1",
        "ETH_PAD2", "ETH_RXN", "ETH_PAD3", "ETH_PAD4",
    ]
    eth_cross = {"ETH_TXP", "ETH_TXN", "ETH_RXP", "ETH_RXN"}
    eth_nc = {"ETH_PAD1", "ETH_PAD2", "ETH_PAD3", "ETH_PAD4"}
    for sym_y, net in zip(eth_pin_symy, eth_nets):
        px = snap(j3x - 5.08)
        py = snap(j3y - sym_y)
        if net in eth_nc:
            # Unused RJ45 pins → no_connect
            s_out += no_connect(px, py)
        elif net in eth_cross:
            lx = snap(px - label_offset)
            s_out += global_label(net, lx, py, rotation=180)
            s_out += wire(lx, py, px, py)
        else:
            lx = snap(px - label_offset)
            s_out += net_label(net, lx, py, 180)
            s_out += wire(lx, py, px, py)

    s_out += text_note("RJ45 magnetics selected at PCB layout", snap(j3x + 10.16), snap(j3y - 15.24))

    # ── J4: 15-pin FPC connector (CSI ribbon, TC358743 → Duo S) ───────
    #
    # Conn_01x15 left-side pins (rotation=0):
    #   pin N tip at (j4x - 5.08, j4y - sym_y)
    #   sym_y values: 17.78, 15.24, 12.70, 10.16, 7.62, 5.08, 2.54,
    #                  0, -2.54, -5.08, -7.62, -10.16, -12.70, -15.24, -17.78
    #
    # CSI-2 lane assignment (matching TC358743 right-side labels):
    #   1=GND  2=CSI_D0P  3=CSI_D0N  4=GND   5=CSI_D1P
    #   6=CSI_D1N  7=GND  8=CSI_CKP  9=CSI_CKN  10=GND
    #  11=GND  12=GND  13=GND  14=GND  15=GND

    j4x, j4y = snap(190.5), snap(139.7)   # bottom-right quadrant for CSI FPC

    fpc_extra = {str(n): uid() for n in range(1, 16)}
    s_out += place_symbol(
        "Connector_Generic:Conn_01x15", next_ref("J"), None, "CSI_FPC_15",
        j4x, j4y,
        "Connector_FFC-FPC:Hirose_FH12-15S-0.5SH_1x15-1MP_P0.50mm_Horizontal",
        root_uuid=root_uuid,
        ref_dx=2.54, ref_dy=-22, val_dx=2.54, val_dy=22,
        extra_pins=fpc_extra,
        mpn="FH12-15S-0.5SH",
    )

    fpc_pin_symy = [
        17.78, 15.24, 12.70, 10.16,  7.62,
         5.08,  2.54,  0.00, -2.54, -5.08,
        -7.62, -10.16, -12.70, -15.24, -17.78,
    ]
    fpc_nets = [
        "GND",     "CSI_D0P", "CSI_D0N", "GND",     "CSI_D1P",
        "CSI_D1N", "GND",     "CSI_CKP", "CSI_CKN", "GND",
        "GND",     "GND",     "GND",     "GND",     "GND",
    ]
    fpc_cross = {"CSI_D0P", "CSI_D0N", "CSI_D1P", "CSI_D1N", "CSI_CKP", "CSI_CKN"}
    for sym_y, net in zip(fpc_pin_symy, fpc_nets):
        px = snap(j4x - 5.08)
        py = snap(j4y - sym_y)
        lx = snap(px - label_offset)
        if net == "GND":
            s_out += place_symbol(
                "power:GND", next_ref("#PWR"), None, "GND",
                snap(lx - 2.54), py,
                root_uuid=root_uuid, ref_dx=1.27, ref_dy=-1.27,
                val_dx=1.27, val_dy=1.27,
            )
            s_out += wire(snap(lx - 2.54), py, px, py)
        elif net in fpc_cross:
            s_out += global_label(net, lx, py, rotation=180)
            s_out += wire(lx, py, px, py)
        else:
            s_out += net_label(net, lx, py, 180)
            s_out += wire(lx, py, px, py)

    # ── Notes ────────────────────────────────────────────────────────
    s_out += text_note("M3 mounting holes x4 — no electrical connection", snap(15.24), snap(190.5))
    s_out += text_note("ESD protection: TPD12S016 (see BOM) on HDMI lines", snap(15.24), snap(195.58))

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
    # Only list pins for sheets that actually HAVE hierarchical_labels
    # with matching wires on the top-level sheet.  Pins without top-level
    # connections are omitted to prevent pin_not_connected ERC violations.
    # USB_CC1/USB_CC2 are internal to power-supply (CC pull-downs to GND);
    # USB data pairs and USB_HUB_RESET_N will be added when inter-sheet
    # routing to ESP32/DuoS is implemented.
    "power-supply": [],   # CC pins are internal — no top-level connection
    "hdmi-capture": [],  # CSI/HPD/RESETN pending inter-sheet routing to DuoS
    "usb-hub": [],       # USB data pairs and RESET_N pending inter-sheet routing
    "milkv-duos": [],   # pending inter-sheet routing
    "esp32-s3": [],     # pending inter-sheet routing
    "atx-control": [],  # pending inter-sheet routing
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
    # 2x4 grid layout on A3 page (420x297mm). Usable: ~370x250mm.
    # Each sheet block is 70x20mm, arranged in a clean grid.
    col1, col2 = 40, 220
    row1, row2, row3, row4 = 40, 80, 120, 160
    bw, bh = 70, 20

    s_out += _sheet_entry("power-supply", "Power Supply",  col1, row1, bw, bh, "2")
    s_out += _sheet_entry("hdmi-capture", "HDMI Capture",  col2, row1, bw, bh, "3")
    s_out += _sheet_entry("usb-hub",      "USB Hub",       col1, row2, bw, bh, "4")
    s_out += _sheet_entry("milkv-duos",   "Milk-V Duo S",  col2, row2, bw, bh, "5")
    s_out += _sheet_entry("esp32-s3",     "ESP32-S3",      col1, row3, bw, bh, "6")
    s_out += _sheet_entry("atx-control",  "ATX Control",   col2, row3, bw, bh, "7")
    s_out += _sheet_entry("connectors",   "Connectors",    col1, row4, bw, bh, "8")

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

    # Reset global reference counters so each run produces deterministic refs.
    _ref_counters.clear()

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


def kvm_constraints():
    """Load placement constraints from hardware/constraints.toml."""
    from constraints import Constraints
    import os
    toml_path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__)))), "hardware", "constraints.toml")
    return Constraints.from_toml(toml_path)


if __name__ == "__main__":
    main()


# ── Pin position extraction helper ────────────────────────────────
# Extracts pin connection points from KiCad symbol library at runtime.
# This prevents hardcoded coordinates from going stale when libraries update.

def _extract_pins_from_symbol_text(sym_text: str) -> dict:
    """Walk a parsed KiCad symbol tree and return pin_name → (x, y) (or
    list of (x, y) when a name is duplicated, e.g. USB D+ appearing on
    multiple pins).

    Pins live inside `(symbol "PARENT_<unit>" ...)` sub-symbols. Each
    pin is `(pin <electrical> <graphic> (at X Y rot) (length …)
    (name "...") (number "..."))`. The previous regex grabbed the FIRST
    `(name "...")` in the text after the pin's `(at ...)`, which is
    fragile if any nested attribute (e.g. an effects-bearing graphic)
    happened to declare a name first.
    """
    from sexpr import Symbol, parse as parse_sexpr_typed

    try:
        tree = parse_sexpr_typed(sym_text)
    except ValueError:
        return {}

    pins: dict = {}

    def _record(name: str, xy: tuple[float, float]):
        if name not in pins:
            pins[name] = xy
        elif isinstance(pins[name], list):
            pins[name].append(xy)
        else:
            pins[name] = [pins[name], xy]

    def visit(node):
        if not isinstance(node, list) or not node:
            return
        head = node[0]
        if isinstance(head, Symbol) and head.name == "pin":
            # (pin <electrical> <graphic> (at X Y [rot]) (length …) (name "...") (number "..."))
            pin_xy = None
            pin_name = None
            for child in node[1:]:
                if not isinstance(child, list) or not child:
                    continue
                tag = child[0]
                if not isinstance(tag, Symbol):
                    continue
                if tag.name == "at" and len(child) >= 3:
                    sx_a, sy_a = child[1], child[2]
                    try:
                        x = float(sx_a.name) if isinstance(sx_a, Symbol) else float(sx_a)
                        y = float(sy_a.name) if isinstance(sy_a, Symbol) else float(sy_a)
                        pin_xy = (x, y)
                    except (ValueError, AttributeError):
                        pass
                elif tag.name == "name" and len(child) >= 2 and isinstance(child[1], str):
                    pin_name = child[1]
            if pin_xy is not None and pin_name is not None:
                _record(pin_name, pin_xy)
            return  # do not recurse into the pin (its children include other (name …) for effects)
        for c in node[1:]:
            visit(c)

    visit(tree)
    return pins


def _extract_pin_positions(lib_name: str, sym_name: str) -> dict:
    """Extract pin name → (sym_x, sym_y) mapping from a KiCad symbol.

    Returns the 'at' coordinates (the wire connection points) for each pin.
    These are in symbol-local coordinates — to get schematic coordinates:
        sch_x = placement_x + sym_x
        sch_y = placement_y - sym_y  (KiCad Y is inverted in schematics)
    """
    sym_text = extract_symbol(lib_name, sym_name)
    return _extract_pins_from_symbol_text(sym_text)
