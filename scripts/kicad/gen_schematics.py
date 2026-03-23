#!/usr/bin/env python3
"""Generate KiCad schematics for the KVM carrier board.

Produces valid KiCad 9 format .kicad_sch files with real components,
wires, power symbols, and hierarchical labels. Each subsystem sheet
gets its own generator function.

Validate output with: kicad-cli sch erc hardware/kvm-carrier.kicad_sch
"""
import uuid
import textwrap

PROJECT_NAME = "kvm-carrier"
ROOT_UUID = None  # Set when generating top-level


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


def lib_symbol_R():
    """Standard resistor symbol."""
    return """    (symbol "Device:R"
      (pin_numbers hide)
      (pin_names (offset 0))
      (exclude_from_sim no)
      (in_bom yes)
      (on_board yes)
      (property "Reference" "R" (at 2.032 0 90) (effects (font (size 1.27 1.27))))
      (property "Value" "R" (at 0 0 90) (effects (font (size 1.27 1.27))))
      (property "Footprint" "" (at -1.778 0 90) (effects (font (size 1.27 1.27)) hide))
      (property "Datasheet" "~" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (property "Description" "Resistor" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (symbol "R_0_1"
        (rectangle (start -1.016 -2.54) (end 1.016 2.54)
          (stroke (width 0.254) (type default)) (fill (type none)))
      )
      (symbol "R_1_1"
        (pin passive line (at 0 3.81 270) (length 1.27)
          (name "~" (effects (font (size 1.27 1.27))))
          (number "1" (effects (font (size 1.27 1.27)))))
        (pin passive line (at 0 -3.81 90) (length 1.27)
          (name "~" (effects (font (size 1.27 1.27))))
          (number "2" (effects (font (size 1.27 1.27)))))
      )
    )
"""


def lib_symbol_C():
    """Standard capacitor symbol."""
    return """    (symbol "Device:C"
      (pin_numbers hide)
      (pin_names (offset 0.254))
      (exclude_from_sim no)
      (in_bom yes)
      (on_board yes)
      (property "Reference" "C" (at 0.635 2.54 0) (effects (font (size 1.27 1.27)) (justify left)))
      (property "Value" "C" (at 0.635 -2.54 0) (effects (font (size 1.27 1.27)) (justify left)))
      (property "Footprint" "" (at 0.9652 -3.81 0) (effects (font (size 1.27 1.27)) hide))
      (property "Datasheet" "~" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (property "Description" "Unpolarized capacitor" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (symbol "C_0_1"
        (polyline (pts (xy -2.032 -0.762) (xy 2.032 -0.762))
          (stroke (width 0.508) (type default)) (fill (type none)))
        (polyline (pts (xy -2.032 0.762) (xy 2.032 0.762))
          (stroke (width 0.508) (type default)) (fill (type none)))
      )
      (symbol "C_1_1"
        (pin passive line (at 0 3.81 270) (length 2.794)
          (name "~" (effects (font (size 1.27 1.27))))
          (number "1" (effects (font (size 1.27 1.27)))))
        (pin passive line (at 0 -3.81 90) (length 2.794)
          (name "~" (effects (font (size 1.27 1.27))))
          (number "2" (effects (font (size 1.27 1.27)))))
      )
    )
"""


def lib_symbol_AMS1117(voltage):
    """AMS1117-X.X LDO regulator. Pins: 1=GND, 2=OUT, 3=IN."""
    return f"""    (symbol "Regulator_Linear:AMS1117-{voltage}"
      (exclude_from_sim no)
      (in_bom yes)
      (on_board yes)
      (property "Reference" "U" (at -3.81 3.81 0) (effects (font (size 1.27 1.27))))
      (property "Value" "AMS1117-{voltage}" (at 0 3.81 0) (effects (font (size 1.27 1.27)) (justify left)))
      (property "Footprint" "Package_TO_SOT_SMD:SOT-223-3_TabPin2" (at 0 5.08 0) (effects (font (size 1.27 1.27)) hide))
      (property "Datasheet" "http://www.advanced-monolithic.com/pdf/ds1117.pdf" (at -2.54 -6.35 0) (effects (font (size 1.27 1.27)) hide))
      (property "Description" "{voltage}V LDO Regulator, SOT-223" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (symbol "AMS1117-{voltage}_0_1"
        (rectangle (start -5.08 -5.08) (end 5.08 2.54)
          (stroke (width 0.254) (type default)) (fill (type background)))
      )
      (symbol "AMS1117-{voltage}_1_1"
        (pin power_in line (at 0 -7.62 90) (length 2.54)
          (name "GND" (effects (font (size 1.27 1.27))))
          (number "1" (effects (font (size 1.27 1.27)))))
        (pin power_out line (at 7.62 0 180) (length 2.54)
          (name "VO" (effects (font (size 1.27 1.27))))
          (number "2" (effects (font (size 1.27 1.27)))))
        (pin power_in line (at -7.62 0 0) (length 2.54)
          (name "VI" (effects (font (size 1.27 1.27))))
          (number "3" (effects (font (size 1.27 1.27)))))
      )
    )
"""


def lib_symbol_power(name, pin_dir=270):
    """Power symbol (GND, +5V, +3V3, etc). Single power_in pin."""
    # GND points down (270), VCC points up (90)
    gfx = ""
    if name == "GND":
        gfx = """      (symbol "GND_0_1"
        (polyline (pts (xy 0 0) (xy 0 -1.27) (xy 1.27 -1.27) (xy 0 -2.54) (xy -1.27 -1.27) (xy 0 -1.27))
          (stroke (width 0) (type default)) (fill (type none)))
      )"""
        pin_dir = 90
    else:
        gfx = f"""      (symbol "{name}_0_1"
        (polyline (pts (xy -0.762 1.27) (xy 0.762 1.27))
          (stroke (width 0.254) (type default)) (fill (type none)))
        (polyline (pts (xy 0 0) (xy 0 1.27))
          (stroke (width 0) (type default)) (fill (type none)))
      )"""
        pin_dir = 270

    return f"""    (symbol "power:{name}"
      (power)
      (pin_numbers hide)
      (pin_names (offset 0) hide)
      (exclude_from_sim no)
      (in_bom yes)
      (on_board yes)
      (property "Reference" "#PWR" (at 0 -3.81 0) (effects (font (size 1.27 1.27)) hide))
      (property "Value" "{name}" (at 0 -3.81 0) (effects (font (size 1.27 1.27))))
      (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
      (property "Description" "Power symbol" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
{gfx}
      (symbol "{name}_1_1"
        (pin power_in line (at 0 0 {pin_dir}) (length 0) hide
          (name "{name}" (effects (font (size 1.27 1.27))))
          (number "1" (effects (font (size 1.27 1.27)))))
      )
    )
"""


def place_symbol(lib_id, ref_prefix, ref_num, value, x, y, footprint="",
                 rotation=0, pin_uuids=None, root_uuid="", properties=None):
    """Place a symbol instance on the schematic."""
    u = uid()
    pin_lines = ""
    if pin_uuids:
        for pnum, puuid in pin_uuids.items():
            pin_lines += f'    (pin "{pnum}" (uuid "{puuid}"))\n'
    else:
        # Auto-generate for common components
        for pnum in ["1", "2", "3", "4"]:
            pin_lines += f'    (pin "{pnum}" (uuid "{uid()}"))\n'

    ref = f"{ref_prefix}{ref_num}"
    prop_lines = ""
    if properties:
        for k, v in properties.items():
            prop_lines += f"""    (property "{k}" "{v}"
      (at {x} {y} 0) (effects (font (size 1.27 1.27)) hide)
    )\n"""

    fp_line = ""
    if footprint:
        fp_line = f"""    (property "Footprint" "{footprint}"
      (at {x} {y} 0) (effects (font (size 1.27 1.27)) hide)
    )"""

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
      (at {x + 2.54} {y - 1.27} 0)
      (effects (font (size 1.27 1.27)) (justify left))
    )
    (property "Value" "{value}"
      (at {x + 2.54} {y + 1.27} 0)
      (effects (font (size 1.27 1.27)) (justify left))
    )
{fp_line}
    (property "Datasheet" "~"
      (at {x} {y} 0) (effects (font (size 1.27 1.27)) hide)
    )
{prop_lines}{pin_lines}    (instances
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


def global_label(name, x, y, shape="passive", rotation=0):
    return f"""  (global_label "{name}"
    (shape {shape})
    (at {x} {y} {rotation})
    (effects (font (size 1.27 1.27)) (justify left))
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
    (at {x} {y} {rotation})
    (effects (font (size 1.27 1.27)) (justify {justify}))
    (uuid "{uid()}")
  )
"""


def sheet_footer(page="1"):
    return f"""  (sheet_instances
    (path "/" (page "{page}"))
  )
)
"""


# ── Power Supply Sheet ──────────────────────────────────────────────


def gen_power_supply(root_uuid, page="2"):
    """Generate power-supply.kicad_sch with AMS1117-3.3/1.8/1.2 LDOs."""
    s = sch_header("Power Supply", "5V USB-C input, 3.3V/1.8V/1.2V regulation")

    # lib_symbols
    s += "  (lib_symbols\n"
    s += lib_symbol_AMS1117("3.3")
    s += lib_symbol_AMS1117("1.8")
    s += lib_symbol_AMS1117("1.2")
    s += lib_symbol_C()
    s += lib_symbol_R()
    s += lib_symbol_power("GND")
    s += lib_symbol_power("+5V")
    s += lib_symbol_power("+3V3")
    s += "  )\n\n"

    # Place 3.3V regulator circuit
    # U1: AMS1117-3.3 at (100, 80)
    s += place_symbol("Regulator_Linear:AMS1117-3.3", "U", 1, "AMS1117-3.3",
                       100, 80, "Package_TO_SOT_SMD:SOT-223-3_TabPin2",
                       root_uuid=root_uuid)

    # C1: 10uF input cap
    s += place_symbol("Device:C", "C", 1, "10u", 85, 90,
                       "Capacitor_SMD:C_0805_2012Metric", root_uuid=root_uuid)
    # C2: 10uF output cap
    s += place_symbol("Device:C", "C", 2, "10u", 115, 90,
                       "Capacitor_SMD:C_0805_2012Metric", root_uuid=root_uuid)
    # C3: 100nF output decoupling
    s += place_symbol("Device:C", "C", 3, "100n", 122, 90,
                       "Capacitor_SMD:C_0402_1005Metric", root_uuid=root_uuid)

    # +5V power symbol feeding input
    s += place_symbol("power:+5V", "#PWR", 1, "+5V", 85, 68,
                       root_uuid=root_uuid)
    # GND symbols
    s += place_symbol("power:GND", "#PWR", 2, "GND", 85, 100,
                       root_uuid=root_uuid)
    s += place_symbol("power:GND", "#PWR", 3, "GND", 100, 100,
                       root_uuid=root_uuid)
    s += place_symbol("power:GND", "#PWR", 4, "GND", 115, 100,
                       root_uuid=root_uuid)
    s += place_symbol("power:GND", "#PWR", 5, "GND", 122, 100,
                       root_uuid=root_uuid)
    # +3V3 output
    s += place_symbol("power:+3V3", "#PWR", 6, "+3V3", 115, 68,
                       root_uuid=root_uuid)

    # Wires: +5V → C1 pin1 → U1 VI
    s += wire(85, 68, 85, 76.19)      # +5V to C1 top
    s += wire(85, 76.19, 92.38, 80)   # C1 top to U1 VI
    s += wire(85, 93.81, 85, 100)     # C1 bottom to GND
    # U1 GND
    s += wire(100, 87.62, 100, 100)   # U1 GND down
    # U1 VO → C2, C3, +3V3
    s += wire(107.62, 80, 115, 80)    # U1 VO to C2
    s += wire(115, 80, 122, 80)       # C2 to C3
    s += wire(115, 68, 115, 80)       # +3V3 up
    s += wire(115, 86.19, 115, 80)    # C2 top to output
    s += wire(115, 93.81, 115, 100)   # C2 bottom to GND
    s += wire(122, 86.19, 122, 80)    # C3 top
    s += wire(122, 93.81, 122, 100)   # C3 bottom to GND

    # Hierarchical labels for connections to other sheets
    s += hier_label("+5V_IN", 75, 80, "input")
    s += hier_label("+3V3_OUT", 130, 80, "output")

    s += sheet_footer(page)
    return s


# ── Generate all sheets ────────────────────────────────────────────


def main():
    import os

    hw_dir = os.path.join(os.path.dirname(__file__), "..", "..", "hardware")
    hw_dir = os.path.abspath(hw_dir)

    # Start with power supply as a test
    root_uuid = uid()

    print("Generating power-supply.kicad_sch...")
    ps = gen_power_supply(root_uuid, page="2")
    with open(os.path.join(hw_dir, "power-supply.kicad_sch"), "w") as f:
        f.write(ps)
    print(f"  Written ({len(ps)} bytes)")

    print("\nDone. Validate with:")
    print(f"  mise run kicad:cli -- sch erc {hw_dir}/kvm-carrier.kicad_sch")


if __name__ == "__main__":
    main()
