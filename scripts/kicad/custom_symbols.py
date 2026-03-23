#!/usr/bin/env python3
"""Custom KiCad symbol definitions for the KVM carrier board.

Provides hand-crafted S-expression symbol definitions for ICs not in KiCad's
standard libraries:

  - TC358743XBG  — Toshiba HDMI-to-CSI-2 bridge, BGA-64
  - USB2514B     — Microchip USB 2.0 hub controller, QFN-36

Symbol format follows KiCad 9 / version 20231120 conventions.  Pin coordinates
use 2.54 mm grid (1 unit = 1.27 mm in the pin 'at' field; all pins land on the
2.54 mm connection grid which is 2x the 1.27 mm KiCad snap grid).

Layout strategy
---------------
Both symbols use a rectangular box with:
  - Signal input pins  on the LEFT  (rotation 0   -> wire exits right-to-left)
  - Signal output pins on the RIGHT (rotation 180 -> wire exits left-to-right)
  - Bidirectional/passive signal pins on left or right depending on group
  - Power (VDD*) pins  on the TOP   (rotation 270 -> wire exits downward-to-upward)
  - Ground (VSS) pins  on the BOTTOM(rotation  90 -> wire exits upward-to-downward)

KiCad pin 'at' semantics:
  (at X Y ROT)  -- X,Y is the pin TIP (connection point on the wire grid).
                   The pin body extends LENGTH in the direction opposite ROT.
  rotation 0   -> tip at X,Y, body extends to the RIGHT  (+X) -- LEFT-side pin
  rotation 180 -> tip at X,Y, body extends to the LEFT   (-X) -- RIGHT-side pin
  rotation 270 -> tip at X,Y, body extends DOWNWARD      (-Y) -- TOP pin
  rotation 90  -> tip at X,Y, body extends UPWARD        (+Y) -- BOTTOM pin

Box coordinates are chosen so all pin tips fall on exact multiples of 2.54 mm.
"""

# ---- Formatting helpers -----------------------------------------------------

PIN_LEN = 2.54   # standard pin stub length (mm)
FONT    = '(effects (font (size 1.27 1.27)))'


def _pin(name, number, ptype, x, y, rotation, length=PIN_LEN):
    """Return S-expression text for one pin."""
    return (
        f'\t\t\t(pin {ptype} line\n'
        f'\t\t\t\t(at {x:.4f} {y:.4f} {rotation})\n'
        f'\t\t\t\t(length {length})\n'
        f'\t\t\t\t(name "{name}" {FONT})\n'
        f'\t\t\t\t(number "{number}" {FONT})\n'
        f'\t\t\t)\n'
    )


def _sym_header(lib_sym_name, ref_default, value_default, footprint,
                datasheet, description):
    """Return the opening lines of a symbol definition."""
    return (
        f'\t(symbol "{lib_sym_name}"\n'
        f'\t\t(exclude_from_sim no)\n'
        f'\t\t(in_bom yes)\n'
        f'\t\t(on_board yes)\n'
        f'\t\t(in_pos_files yes)\n'
        f'\t\t(duplicate_pin_numbers_are_jumpers no)\n'
        f'\t\t(property "Reference" "{ref_default}"\n'
        f'\t\t\t(at 0 0 0)\n'
        f'\t\t\t(show_name no)\n'
        f'\t\t\t(do_not_autoplace no)\n'
        f'\t\t\t{FONT}\n'
        f'\t\t)\n'
        f'\t\t(property "Value" "{value_default}"\n'
        f'\t\t\t(at 0 0 0)\n'
        f'\t\t\t(show_name no)\n'
        f'\t\t\t(do_not_autoplace no)\n'
        f'\t\t\t{FONT}\n'
        f'\t\t)\n'
        f'\t\t(property "Footprint" "{footprint}"\n'
        f'\t\t\t(at 0 0 0)\n'
        f'\t\t\t(show_name no)\n'
        f'\t\t\t(do_not_autoplace no)\n'
        f'\t\t\t(hide yes)\n'
        f'\t\t\t{FONT}\n'
        f'\t\t)\n'
        f'\t\t(property "Datasheet" "{datasheet}"\n'
        f'\t\t\t(at 0 0 0)\n'
        f'\t\t\t(show_name no)\n'
        f'\t\t\t(do_not_autoplace no)\n'
        f'\t\t\t(hide yes)\n'
        f'\t\t\t{FONT}\n'
        f'\t\t)\n'
        f'\t\t(property "Description" "{description}"\n'
        f'\t\t\t(at 0 0 0)\n'
        f'\t\t\t(show_name no)\n'
        f'\t\t\t(do_not_autoplace no)\n'
        f'\t\t\t(hide yes)\n'
        f'\t\t\t{FONT}\n'
        f'\t\t)\n'
    )


def _rect(x1, y1, x2, y2):
    return (
        f'\t\t\t(rectangle\n'
        f'\t\t\t\t(start {x1:.4f} {y1:.4f})\n'
        f'\t\t\t\t(end {x2:.4f} {y2:.4f})\n'
        f'\t\t\t\t(stroke (width 0.254) (type default))\n'
        f'\t\t\t\t(fill (type background))\n'
        f'\t\t\t)\n'
    )


def _pin_ys(n, pitch=3.81):
    """Return n Y (or X) coords centred around 0, spaced pitch apart.
    Default 3.81mm (3x1.27) gives readable labels for dense ICs.

    The start value is snapped to the nearest 1.27mm grid point so that
    every returned coordinate lands on KiCad's 1.27mm connection grid,
    regardless of whether n is odd or even.
    """
    total = (n - 1) * pitch
    start = total / 2.0
    # Snap start to 1.27mm grid to ensure all pin tips are on-grid
    start = round(round(start / 1.27) * 1.27, 4)
    return [round(start - i * pitch, 4) for i in range(n)]


# ---- TC358743XBG ------------------------------------------------------------
#
# BGA-64 (8x8 grid, 0.65 mm pitch, 6x6 mm package).
#
# Full BGA ball assignment (top view, A1 at top-left):
#   Col:  1       2       3       4       5       6       7       8
# A: REXT    VSS     VPGM    BIASDA  DAOUT   PFIL    CSID3N  CSID3P
# B: AVDD33  AVDD12  INT     IR      AVDD25  PCKIN   CSID2N  CSID2P
# C: HDMICP  HDMICN  VDDC2   VSS     VSS     VDD_MIPI CSICN  CSICP
# D: HDMID0P HDMID0N AVDD12  VSS     VSS     VSS     CSID1N  CSID1P
# E: HDMID1P HDMID1N VSS     VSS     VSS     VSS     CSID0N  CSID0P
# F: HDMID2P HDMID2N AVDD33  VDDIO1  VDDC2   VDD_MIPI A_SCK  A_SD
# G: CEC     VDDC1   DDC_SDA I2C_SDA RESETN  EDID_SDA A_WFS  A_OSCK
# H: HPDO    HPDI    DDC_SCL I2C_SCL REFCLK  EDID_SCL VDDIO2 VSS
#
# TEST is a dedicated pin not listed in the 8x8 grid excerpt (it is present
# on the physical package but appears on a non-standard ball; the Toshiba
# datasheet describes it as "tie to GND"). We assign it the mnemonic pin
# number "TEST" to match the schematic net name.
#
# Symbol box: 25.4 mm wide x 60.96 mm tall
#   x: -12.7 to +12.7,  y: +30.48 to -30.48
#
# Side assignment:
#   LEFT  (rotation=0):  RESETN,REFCLK,INT,TEST,HPDI,HPDO,IR,
#                        DDC_SCL,DDC_SDA,EDID_SCL,EDID_SDA,CEC,
#                        I2C_SCL,I2C_SDA,PCKIN,REXT,VPGM
#   RIGHT (rotation=180): HDMICP,HDMICN,HDMID0P..D2N,
#                          CSICP,CSICN,CSID0P..D3N,
#                          A_SCK,A_WFS,A_SD,A_OSCK,
#                          BIASDA,DAOUT,PFIL
#   TOP   (rotation=270): VDDC1,VDDC2(x2),VDDIO1,VDDIO2,
#                          VDD_MIPI(x2),AVDD12(x2),AVDD25,AVDD33(x2)
#   BOTTOM(rotation=90):  VSS(x10)

def tc358743xbg_symbol():
    """Return the lib_symbols S-expression entry for custom:TC358743XBG."""

    # TC358743: ~20 pins on left/right sides → need ~80mm tall box at 3.81mm pitch
    BOX_X1, BOX_Y1 = -15.24,  43.18
    BOX_X2, BOX_Y2 =  15.24, -43.18
    LX = BOX_X1 - PIN_LEN   # left pin x
    RX = BOX_X2 + PIN_LEN   # right pin x
    TY = BOX_Y1 + PIN_LEN   # top pin y
    BY = BOX_Y2 - PIN_LEN   # bottom pin y

    left_pins = [
        # System
        # Active-low reset — driven by pull-up RC circuit or GPIO.
        # Use passive type so ERC accepts pull-up resistor as sufficient driver.
        ("RESETN",    "G5",   "passive"),
        ("REFCLK",    "H5",   "input"),
        ("INT",       "B3",   "output"),
        ("TEST",      "TEST", "input"),    # dedicated ball, tie to GND
        # HPD
        ("HPDI",      "H2",   "input"),
        ("HPDO",      "H1",   "output"),
        # IR
        ("IR",        "B4",   "input"),
        # DDC
        ("DDC_SCL",   "H3",   "bidirectional"),
        ("DDC_SDA",   "G3",   "bidirectional"),
        # EDID
        ("EDID_SCL",  "H6",   "bidirectional"),
        ("EDID_SDA",  "G6",   "bidirectional"),
        # CEC
        ("CEC",       "G1",   "bidirectional"),
        # I2C
        ("I2C_SCL",   "H4",   "bidirectional"),
        ("I2C_SDA",   "G4",   "bidirectional"),
        # APLL input — oscillator connection; use passive so ERC doesn't
        # require a logic output driver (crystal pins are passive).
        ("PCKIN",     "B6",   "passive"),
        # Misc passive
        ("REXT",      "A1",   "passive"),
        ("VPGM",      "A3",   "passive"),
    ]

    right_pins = [
        # HDMI-RX differential pairs
        ("HDMICP",    "C1",   "passive"),
        ("HDMICN",    "C2",   "passive"),
        ("HDMID0P",   "D1",   "passive"),
        ("HDMID0N",   "D2",   "passive"),
        ("HDMID1P",   "E1",   "passive"),
        ("HDMID1N",   "E2",   "passive"),
        ("HDMID2P",   "F1",   "passive"),
        ("HDMID2N",   "F2",   "passive"),
        # CSI-2 TX differential pairs
        ("CSICP",     "C8",   "output"),
        ("CSICN",     "C7",   "output"),
        ("CSID0P",    "E8",   "output"),
        ("CSID0N",    "E7",   "output"),
        ("CSID1P",    "D8",   "output"),
        ("CSID1N",    "D7",   "output"),
        ("CSID2P",    "B8",   "output"),
        ("CSID2N",    "B7",   "output"),
        ("CSID3P",    "A8",   "output"),
        ("CSID3N",    "A7",   "output"),
        # Audio outputs
        ("A_SCK",     "F7",   "output"),
        ("A_WFS",     "G7",   "output"),
        ("A_SD",      "F8",   "output"),
        ("A_OSCK",    "G8",   "output"),
        # APLL bias/filter — passive type so ERC accepts GND/cap connections
        ("BIASDA",    "A4",   "passive"),
        ("DAOUT",     "A5",   "output"),
        ("PFIL",      "A6",   "passive"),
    ]

    # Power rails -- multiple balls share the same net.
    # Use distinct pin numbers (ball coords) so KiCad does not complain.
    top_pins = [
        ("VDDC1",     "G2",   "power_in"),
        ("VDDC2",     "C3",   "power_in"),
        ("VDDC2",     "F5",   "power_in"),
        ("VDDIO1",    "F4",   "power_in"),
        ("VDDIO2",    "H7",   "power_in"),
        ("VDD_MIPI",  "C6",   "power_in"),
        ("VDD_MIPI",  "F6",   "power_in"),
        ("AVDD12",    "B2",   "power_in"),
        ("AVDD12",    "D3",   "power_in"),
        ("AVDD25",    "B5",   "power_in"),
        ("AVDD33",    "B1",   "power_in"),
        ("AVDD33",    "F3",   "power_in"),
    ]

    bot_pins = [
        ("VSS",  "A2",  "power_in"),
        ("VSS",  "C4",  "power_in"),
        ("VSS",  "C5",  "power_in"),
        ("VSS",  "D4",  "power_in"),
        ("VSS",  "D5",  "power_in"),
        ("VSS",  "D6",  "power_in"),
        ("VSS",  "E3",  "power_in"),
        ("VSS",  "E4",  "power_in"),
        ("VSS",  "E5",  "power_in"),
        ("VSS",  "H8",  "power_in"),
    ]

    left_ys  = _pin_ys(len(left_pins))
    right_ys = _pin_ys(len(right_pins))
    top_xs   = _pin_ys(len(top_pins))
    bot_xs   = _pin_ys(len(bot_pins))

    body = f'\t\t(symbol "TC358743XBG_0_1"\n'
    body += _rect(BOX_X1, BOX_Y1, BOX_X2, BOX_Y2)
    body += '\t\t)\n'

    body += f'\t\t(symbol "TC358743XBG_1_1"\n'
    for (name, num, ptype), y in zip(left_pins, left_ys):
        body += _pin(name, num, ptype, LX, y, 0)
    for (name, num, ptype), y in zip(right_pins, right_ys):
        body += _pin(name, num, ptype, RX, y, 180)
    for (name, num, ptype), x in zip(top_pins, top_xs):
        body += _pin(name, num, ptype, x, TY, 270)
    for (name, num, ptype), x in zip(bot_pins, bot_xs):
        body += _pin(name, num, ptype, x, BY, 90)
    body += '\t\t)\n'
    body += '\t\t(embedded_fonts no)\n'
    body += '\t)\n'

    return _sym_header(
        "custom:TC358743XBG", "U", "TC358743XBG",
        "Package_BGA:TFBGA-64_6x6mm_Layout8x8_P0.65mm",
        "https://toshiba.semicon-storage.com/us/semiconductor/product/interface-bridge-ics-for-storage-peripheral-devices/hdmir-interface-bridge-ics/detail.TC358743XBG.html",
        "HDMI to CSI-2 bridge, BGA-64",
    ) + body


# ---- USB2514B ---------------------------------------------------------------
#
# QFN-36 + exposed pad (ePad = GND, assigned pin number "37").
#
# Side assignment:
#   LEFT  (rotation=0):  RESET_N, VBUS_DET, SCL, SDA, HS_IND, SUSP_IND,
#                        TEST, OCS_N1..4, XTALIN, XTALOUT
#   RIGHT (rotation=180): downstream USB pairs (DN1..4), upstream USB pair,
#                          port-power enables (PRTPWR1..4)
#   TOP   (rotation=270): VDDA33(x4), VDD33(x2)
#   BOTTOM(rotation=90):  CRFILT, PLLFILT, RBIAS, GND(ePad)

def usb2514b_symbol():
    """Return the lib_symbols S-expression entry for custom:USB2514B."""

    # USB2514B: ~14 pins on left/right → need ~55mm tall box at 3.81mm pitch
    BOX_X1, BOX_Y1 = -15.24,  30.48
    BOX_X2, BOX_Y2 =  15.24, -30.48
    LX = BOX_X1 - PIN_LEN   # left pin x
    RX = BOX_X2 + PIN_LEN   # right pin x
    TY = BOX_Y1 + PIN_LEN   # top pin y
    BY = BOX_Y2 - PIN_LEN   # bottom pin y

    left_pins = [
        # Active-low reset — driven by pull-up RC circuit or GPIO.
        # Use passive type so ERC accepts pull-up resistor as sufficient driver.
        ("RESET_N",                       "26", "passive"),
        ("VBUS_DET",                      "27", "input"),
        ("SCL/SMBCLK/CFG_SEL0",           "24", "bidirectional"),
        ("SDA/SMBDATA/NON_REM1",          "22", "bidirectional"),
        ("HS_IND/CFG_SEL1",               "25", "bidirectional"),
        ("SUSP_IND/LOCAL_PWR/NON_REM0",   "28", "bidirectional"),
        ("TEST",                          "11", "input"),
        ("OCS_N1",                        "13", "input"),
        ("OCS_N2",                        "17", "input"),
        ("OCS_N3",                        "19", "input"),
        ("OCS_N4",                        "21", "input"),
        # Crystal oscillator pins — passive type so ERC doesn't require a
        # logic output driver (crystal pins on both sides are passive).
        ("XTALIN/CLKIN",                  "33", "passive"),
        ("XTALOUT",                       "32", "passive"),
    ]

    right_pins = [
        # Downstream differential pairs
        ("USBDM_DN1/PRT_DIS_M1",  "1",  "passive"),
        ("USBDP_DN1/PRT_DIS_P1",  "2",  "passive"),
        ("USBDM_DN2/PRT_DIS_M2",  "3",  "passive"),
        ("USBDP_DN2/PRT_DIS_P2",  "4",  "passive"),
        ("USBDM_DN3/PRT_DIS_M3",  "6",  "passive"),
        ("USBDP_DN3/PRT_DIS_P3",  "7",  "passive"),
        ("USBDM_DN4/PRT_DIS_M4",  "8",  "passive"),
        ("USBDP_DN4/PRT_DIS_P4",  "9",  "passive"),
        # Upstream differential pair
        ("USBDM_UP",              "30", "passive"),
        ("USBDP_UP",              "31", "passive"),
        # Port power enables
        ("PRTPWR1/BC_EN1",        "12", "output"),
        ("PRTPWR2/BC_EN2",        "16", "output"),
        ("PRTPWR3/BC_EN3",        "18", "output"),
        ("PRTPWR4/BC_EN4",        "20", "output"),
    ]

    top_pins = [
        ("VDDA33",  "5",  "power_in"),
        ("VDDA33",  "10", "power_in"),
        ("VDD33",   "15", "power_in"),
        ("VDD33",   "23", "power_in"),
        ("VDDA33",  "29", "power_in"),
        ("VDDA33",  "36", "power_in"),
    ]

    bot_pins = [
        ("CRFILT",  "14", "passive"),
        ("PLLFILT", "34", "passive"),
        ("RBIAS",   "35", "passive"),
        ("GND",     "37", "power_in"),   # exposed pad
    ]

    left_ys  = _pin_ys(len(left_pins))
    right_ys = _pin_ys(len(right_pins))
    top_xs   = _pin_ys(len(top_pins))
    bot_xs   = _pin_ys(len(bot_pins))

    body = '\t\t(symbol "USB2514B_0_1"\n'
    body += _rect(BOX_X1, BOX_Y1, BOX_X2, BOX_Y2)
    body += '\t\t)\n'

    body += '\t\t(symbol "USB2514B_1_1"\n'
    for (name, num, ptype), y in zip(left_pins, left_ys):
        body += _pin(name, num, ptype, LX, y, 0)
    for (name, num, ptype), y in zip(right_pins, right_ys):
        body += _pin(name, num, ptype, RX, y, 180)
    for (name, num, ptype), x in zip(top_pins, top_xs):
        body += _pin(name, num, ptype, x, TY, 270)
    for (name, num, ptype), x in zip(bot_pins, bot_xs):
        body += _pin(name, num, ptype, x, BY, 90)
    body += '\t\t)\n'
    body += '\t\t(embedded_fonts no)\n'
    body += '\t)\n'

    return _sym_header(
        "custom:USB2514B", "U", "USB2514B",
        "Package_DFN_QFN:QFN-36-1EP_6x6mm_P0.5mm_EP3.4x3.4mm",
        "https://ww1.microchip.com/downloads/aemDocuments/documents/UNG/ProductDocuments/DataSheets/USB2514B-USB2514Bi-USB2512B-USB2512Bi-Data-Sheet-DS00001692.pdf",
        "USB 2.0 Hi-Speed 4-Port Hub Controller, QFN-36",
    ) + body


# ---- Public API -------------------------------------------------------------

_GENERATORS = {
    "TC358743XBG": tc358743xbg_symbol,
    "USB2514B":    usb2514b_symbol,
}


def custom_symbol_text(name):
    """Return the raw S-expression text for one custom symbol.

    The returned text is a single ``(symbol "custom:NAME" ...)`` block
    indented with 4 spaces, ready to be embedded inside a ``(lib_symbols
    ...)`` section.

    Args:
        name: "TC358743XBG" or "USB2514B"

    Returns:
        String with leading 4-space indent, no trailing newline.
    """
    gen = _GENERATORS.get(name)
    if gen is None:
        raise ValueError(f"Unknown custom symbol: {name!r}")
    return gen().replace("\t", "    ")


def custom_lib_symbols(*names):
    """Return a complete (lib_symbols ...) block for the requested custom symbols.

    Args:
        names: one or more of "TC358743XBG", "USB2514B"

    Returns:
        String containing the full lib_symbols S-expression block, with
        standard 2-space indentation suitable for embedding in a .kicad_sch.
    """
    parts = ["  (lib_symbols\n"]
    for name in names:
        parts.append(custom_symbol_text(name))
        parts.append("\n")
    parts.append("  )\n")
    return "".join(parts)


if __name__ == "__main__":
    import sys
    names = sys.argv[1:] or ["TC358743XBG", "USB2514B"]
    print(custom_lib_symbols(*names))
