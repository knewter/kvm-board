#!/usr/bin/env python3
"""Generate BOM for JLCPCB/LCSC ordering.

Outputs a CSV with component, value, footprint, quantity, and LCSC part number.
Based on the design spec BOM — maps our components to LCSC catalog numbers.
"""
import csv
import sys

# BOM data: (ref_prefix, value, footprint, qty, lcsc_part, description, unit_price_usd)
BOM = [
    # ── Modules (socketed, not on JLCPCB BOM) ──
    # Milk-V Duo S — order from milkv.io
    # ESP32-S3-DevKitC-1 — order from Espressif/distributors

    # ── Active ICs ──
    ("U", "AMS1117-3.3", "SOT-223-3_TabPin2", 1, "C6186", "3.3V 1A LDO Regulator", 0.30),
    ("U", "AMS1117-1.8", "SOT-223-3_TabPin2", 1, "C6187", "1.8V 1A LDO Regulator", 0.30),
    ("U", "AMS1117-1.2", "SOT-223-3_TabPin2", 1, "C6185", "1.2V 1A LDO Regulator", 0.30),
    ("U", "TC358743XBG", "BGA-80", 1, "C133073", "HDMI 1.4 to MIPI CSI-2 Bridge", 6.00),
    ("U", "USB2514B-I/M2", "QFN-36", 1, "C136032", "4-Port USB 2.0 Hub Controller", 3.50),
    ("U", "TPD12S016PWR", "TSSOP-24", 1, "C130412", "HDMI ESD Protection + Level Shift", 2.00),

    # ── Optocouplers ──
    ("U", "PC817", "DIP-4_W7.62mm", 4, "C66958", "Phototransistor Optocoupler", 0.20),

    # ── Capacitors ──
    ("C", "10u", "C_0805_2012Metric", 6, "C19702", "10uF 25V MLCC X5R 0805", 0.05),
    ("C", "100n", "C_0402_1005Metric", 15, "C1525", "100nF 50V MLCC X7R 0402", 0.01),
    ("C", "1u", "C_0402_1005Metric", 6, "C52923", "1uF 25V MLCC X5R 0402", 0.02),
    ("C", "22u", "C_0805_2012Metric", 2, "C45783", "22uF 16V MLCC X5R 0805", 0.08),

    # ── Resistors ──
    ("R", "5.1k", "R_0402_1005Metric", 2, "C25905", "5.1k 1% 0402 (USB-C CC)", 0.01),
    ("R", "330", "R_0402_1005Metric", 4, "C25104", "330R 1% 0402 (Opto LED)", 0.01),
    ("R", "10k", "R_0402_1005Metric", 4, "C25744", "10k 1% 0402 (Pull-ups)", 0.01),
    ("R", "4.7k", "R_0402_1005Metric", 2, "C25900", "4.7k 1% 0402 (I2C pull-up)", 0.01),
    ("R", "1k", "R_0402_1005Metric", 1, "C11702", "1k 1% 0402 (Power LED)", 0.01),

    # ── Crystals ──
    ("Y", "24MHz", "Crystal_SMD_3215", 1, "C32516", "24MHz Crystal (USB2514B)", 0.50),
    ("Y", "27MHz", "Crystal_SMD_3215", 1, "C16215", "27MHz Crystal (TC358743)", 0.50),

    # ── Ferrite Beads ──
    ("FB", "600R", "L_0402_1005Metric", 5, "C1015", "600R@100MHz Ferrite Bead 0402", 0.02),

    # ── LEDs ──
    ("D", "Green", "LED_0603_1608Metric", 1, "C72043", "Green LED 0603 (Power)", 0.03),
    ("D", "Yellow", "LED_0603_1608Metric", 1, "C72038", "Yellow LED 0603 (Network)", 0.03),
    ("D", "Blue", "LED_0603_1608Metric", 1, "C72041", "Blue LED 0603 (HDMI)", 0.03),

    # ── Connectors ──
    ("J", "HDMI_A", "HDMI_A_Horizontal", 1, "C138388", "HDMI Type-A Receptacle", 0.80),
    ("J", "USB_A", "USB_A_Horizontal", 1, "C46407", "USB-A Receptacle (to target)", 0.30),
    ("J", "USB_C", "USB_C_Receptacle", 1, "C168688", "USB-C Receptacle (power input)", 0.50),
    ("J", "RJ45", "RJ45_Shielded", 1, "C911279", "RJ45 Jack w/ Integrated Magnetics", 1.00),
    ("J", "ATX_Header", "PinHeader_2x05_P2.54mm", 1, "C50982", "2x5 2.54mm Pin Header", 0.20),
    ("J", "FPC_15", "FFC_FPC_15pin_1mm", 1, "C262667", "15-pin 1.0mm FPC Connector (CSI)", 0.30),

    # ── Module Sockets ──
    ("J", "DuoS_Hdr1", "PinSocket_2x13_P2.54mm", 1, "C2337", "2x13 Female Pin Header", 0.75),
    ("J", "DuoS_Hdr2", "PinSocket_2x13_P2.54mm", 1, "C2337", "2x13 Female Pin Header", 0.75),
    ("J", "ESP32_Hdr1", "PinSocket_1x20_P2.54mm", 1, "C2336", "1x20 Female Pin Header", 0.50),
    ("J", "ESP32_Hdr2", "PinSocket_1x20_P2.54mm", 1, "C2336", "1x20 Female Pin Header", 0.50),
]


def generate_csv(output_path=None):
    """Generate JLCPCB-compatible BOM CSV."""
    out = open(output_path, "w", newline="") if output_path else sys.stdout

    writer = csv.writer(out)
    writer.writerow([
        "Comment", "Designator", "Footprint", "Quantity",
        "LCSC Part #", "Description", "Unit Price (USD)", "Ext Price (USD)"
    ])

    total = 0.0
    ref_counts = {}

    for ref_prefix, value, footprint, qty, lcsc, desc, price in BOM:
        # Generate designator (R1, R2, etc.)
        ref_counts[ref_prefix] = ref_counts.get(ref_prefix, 0) + 1
        ref_num = ref_counts[ref_prefix]
        if qty > 1:
            designators = ", ".join(
                f"{ref_prefix}{ref_num + i}" for i in range(qty)
            )
            ref_counts[ref_prefix] += qty - 1
        else:
            designators = f"{ref_prefix}{ref_num}"

        ext_price = round(price * qty, 2)
        total += ext_price

        writer.writerow([
            value, designators, footprint, qty,
            lcsc, desc, f"{price:.2f}", f"{ext_price:.2f}"
        ])

    writer.writerow([])
    writer.writerow(["", "", "", "", "", "TOTAL (components only)", "", f"{total:.2f}"])

    if output_path:
        out.close()
        print(f"BOM written to {output_path}")
        print(f"Total component cost: ${total:.2f}")
        print(f"(Does not include PCB fabrication, assembly, or modules)")


def generate_lcsc_csv(output_path):
    """Generate minimal LCSC ordering CSV (just part + qty)."""
    with open(output_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["LCSC Part Number", "Quantity"])
        for _, _, _, qty, lcsc, _, _ in BOM:
            if lcsc:
                writer.writerow([lcsc, qty])
    print(f"LCSC order list written to {output_path}")


if __name__ == "__main__":
    import os
    hw_dir = os.path.join(os.path.dirname(__file__), "..", "..", "hardware", "manufacturing", "bom")
    os.makedirs(hw_dir, exist_ok=True)

    bom_path = os.path.join(hw_dir, "kvm-carrier-bom.csv")
    lcsc_path = os.path.join(hw_dir, "lcsc-order.csv")

    generate_csv(bom_path)
    generate_lcsc_csv(lcsc_path)
