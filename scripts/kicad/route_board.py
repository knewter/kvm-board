#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# ///
"""Route a KiCad PCB using KiCadRoutingTools.

Filters out power nets (handled by copper zones) and routes only signal nets.
"""
import subprocess
import sys
import os

ROUTER_DIR = os.path.join(os.path.dirname(__file__), "../../.tools/KiCadRoutingTools")
POWER_NETS = {"GND", "+3V3", "+1V2", "+1V8", "+2V5", "+5V", "HDMI_5V"}

def main():
    pcb_file = sys.argv[1] if len(sys.argv) > 1 else "hardware/kvm-carrier.kicad_pcb"

    if not os.path.isdir(ROUTER_DIR):
        print(f"ERROR: KiCadRoutingTools not found at {ROUTER_DIR}")
        print("Run: bash scripts/kicad/install_router.sh")
        sys.exit(1)

    route_py = os.path.join(ROUTER_DIR, "route.py")
    if not os.path.isfile(route_py):
        print(f"ERROR: route.py not found in {ROUTER_DIR}")
        sys.exit(1)

    # Build net filter: exclude power nets
    net_filter = ",".join(f"!{net}" for net in sorted(POWER_NETS))

    cmd = [
        sys.executable, route_py, pcb_file,
        "--net-filter", net_filter,
    ]

    print(f"Routing {pcb_file}...")
    print(f"Excluding power nets: {', '.join(sorted(POWER_NETS))}")
    print(f"Command: {' '.join(cmd)}")

    result = subprocess.run(cmd, cwd=ROUTER_DIR)
    sys.exit(result.returncode)

if __name__ == "__main__":
    main()
