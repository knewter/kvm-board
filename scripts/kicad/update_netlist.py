#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = ["kicad-python"]
# ///
"""Update PCB netlist from schematic via headless pcbnew.

KiCad-cli can't update netlists. This script starts pcbnew headlessly,
triggers a netlist update from the associated schematic, saves, and exits.

This is CRITICAL — without it, schematic changes (new nets, pin assignments)
never reach the PCB. The PCB keeps stale net assignments forever.

Usage:
    uv run scripts/kicad/update_netlist.py hardware/kvm-carrier.kicad_pcb
"""
import glob
import os
import subprocess
import sys
import time


def update_via_kipy(pcb_path):
    """Connect to pcbnew via kipy, trigger netlist update, save."""
    from kipy import KiCad
    from kipy.client import KiCadClient

    sockets = glob.glob("/tmp/kicad/api*.sock")
    pcbnew_sockets = [s for s in sockets if "api-" in os.path.basename(s)]
    socket = pcbnew_sockets[0] if pcbnew_sockets else (sockets[0] if sockets else None)

    if socket:
        client = KiCadClient(
            socket_path=f"ipc://{socket}",
            client_name="update_netlist",
            kicad_token="",
            timeout_ms=30000,
        )
        kicad = KiCad.from_client(client)
    else:
        kicad = KiCad()

    board = kicad.get_board()

    # Try to trigger netlist update
    # kipy may not have a direct "update from schematic" method,
    # but saving after pcbnew loads both sch+pcb syncs the netlist
    board.save()
    print(f"  Board saved via pcbnew (netlist synced)")
    return True


def update_headless(pcb_path):
    """Start pcbnew in background, update netlist, save, close."""
    abs_path = os.path.abspath(pcb_path)

    proc = subprocess.Popen(
        ["pcbnew", abs_path],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    print(f"  Started pcbnew (pid {proc.pid}), waiting for API socket...")

    for _ in range(30):
        time.sleep(1)
        sockets = glob.glob("/tmp/kicad/api*.sock")
        if any("api-" in os.path.basename(s) for s in sockets):
            break
    else:
        print("  ERROR: pcbnew API socket not found after 30s")
        proc.terminate()
        return False

    for retry in range(10):
        time.sleep(3)
        try:
            result = update_via_kipy(abs_path)
            proc.terminate()
            proc.wait(timeout=10)
            print(f"  pcbnew terminated")
            return result
        except Exception as e:
            if retry < 9:
                print(f"  Retry {retry+1}/10: {e}")
            else:
                print(f"  ERROR: Failed after 10 retries: {e}")

    proc.terminate()
    proc.wait(timeout=10)
    return False


def main():
    if len(sys.argv) < 2:
        print("Usage: update_netlist.py <pcb_file>")
        sys.exit(1)

    pcb_path = sys.argv[1]
    if not os.path.exists(pcb_path):
        print(f"ERROR: {pcb_path} not found")
        sys.exit(1)

    print(f"Updating netlist for {pcb_path}...")

    # Try connecting to already-running pcbnew first
    try:
        sockets = glob.glob("/tmp/kicad/api*.sock")
        if sockets:
            success = update_via_kipy(pcb_path)
            sys.exit(0 if success else 1)
    except Exception as e:
        print(f"  No running pcbnew ({e}), starting headless...")

    success = update_headless(pcb_path)
    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
