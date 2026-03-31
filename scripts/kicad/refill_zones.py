#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = ["kicad-python"]
# ///
"""Refill zones via KiCad pcbnew IPC and save the board.

kicad-cli can't write zone fills. This script connects to a running
pcbnew instance, triggers zone refill, and saves. If pcbnew isn't
running, starts it headlessly.

Usage:
    uv run scripts/kicad/refill_zones.py hardware/kvm-carrier-routed.kicad_pcb
"""
import glob
import os
import subprocess
import sys
import time


def refill_via_kipy(pcb_path):
    """Connect to pcbnew via kipy, refill zones, save."""
    from kipy import KiCad
    from kipy.client import KiCadClient

    # Find pcbnew API socket
    sockets = glob.glob("/tmp/kicad/api*.sock")
    pcbnew_sockets = [s for s in sockets if "api-" in os.path.basename(s)]
    socket = pcbnew_sockets[0] if pcbnew_sockets else (sockets[0] if sockets else None)

    if socket:
        client = KiCadClient(
            socket_path=f"ipc://{socket}",
            client_name="refill_zones",
            kicad_token="",
            timeout_ms=30000,
        )
        kicad = KiCad.from_client(client)
    else:
        kicad = KiCad()

    board = kicad.get_board()
    board.refill_zones()
    board.save()
    print(f"  Zones refilled and saved via pcbnew")
    return True


def refill_headless(pcb_path):
    """Start pcbnew in background, refill, save, close."""
    abs_path = os.path.abspath(pcb_path)

    # Start pcbnew in background
    proc = subprocess.Popen(
        ["pcbnew", abs_path],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    print(f"  Started pcbnew (pid {proc.pid}), waiting for API socket...")

    # Wait for API socket to appear
    for _ in range(30):
        time.sleep(1)
        sockets = glob.glob("/tmp/kicad/api*.sock")
        if any("api-" in os.path.basename(s) for s in sockets):
            break
    else:
        print("  ERROR: pcbnew API socket not found after 30s")
        proc.terminate()
        return False

    # Wait for pcbnew to fully load the board
    for retry in range(10):
        time.sleep(3)
        try:
            result = refill_via_kipy(abs_path)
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
        print("Usage: refill_zones.py <pcb_file>")
        sys.exit(1)

    pcb_path = sys.argv[1]
    if not os.path.exists(pcb_path):
        print(f"ERROR: {pcb_path} not found")
        sys.exit(1)

    # Try connecting to already-running pcbnew first
    try:
        sockets = glob.glob("/tmp/kicad/api*.sock")
        if sockets:
            return 0 if refill_via_kipy(pcb_path) else 1
    except Exception as e:
        print(f"  No running pcbnew ({e}), starting headless...")

    # Start pcbnew headlessly
    return 0 if refill_headless(pcb_path) else 1


if __name__ == "__main__":
    sys.exit(main())
