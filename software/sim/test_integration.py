"""Integration test: build packets, send over pty pair, verify reception."""
import os
import subprocess
import time
import struct
import pytest
from protocol import build_packet, CMD_KEY_DOWN, CMD_MOUSE_MOVE, CMD_RESET

@pytest.fixture
def pty_pair():
    """Create a virtual serial pair using socat."""
    import tempfile
    tmpdir = tempfile.mkdtemp()
    pty_a = os.path.join(tmpdir, "pty_a")
    pty_b = os.path.join(tmpdir, "pty_b")
    proc = subprocess.Popen([
        "socat", "-d", "-d",
        f"pty,raw,echo=0,link={pty_a}",
        f"pty,raw,echo=0,link={pty_b}",
    ], stderr=subprocess.DEVNULL)
    time.sleep(0.5)
    yield pty_a, pty_b
    proc.terminate()
    proc.wait()

def test_key_down_over_pty(pty_pair):
    pty_a, pty_b = pty_pair
    pkt = build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))
    with open(pty_a, "wb", buffering=0) as w:
        w.write(pkt)
    with open(pty_b, "rb") as r:
        received = r.read(len(pkt))
    assert received == pkt

def test_mouse_move_over_pty(pty_pair):
    pty_a, pty_b = pty_pair
    payload = struct.pack("<hh", -200, 150)
    pkt = build_packet(CMD_MOUSE_MOVE, payload)
    with open(pty_a, "wb", buffering=0) as w:
        w.write(pkt)
    with open(pty_b, "rb") as r:
        received = r.read(len(pkt))
    assert received == pkt
