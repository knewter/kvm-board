# ESP32-S3 HID Firmware + Integration Simulation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the ESP32-S3 USB HID composite firmware and integration simulation so the full KVMD → UART → HID pipeline can be tested without hardware.

**Architecture:** ESP32-S3 firmware receives HID commands over UART (115200 baud, binary protocol with type/length/payload/checksum framing) and presents as a USB composite device (keyboard + relative mouse + absolute pointer) via TinyUSB. Integration simulation uses socat virtual serial pairs to wire a Python KVMD mock to a Python HID protocol simulator, proving the protocol end-to-end.

**Tech Stack:** ESP-IDF 5.x, TinyUSB, FreeRTOS, Python 3.12, socat

**Spec:** `docs/superpowers/specs/2026-03-22-kvm-board-design.md`

---

## File Structure

```
firmware/esp32-hid/
├── CMakeLists.txt                  # Top-level ESP-IDF project
├── sdkconfig.defaults              # Kconfig defaults for USB HID
├── main/
│   ├── CMakeLists.txt              # Component build file
│   ├── idf_component.yml          # esp_tinyusb dependency
│   ├── tusb_config.h              # TinyUSB compile-time config
│   ├── protocol.h                 # UART protocol definitions (shared with sim)
│   ├── protocol.c                 # Protocol parser
│   ├── usb_descriptors.h          # USB descriptor declarations
│   ├── usb_descriptors.c          # Device/config/HID report descriptors
│   ├── hid.h                      # HID report sending API
│   ├── hid.c                      # HID report sending implementation
│   └── main.c                     # app_main, UART task, HID dispatch
└── test/
    └── test_protocol.c            # Protocol parser unit tests

software/sim/
├── protocol.py                    # Python port of the UART protocol (shared defs)
├── hid_sim.py                     # ESP32 HID simulator (receives UART, logs HID reports)
├── kvmd_mock.py                   # KVMD mock server (web UI, sends UART commands)
└── test_protocol.py               # Protocol round-trip tests
```

---

### Task 1: UART Protocol Library (shared definitions)

**Files:**
- Create: `firmware/esp32-hid/main/protocol.h`
- Create: `firmware/esp32-hid/main/protocol.c`
- Create: `software/sim/protocol.py`
- Create: `software/sim/test_protocol.py`

- [ ] **Step 1: Write Python protocol tests**

```python
# software/sim/test_protocol.py
import pytest
from protocol import (
    CMD_KEY_DOWN, CMD_KEY_UP, CMD_MOUSE_MOVE, CMD_MOUSE_BUTTON,
    CMD_MOUSE_SCROLL, CMD_RESET, build_packet, parse_packet,
    compute_checksum,
)

def test_build_key_down():
    pkt = build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))  # no modifier + 'A' keycode
    assert len(pkt) == 5  # type(1) + length(1) + payload(2) + checksum(1)
    assert pkt[0] == CMD_KEY_DOWN
    assert pkt[1] == 2  # length
    assert pkt[2] == 0x00  # modifier
    assert pkt[3] == 0x04  # keycode

def test_roundtrip_key():
    pkt = build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))
    cmd = parse_packet(pkt)
    assert cmd is not None
    assert cmd["type"] == CMD_KEY_DOWN
    assert cmd["payload"] == bytes([0x00, 0x04])

def test_roundtrip_mouse_move():
    import struct
    payload = struct.pack("<hh", -100, 50)
    pkt = build_packet(CMD_MOUSE_MOVE, payload)
    cmd = parse_packet(pkt)
    assert cmd["type"] == CMD_MOUSE_MOVE
    dx, dy = struct.unpack("<hh", cmd["payload"])
    assert dx == -100
    assert dy == 50

def test_roundtrip_reset():
    pkt = build_packet(CMD_RESET, b"")
    cmd = parse_packet(pkt)
    assert cmd["type"] == CMD_RESET
    assert cmd["payload"] == b""

def test_bad_checksum():
    pkt = build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))
    bad = pkt[:-1] + bytes([pkt[-1] ^ 0xFF])
    cmd = parse_packet(bad)
    assert cmd is None

def test_short_packet():
    assert parse_packet(b"\x01") is None
    assert parse_packet(b"\x01\x01") is None
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd software/sim && python -m pytest test_protocol.py -v`
Expected: FAIL — `protocol` module not found

- [ ] **Step 3: Write Python protocol module**

```python
# software/sim/protocol.py
"""UART protocol shared between KVMD and ESP32-S3 HID bridge.

Packet format: [type:1][length:1][payload:0-255][checksum:1]
Checksum: sum of all bytes before checksum, masked to 8 bits.
"""
import struct

CMD_KEY_DOWN      = 0x01
CMD_KEY_UP        = 0x02
CMD_MOUSE_MOVE    = 0x03  # payload: dx(i16 LE), dy(i16 LE)
CMD_MOUSE_BUTTON  = 0x04  # payload: buttons(u8)
CMD_MOUSE_SCROLL  = 0x05  # payload: delta(i8)
CMD_RESET         = 0x06

CMD_NAMES = {
    CMD_KEY_DOWN: "KEY_DOWN",
    CMD_KEY_UP: "KEY_UP",
    CMD_MOUSE_MOVE: "MOUSE_MOVE",
    CMD_MOUSE_BUTTON: "MOUSE_BUTTON",
    CMD_MOUSE_SCROLL: "MOUSE_SCROLL",
    CMD_RESET: "RESET",
}

def compute_checksum(data: bytes) -> int:
    return sum(data) & 0xFF

def build_packet(cmd_type: int, payload: bytes = b"") -> bytes:
    header = bytes([cmd_type, len(payload)])
    body = header + payload
    return body + bytes([compute_checksum(body)])

def parse_packet(data: bytes) -> dict | None:
    if len(data) < 3:
        return None
    cmd_type = data[0]
    length = data[1]
    if len(data) < 2 + length + 1:
        return None
    payload = data[2:2 + length]
    checksum = data[2 + length]
    if checksum != compute_checksum(data[:2 + length]):
        return None
    return {"type": cmd_type, "payload": payload}
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `cd software/sim && python -m pytest test_protocol.py -v`
Expected: All 6 tests PASS

- [ ] **Step 5: Write C protocol header**

```c
// firmware/esp32-hid/main/protocol.h
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// Command types — must match software/sim/protocol.py
#define CMD_KEY_DOWN      0x01
#define CMD_KEY_UP        0x02
#define CMD_MOUSE_MOVE    0x03
#define CMD_MOUSE_BUTTON  0x04
#define CMD_MOUSE_SCROLL  0x05
#define CMD_RESET         0x06

#define PROTOCOL_MAX_PAYLOAD 255
#define PROTOCOL_HEADER_SIZE 2   // type + length
#define PROTOCOL_CHECKSUM_SIZE 1

typedef struct {
    uint8_t type;
    uint8_t length;
    uint8_t payload[PROTOCOL_MAX_PAYLOAD];
} protocol_cmd_t;

// Parser state machine — feed bytes one at a time
typedef enum {
    PARSE_STATE_TYPE,
    PARSE_STATE_LENGTH,
    PARSE_STATE_PAYLOAD,
    PARSE_STATE_CHECKSUM,
} parse_state_t;

typedef struct {
    parse_state_t state;
    protocol_cmd_t cmd;
    uint8_t payload_idx;
    uint8_t running_sum;
} protocol_parser_t;

void protocol_parser_init(protocol_parser_t *parser);

// Feed one byte. Returns true when a complete valid command is ready.
// On true, read parser->cmd for the result.
bool protocol_parser_feed(protocol_parser_t *parser, uint8_t byte);

// Build a packet into buf. Returns number of bytes written.
size_t protocol_build_packet(uint8_t *buf, size_t buf_size,
                             uint8_t cmd_type,
                             const uint8_t *payload, uint8_t payload_len);

uint8_t protocol_checksum(const uint8_t *data, size_t len);
```

- [ ] **Step 6: Write C protocol implementation**

```c
// firmware/esp32-hid/main/protocol.c
#include "protocol.h"
#include <string.h>

uint8_t protocol_checksum(const uint8_t *data, size_t len) {
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return sum;
}

void protocol_parser_init(protocol_parser_t *parser) {
    memset(parser, 0, sizeof(*parser));
    parser->state = PARSE_STATE_TYPE;
}

bool protocol_parser_feed(protocol_parser_t *parser, uint8_t byte) {
    switch (parser->state) {
        case PARSE_STATE_TYPE:
            parser->cmd.type = byte;
            parser->running_sum = byte;
            parser->state = PARSE_STATE_LENGTH;
            break;

        case PARSE_STATE_LENGTH:
            parser->cmd.length = byte;
            parser->running_sum += byte;
            parser->payload_idx = 0;
            if (byte == 0) {
                parser->state = PARSE_STATE_CHECKSUM;
            } else {
                parser->state = PARSE_STATE_PAYLOAD;
            }
            break;

        case PARSE_STATE_PAYLOAD:
            parser->cmd.payload[parser->payload_idx++] = byte;
            parser->running_sum += byte;
            if (parser->payload_idx >= parser->cmd.length) {
                parser->state = PARSE_STATE_CHECKSUM;
            }
            break;

        case PARSE_STATE_CHECKSUM:
            parser->state = PARSE_STATE_TYPE;
            if (byte == (parser->running_sum & 0xFF)) {
                return true;
            }
            // Bad checksum — discard and reset
            break;
    }
    return false;
}

size_t protocol_build_packet(uint8_t *buf, size_t buf_size,
                             uint8_t cmd_type,
                             const uint8_t *payload, uint8_t payload_len) {
    size_t total = PROTOCOL_HEADER_SIZE + payload_len + PROTOCOL_CHECKSUM_SIZE;
    if (buf_size < total) return 0;

    buf[0] = cmd_type;
    buf[1] = payload_len;
    if (payload_len > 0 && payload != NULL) {
        memcpy(&buf[2], payload, payload_len);
    }
    buf[2 + payload_len] = protocol_checksum(buf, 2 + payload_len);
    return total;
}
```

- [ ] **Step 7: Commit protocol library**

```bash
git add firmware/esp32-hid/main/protocol.h firmware/esp32-hid/main/protocol.c \
        software/sim/protocol.py software/sim/test_protocol.py
git commit -m "feat: add UART protocol library (C + Python) with tests"
```

---

### Task 2: ESP32-S3 Project Scaffolding

**Files:**
- Create: `firmware/esp32-hid/CMakeLists.txt`
- Create: `firmware/esp32-hid/sdkconfig.defaults`
- Create: `firmware/esp32-hid/main/CMakeLists.txt`
- Create: `firmware/esp32-hid/main/idf_component.yml`
- Create: `firmware/esp32-hid/main/tusb_config.h`

- [ ] **Step 1: Create top-level CMakeLists.txt**

```cmake
# firmware/esp32-hid/CMakeLists.txt
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(kvm_hid_bridge)
```

- [ ] **Step 2: Create sdkconfig.defaults**

```
# firmware/esp32-hid/sdkconfig.defaults
CONFIG_IDF_TARGET="esp32s3"
CONFIG_USB_OTG_SUPPORTED=y
CONFIG_TINYUSB=y
CONFIG_TINYUSB_HID_ENABLED=y
CONFIG_TINYUSB_HID_BUFSIZE=64
CONFIG_ESP_CONSOLE_UART_DEFAULT=y
CONFIG_ESP_CONSOLE_UART_NUM=0
# Protocol UART uses UART1 (not UART0) to avoid console conflict
```

- [ ] **Step 3: Create main/CMakeLists.txt**

```cmake
# firmware/esp32-hid/main/CMakeLists.txt
idf_component_register(
    SRCS
        "main.c"
        "protocol.c"
        "usb_descriptors.c"
        "hid.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_tinyusb
)
```

- [ ] **Step 4: Create main/idf_component.yml**

```yaml
# firmware/esp32-hid/main/idf_component.yml
dependencies:
  espressif/esp_tinyusb: ">=1.4.0"
  idf: ">=5.0"
```

- [ ] **Step 5: Create tusb_config.h**

```c
// firmware/esp32-hid/main/tusb_config.h
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUSB_OS             OPT_OS_FREERTOS
#define CFG_TUSB_MEM_ALIGN      __attribute__((aligned(4)))
#define CFG_TUSB_DEBUG          0

#define CFG_TUD_HID             2  // keyboard + mouse interfaces
#define CFG_TUD_CDC             0
#define CFG_TUD_MSC             0
#define CFG_TUD_MIDI            0
#define CFG_TUD_VENDOR          0

#define CFG_TUD_HID_EP_BUFSIZE  64

#ifdef __cplusplus
}
#endif
```

- [ ] **Step 6: Commit project scaffolding**

```bash
git add firmware/esp32-hid/
git commit -m "feat: ESP32-S3 HID project scaffolding with TinyUSB config"
```

---

### Task 3: USB HID Descriptors

**Files:**
- Create: `firmware/esp32-hid/main/usb_descriptors.h`
- Create: `firmware/esp32-hid/main/usb_descriptors.c`

- [ ] **Step 1: Create usb_descriptors.h**

```c
// firmware/esp32-hid/main/usb_descriptors.h
#pragma once
#include <stdint.h>

enum {
    REPORT_ID_KEYBOARD  = 1,
    REPORT_ID_MOUSE     = 2,
    REPORT_ID_ABS_MOUSE = 3,
};

enum {
    ITF_NUM_HID_KBD,
    ITF_NUM_HID_MOUSE,
    ITF_NUM_TOTAL
};

#define EPNUM_HID_KBD    0x81
#define EPNUM_HID_MOUSE  0x82
```

- [ ] **Step 2: Create usb_descriptors.c**

Write the full descriptor file with device descriptor, configuration descriptor, HID report descriptors (keyboard, relative mouse, absolute pointer), and string descriptors. Use `TUD_HID_REPORT_DESC_KEYBOARD`, `TUD_HID_REPORT_DESC_MOUSE` macros, and a custom absolute pointer descriptor with 16-bit X/Y in range [0, 32767].

Key details:
- Two HID interfaces: ITF 0 = keyboard (boot protocol), ITF 1 = mouse (relative + absolute multi-report)
- Boot protocol enabled for BIOS/UEFI compatibility
- Absolute pointer uses `HID_LOGICAL_MAX_N(0x7FFF, 2)` for 16-bit range
- idVendor = 0x303A (Espressif test VID), idProduct = 0x4004
- Implement all required TinyUSB callbacks: `tud_descriptor_device_cb`, `tud_descriptor_configuration_cb`, `tud_hid_descriptor_report_cb`, `tud_descriptor_string_cb`

- [ ] **Step 3: Commit descriptors**

```bash
git add firmware/esp32-hid/main/usb_descriptors.h firmware/esp32-hid/main/usb_descriptors.c
git commit -m "feat: USB HID composite descriptors (keyboard + mouse + absolute pointer)"
```

---

### Task 4: HID Report Sending Layer

**Files:**
- Create: `firmware/esp32-hid/main/hid.h`
- Create: `firmware/esp32-hid/main/hid.c`

- [ ] **Step 1: Create hid.h**

```c
// firmware/esp32-hid/main/hid.h
#pragma once
#include <stdint.h>

void hid_send_key_down(uint8_t modifier, uint8_t keycode);
void hid_send_key_up(void);
void hid_send_mouse_move(int16_t dx, int16_t dy);
void hid_send_mouse_button(uint8_t buttons);
void hid_send_mouse_scroll(int8_t delta);
void hid_send_abs_mouse(uint16_t x, uint16_t y, uint8_t buttons);
```

- [ ] **Step 2: Create hid.c**

Implement each function using `tud_hid_n_keyboard_report`, `tud_hid_n_mouse_report`, and `tud_hid_n_report` (for absolute pointer). Each function checks `tud_hid_n_ready()` before sending.

For `hid_send_mouse_move`, clamp dx/dy to int8_t range since relative mouse reports use signed 8-bit. For large movements, split into multiple reports.

- [ ] **Step 3: Commit HID layer**

```bash
git add firmware/esp32-hid/main/hid.h firmware/esp32-hid/main/hid.c
git commit -m "feat: HID report sending layer (keyboard, mouse, absolute pointer)"
```

---

### Task 5: Main Application (UART + HID dispatch)

**Files:**
- Create: `firmware/esp32-hid/main/main.c`

- [ ] **Step 1: Write main.c**

Structure:
1. `app_main()`: Initialize UART1 (115200 baud, **not** UART0 which is reserved for console/debug), install TinyUSB driver, create FreeRTOS queue, launch `uart_rx_task` and `hid_dispatch_task`
2. `uart_rx_task`: Read bytes from UART, feed to `protocol_parser_t` one byte at a time, on complete command push to queue
3. `hid_dispatch_task`: Receive from queue, switch on command type, call appropriate `hid_send_*` function. For `CMD_KEY_DOWN`/`CMD_KEY_UP`, extract modifier+keycode from payload. For `CMD_MOUSE_MOVE`, unpack `int16_t dx, dy` from payload (little-endian). For `CMD_RESET`, send empty keyboard + mouse reports.
4. Implement TinyUSB callbacks: `tud_hid_get_report_cb` (return 0), `tud_hid_set_report_cb` (log keyboard LED state)

UART pin config: use UART1 on GPIO17 (TX) and GPIO18 (RX) on ESP32-S3 DevKitC — these connect to the Duo S UART. UART0 (GPIO43/44) stays as debug console. Both are separate from USB D+/D- (GPIO19/20).

- [ ] **Step 2: Verify build compiles**

Run: `cd firmware/esp32-hid && idf.py set-target esp32s3 && idf.py build`
Expected: BUILD SUCCESS (or instructions for ESP-IDF setup if not installed)

- [ ] **Step 3: Commit main application**

```bash
git add firmware/esp32-hid/main/main.c
git commit -m "feat: main application with UART rx + HID dispatch tasks"
```

---

### Task 6: Update Integration Simulation Mocks

**Files:**
- Modify: `software/sim/hid_sim.py` — rewrite to use `protocol.py` instead of inline parsing
- Modify: `software/sim/kvmd_mock.py` — rewrite to use `protocol.py`, add working WebSocket server

- [ ] **Step 1: Rewrite hid_sim.py to use protocol module**

Replace the inline protocol parsing with imports from `protocol.py`. Use `protocol_parser_feed` equivalent (byte-by-byte reading from the pty, calling `parse_packet` on accumulated data). Add structured logging of HID reports with timestamps.

- [ ] **Step 2: Rewrite kvmd_mock.py with working WebSocket**

Replace the stub with a working implementation using `asyncio` and `websockets` library:
- HTTP server serves the test page on `--port`
- WebSocket endpoint at `/ws` receives JSON commands from browser
- Translates commands to protocol packets via `protocol.build_packet()`
- Writes packets to the virtual UART fd

Add `websockets` to a `requirements.txt` in `software/sim/`.

- [ ] **Step 3: Create requirements.txt**

```
# software/sim/requirements.txt
websockets>=12.0
```

- [ ] **Step 4: Test integration sim manually**

Run: `mise run sim:integration`
Expected:
- socat creates virtual serial pair
- kvmd_mock starts web server on port 8080
- hid_sim starts listening on the other end
- Open http://localhost:8080, click "Send 'A'" button
- hid_sim logs: `KEY_DOWN → KB PRESS: 0x04`

- [ ] **Step 5: Commit updated simulation**

```bash
git add software/sim/
git commit -m "feat: rewrite simulation mocks to use shared protocol module"
```

---

### Task 7: Protocol Round-Trip Integration Test

**Files:**
- Create: `software/sim/test_integration.py`

- [ ] **Step 1: Write integration test**

```python
# software/sim/test_integration.py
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
```

- [ ] **Step 2: Run integration tests**

Run: `cd software/sim && python -m pytest test_integration.py -v`
Expected: PASS (requires `socat` installed)

- [ ] **Step 3: Commit integration tests**

```bash
git add software/sim/test_integration.py
git commit -m "test: add protocol round-trip integration tests over virtual serial"
```

---

### Task 8: Verify Full Pipeline

- [ ] **Step 1: Run all Python tests**

Run: `cd software/sim && python -m pytest -v`
Expected: All tests pass (protocol unit tests + integration tests)

- [ ] **Step 2: Run integration simulation end-to-end**

Run: `mise run sim:integration`
Expected: Web UI at http://localhost:8080, clicking buttons produces HID report logs in terminal

- [ ] **Step 3: Verify ESP32 firmware builds (if ESP-IDF installed)**

Run: `cd firmware/esp32-hid && idf.py set-target esp32s3 && idf.py build`
Expected: BUILD SUCCESS

- [ ] **Step 4: Final commit**

```bash
git add -A
git commit -m "feat: complete ESP32-S3 HID firmware + integration simulation"
```
