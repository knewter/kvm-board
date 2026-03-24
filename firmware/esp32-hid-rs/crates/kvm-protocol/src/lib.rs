//! UART protocol shared between KVMD and ESP32-S3 HID bridge.
//!
//! Packet format: `[type:1][length:1][payload:0-255][checksum:1]`
//! Checksum: sum of all preceding bytes, masked to u8.
#![no_std]

// ── Constants ────────────────────────────────────────────────────────────────

pub const CMD_KEY_DOWN: u8 = 0x01;
pub const CMD_KEY_UP: u8 = 0x02;
pub const CMD_MOUSE_MOVE: u8 = 0x03;
pub const CMD_MOUSE_BUTTON: u8 = 0x04;
pub const CMD_MOUSE_SCROLL: u8 = 0x05;
pub const CMD_RESET: u8 = 0x06;

pub const MAX_PAYLOAD: usize = 255;
pub const HEADER_SIZE: usize = 2;
pub const CHECKSUM_SIZE: usize = 1;
pub const MAX_PACKET_SIZE: usize = HEADER_SIZE + MAX_PAYLOAD + CHECKSUM_SIZE;

// ── Command enum ─────────────────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    KeyDown { modifier: u8, keycode: u8 },
    KeyUp,
    MouseMove { dx: i16, dy: i16 },
    MouseButton { buttons: u8 },
    MouseScroll { delta: i8 },
    Reset,
}

// ── Checksum ─────────────────────────────────────────────────────────────────

/// Sum all bytes in `data`, masked to u8 — matches Python's `compute_checksum`.
pub fn checksum(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
}

// ── Packet builder ───────────────────────────────────────────────────────────

/// Write a complete packet into `buf`. Returns the number of bytes written,
/// or 0 if `buf` is too small to hold the packet.
pub fn build_packet(buf: &mut [u8], cmd: &Command) -> usize {
    // Encode the payload into a small stack buffer.
    let mut payload_buf = [0u8; MAX_PAYLOAD];
    let (cmd_type, payload_len) = encode_payload(cmd, &mut payload_buf);
    let payload = &payload_buf[..payload_len];

    // Total packet = type(1) + length(1) + payload + checksum(1)
    let total = HEADER_SIZE + payload_len + CHECKSUM_SIZE;
    if buf.len() < total {
        return 0;
    }

    buf[0] = cmd_type;
    buf[1] = payload_len as u8;
    buf[2..2 + payload_len].copy_from_slice(payload);

    let csum = checksum(&buf[..2 + payload_len]);
    buf[2 + payload_len] = csum;

    total
}

/// Encode the command payload into `out`. Returns `(cmd_type, payload_len)`.
fn encode_payload(cmd: &Command, out: &mut [u8]) -> (u8, usize) {
    match cmd {
        Command::KeyDown { modifier, keycode } => {
            out[0] = *modifier;
            out[1] = *keycode;
            (CMD_KEY_DOWN, 2)
        }
        Command::KeyUp => (CMD_KEY_UP, 0),
        Command::MouseMove { dx, dy } => {
            let dx_bytes = dx.to_le_bytes();
            let dy_bytes = dy.to_le_bytes();
            out[0] = dx_bytes[0];
            out[1] = dx_bytes[1];
            out[2] = dy_bytes[0];
            out[3] = dy_bytes[1];
            (CMD_MOUSE_MOVE, 4)
        }
        Command::MouseButton { buttons } => {
            out[0] = *buttons;
            (CMD_MOUSE_BUTTON, 1)
        }
        Command::MouseScroll { delta } => {
            out[0] = *delta as u8;
            (CMD_MOUSE_SCROLL, 1)
        }
        Command::Reset => (CMD_RESET, 0),
    }
}

// ── Parser ───────────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq)]
enum ParseState {
    Type,
    Length,
    Payload,
    Checksum,
}

/// Streaming byte-at-a-time parser. Feed bytes with [`Parser::feed`]; a
/// `Some(Command)` is returned when a valid packet is complete.
pub struct Parser {
    state: ParseState,
    cmd_type: u8,
    expected_len: u8,
    payload: [u8; MAX_PAYLOAD],
    payload_pos: usize,
    running_checksum: u8,
}

impl Parser {
    pub const fn new() -> Self {
        Self {
            state: ParseState::Type,
            cmd_type: 0,
            expected_len: 0,
            payload: [0u8; MAX_PAYLOAD],
            payload_pos: 0,
            running_checksum: 0,
        }
    }

    /// Reset to the initial state, ready for the next packet.
    pub fn reset(&mut self) {
        self.state = ParseState::Type;
        self.cmd_type = 0;
        self.expected_len = 0;
        self.payload_pos = 0;
        self.running_checksum = 0;
    }

    /// Feed one byte into the parser. Returns `Some(Command)` when a valid,
    /// complete packet has been received. Returns `None` on bad checksum
    /// (silently resets) or while still accumulating bytes.
    pub fn feed(&mut self, byte: u8) -> Option<Command> {
        match self.state {
            ParseState::Type => {
                self.cmd_type = byte;
                self.running_checksum = byte;
                self.state = ParseState::Length;
                None
            }
            ParseState::Length => {
                self.expected_len = byte;
                self.running_checksum = self.running_checksum.wrapping_add(byte);
                self.payload_pos = 0;
                if byte == 0 {
                    // No payload — go straight to checksum.
                    self.state = ParseState::Checksum;
                } else {
                    self.state = ParseState::Payload;
                }
                None
            }
            ParseState::Payload => {
                self.payload[self.payload_pos] = byte;
                self.payload_pos += 1;
                self.running_checksum = self.running_checksum.wrapping_add(byte);
                if self.payload_pos == self.expected_len as usize {
                    self.state = ParseState::Checksum;
                }
                None
            }
            ParseState::Checksum => {
                let result = if byte == self.running_checksum {
                    self.decode_command()
                } else {
                    // Bad checksum — silently discard.
                    None
                };
                self.reset();
                result
            }
        }
    }

    /// Translate the accumulated type/payload into a `Command`.
    fn decode_command(&self) -> Option<Command> {
        let payload = &self.payload[..self.payload_pos];
        match self.cmd_type {
            CMD_KEY_DOWN if payload.len() >= 2 => Some(Command::KeyDown {
                modifier: payload[0],
                keycode: payload[1],
            }),
            CMD_KEY_UP => Some(Command::KeyUp),
            CMD_MOUSE_MOVE if payload.len() >= 4 => {
                let dx = i16::from_le_bytes([payload[0], payload[1]]);
                let dy = i16::from_le_bytes([payload[2], payload[3]]);
                Some(Command::MouseMove { dx, dy })
            }
            CMD_MOUSE_BUTTON if payload.len() >= 1 => Some(Command::MouseButton {
                buttons: payload[0],
            }),
            CMD_MOUSE_SCROLL if payload.len() >= 1 => Some(Command::MouseScroll {
                delta: payload[0] as i8,
            }),
            CMD_RESET => Some(Command::Reset),
            _ => None,
        }
    }
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: feed a full byte slice through the parser, return the result
    /// of the last feed (the one that completes the packet).
    fn parse_all(parser: &mut Parser, data: &[u8]) -> Option<Command> {
        let mut result = None;
        for &b in data {
            result = parser.feed(b);
        }
        result
    }

    // 1. Parse key_down packet
    #[test]
    fn test_parse_key_down() {
        // Manually build: type=0x01, len=2, modifier=0x02, keycode=0x04
        // header bytes: [0x01, 0x02], payload: [0x02, 0x04]
        // checksum = (0x01 + 0x02 + 0x02 + 0x04) & 0xFF = 0x09
        let packet = [0x01u8, 0x02, 0x02, 0x04, 0x09];
        let mut parser = Parser::new();
        let cmd = parse_all(&mut parser, &packet);
        assert_eq!(
            cmd,
            Some(Command::KeyDown {
                modifier: 0x02,
                keycode: 0x04,
            })
        );
    }

    // 2. Parse reset packet (empty payload)
    #[test]
    fn test_parse_reset() {
        // type=0x06, len=0, checksum = (0x06 + 0x00) & 0xFF = 0x06
        let packet = [0x06u8, 0x00, 0x06];
        let mut parser = Parser::new();
        let cmd = parse_all(&mut parser, &packet);
        assert_eq!(cmd, Some(Command::Reset));
    }

    // 3. Parse mouse_move with negative values
    #[test]
    fn test_parse_mouse_move_negative() {
        // dx = -1 = 0xFFFF (LE: 0xFF, 0xFF), dy = -100 = 0xFF9C (LE: 0x9C, 0xFF)
        let dx: i16 = -1;
        let dy: i16 = -100;
        let dx_bytes = dx.to_le_bytes();
        let dy_bytes = dy.to_le_bytes();
        let payload = [dx_bytes[0], dx_bytes[1], dy_bytes[0], dy_bytes[1]];
        let header = [CMD_MOUSE_MOVE, 4u8];
        let csum = checksum(&[header[0], header[1], payload[0], payload[1], payload[2], payload[3]]);
        let packet = [header[0], header[1], payload[0], payload[1], payload[2], payload[3], csum];

        let mut parser = Parser::new();
        let cmd = parse_all(&mut parser, &packet);
        assert_eq!(cmd, Some(Command::MouseMove { dx: -1, dy: -100 }));
    }

    // 4. Bad checksum returns None
    #[test]
    fn test_bad_checksum_returns_none() {
        // Correct reset packet with last byte (checksum) corrupted.
        let packet = [0x06u8, 0x00, 0xFF]; // 0xFF != correct checksum 0x06
        let mut parser = Parser::new();
        let cmd = parse_all(&mut parser, &packet);
        assert_eq!(cmd, None);
    }

    // 5. Build + parse roundtrip for a single command
    #[test]
    fn test_roundtrip_single() {
        let original = Command::MouseButton { buttons: 0x03 };
        let mut buf = [0u8; MAX_PACKET_SIZE];
        let n = build_packet(&mut buf, &original);
        assert!(n > 0);

        let mut parser = Parser::new();
        let cmd = parse_all(&mut parser, &buf[..n]);
        assert_eq!(cmd, Some(original));
    }

    // 6. Build + parse roundtrip for ALL command types
    #[test]
    fn test_roundtrip_all_commands() {
        let commands = [
            Command::KeyDown { modifier: 0x01, keycode: 0x28 },
            Command::KeyUp,
            Command::MouseMove { dx: 300, dy: -200 },
            Command::MouseButton { buttons: 0x01 },
            Command::MouseScroll { delta: -5 },
            Command::Reset,
        ];

        for original in &commands {
            let mut buf = [0u8; MAX_PACKET_SIZE];
            let n = build_packet(&mut buf, original);
            assert!(n > 0, "build_packet returned 0 for {original:?}");

            let mut parser = Parser::new();
            let cmd = parse_all(&mut parser, &buf[..n]);
            assert_eq!(
                cmd,
                Some(original.clone()),
                "roundtrip failed for {original:?}"
            );
        }
    }

    // Extra: parser resets cleanly after a bad checksum and can handle next packet
    #[test]
    fn test_parser_recovers_after_bad_checksum() {
        let mut parser = Parser::new();

        // Bad packet (corrupted checksum)
        let bad = [0x06u8, 0x00, 0xFF];
        let r = parse_all(&mut parser, &bad);
        assert_eq!(r, None);

        // Good reset packet immediately after
        let good = [0x06u8, 0x00, 0x06];
        let r2 = parse_all(&mut parser, &good);
        assert_eq!(r2, Some(Command::Reset));
    }

    // Extra: checksum function matches Python's compute_checksum
    #[test]
    fn test_checksum_known_values() {
        // Python: sum([0x01, 0x02, 0x02, 0x04]) & 0xFF == 0x09
        assert_eq!(checksum(&[0x01, 0x02, 0x02, 0x04]), 0x09);
        // Wrap-around: sum([0xFF, 0x01]) & 0xFF == 0x00
        assert_eq!(checksum(&[0xFF, 0x01]), 0x00);
    }

    mod cross_validation {
        use super::super::*;
        use serde::Deserialize;
        extern crate std;
        use std::vec::Vec;

        #[derive(Deserialize)]
        struct TestVectors { parse: Vec<ParseVector>, build: Vec<BuildVector> }
        #[derive(Deserialize)]
        struct ParseVector { input: Vec<u8>, expected: serde_json::Value }
        #[derive(Deserialize)]
        struct BuildVector { command: serde_json::Value, expected: Vec<u8> }

        fn json_to_command(v: &serde_json::Value) -> Command {
            match v["type"].as_str().unwrap() {
                "KeyDown" => Command::KeyDown { modifier: v["modifier"].as_u64().unwrap() as u8, keycode: v["keycode"].as_u64().unwrap() as u8 },
                "KeyUp" => Command::KeyUp,
                "MouseMove" => Command::MouseMove { dx: v["dx"].as_i64().unwrap() as i16, dy: v["dy"].as_i64().unwrap() as i16 },
                "MouseButton" => Command::MouseButton { buttons: v["buttons"].as_u64().unwrap() as u8 },
                "MouseScroll" => Command::MouseScroll { delta: v["delta"].as_i64().unwrap() as i8 },
                "Reset" => Command::Reset,
                other => panic!("Unknown: {}", other),
            }
        }

        #[test]
        fn test_parse_vectors_from_python() {
            let data: TestVectors = serde_json::from_str(include_str!("../../../test-vectors/protocol.json")).unwrap();
            for (i, v) in data.parse.iter().enumerate() {
                let mut parser = Parser::new();
                let mut result = None;
                for &byte in &v.input { result = parser.feed(byte).or(result); }
                assert_eq!(result, Some(json_to_command(&v.expected)), "Parse vector {} failed", i);
            }
        }

        #[test]
        fn test_build_vectors_match_python() {
            let data: TestVectors = serde_json::from_str(include_str!("../../../test-vectors/protocol.json")).unwrap();
            for (i, v) in data.build.iter().enumerate() {
                let cmd = json_to_command(&v.command);
                let mut buf = [0u8; MAX_PACKET_SIZE];
                let len = build_packet(&mut buf, &cmd);
                assert_eq!(&buf[..len], &v.expected[..], "Build vector {} failed for {:?}", i, cmd);
            }
        }
    }
}
