//! Passive wire tap (`MAIN ↔ PANEL`) and PANEL → MAIN frame parser (`#![no_std]`).
//!
//! Use [`HeadParser`] to decode the head-to-MAIN stream (`0xf0`, `0xe0`, `0xe1`, `ACK`, `NAK`)
//! and [`PassiveTap`] to monitor both directions of a stock separation cable with **zero TX**
//! (ideal for bench probing, protocol logging, or driving a big secondary panadapter display
//! while the stock FT-891 head stays in control).

use crate::keys::KeyMask;
use crate::parser::{ParseEvent, Parser};
use crate::state::{DirtyFlags, RadioState};
use crate::tx::{ControlReport, EncoderReport, ReadyFrame, Version};
use crate::wire::{ACK, MAX_HEAD_FRAME_WIRE_LEN, NAK, head_cmd, head_payload_len};

/// Direction of bytes observed on the MAIN ↔ PANEL UART bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireDirection {
    /// `MAIN SCI5` → `PANEL SCI4` (`0x20`–`0x76`, `0x5a`/`0x55`, `ACK`/`NAK`).
    MainToPanel,
    /// `PANEL SCI4` → `MAIN SCI5` (`0xf0`, `0xe0`, `0xe1`, `ACK`/`NAK`).
    PanelToMain,
}

/// Decoded Head → MAIN framed packet (`0xf0`, `0xe0`, or `0xe1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeadFrame {
    /// `0xf0` — Startup ready/version frame (14 B payload).
    Ready(ReadyFrame),
    /// `0xe0` — Keys, AF gain ADC, `RF/SQL` encoder, discrete input (6 B payload).
    Controls(ControlReport),
    /// `0xe1` — Fast rotary encoders (`MAIN` dial + `MULTI` knob, 2 B payload).
    Encoders(EncoderReport),
}

impl HeadFrame {
    /// Decodes a checksum-verified Head → MAIN `(cmd, payload)` pair.
    pub fn decode(cmd: u8, payload: &[u8]) -> Option<Self> {
        match cmd {
            head_cmd::READY if payload.len() == 14 => Some(Self::Ready(ReadyFrame {
                version: Version {
                    major_bcd: payload[0],
                    minor_bcd: payload[1],
                },
                keys: KeyMask::from_wire_bytes(payload[6], payload[7]),
                af_gain: payload[8],
                enc3: payload[9],
                discrete_bit4: (payload[10] & 0x01) != 0,
                enc1: payload[12],
                enc2: payload[13],
            })),
            head_cmd::CONTROL if payload.len() == 6 => Some(Self::Controls(ControlReport {
                keys: KeyMask::from_wire_bytes(payload[0], payload[1]),
                af_gain: payload[2],
                enc3: payload[3],
                discrete_bit4: (payload[4] & 0x01) != 0,
                ext_byte: payload[5],
            })),
            head_cmd::ENCODERS if payload.len() == 2 => Some(Self::Encoders(EncoderReport {
                enc1: payload[0],
                enc2: payload[1],
            })),
            _ => None,
        }
    }
}

/// Event emitted by [`HeadParser::feed_byte`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeadParseEvent {
    /// Single-byte `0x06` (`ACK`) sent by the control head.
    Ack,
    /// Single-byte `0x15` (`NAK`) sent by the control head.
    Nak,
    /// A valid decoded Head → MAIN frame (`0xf0`, `0xe0`, or `0xe1`).
    Frame(HeadFrame),
    /// Checksum mismatch on a Head → MAIN frame.
    ChecksumError {
        /// Command byte.
        cmd: u8,
        /// Expected 8-bit modular sum.
        expected: u8,
        /// Received trailing byte.
        actual: u8,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HeadRxState {
    Idle,
    Payload,
    Checksum,
    Discard,
}

/// Zero-allocation streaming parser for Head → MAIN (`PANEL SCI4` → `MAIN SCI5`) bytes.
#[derive(Debug, Clone)]
pub struct HeadParser {
    state: HeadRxState,
    cmd: u8,
    expected_len: usize,
    received: usize,
    running_sum: u8,
    timeout_ms: u8,
    payload: [u8; MAX_HEAD_FRAME_WIRE_LEN],
}

impl HeadParser {
    /// Creates a fresh idle head-stream parser.
    pub const fn new() -> Self {
        Self {
            state: HeadRxState::Idle,
            cmd: 0,
            expected_len: 0,
            received: 0,
            running_sum: 0,
            timeout_ms: 0,
            payload: [0u8; MAX_HEAD_FRAME_WIRE_LEN],
        }
    }

    /// Advances the inter-byte timeout (5 ms matching MAIN `SCI5`) and resets stalled states.
    pub fn tick_ms(&mut self, elapsed_ms: u8) {
        if !matches!(self.state, HeadRxState::Idle) {
            if elapsed_ms >= self.timeout_ms {
                self.timeout_ms = 0;
                self.state = HeadRxState::Idle;
            } else {
                self.timeout_ms -= elapsed_ms;
            }
        }
    }

    /// Feeds one byte from the PANEL → MAIN wire.
    pub fn feed_byte(&mut self, byte: u8) -> Option<HeadParseEvent> {
        self.timeout_ms = 5;
        match self.state {
            HeadRxState::Idle => {
                if byte == ACK {
                    self.timeout_ms = 0;
                    return Some(HeadParseEvent::Ack);
                }
                if byte == NAK {
                    self.timeout_ms = 0;
                    return Some(HeadParseEvent::Nak);
                }
                if let Some(len) = head_payload_len(byte) {
                    self.cmd = byte;
                    self.expected_len = len;
                    self.received = 0;
                    self.running_sum = byte;
                    self.state = HeadRxState::Payload;
                    return None;
                }
                self.state = HeadRxState::Discard;
                None
            }
            HeadRxState::Payload => {
                self.payload[self.received] = byte;
                self.received += 1;
                self.running_sum = self.running_sum.wrapping_add(byte);
                if self.received == self.expected_len {
                    self.state = HeadRxState::Checksum;
                }
                None
            }
            HeadRxState::Checksum => {
                self.state = HeadRxState::Idle;
                self.timeout_ms = 0;
                if byte == self.running_sum {
                    let slice = &self.payload[..self.expected_len];
                    HeadFrame::decode(self.cmd, slice).map(HeadParseEvent::Frame)
                } else {
                    Some(HeadParseEvent::ChecksumError {
                        cmd: self.cmd,
                        expected: self.running_sum,
                        actual: byte,
                    })
                }
            }
            HeadRxState::Discard => None,
        }
    }
}

impl Default for HeadParser {
    fn default() -> Self {
        Self::new()
    }
}

/// Statistics accumulated by [`PassiveTap`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TapStats {
    /// Valid MAIN → PANEL frames decoded.
    pub main_frames: u64,
    /// Valid PANEL → MAIN frames decoded.
    pub head_frames: u64,
    /// `ACK` bytes observed from MAIN.
    pub main_acks: u64,
    /// `ACK` bytes observed from PANEL.
    pub head_acks: u64,
    /// Checksum errors observed in either direction.
    pub checksum_errors: u64,
}

/// Dual-direction passive sniffer for a live FT-891 separation cable (zero TX).
///
/// Automatically merges every valid MAIN frame into an embedded [`RadioState`] so a
/// secondary panadapter / shack display can render live radio state with [`DirtyFlags`]
/// while the stock head remains fully in charge of the link.
#[derive(Debug, Clone)]
pub struct PassiveTap {
    main_parser: Parser,
    head_parser: HeadParser,
    state: RadioState,
    last_head_version: Option<Version>,
    last_controls: Option<ControlReport>,
    stats: TapStats,
}

impl PassiveTap {
    /// Creates a fresh passive wire tap.
    pub const fn new() -> Self {
        Self {
            main_parser: Parser::new(),
            head_parser: HeadParser::new(),
            state: RadioState::new(),
            last_head_version: None,
            last_controls: None,
            stats: TapStats {
                main_frames: 0,
                head_frames: 0,
                main_acks: 0,
                head_acks: 0,
                checksum_errors: 0,
            },
        }
    }

    /// Borrows the live merged [`RadioState`] decoded from `MAIN → PANEL` traffic.
    pub const fn state(&self) -> &RadioState {
        &self.state
    }

    /// Mutably borrows [`RadioState`] (e.g., to call [`RadioState::take_dirty`]).
    pub fn state_mut(&mut self) -> &mut RadioState {
        &mut self.state
    }

    /// Last firmware version observed in a `0xf0` ready frame.
    pub const fn head_version(&self) -> Option<Version> {
        self.last_head_version
    }

    /// Last key/ADC/RF-SQL snapshot observed in `0xf0` or `0xe0`.
    pub const fn last_controls(&self) -> Option<ControlReport> {
        self.last_controls
    }

    /// Running packet and error counters.
    pub const fn stats(&self) -> TapStats {
        self.stats
    }

    /// Advances inter-byte timeouts on both stream parsers.
    pub fn tick_ms(&mut self, elapsed_ms: u8) {
        self.main_parser.tick_ms(elapsed_ms);
        self.head_parser.tick_ms(elapsed_ms);
    }

    /// Feeds one byte observed on `MAIN → PANEL` (`MAIN SCI5 TXD`).
    ///
    /// Returns `(ParseEvent, DirtyFlags)` whenever a complete event is decoded.
    pub fn feed_main_byte(&mut self, byte: u8) -> Option<(ParseEvent<'_>, DirtyFlags)> {
        let ev = self.main_parser.feed_byte(byte)?;
        let dirty = match ev {
            ParseEvent::Ack => {
                self.stats.main_acks += 1;
                DirtyFlags::EMPTY
            }
            ParseEvent::Nak => DirtyFlags::EMPTY,
            ParseEvent::Frame(frame) => {
                self.stats.main_frames += 1;
                self.state.apply(frame)
            }
            ParseEvent::ChecksumError { .. } => {
                self.stats.checksum_errors += 1;
                DirtyFlags::EMPTY
            }
        };
        Some((ev, dirty))
    }

    /// Feeds one byte observed on `PANEL → MAIN` (`PANEL SCI4 TXD`).
    pub fn feed_head_byte(&mut self, byte: u8) -> Option<HeadParseEvent> {
        let ev = self.head_parser.feed_byte(byte)?;
        match ev {
            HeadParseEvent::Ack => self.stats.head_acks += 1,
            HeadParseEvent::Nak => {}
            HeadParseEvent::Frame(frame) => {
                self.stats.head_frames += 1;
                match frame {
                    HeadFrame::Ready(r) => {
                        self.last_head_version = Some(r.version);
                        self.last_controls = Some(ControlReport {
                            keys: r.keys,
                            af_gain: r.af_gain,
                            enc3: r.enc3,
                            discrete_bit4: r.discrete_bit4,
                            ext_byte: 0,
                        });
                    }
                    HeadFrame::Controls(c) => {
                        self.last_controls = Some(c);
                    }
                    HeadFrame::Encoders(_) => {}
                }
            }
            HeadParseEvent::ChecksumError { .. } => self.stats.checksum_errors += 1,
        }
        Some(ev)
    }
}

impl Default for PassiveTap {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{HeadSession, Key, MockBase};

    #[test]
    fn passive_tap_mirrors_both_directions_without_tx() {
        let mut base = MockBase::new();
        let mut head = HeadSession::new(Version::from_decimal(90, 1).unwrap());
        let mut tap = PassiveTap::new();
        let mut tx = [0u8; 32];

        for tick in 0..150 {
            if tick == 60 {
                head.set_key(Key::F, true);
            }
            while let Some(bytes) = head.next_tx(&mut tx) {
                for &b in bytes {
                    tap.feed_head_byte(b);
                    base.feed_byte(b);
                }
            }
            base.tick_1ms();
            while let Some(b) = base.pop_tx_byte() {
                tap.feed_main_byte(b);
                let _ = head.feed_byte(b);
                if head.has_urgent_tx()
                    && let Some(ack) = head.next_tx(&mut tx)
                {
                    for &ab in ack {
                        tap.feed_head_byte(ab);
                        base.feed_byte(ab);
                    }
                }
            }
            head.tick_ms(1);
            tap.tick_ms(1);
        }

        assert_eq!(tap.head_version(), Version::from_decimal(90, 1));
        assert_eq!(tap.state().main_freq_hz, Some(14_074_000));
        assert!(
            tap.last_controls()
                .is_some_and(|c| c.keys.is_pressed(Key::F))
        );
        assert!(tap.stats().main_frames >= 2);
        assert!(tap.stats().head_frames >= 2);
        assert!(tap.stats().head_acks >= 2);
        assert_eq!(tap.stats().checksum_errors, 0);
    }
}
