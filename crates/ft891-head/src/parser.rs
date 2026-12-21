//! Streaming byte-at-a-time sans-I/O parser for MAIN → Head UART bytes.
//!
//! Mirrors stock `PANEL 01-01` `vector_rxi4` (`0x0089da`) and `link_rx_timeout_tick` (`0x009300`)
//! using a single fixed 384-byte payload buffer with zero heap allocation.

use crate::rx::MainFrame;
use crate::wire::{
    ACK, DSP_WRITE_BLINK, DSP_WRITE_SYNC, MAX_MAIN_PAYLOAD_LEN, NAK, main_cmd, main_payload_len,
};

/// Event emitted by [`Parser::feed_byte`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseEvent<'a> {
    /// Single-byte `0x06` (`ACK`) from MAIN.
    Ack,
    /// Single-byte `0x15` (`NAK`) (not emitted by stock MAIN, recognized for symmetry).
    Nak,
    /// A valid decoded MAIN frame. Caller **must** queue `0x06` (`ACK`) within `< 5 ms`
    /// for framed packets (all variants except `DspWriteMode` and `DspWriteBlink`).
    Frame(MainFrame<'a>),
    /// Checksum mismatch on a framed packet. Caller may send `0x15` (`NAK`).
    ChecksumError {
        /// Command byte of the failed frame.
        cmd: u8,
        /// Expected 8-bit modular sum.
        expected: u8,
        /// Received trailing byte.
        actual: u8,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Idle,
    Payload,
    Checksum,
    Discard,
}

/// Zero-allocation streaming parser for MAIN → Head frames.
#[derive(Debug, Clone)]
pub struct Parser {
    state: State,
    cmd: u8,
    expected_len: usize,
    received: usize,
    running_sum: u8,
    timeout_ms: u8,
    seen_valid_frame: bool,
    locked_out_dsp_raw: bool,
    dsp_sync_count: u8,
    payload: [u8; MAX_MAIN_PAYLOAD_LEN],
}

impl Parser {
    /// Creates a fresh idle parser.
    pub const fn new() -> Self {
        Self {
            state: State::Idle,
            cmd: 0,
            expected_len: 0,
            received: 0,
            running_sum: 0,
            timeout_ms: 0,
            seen_valid_frame: false,
            locked_out_dsp_raw: false,
            dsp_sync_count: 0,
            payload: [0u8; MAX_MAIN_PAYLOAD_LEN],
        }
    }

    /// Returns `true` when the parser is mid-frame or discarding noise (not idle).
    pub const fn is_busy(&self) -> bool {
        !matches!(self.state, State::Idle)
    }

    /// Advances the inter-byte RX timeout by `elapsed_ms`.
    ///
    /// Mirrors `link_rx_timeout_tick` (`0x009300`): resets stalled or discard states to idle.
    pub fn tick_ms(&mut self, elapsed_ms: u8) {
        if !matches!(self.state, State::Idle) {
            if elapsed_ms >= self.timeout_ms {
                self.timeout_ms = 0;
                self.state = State::Idle;
            } else {
                self.timeout_ms -= elapsed_ms;
            }
        }
    }

    /// Feeds one byte received from MAIN `SCI5` into the parser.
    pub fn feed_byte(&mut self, byte: u8) -> Option<ParseEvent<'_>> {
        self.timeout_ms = 10;
        match self.state {
            State::Idle => {
                if byte == ACK {
                    self.seen_valid_frame = true;
                    self.timeout_ms = 0;
                    return Some(ParseEvent::Ack);
                }
                if byte == NAK {
                    self.seen_valid_frame = true;
                    self.timeout_ms = 0;
                    return Some(ParseEvent::Nak);
                }
                if byte == DSP_WRITE_SYNC && !self.locked_out_dsp_raw {
                    self.seen_valid_frame = true;
                    self.dsp_sync_count = self.dsp_sync_count.saturating_add(1);
                    self.timeout_ms = 0;
                    if self.dsp_sync_count == 2 {
                        return Some(ParseEvent::Frame(MainFrame::DspWriteMode));
                    }
                    return None;
                }
                if byte == DSP_WRITE_BLINK && !self.locked_out_dsp_raw {
                    self.seen_valid_frame = true;
                    self.timeout_ms = 0;
                    return Some(ParseEvent::Frame(MainFrame::DspWriteBlink));
                }
                if let Some(len) = main_payload_len(byte) {
                    if byte == main_cmd::LEDS {
                        self.timeout_ms = 5;
                    }
                    self.seen_valid_frame = true;
                    self.cmd = byte;
                    self.expected_len = len;
                    self.received = 0;
                    self.running_sum = byte;
                    self.state = State::Payload;
                    return None;
                }
                if self.seen_valid_frame {
                    self.state = State::Discard;
                } else {
                    self.timeout_ms = 0;
                }
                None
            }
            State::Payload => {
                self.payload[self.received] = byte;
                self.received += 1;
                self.running_sum = self.running_sum.wrapping_add(byte);
                if self.received == self.expected_len {
                    self.state = State::Checksum;
                }
                None
            }
            State::Checksum => {
                self.state = State::Idle;
                self.timeout_ms = 0;
                if byte == self.running_sum {
                    self.locked_out_dsp_raw = true;
                    let slice = &self.payload[..self.expected_len];
                    MainFrame::decode(self.cmd, slice).map(ParseEvent::Frame)
                } else {
                    Some(ParseEvent::ChecksumError {
                        cmd: self.cmd,
                        expected: self.running_sum,
                        actual: byte,
                    })
                }
            }
            State::Discard => None,
        }
    }
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rx::LedState;
    use crate::wire::encode_frame;

    #[test]
    fn parses_led_and_recovers_after_bad_checksum_or_noise() {
        let mut p = Parser::new();
        let mut wire = [0u8; 3];
        encode_frame(main_cmd::LEDS, &[0x80], &mut wire).unwrap();

        assert!(p.feed_byte(wire[0]).is_none());
        assert!(p.feed_byte(wire[1]).is_none());
        assert_eq!(
            p.feed_byte(wire[2]),
            Some(ParseEvent::Frame(MainFrame::Leds(LedState(0x80))))
        );

        // Corrupt checksum
        assert!(p.feed_byte(0x31).is_none());
        assert!(p.feed_byte(0x40).is_none());
        assert_eq!(
            p.feed_byte(0x00),
            Some(ParseEvent::ChecksumError {
                cmd: 0x31,
                expected: 0x71,
                actual: 0x00
            })
        );

        // Unknown byte enters Discard until timeout expires
        assert!(p.feed_byte(0x99).is_none());
        assert!(p.is_busy());
        p.tick_ms(10);
        assert!(!p.is_busy());
        assert_eq!(p.feed_byte(ACK), Some(ParseEvent::Ack));
    }

    #[test]
    fn parses_unframed_dsp_write_mode_before_first_valid_frame() {
        let mut p = Parser::new();
        assert!(p.feed_byte(DSP_WRITE_SYNC).is_none());
        assert_eq!(
            p.feed_byte(DSP_WRITE_SYNC),
            Some(ParseEvent::Frame(MainFrame::DspWriteMode))
        );
        assert_eq!(
            p.feed_byte(DSP_WRITE_BLINK),
            Some(ParseEvent::Frame(MainFrame::DspWriteBlink))
        );
    }
}
