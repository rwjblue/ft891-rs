//! Sans-I/O `HeadSession` managing the full MAIN ↔ Head UART protocol lifecycle.
//!
//! `HeadSession` implements every timing and polarity requirement of stock `MAIN 01-10`:
//!
//! - **Immediate `< 5 ms` ACK priority:** `next_tx` always emits a pending `0x06` (`ACK`) or
//!   `0x15` (`NAK`) before any control or encoder packet.
//! - **Boot handshake (`0xf0`):** Retries `0xf0` every 30 ms until MAIN replies with `0x06`
//!   (well inside MAIN's ~5 s timeout into the 19,200 8N2 update bridge).
//! - **Reliable `0xe0` control reports:** Tracks ACK timeout (5 ms) and retries up to 3 total
//!   attempts (compensating for MAIN never emitting `NAK` on checksum failure).
//! - **Fire-and-forget `0xe1` encoders:** Emits wrapping 8-bit counters with automatic
//!   **inverted `MULTI` polarity** (`turn_multi(+1)` decrements `enc2` so callers always use
//!   `+` = CW / increment across all three encoders) and splits large turns into `[-127, +127]`
//!   chunks automatically.

use crate::keys::{Key, KeyMask};
use crate::parser::{ParseEvent, Parser};
use crate::rx::MainFrame;
use crate::tx::{ControlReport, EncoderReport, ReadyFrame, Version};
use crate::wire::{ACK, MAX_HEAD_FRAME_WIRE_LEN, NAK, head_cmd};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BootPhase {
    SendingReady,
    Online,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InFlight {
    None,
    Ready,
    Control,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PendingReply {
    None,
    Ack,
    Nak,
}

/// Sans-I/O protocol session for a custom FT-891 control head.
#[derive(Debug, Clone)]
pub struct HeadSession {
    parser: Parser,
    version: Version,
    boot: BootPhase,

    pending_reply: PendingReply,

    // Desired current hardware state
    keys: KeyMask,
    af_gain: u8,
    enc3_counter: u8,
    discrete_bit4: bool,
    ext_byte: u8,

    // Pending signed deltas for fast encoders (enc1 = MAIN dial, enc2 = MULTI)
    pending_enc1_delta: i32,
    pending_enc2_delta: i32,
    enc1_wire: u8,
    enc2_wire: u8,

    // Last sent control/encoder snapshots for change detection
    last_control: ControlReport,
    last_encoders: EncoderReport,

    // TX pacing, ACK wait, and retry state
    in_flight: InFlight,
    in_flight_buf: [u8; MAX_HEAD_FRAME_WIRE_LEN],
    in_flight_len: usize,
    retry_remaining: u8,
    retry_needed: bool,
    ack_timeout_ms: u8,
    pacing_ms: u8,

    /// Count of counts-per-detent for `MULTI` (`turn_multi`). Stock PANEL TPU2 is 4;
    /// list/menu handlers step 1 item per changed `0xe1` packet.
    multi_counts_per_step: i32,
}

impl HeadSession {
    /// Creates a new session starting in the `0xf0` boot handshake phase.
    ///
    /// Pass [`Version::STOCK`] (`01-01`) or any valid packed-BCD version from
    /// [`Version::from_decimal`].
    pub fn new(version: Version) -> Self {
        let initial_control = ControlReport::default();
        Self {
            parser: Parser::new(),
            version,
            boot: BootPhase::SendingReady,
            pending_reply: PendingReply::None,
            keys: initial_control.keys,
            af_gain: initial_control.af_gain,
            enc3_counter: initial_control.enc3,
            discrete_bit4: initial_control.discrete_bit4,
            ext_byte: initial_control.ext_byte,
            pending_enc1_delta: 0,
            pending_enc2_delta: 0,
            enc1_wire: 0,
            enc2_wire: 0,
            last_control: initial_control,
            last_encoders: EncoderReport::default(),
            in_flight: InFlight::None,
            in_flight_buf: [0u8; MAX_HEAD_FRAME_WIRE_LEN],
            in_flight_len: 0,
            retry_remaining: 0,
            retry_needed: false,
            ack_timeout_ms: 0,
            pacing_ms: 0,
            multi_counts_per_step: 4,
        }
    }

    /// Creates a new session with a specific initial key mask (e.g., [`KeyMask::dsp_write_mode_chord`]
    /// to boot MAIN into `DSP WRITE MODE`) and initial AF gain.
    pub fn with_initial_controls(version: Version, keys: KeyMask, af_gain: u8) -> Self {
        let mut s = Self::new(version);
        s.keys = keys;
        s.af_gain = af_gain;
        s.last_control.keys = keys;
        s.last_control.af_gain = af_gain;
        s
    }

    /// Overrides the raw wire count step emitted per `turn_multi(1)` call (default: `4`, matching
    /// stock PANEL's TPU2 quadrature counter).
    pub fn set_multi_counts_per_step(&mut self, counts: u8) {
        self.multi_counts_per_step = i32::from(counts.max(1));
    }

    /// Returns `true` once MAIN has ACK'd the `0xf0` startup ready packet.
    pub const fn is_ready(&self) -> bool {
        matches!(self.boot, BootPhase::Online)
    }

    /// Returns `true` if a single-byte `ACK` or `NAK` is queued and should be transmitted immediately.
    pub const fn has_urgent_tx(&self) -> bool {
        !matches!(self.pending_reply, PendingReply::None)
    }

    /// Sets the pressed state of one of the 13 UART-carried front-panel buttons.
    pub fn set_key(&mut self, key: Key, pressed: bool) {
        self.keys.set(key, pressed);
    }

    /// Replaces the full 13-key mask.
    pub fn set_key_mask(&mut self, mask: KeyMask) {
        self.keys = mask;
    }

    /// Returns the current desired key mask.
    pub const fn key_mask(&self) -> KeyMask {
        self.keys
    }

    /// Sets the AF-gain value (`0..=255`). MAIN applies a `> 3` deadband and clamps `< 8` to mute.
    pub fn set_af_gain(&mut self, value: u8) {
        self.af_gain = value;
    }

    /// Steps the RF/SQL outer-ring encoder (`enc3`): positive = CW (+1 RF gain or +5 SQL),
    /// negative = CCW.
    pub fn turn_rf_sql(&mut self, delta: i8) {
        self.enc3_counter = self.enc3_counter.wrapping_add(delta as u8);
    }

    /// Sets the discrete input bit (`0xe0` byte 4 bit 0 → inverted MAIN `PM4`).
    pub fn set_discrete_bit4(&mut self, high: bool) {
        self.discrete_bit4 = high;
    }

    /// Sets unused `0xe0` byte 5 (keep `0x00` for stock MAIN; available for patched MAIN extensions).
    pub fn set_ext_byte(&mut self, value: u8) {
        self.ext_byte = value;
    }

    /// Turns the MAIN VFO dial (`enc1`): positive = CW / frequency up, negative = CCW / down.
    pub fn turn_main_dial(&mut self, delta: i32) {
        self.pending_enc1_delta = self.pending_enc1_delta.saturating_add(delta);
    }

    /// Turns the `MULTI` knob (`enc2`): **positive = CW / increment / scroll-down**,
    /// negative = CCW / decrement / scroll-up.
    ///
    /// `HeadSession` automatically handles stock MAIN's inverted `enc2` polarity on the wire.
    pub fn turn_multi(&mut self, delta_detents: i32) {
        // On stock MAIN 01-10 (`multi_knob_handler` 0x00b902), CW = negative wire delta.
        let wire_delta = delta_detents.saturating_mul(-self.multi_counts_per_step);
        self.pending_enc2_delta = self.pending_enc2_delta.saturating_add(wire_delta);
    }

    /// Feeds one byte received from MAIN `SCI5`.
    ///
    /// Whenever a valid framed MAIN packet completes, `HeadSession` automatically queues an
    /// immediate `0x06` (`ACK`). Call [`Self::next_tx`] promptly (`< 5 ms`) to transmit it.
    pub fn feed_byte(&mut self, byte: u8) -> Option<MainFrame<'_>> {
        match self.parser.feed_byte(byte)? {
            ParseEvent::Ack => {
                match self.in_flight {
                    InFlight::Ready => {
                        self.boot = BootPhase::Online;
                        self.in_flight = InFlight::None;
                        self.retry_needed = false;
                        self.ack_timeout_ms = 0;
                        self.pacing_ms = 0;
                    }
                    InFlight::Control => {
                        self.in_flight = InFlight::None;
                        self.retry_needed = false;
                        self.ack_timeout_ms = 0;
                    }
                    InFlight::None => {}
                }
                None
            }
            ParseEvent::Nak => {
                if !matches!(self.in_flight, InFlight::None) {
                    self.retry_needed = true;
                }
                None
            }
            ParseEvent::ChecksumError { .. } => {
                self.pending_reply = PendingReply::Nak;
                None
            }
            ParseEvent::Frame(frame) => {
                if !matches!(frame, MainFrame::DspWriteMode | MainFrame::DspWriteBlink) {
                    self.pending_reply = PendingReply::Ack;
                }
                Some(frame)
            }
        }
    }

    /// Advances internal RX/TX timers by `elapsed_ms` (call every 1 ms or on tick boundaries).
    pub fn tick_ms(&mut self, elapsed_ms: u8) {
        self.parser.tick_ms(elapsed_ms);

        if self.pacing_ms > 0 {
            self.pacing_ms = self.pacing_ms.saturating_sub(elapsed_ms);
        }

        // Only expire TX ACK wait when not actively mid-reception from MAIN.
        if !matches!(self.in_flight, InFlight::None) && !self.parser.is_busy() {
            if elapsed_ms >= self.ack_timeout_ms {
                self.ack_timeout_ms = 0;
                self.retry_needed = true;
            } else {
                self.ack_timeout_ms -= elapsed_ms;
            }
        }
    }

    /// Produces the next wire chunk to transmit to MAIN `SCI5` into `out`, returning the slice
    /// to send contiguously (inter-byte gap `< 5 ms`).
    ///
    /// Call in a loop until `None` is returned. `out` must be at least
    /// [`MAX_HEAD_FRAME_WIRE_LEN`] (16) bytes.
    pub fn next_tx<'a>(&mut self, out: &'a mut [u8]) -> Option<&'a [u8]> {
        if out.is_empty() {
            return None;
        }

        // 1. Highest priority: immediate single-byte ACK/NAK (< 5 ms requirement).
        match self.pending_reply {
            PendingReply::Ack => {
                self.pending_reply = PendingReply::None;
                out[0] = ACK;
                return Some(&out[..1]);
            }
            PendingReply::Nak => {
                self.pending_reply = PendingReply::None;
                out[0] = NAK;
                return Some(&out[..1]);
            }
            PendingReply::None => {}
        }

        if out.len() < MAX_HEAD_FRAME_WIRE_LEN || self.pacing_ms > 0 {
            return None;
        }

        // 2. Retries for an unacknowledged 0xf0 or 0xe0 frame.
        if let Some(len) = self.take_retry_tx(out) {
            return Some(&out[..len]);
        }

        // Do not start a new framed packet while waiting for ACK of an in-flight 0xf0/0xe0.
        if !matches!(self.in_flight, InFlight::None) {
            return None;
        }

        let len = self.encode_next_frame(out)?;
        Some(&out[..len])
    }

    fn take_retry_tx(&mut self, out: &mut [u8]) -> Option<usize> {
        if !self.retry_needed {
            return None;
        }
        self.retry_needed = false;
        match self.in_flight {
            InFlight::Ready => {
                let n = self.in_flight_len;
                out[..n].copy_from_slice(&self.in_flight_buf[..n]);
                self.ack_timeout_ms = 10;
                self.pacing_ms = 30;
                Some(n)
            }
            InFlight::Control => {
                if self.retry_remaining > 1 {
                    self.retry_remaining -= 1;
                    let n = self.in_flight_len;
                    out[..n].copy_from_slice(&self.in_flight_buf[..n]);
                    self.ack_timeout_ms = 5;
                    self.pacing_ms = 10;
                    Some(n)
                } else {
                    self.in_flight = InFlight::None;
                    None
                }
            }
            InFlight::None => None,
        }
    }

    fn encode_next_frame(&mut self, out: &mut [u8]) -> Option<usize> {
        // Initial 0xf0 boot handshake.
        if matches!(self.boot, BootPhase::SendingReady) {
            let ready = ReadyFrame {
                version: self.version,
                keys: self.keys,
                af_gain: self.af_gain,
                enc3: self.enc3_counter,
                discrete_bit4: self.discrete_bit4,
                enc1: self.enc1_wire,
                enc2: self.enc2_wire,
            };
            let mut buf = [0u8; 16];
            let n = ready.encode(&mut buf)?;
            self.in_flight_buf[..n].copy_from_slice(&buf[..n]);
            self.in_flight_len = n;
            self.in_flight = InFlight::Ready;
            self.retry_remaining = 3;
            self.ack_timeout_ms = 10;
            self.pacing_ms = 30;
            self.last_control = ControlReport {
                keys: self.keys,
                af_gain: self.af_gain,
                enc3: self.enc3_counter,
                discrete_bit4: self.discrete_bit4,
                ext_byte: self.ext_byte,
            };
            self.last_encoders = EncoderReport {
                enc1: self.enc1_wire,
                enc2: self.enc2_wire,
            };
            out[..n].copy_from_slice(&buf[..n]);
            return Some(n);
        }

        // Control report (0xe0) when keys, AF gain, RF/SQL enc3, discrete bit, or ext byte changed.
        let desired_control = ControlReport {
            keys: self.keys,
            af_gain: self.af_gain,
            enc3: self.enc3_counter,
            discrete_bit4: self.discrete_bit4,
            ext_byte: self.ext_byte,
        };
        if desired_control != self.last_control {
            let mut buf = [0u8; 8];
            let n = desired_control.encode(&mut buf);
            debug_assert_eq!(buf[0], head_cmd::CONTROL);
            self.last_control = desired_control;
            self.in_flight_buf[..n].copy_from_slice(&buf[..n]);
            self.in_flight_len = n;
            self.in_flight = InFlight::Control;
            self.retry_remaining = 3;
            self.ack_timeout_ms = 5;
            self.pacing_ms = 10;
            out[..n].copy_from_slice(&buf[..n]);
            return Some(n);
        }

        // Fast rotary encoder report (0xe1, fire-and-forget, clamped to [-127, +127] per packet).
        if self.pending_enc1_delta != 0 || self.pending_enc2_delta != 0 {
            let d1 = self.pending_enc1_delta.clamp(-127, 127);
            let d2 = self.pending_enc2_delta.clamp(-127, 127);
            self.pending_enc1_delta -= d1;
            self.pending_enc2_delta -= d2;
            self.enc1_wire = self.enc1_wire.wrapping_add(d1 as i8 as u8);
            self.enc2_wire = self.enc2_wire.wrapping_add(d2 as i8 as u8);
            let enc = EncoderReport {
                enc1: self.enc1_wire,
                enc2: self.enc2_wire,
            };
            if enc != self.last_encoders {
                self.last_encoders = enc;
                let mut buf = [0u8; 4];
                let n = enc.encode(&mut buf);
                self.pacing_ms = 10;
                out[..n].copy_from_slice(&buf[..n]);
                return Some(n);
            }
        }

        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::{encode_frame, main_cmd};

    #[test]
    fn boots_retries_f0_then_transitions_online_and_acks_immediately() {
        let mut session = HeadSession::new(Version::STOCK);
        let mut out = [0u8; 16];

        // First TX is 0xf0
        let f0 = session.next_tx(&mut out).unwrap();
        assert_eq!(f0.len(), 16);
        assert_eq!(f0[0], 0xf0);
        assert!(!session.is_ready());

        // No ACK for 30 ms -> retries 0xf0
        session.tick_ms(30);
        let f0_retry = session.next_tx(&mut out).unwrap();
        assert_eq!(f0_retry[0], 0xf0);

        // MAIN sends ACK -> session is online
        assert!(session.feed_byte(ACK).is_none());
        assert!(session.is_ready());

        // MAIN sends LED frame (0x20 = RX/BUSY) -> ACK is emitted immediately even before pacing expires
        let mut led = [0u8; 3];
        encode_frame(main_cmd::LEDS, &[0x20], &mut led).unwrap();
        assert!(session.feed_byte(led[0]).is_none());
        assert!(session.feed_byte(led[1]).is_none());
        assert!(matches!(
            session.feed_byte(led[2]),
            Some(MainFrame::Leds(l)) if l.busy() && !l.tx()
        ));
        assert!(session.has_urgent_tx());
        assert_eq!(session.next_tx(&mut out), Some(&[ACK][..]));
    }

    #[test]
    fn inverts_multi_polarity_and_clamps_large_dial_turns() {
        let mut session = HeadSession::new(Version::STOCK);
        let mut out = [0u8; 16];
        let _ = session.next_tx(&mut out).unwrap();
        session.feed_byte(ACK);

        session.turn_main_dial(200);
        session.turn_multi(1); // CW -> -4 on wire
        let first = session.next_tx(&mut out).unwrap();
        assert_eq!(first[0], 0xe1);
        assert_eq!(first[1], 127); // clamped to +127
        assert_eq!(first[2], (-4i8) as u8); // 0xfc

        // Remainder (+73) sent after 10 ms pacing
        session.tick_ms(10);
        let second = session.next_tx(&mut out).unwrap();
        assert_eq!(second[0], 0xe1);
        assert_eq!(second[1], 200u8); // 127 + 73
        assert_eq!(second[2], (-4i8) as u8);
    }

    #[test]
    fn retries_unacked_e0_up_to_three_total_attempts() {
        let mut session = HeadSession::new(Version::STOCK);
        let mut out = [0u8; 16];
        let _ = session.next_tx(&mut out).unwrap();
        session.feed_byte(ACK);

        session.set_key(Key::Band, true);
        assert_eq!(session.next_tx(&mut out).unwrap()[0], 0xe0); // attempt 1
        session.tick_ms(10);
        assert_eq!(session.next_tx(&mut out).unwrap()[0], 0xe0); // attempt 2
        session.tick_ms(10);
        assert_eq!(session.next_tx(&mut out).unwrap()[0], 0xe0); // attempt 3
        session.tick_ms(10);
        assert!(session.next_tx(&mut out).is_none()); // exhausted
    }
}
