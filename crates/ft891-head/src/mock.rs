//! Pure-Rust `#![no_std]` mock of the FT-891 MAIN `01-10` `SCI5` peer for zero-firmware testing.
//!
//! [`MockBase`] lets custom control head authors unit-test their UI, encoder logic, and
//! protocol timing in milliseconds with **no C compiler and no Yaesu firmware files**, while
//! still enforcing stock `MAIN 01-10`'s real wire rules:
//!
//! - 5-second (`5_000 ms`) boot window for `0xf0` before falling into the update bridge.
//! - Packed-BCD validation of `0xf0` version bytes (silently rejects invalid nibbles `> 9`).
//! - Boot-time discard latch (`rx_state = 3` never clears during boot wait).
//! - Silent checksum drop (MAIN never emits `NAK`).
//! - 5 ms inter-byte RX timeout and 5 ms TX ACK timeout (up to 3 attempts per frame).
//! - Exact wire encodings: 1 Hz LSD BCD frequencies in `0x20`, `0x40`/`0x20`/`0x80` LED bits in
//!   `0x31`, and inverted `MULTI` (`enc2`) polarity in `0xe1`.

use crate::keys::KeyMask;
use crate::rx::{LedState, MainFrame, OperatingMode};
use crate::session::HeadSession;
use crate::tx::Version;
use crate::wire::{
    ACK, MAX_MAIN_FRAME_WIRE_LEN, encode_frame, head_cmd, head_payload_len, main_cmd,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RxState {
    Idle,
    Payload,
    Checksum,
    Discard,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BootState {
    WaitingReady { remaining_ms: u16 },
    Online,
    UpdateBridge,
}

/// Pure-Rust mock FT-891 `MAIN 01-10` base unit (`SCI5` wire peer).
#[derive(Debug, Clone)]
#[allow(clippy::struct_excessive_bools)]
pub struct MockBase {
    boot: BootState,
    rx_state: RxState,
    rx_cmd: u8,
    rx_buf: [u8; 16],
    rx_idx: usize,
    rx_rem: usize,
    rx_sum: u8,
    rx_timeout_ms: u8,

    // Wire TX state
    pending_ack: bool,
    tx_buf: [u8; MAX_MAIN_FRAME_WIRE_LEN],
    tx_len: usize,
    tx_pos: usize,
    awaiting_ack: bool,
    ack_timeout_ms: u8,
    retry_remaining: u8,
    retry_needed: bool,
    frame_accum_ms: u8,
    led_accum_ms: u8,
    need_startup_70: bool,
    startup_70_in_flight: bool,

    // Radio state mirrored onto 0x20 / 0x31 / 0x70
    vfo_a_hz: u32,
    vfo_b_hz: u32,
    mode: OperatingMode,
    dial_step_hz: u32,
    dial_locked: bool,
    ptt: bool,
    busy: bool,
    meter_value: u8,
    vdd_decivolts: u16,
    last_sent_led: u8,
    last_sent_base: [u8; 182],
    sent_operating_once: bool,

    // Inputs received from the head
    head_version: Option<Version>,
    keys: KeyMask,
    af_gain: u8,
    active_af_gain: u8,
    rf_gain: u8,
    enc1_prev: u8,
    enc2_prev: u8,
    enc3_prev: u8,
    multi_position: i32,
    discrete_bit4: bool,
    tx_ack_timeouts: u32,
}

impl MockBase {
    /// Creates a powered-on mock FT-891 base unit starting at `14.074 MHz USB`, `13.8 V`,
    /// waiting for the head's `0xf0` ready frame.
    pub const fn new() -> Self {
        Self {
            boot: BootState::WaitingReady {
                remaining_ms: 5_000,
            },
            rx_state: RxState::Idle,
            rx_cmd: 0,
            rx_buf: [0; 16],
            rx_idx: 0,
            rx_rem: 0,
            rx_sum: 0,
            rx_timeout_ms: 0,
            pending_ack: false,
            tx_buf: [0; MAX_MAIN_FRAME_WIRE_LEN],
            tx_len: 0,
            tx_pos: 0,
            awaiting_ack: false,
            ack_timeout_ms: 0,
            retry_remaining: 0,
            retry_needed: false,
            frame_accum_ms: 0,
            led_accum_ms: 0,
            need_startup_70: false,
            startup_70_in_flight: false,
            vfo_a_hz: 14_074_000,
            vfo_b_hz: 7_074_000,
            mode: OperatingMode::Usb,
            dial_step_hz: 10,
            dial_locked: false,
            ptt: false,
            busy: false,
            meter_value: 0,
            vdd_decivolts: 138,
            last_sent_led: 0,
            last_sent_base: [0; 182],
            sent_operating_once: false,
            head_version: None,
            keys: KeyMask::RELEASED,
            af_gain: 0x80,
            active_af_gain: 0x80,
            rf_gain: 30,
            enc1_prev: 0,
            enc2_prev: 0,
            enc3_prev: 0,
            multi_position: 0,
            discrete_bit4: false,
            tx_ack_timeouts: 0,
        }
    }

    /// Returns `true` once a valid `0xf0` frame has been accepted.
    pub const fn is_online(&self) -> bool {
        matches!(self.boot, BootState::Online)
    }

    /// Returns `true` if the 5-second boot window expired and MAIN fell into the update bridge.
    pub const fn in_update_bridge(&self) -> bool {
        matches!(self.boot, BootState::UpdateBridge)
    }

    /// Version reported by the head in `0xf0`.
    pub const fn head_version(&self) -> Option<Version> {
        self.head_version
    }

    /// Current VFO-A frequency in Hz.
    pub const fn vfo_a_hz(&self) -> u32 {
        self.vfo_a_hz
    }

    /// Sets VFO-A frequency in Hz (triggers a fresh `0x20` on the next 50 ms cycle).
    pub fn set_vfo_a_hz(&mut self, hz: u32) {
        self.vfo_a_hz = hz.min(99_999_999);
    }

    /// Current operating mode.
    pub const fn mode(&self) -> OperatingMode {
        self.mode
    }

    /// Sets operating mode (triggers a fresh `0x20`).
    pub fn set_mode(&mut self, mode: OperatingMode) {
        self.mode = mode;
    }

    /// Current dial lock state.
    pub const fn dial_locked(&self) -> bool {
        self.dial_locked
    }

    /// Toggles dial lock (models a short press on out-of-band `[PWR/LOCK]`).
    pub fn toggle_lock(&mut self) {
        self.dial_locked = !self.dial_locked;
    }

    /// Sets microphone PTT (`true` lights TX LED `0x40` in `0x31` and sets TX meter bit in `0x20`).
    pub fn set_ptt(&mut self, keyed: bool) {
        self.ptt = keyed;
    }

    /// Sets RX busy / squelch-open state (`true` lights RX/BUSY LED `0x20` in `0x31`).
    pub fn set_busy(&mut self, busy: bool) {
        self.busy = busy;
    }

    /// Sets raw meter bar reading (`0..=255`).
    pub fn set_meter_value(&mut self, value: u8) {
        self.meter_value = value;
    }

    /// Last active-low key mask received from the head.
    pub const fn keys(&self) -> KeyMask {
        self.keys
    }

    /// Effective AF gain after MAIN's `> 3` deadband and `< 8` mute clamp.
    pub const fn effective_af_dac(&self) -> u8 {
        if self.active_af_gain < 8 {
            0
        } else {
            self.active_af_gain
        }
    }

    /// Current RF gain (`0..=30`, stepped by `enc3`).
    pub const fn rf_gain(&self) -> u8 {
        self.rf_gain
    }

    /// Signed cumulative `MULTI` knob position (CW = `+`, CCW = `-`, verifying inverted `enc2` decode).
    pub const fn multi_position(&self) -> i32 {
        self.multi_position
    }

    /// Number of times the head missed MAIN's 5 ms ACK deadline.
    pub const fn tx_ack_timeouts(&self) -> u32 {
        self.tx_ack_timeouts
    }

    /// Feeds one wire byte sent by the control head into MAIN `SCI5`.
    pub fn feed_byte(&mut self, byte: u8) {
        if self.in_update_bridge() {
            return;
        }
        self.rx_timeout_ms = 5;
        match self.rx_state {
            RxState::Idle => {
                if byte == ACK {
                    self.rx_timeout_ms = 0;
                    if self.awaiting_ack {
                        self.awaiting_ack = false;
                        self.ack_timeout_ms = 0;
                        if self.startup_70_in_flight {
                            self.startup_70_in_flight = false;
                            self.need_startup_70 = false;
                        }
                    }
                } else if byte == crate::wire::NAK {
                    self.rx_timeout_ms = 0;
                    if self.awaiting_ack {
                        self.retry_needed = true;
                    }
                } else if let Some(len) = head_payload_len(byte) {
                    self.rx_cmd = byte;
                    self.rx_buf[0] = byte;
                    self.rx_idx = 1;
                    self.rx_rem = len;
                    self.rx_sum = byte;
                    self.rx_state = RxState::Payload;
                } else {
                    self.rx_state = RxState::Discard;
                }
            }
            RxState::Payload => {
                self.rx_buf[self.rx_idx] = byte;
                self.rx_idx += 1;
                self.rx_sum = self.rx_sum.wrapping_add(byte);
                self.rx_rem -= 1;
                if self.rx_rem == 0 {
                    self.rx_state = RxState::Checksum;
                }
            }
            RxState::Checksum => {
                self.rx_state = RxState::Idle;
                self.rx_timeout_ms = 0;
                // Stock MAIN silently drops bad checksums without sending NAK.
                if byte == self.rx_sum {
                    self.dispatch_head_frame();
                }
            }
            RxState::Discard => {}
        }
    }

    fn dispatch_head_frame(&mut self) {
        match self.rx_cmd {
            head_cmd::READY => {
                let ver = Version {
                    major_bcd: self.rx_buf[1],
                    minor_bcd: self.rx_buf[2],
                };
                if !ver.is_valid_bcd() {
                    return;
                }
                self.head_version = Some(ver);
                self.boot = BootState::Online;
                self.pending_ack = true;
                self.need_startup_70 = true;
                self.keys = KeyMask::from_wire_bytes(self.rx_buf[7], self.rx_buf[8]);
                self.af_gain = self.rx_buf[9];
                self.active_af_gain = self.rx_buf[9];
                self.enc3_prev = self.rx_buf[10];
                self.discrete_bit4 = (self.rx_buf[11] & 1) != 0;
                self.enc1_prev = self.rx_buf[13];
                self.enc2_prev = self.rx_buf[14];
            }
            head_cmd::CONTROL => {
                self.pending_ack = true;
                self.keys = KeyMask::from_wire_bytes(self.rx_buf[1], self.rx_buf[2]);
                let new_af = self.rx_buf[3];
                self.af_gain = new_af;
                if new_af.abs_diff(self.active_af_gain) > 3 {
                    self.active_af_gain = new_af;
                }
                let new_enc3 = self.rx_buf[4];
                if new_enc3 != self.enc3_prev {
                    let delta = new_enc3.wrapping_sub(self.enc3_prev) as i8;
                    self.enc3_prev = new_enc3;
                    if delta > 0 {
                        self.rf_gain = (self.rf_gain + 1).min(30);
                    } else if delta < 0 {
                        self.rf_gain = self.rf_gain.saturating_sub(1);
                    }
                }
                self.discrete_bit4 = (self.rx_buf[5] & 1) != 0;
            }
            head_cmd::ENCODERS => {
                // Fire-and-forget: no ACK.
                let new_enc1 = self.rx_buf[1];
                if new_enc1 != self.enc1_prev {
                    let delta = new_enc1.wrapping_sub(self.enc1_prev) as i8;
                    self.enc1_prev = new_enc1;
                    if !self.dial_locked {
                        let step = i64::from(delta) * i64::from(self.dial_step_hz);
                        let next = (i64::from(self.vfo_a_hz) + step).clamp(30_000, 56_000_000);
                        self.vfo_a_hz = next as u32;
                    }
                }
                let new_enc2 = self.rx_buf[2];
                if new_enc2 != self.enc2_prev {
                    let delta = new_enc2.wrapping_sub(self.enc2_prev) as i8;
                    self.enc2_prev = new_enc2;
                    // Inverted polarity matching stock `multi_knob_handler` (0x00b902):
                    // negative wire delta = CW (+1), positive wire delta = CCW (-1).
                    if delta < 0 {
                        self.multi_position += 1;
                    } else if delta > 0 {
                        self.multi_position -= 1;
                    }
                }
            }
            _ => {}
        }
    }

    /// Advances MAIN's internal timers by 1 ms.
    pub fn tick_1ms(&mut self) {
        match self.boot {
            BootState::WaitingReady { remaining_ms } => {
                // Mirrors real stock `boot_panel_key_mode_check`: does NOT run rx_timeout_tick!
                if remaining_ms <= 1 {
                    self.boot = BootState::UpdateBridge;
                } else {
                    self.boot = BootState::WaitingReady {
                        remaining_ms: remaining_ms - 1,
                    };
                }
                return;
            }
            BootState::UpdateBridge => return,
            BootState::Online => {}
        }

        // RX inter-byte timeout (5 ms)
        if !matches!(self.rx_state, RxState::Idle) {
            if self.rx_timeout_ms == 0 {
                self.rx_state = RxState::Idle;
            } else {
                self.rx_timeout_ms -= 1;
            }
        }

        // TX ACK timeout (5 ms) once frame finishes shifting out
        if self.awaiting_ack && self.tx_pos >= self.tx_len {
            if self.ack_timeout_ms == 0 {
                self.awaiting_ack = false;
                self.retry_needed = true;
                self.tx_ack_timeouts += 1;
            } else {
                self.ack_timeout_ms -= 1;
            }
        }

        // Do not stage new frames while shifting bytes out or waiting for ACK
        if self.tx_pos < self.tx_len || self.awaiting_ack || self.pending_ack {
            return;
        }

        // 10 ms LED poll (0x31)
        self.led_accum_ms = self.led_accum_ms.saturating_add(1);
        if self.led_accum_ms >= 10 {
            self.led_accum_ms -= 10;
            let led = self.compute_led_byte();
            if led != self.last_sent_led {
                self.last_sent_led = led;
                self.stage_frame(main_cmd::LEDS, &[led]);
                return;
            }
        }

        // 50 ms screen builder
        self.frame_accum_ms = self.frame_accum_ms.saturating_add(1);
        if self.frame_accum_ms >= 50 {
            self.frame_accum_ms -= 50;
            if self.retry_needed {
                self.retry_needed = false;
                if self.retry_remaining > 1 {
                    self.retry_remaining -= 1;
                    self.tx_pos = 0;
                    self.awaiting_ack = true;
                    self.ack_timeout_ms = 5;
                    return;
                }
            }
            self.build_next_screen();
        }
    }

    const fn compute_led_byte(&self) -> u8 {
        if self.ptt {
            0x40 // TX (bit 6 on wire)
        } else if self.busy {
            0x20 // RX / BUSY (bit 5 on wire)
        } else {
            0x00
        }
    }

    fn build_base_payload(&self) -> [u8; 182] {
        let mut p = [0u8; 182];
        p[0] = 1; // VFO
        p[1] = self.mode as u8;
        p[2] = OperatingMode::Lsb as u8;
        p[4] = 0x88; // default contrast + PWM
        p[5] = 0x88;
        p[12] = if self.ptt { 0x10 } else { 0x00 }; // TX PO vs RX S-meter
        p[13] = self.meter_value;
        p[19] = 0xf0; // MHz + kHz dots + leading-zero suppress + 10Hz digit
        p[20..24].copy_from_slice(&encode_freq_bcd_hz(self.vfo_a_hz));
        p[36] = 0xf0;
        p[37..41].copy_from_slice(&encode_freq_bcd_hz(self.vfo_b_hz));
        p[76] = if self.dial_locked { 0x80 } else { 0x00 };
        p
    }

    fn build_next_screen(&mut self) {
        let base = self.build_base_payload();
        if self.need_startup_70 {
            let mut payload = [0u8; 379];
            payload[..182].copy_from_slice(&base);
            payload[182] = 0x03; // 3-second hold
            payload[183..193].copy_from_slice(b"FT-891    ");
            let [vhi, vlo] = encode_u16_bcd(self.vdd_decivolts);
            payload[193] = vhi;
            payload[194] = vlo;
            self.startup_70_in_flight = true;
            self.last_sent_base = base;
            self.stage_frame(main_cmd::STARTUP_MESSAGE, &payload);
            return;
        }
        if !self.sent_operating_once || base != self.last_sent_base {
            self.sent_operating_once = true;
            self.last_sent_base = base;
            self.stage_frame(main_cmd::OPERATING, &base);
        }
    }

    fn stage_frame(&mut self, cmd: u8, payload: &[u8]) {
        if let Some(len) = encode_frame(cmd, payload, &mut self.tx_buf) {
            self.tx_len = len;
            self.tx_pos = 0;
            self.retry_remaining = 3;
            self.awaiting_ack = true;
            self.ack_timeout_ms = 5;
        }
    }

    /// Pops the next outbound wire byte from MAIN `SCI5` toward the control head.
    pub fn pop_tx_byte(&mut self) -> Option<u8> {
        if self.pending_ack {
            self.pending_ack = false;
            return Some(ACK);
        }
        if self.tx_pos < self.tx_len {
            let b = self.tx_buf[self.tx_pos];
            self.tx_pos += 1;
            return Some(b);
        }
        None
    }

    /// Convenience helper mirroring `ft891_radiosim::VirtualBase::step_with_head`:
    /// pumps `MockBase` ↔ `HeadSession` for `total_ms` simulated milliseconds.
    pub fn step_with_head<F>(&mut self, total_ms: u32, head: &mut HeadSession, mut on_frame: F)
    where
        F: FnMut(MainFrame<'_>),
    {
        let mut tx = [0u8; 32];
        for _ in 0..total_ms {
            while let Some(bytes) = head.next_tx(&mut tx) {
                for &b in bytes {
                    self.feed_byte(b);
                }
            }
            self.tick_1ms();
            while let Some(b) = self.pop_tx_byte() {
                if let Some(frame) = head.feed_byte(b) {
                    on_frame(frame);
                }
                if head.has_urgent_tx() {
                    if let Some(ack_bytes) = head.next_tx(&mut tx) {
                        for &ab in ack_bytes {
                            self.feed_byte(ab);
                        }
                    }
                }
            }
            head.tick_ms(1);
        }
    }

    /// Returns the expected [`LedState`] for the current `ptt`/`busy` flags.
    pub const fn expected_leds(&self) -> LedState {
        LedState(self.compute_led_byte())
    }
}

impl Default for MockBase {
    fn default() -> Self {
        Self::new()
    }
}

const fn encode_freq_bcd_hz(hz: u32) -> [u8; 4] {
    let mut v = hz;
    let mut digits = [0u8; 8];
    let mut i = 8;
    while i > 0 {
        i -= 1;
        digits[i] = (v % 10) as u8;
        v /= 10;
    }
    [
        (digits[0] << 4) | digits[1],
        (digits[2] << 4) | digits[3],
        (digits[4] << 4) | digits[5],
        (digits[6] << 4) | digits[7],
    ]
}

const fn encode_u16_bcd(val: u16) -> [u8; 2] {
    let d0 = ((val / 1000) % 10) as u8;
    let d1 = ((val / 100) % 10) as u8;
    let d2 = ((val / 10) % 10) as u8;
    let d3 = (val % 10) as u8;
    [(d0 << 4) | d1, (d2 << 4) | d3]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::keys::Key;

    #[test]
    fn mock_base_enforces_5s_boot_timeout_and_discard_latch() {
        let mut base = MockBase::new();
        for _ in 0..5_000 {
            base.tick_1ms();
        }
        assert!(base.in_update_bridge());

        // Stray mid-frame byte during boot permanently wedges boot wait until 5 s timeout
        let mut wedged = MockBase::new();
        wedged.feed_byte(0x00); // not a valid opcode -> Discard state
        let mut head = HeadSession::new(Version::STOCK);
        wedged.step_with_head(200, &mut head, |_| {});
        assert!(!wedged.is_online());
        assert!(!head.is_ready());
    }

    #[test]
    fn mock_base_drives_full_head_session_cycle() {
        let mut base = MockBase::new();
        let mut head = HeadSession::new(Version::from_decimal(90, 1).unwrap());
        let mut last_freq = None;
        let mut last_leds = None;
        let mut saw_70 = false;

        base.step_with_head(200, &mut head, |f| match f {
            MainFrame::StartupMessage(s) => {
                saw_70 = true;
                assert_eq!(s.banner().voltage_decivolts, Some(138));
            }
            MainFrame::Operating(op) => last_freq = op.main_freq_hz(),
            MainFrame::Leds(l) => last_leds = Some(l),
            _ => {}
        });

        assert!(base.is_online());
        assert!(head.is_ready());
        assert!(saw_70);
        assert_eq!(base.head_version(), Version::from_decimal(90, 1));
        assert_eq!(last_freq, Some(14_074_000));
        assert_eq!(base.tx_ack_timeouts(), 0);

        head.turn_main_dial(5);
        head.turn_multi(1); // CW -> MockBase decodes negative wire delta as +1
        head.set_key(Key::Band, true);
        head.set_af_gain(0xc0);
        head.turn_rf_sql(-1);
        base.set_ptt(true);
        base.step_with_head(150, &mut head, |f| match f {
            MainFrame::Operating(op) => last_freq = op.main_freq_hz(),
            MainFrame::Leds(l) => last_leds = Some(l),
            _ => {}
        });

        assert_eq!(last_freq, Some(14_074_050));
        assert_eq!(base.multi_position(), 1);
        assert!(base.keys().is_pressed(Key::Band));
        assert_eq!(base.effective_af_dac(), 0xc0);
        assert_eq!(base.rf_gain(), 29);
        assert!(last_leds.is_some_and(LedState::tx));
    }
}
