//! Active inline MITM enhancer bridge (`MAIN SCI5` ↔ [`BridgeSession`] ↔ `Stock PANEL`).
//!
//! Sit an ESP32 or dual-UART board directly on the separation cable:
//! - The stock FT-891 head continues working 100% natively (all buttons, encoders, and ACKs).
//! - The bridge maintains a live [`RadioState`] for an external display / panadapter.
//! - The bridge can **inject extra controls** (synthetic key presses, extra VFO/`MULTI` rotary
//!   encoders) into the `0xe0`/`0xe1` stream toward MAIN.
//! - The bridge can **overlay custom UI onto the stock FT-891 LCD** (e.g., two-line center toast
//!   messages or the `180..181` voltmeter BCD slot) by rewriting `0x20` payloads and updating
//!   the trailing checksum on the fly — with zero MAIN firmware patches required!

use crate::keys::{Key, KeyMask};
use crate::rx::MainFrame;
use crate::state::RadioState;
use crate::wire::{
    ACK, DSP_WRITE_BLINK, DSP_WRITE_SYNC, MAX_HEAD_FRAME_WIRE_LEN, MAX_MAIN_FRAME_WIRE_LEN, NAK,
    checksum, head_cmd, head_payload_len, main_cmd, main_payload_len,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RawState {
    Idle,
    Payload,
    Checksum,
}

#[derive(Debug, Clone)]
struct ByteRing<const N: usize> {
    buf: [u8; N],
    head: usize,
    len: usize,
}

impl<const N: usize> ByteRing<N> {
    const fn new() -> Self {
        Self {
            buf: [0u8; N],
            head: 0,
            len: 0,
        }
    }

    fn push(&mut self, byte: u8) -> bool {
        if self.len >= N {
            return false;
        }
        let tail = (self.head + self.len) % N;
        self.buf[tail] = byte;
        self.len += 1;
        true
    }

    fn push_slice(&mut self, bytes: &[u8]) -> usize {
        let mut count = 0;
        for &b in bytes {
            if !self.push(b) {
                break;
            }
            count += 1;
        }
        count
    }

    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let b = self.buf[self.head];
        self.head = (self.head + 1) % N;
        self.len -= 1;
        Some(b)
    }

    fn drain_into(&mut self, out: &mut [u8]) -> usize {
        let mut n = 0;
        while n < out.len() {
            let Some(b) = self.pop() else {
                break;
            };
            out[n] = b;
            n += 1;
        }
        n
    }

    const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Active inline enhancer sitting between `MAIN SCI5` and a stock FT-891 `PANEL`.
#[derive(Debug, Clone)]
#[allow(clippy::struct_excessive_bools)]
pub struct BridgeSession {
    // MAIN -> PANEL raw framing buffer
    m2p_state: RawState,
    m2p_cmd: u8,
    m2p_expected: usize,
    m2p_received: usize,
    m2p_sum: u8,
    m2p_timeout_ms: u8,
    m2p_buf: [u8; MAX_MAIN_FRAME_WIRE_LEN],

    // PANEL -> MAIN raw framing buffer
    p2m_state: RawState,
    p2m_cmd: u8,
    p2m_expected: usize,
    p2m_received: usize,
    p2m_sum: u8,
    p2m_timeout_ms: u8,
    p2m_buf: [u8; MAX_HEAD_FRAME_WIRE_LEN],

    // Outbound byte rings
    to_panel: ByteRing<1024>,
    to_main: ByteRing<128>,

    // Merged live radio state
    state: RadioState,

    // Stock PANEL shadow state (so bridge injections stay seamlessly aligned)
    panel_online: bool,
    stock_keys: KeyMask,
    stock_af_gain: u8,
    stock_enc3: u8,
    stock_discrete: bool,
    stock_enc1: u8,
    stock_enc2: u8,

    // Bridge-injected overlays & virtual inputs
    injected_keys: KeyMask,
    enc1_offset: u8,
    enc2_offset: u8,
    dirty_injected_controls: bool,
    dirty_injected_encoders: bool,
    toast_override: Option<([u8; 14], [u8; 14])>,
    voltmeter_override_dv: Option<u16>,
}

impl BridgeSession {
    /// Creates a fresh transparent inline bridge.
    pub const fn new() -> Self {
        Self {
            m2p_state: RawState::Idle,
            m2p_cmd: 0,
            m2p_expected: 0,
            m2p_received: 0,
            m2p_sum: 0,
            m2p_timeout_ms: 0,
            m2p_buf: [0u8; MAX_MAIN_FRAME_WIRE_LEN],
            p2m_state: RawState::Idle,
            p2m_cmd: 0,
            p2m_expected: 0,
            p2m_received: 0,
            p2m_sum: 0,
            p2m_timeout_ms: 0,
            p2m_buf: [0u8; MAX_HEAD_FRAME_WIRE_LEN],
            to_panel: ByteRing::new(),
            to_main: ByteRing::new(),
            state: RadioState::new(),
            panel_online: false,
            stock_keys: KeyMask::RELEASED,
            stock_af_gain: 0x80,
            stock_enc3: 0,
            stock_discrete: false,
            stock_enc1: 0,
            stock_enc2: 0,
            injected_keys: KeyMask::RELEASED,
            enc1_offset: 0,
            enc2_offset: 0,
            dirty_injected_controls: false,
            dirty_injected_encoders: false,
            toast_override: None,
            voltmeter_override_dv: None,
        }
    }

    /// Borrows the live [`RadioState`] mirrored from `MAIN → PANEL` traffic.
    pub const fn state(&self) -> &RadioState {
        &self.state
    }

    /// Mutably borrows [`RadioState`] (e.g., for [`RadioState::take_dirty`]).
    pub fn state_mut(&mut self) -> &mut RadioState {
        &mut self.state
    }

    /// Injects or releases a synthetic front-panel key merged (active-low AND) with the stock PANEL.
    pub fn set_injected_key(&mut self, key: Key, pressed: bool) {
        let next = self.injected_keys.with(key, pressed);
        if next != self.injected_keys {
            self.injected_keys = next;
            self.dirty_injected_controls = true;
        }
    }

    /// Injects synthetic main VFO dial steps (`+` = CW / up, `-` = CCW / down) toward MAIN.
    pub fn inject_main_dial(&mut self, delta: i8) {
        if delta != 0 {
            self.enc1_offset = self.enc1_offset.wrapping_add(delta as u8);
            self.dirty_injected_encoders = true;
        }
    }

    /// Injects synthetic `MULTI` knob detents (`+` = CW / increment, polarity handled internally).
    pub fn inject_multi(&mut self, detents: i8) {
        if detents != 0 {
            // Wire enc2 is inverted: negative wire delta = CW (+).
            self.enc2_offset = self.enc2_offset.wrapping_sub(detents as u8);
            self.dirty_injected_encoders = true;
        }
    }

    /// Installs or clears a custom 2×14-char center toast overlay rewritten onto `0x20` frames
    /// sent to the stock PANEL (recomputes checksum automatically).
    pub fn set_toast_override(&mut self, lines: Option<([u8; 14], [u8; 14])>) {
        self.toast_override = lines;
    }

    /// Installs or clears a live supply-voltage override (decivolts, e.g., `138` = `13.8 V`)
    /// written into `0x20` offsets `180..181` (readable by voltmeter-patched PANEL firmware).
    pub fn set_voltmeter_override_dv(&mut self, decivolts: Option<u16>) {
        self.voltmeter_override_dv = decivolts;
    }

    /// Advances inter-byte timeouts and flushes any pending bridge-injected `0xe0`/`0xe1` frames.
    pub fn tick_ms(&mut self, elapsed_ms: u8) {
        if !matches!(self.m2p_state, RawState::Idle) {
            if elapsed_ms >= self.m2p_timeout_ms {
                self.m2p_state = RawState::Idle;
                self.m2p_timeout_ms = 0;
            } else {
                self.m2p_timeout_ms -= elapsed_ms;
            }
        }
        if !matches!(self.p2m_state, RawState::Idle) {
            if elapsed_ms >= self.p2m_timeout_ms {
                self.p2m_state = RawState::Idle;
                self.p2m_timeout_ms = 0;
            } else {
                self.p2m_timeout_ms -= elapsed_ms;
            }
        }
        if self.panel_online && matches!(self.p2m_state, RawState::Idle) {
            if self.dirty_injected_controls {
                self.dirty_injected_controls = false;
                self.enqueue_synthesized_e0();
            } else if self.dirty_injected_encoders {
                self.dirty_injected_encoders = false;
                self.enqueue_synthesized_e1();
            }
        }
    }

    fn merged_key_bytes(&self) -> [u8; 2] {
        let s = self.stock_keys.to_wire_bytes();
        let i = self.injected_keys.to_wire_bytes();
        // Active-low keys: 0 = pressed, so bitwise AND merges presses from either source.
        [s[0] & i[0], (s[1] & i[1]) | 0xe0]
    }

    fn enqueue_synthesized_e0(&mut self) {
        let keys = self.merged_key_bytes();
        let payload = [
            keys[0],
            keys[1],
            self.stock_af_gain,
            self.stock_enc3,
            u8::from(self.stock_discrete),
            0,
        ];
        let mut wire = [0u8; 8];
        wire[0] = head_cmd::CONTROL;
        wire[1..7].copy_from_slice(&payload);
        wire[7] = checksum(head_cmd::CONTROL, &payload);
        self.to_main.push_slice(&wire);
    }

    fn enqueue_synthesized_e1(&mut self) {
        let payload = [
            self.stock_enc1.wrapping_add(self.enc1_offset),
            self.stock_enc2.wrapping_add(self.enc2_offset),
        ];
        let mut wire = [0u8; 4];
        wire[0] = head_cmd::ENCODERS;
        wire[1..3].copy_from_slice(&payload);
        wire[3] = checksum(head_cmd::ENCODERS, &payload);
        self.to_main.push_slice(&wire);
    }

    /// Feeds one byte arriving from `MAIN SCI5` toward the stock PANEL.
    pub fn feed_from_main(&mut self, byte: u8) {
        self.m2p_timeout_ms = 10;
        match self.m2p_state {
            RawState::Idle => {
                if matches!(byte, ACK | NAK | DSP_WRITE_SYNC | DSP_WRITE_BLINK) {
                    self.m2p_timeout_ms = 0;
                    self.to_panel.push(byte);
                    if byte == DSP_WRITE_BLINK {
                        self.state.apply(MainFrame::DspWriteBlink);
                    }
                    return;
                }
                if let Some(len) = main_payload_len(byte) {
                    self.m2p_cmd = byte;
                    self.m2p_expected = len;
                    self.m2p_received = 0;
                    self.m2p_sum = byte;
                    self.m2p_buf[0] = byte;
                    self.m2p_state = RawState::Payload;
                } else {
                    self.m2p_timeout_ms = 0;
                    self.to_panel.push(byte);
                }
            }
            RawState::Payload => {
                self.m2p_buf[1 + self.m2p_received] = byte;
                self.m2p_received += 1;
                self.m2p_sum = self.m2p_sum.wrapping_add(byte);
                if self.m2p_received == self.m2p_expected {
                    self.m2p_state = RawState::Checksum;
                }
            }
            RawState::Checksum => {
                self.m2p_state = RawState::Idle;
                self.m2p_timeout_ms = 0;
                let total = self.m2p_expected + 2;
                if byte == self.m2p_sum {
                    // Apply optional bridge overlays on 0x20 Operating frames.
                    if self.m2p_cmd == main_cmd::OPERATING && self.m2p_expected == 182 {
                        if let Some((l1, l2)) = self.toast_override {
                            // Offset 7 bit 0 = 2-line center toast; offsets 124..152 = lines 1 & 2.
                            self.m2p_buf[1 + 7] |= 0x01;
                            self.m2p_buf[125..=138].copy_from_slice(&l1);
                            self.m2p_buf[139..=152].copy_from_slice(&l2);
                        }
                        if let Some(dv) = self.voltmeter_override_dv {
                            let [hi, lo] = encode_u16_bcd(dv);
                            self.m2p_buf[1 + 180] = hi;
                            self.m2p_buf[1 + 181] = lo;
                        }
                    }
                    let payload = &self.m2p_buf[1..=self.m2p_expected];
                    if let Some(frame) = MainFrame::decode(self.m2p_cmd, payload) {
                        self.state.apply(frame);
                    }
                    self.m2p_buf[total - 1] = checksum(self.m2p_cmd, payload);
                } else {
                    // Forward original bad checksum transparently so PANEL sends NAK if appropriate.
                    self.m2p_buf[total - 1] = byte;
                }
                self.to_panel.push_slice(&self.m2p_buf[..total]);
            }
        }
    }

    /// Feeds one byte arriving from the stock `PANEL SCI4` toward MAIN.
    pub fn feed_from_panel(&mut self, byte: u8) {
        self.p2m_timeout_ms = 5;
        match self.p2m_state {
            RawState::Idle => {
                if matches!(byte, ACK | NAK) {
                    self.p2m_timeout_ms = 0;
                    self.to_main.push(byte);
                    return;
                }
                if let Some(len) = head_payload_len(byte) {
                    self.p2m_cmd = byte;
                    self.p2m_expected = len;
                    self.p2m_received = 0;
                    self.p2m_sum = byte;
                    self.p2m_buf[0] = byte;
                    self.p2m_state = RawState::Payload;
                } else {
                    self.p2m_timeout_ms = 0;
                    self.to_main.push(byte);
                }
            }
            RawState::Payload => {
                self.p2m_buf[1 + self.p2m_received] = byte;
                self.p2m_received += 1;
                self.p2m_sum = self.p2m_sum.wrapping_add(byte);
                if self.p2m_received == self.p2m_expected {
                    self.p2m_state = RawState::Checksum;
                }
            }
            RawState::Checksum => {
                self.p2m_state = RawState::Idle;
                self.p2m_timeout_ms = 0;
                let total = self.p2m_expected + 2;
                if byte == self.p2m_sum {
                    match self.p2m_cmd {
                        head_cmd::READY if self.p2m_expected == 14 => {
                            self.panel_online = true;
                            self.stock_keys =
                                KeyMask::from_wire_bytes(self.p2m_buf[1 + 6], self.p2m_buf[1 + 7]);
                            self.stock_af_gain = self.p2m_buf[1 + 8];
                            self.stock_enc3 = self.p2m_buf[1 + 9];
                            self.stock_discrete = (self.p2m_buf[1 + 10] & 1) != 0;
                            let merged = self.merged_key_bytes();
                            self.p2m_buf[1 + 6] = merged[0];
                            self.p2m_buf[1 + 7] = merged[1];
                        }
                        head_cmd::CONTROL if self.p2m_expected == 6 => {
                            self.panel_online = true;
                            self.stock_keys =
                                KeyMask::from_wire_bytes(self.p2m_buf[1], self.p2m_buf[2]);
                            self.stock_af_gain = self.p2m_buf[3];
                            self.stock_enc3 = self.p2m_buf[4];
                            self.stock_discrete = (self.p2m_buf[5] & 1) != 0;
                            let merged = self.merged_key_bytes();
                            self.p2m_buf[1] = merged[0];
                            self.p2m_buf[2] = merged[1];
                            self.dirty_injected_controls = false;
                        }
                        head_cmd::ENCODERS if self.p2m_expected == 2 => {
                            self.panel_online = true;
                            self.stock_enc1 = self.p2m_buf[1];
                            self.stock_enc2 = self.p2m_buf[2];
                            self.p2m_buf[1] = self.stock_enc1.wrapping_add(self.enc1_offset);
                            self.p2m_buf[2] = self.stock_enc2.wrapping_add(self.enc2_offset);
                            self.dirty_injected_encoders = false;
                        }
                        _ => {}
                    }
                    let payload = &self.p2m_buf[1..=self.p2m_expected];
                    self.p2m_buf[total - 1] = checksum(self.p2m_cmd, payload);
                } else {
                    self.p2m_buf[total - 1] = byte;
                }
                self.to_main.push_slice(&self.p2m_buf[..total]);
            }
        }
    }

    /// Drains queued bytes destined for the stock `PANEL` UART into `out`.
    pub fn drain_to_panel(&mut self, out: &mut [u8]) -> usize {
        self.to_panel.drain_into(out)
    }

    /// Drains queued bytes destined for `MAIN SCI5` into `out`.
    pub fn drain_to_main(&mut self, out: &mut [u8]) -> usize {
        self.to_main.drain_into(out)
    }

    /// Returns `true` if any bytes are queued for the stock PANEL.
    pub const fn has_tx_to_panel(&self) -> bool {
        !self.to_panel.is_empty()
    }

    /// Returns `true` if any bytes are queued for MAIN.
    pub const fn has_tx_to_main(&self) -> bool {
        !self.to_main.is_empty()
    }
}

impl Default for BridgeSession {
    fn default() -> Self {
        Self::new()
    }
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
    use crate::{HeadSession, MockBase, Version};

    fn pump(
        base: &mut MockBase,
        bridge: &mut BridgeSession,
        panel: &mut HeadSession,
        ms: u32,
        mut on_panel_frame: impl FnMut(MainFrame<'_>),
    ) {
        let mut p_tx = [0u8; 32];
        let mut b_out = [0u8; 512];
        let mut ack_out = [0u8; 32];
        for _ in 0..ms {
            while let Some(bytes) = panel.next_tx(&mut p_tx) {
                for &b in bytes {
                    bridge.feed_from_panel(b);
                }
            }
            let n = bridge.drain_to_main(&mut b_out);
            for &b in &b_out[..n] {
                base.feed_byte(b);
            }
            base.tick_1ms();
            while let Some(b) = base.pop_tx_byte() {
                bridge.feed_from_main(b);
            }
            let n = bridge.drain_to_panel(&mut b_out);
            for &b in &b_out[..n] {
                if let Some(frame) = panel.feed_byte(b) {
                    on_panel_frame(frame);
                }
                if panel.has_urgent_tx()
                    && let Some(ack) = panel.next_tx(&mut p_tx)
                {
                    for &ab in ack {
                        bridge.feed_from_panel(ab);
                    }
                    let m = bridge.drain_to_main(&mut ack_out);
                    for &mb in &ack_out[..m] {
                        base.feed_byte(mb);
                    }
                }
            }
            panel.tick_ms(1);
            bridge.tick_ms(1);
        }
    }

    #[test]
    fn bridge_relays_injects_controls_and_rewrites_stock_lcd_toast() {
        let mut base = MockBase::new();
        let mut bridge = BridgeSession::new();
        let mut stock_panel = HeadSession::new(Version::STOCK);

        // 1. Transparent boot through bridge
        pump(&mut base, &mut bridge, &mut stock_panel, 200, |_| {});
        assert!(stock_panel.is_ready());
        assert_eq!(bridge.state().main_freq_hz, Some(14_074_000));
        assert_eq!(base.tx_ack_timeouts(), 0);

        // 2. Bridge injects +5 VFO steps + custom toast overlay onto stock PANEL LCD!
        bridge.inject_main_dial(5);
        bridge.set_toast_override(Some((*b"  ESP32 TAP   ", *b"  13.8V  OK   ")));
        bridge.set_voltmeter_override_dv(Some(139));

        let mut panel_saw_toast = false;
        let mut panel_saw_vdd = None;
        pump(&mut base, &mut bridge, &mut stock_panel, 150, |f| {
            if let MainFrame::Operating(op) = f {
                if op.overlays().center_toast() && op.toast_center_line1() == b"  ESP32 TAP   " {
                    panel_saw_toast = true;
                }
                panel_saw_vdd = op.voltmeter_bcd_decivolts();
            }
        });

        assert_eq!(base.vfo_a_hz(), 14_074_050);
        assert!(panel_saw_toast);
        assert_eq!(panel_saw_vdd, Some(139));
        assert_eq!(base.tx_ack_timeouts(), 0);
    }
}
