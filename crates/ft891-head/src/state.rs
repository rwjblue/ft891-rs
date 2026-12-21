//! Stateful `#![no_std]` display model with per-region [`DirtyFlags`] for SPI TFT / OLED / LVGL heads.
//!
//! [`RadioState`] merges every [`MainFrame`] emitted by MAIN (`0x20`, `0x21`, `0x31`,
//! `0x40`, `0x42`, `0x43`, `0x70`, `0x71`, `0x72`, `0x74`, `0x76`, and unframed `0x5a`/`0x55`)
//! into a single zero-allocation snapshot and raises fine-grained [`DirtyFlags`] so an
//! embedded renderer only redraws the widgets that actually changed.

use crate::rx::{
    Badge, DspPopup, GridLayout, GridSlot, LedState, MainFrame, MeterMode, OperatingMode,
    OperatingScreen, OverlayFlags, PeakHold, ScopeSpan, Softkey, TxMeterScale,
};

/// Fine-grained bitmask of display regions modified by [`RadioState::apply`].
///
/// Embedded SPI TFT / OLED renderers can call [`RadioState::take_dirty`] once per frame
/// and redraw only the dirty widgets (e.g., update just the S-meter bar without repainting
/// the large VFO frequency digits).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DirtyFlags(u16);

impl DirtyFlags {
    /// No regions changed.
    pub const EMPTY: Self = Self(0);
    /// Main or sub VFO frequency, alpha tag, memory channel, or VFO/MEM kind changed.
    pub const FREQ: Self = Self(1 << 0);
    /// Main or sub operating mode or VFO-A/B main selector changed.
    pub const MODE: Self = Self(1 << 1);
    /// S-meter / TX meter mode or bar value changed.
    pub const METER: Self = Self(1 << 2);
    /// `0x21` spectrum scope trace bins, span, markers, or baseline offset changed.
    pub const SCOPE: Self = Self(1 << 3);
    /// `0x31` / `0x76` RGB status LEDs changed.
    pub const LEDS: Self = Self(1 << 4);
    /// Left/right side badges or dial `LOCK` icon changed.
    pub const BADGES: Self = Self(1 << 5);
    /// Bottom softkey strip changed.
    pub const SOFTKEYS: Self = Self(1 << 6);
    /// Overlays (QMB, DSP/SQL popup, or toast banners) changed.
    pub const OVERLAYS: Self = Self(1 << 7);
    /// Active screen kind or non-operating screen body (menu, grid, list/edit, version, ADJ, test, write) changed.
    pub const SCREEN: Self = Self(1 << 8);
    /// Contrast or backlight/key PWM brightness levels changed.
    pub const BRIGHTNESS: Self = Self(1 << 9);
    /// Startup banner, registered name, or supply voltage (`VDD`) changed.
    pub const STARTUP: Self = Self(1 << 10);
    /// All regions marked dirty (useful on initial screen paint).
    pub const ALL: Self = Self((1 << 11) - 1);

    /// Returns `true` if no dirty bits are set.
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Returns `true` if any dirty bit is set.
    pub const fn any(self) -> bool {
        self.0 != 0
    }

    /// Returns `true` if all bits in `mask` are set.
    pub const fn contains(self, mask: Self) -> bool {
        (self.0 & mask.0) == mask.0
    }

    /// Returns `true` if any bit in `mask` is set.
    pub const fn intersects(self, mask: Self) -> bool {
        (self.0 & mask.0) != 0
    }

    /// Bitwise union of two flag sets.
    #[must_use]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// Inserts `other` into `self`.
    pub fn insert(&mut self, other: Self) {
        self.0 |= other.0;
    }

    /// Raw bitmask value.
    pub const fn bits(self) -> u16 {
        self.0
    }
}

/// Owned copy of one `0x40` numbered menu row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MenuRowBuf {
    /// 5-char menu number (e.g., `07-11`).
    pub number: [u8; 5],
    /// 10-char menu group name.
    pub group: [u8; 10],
    /// 15-char item title.
    pub title: [u8; 15],
    /// 10-char live value string.
    pub value: [u8; 10],
}

impl Default for MenuRowBuf {
    fn default() -> Self {
        Self {
            number: [b' '; 5],
            group: [b' '; 10],
            title: [b' '; 15],
            value: [b' '; 10],
        }
    }
}

/// Owned copy of one `0x72` Service Alignment `ADJ` row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuickRowBuf {
    /// 5-char left column.
    pub col0: [u8; 5],
    /// 17-char center label column.
    pub col1: [u8; 17],
    /// 3-char right value column.
    pub col2: [u8; 3],
}

impl Default for QuickRowBuf {
    fn default() -> Self {
        Self {
            col0: [b' '; 5],
            col1: [b' '; 17],
            col2: [b' '; 3],
        }
    }
}

/// Active screen currently displayed by MAIN.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum ScreenView {
    /// Standard `0x20` operating screen.
    #[default]
    Operating,
    /// `0x21` spectrum scope screen.
    Scope {
        /// Vertical baseline offset (`0`, `1`, or `2`).
        level_offset: u8,
        /// Frequency span (`5`, `10`, `20`, `50`, or `100` kHz).
        span: ScopeSpan,
        /// RX marker frequency word.
        rx_freq: u32,
        /// TX marker frequency word.
        tx_freq: u32,
        /// Scope center frequency word.
        center_freq: u32,
        /// 151 unsigned spectrum amplitude bins.
        bins: [u8; 151],
    },
    /// `0x40` numbered menu list (4 visible rows).
    MenuList {
        /// Highlighted row index (`0..=3`).
        selected_row: usize,
        /// `true` when editing the highlighted row's value.
        editing: bool,
        /// Four visible menu rows.
        rows: [MenuRowBuf; 4],
    },
    /// `0x42` dual-mode 3-row memory/QMB list or 2-line alpha-tag editor.
    TextEdit {
        /// Cursor position (`0..=49`) in edit mode.
        cursor_pos: u8,
        /// Highlighted row (`0..=2`) in 3-row list mode.
        selected_row: usize,
        /// `true` = alpha-tag editor, `false` = 3-row list.
        editing: bool,
        /// Cursor blink flag.
        blink_cursor: bool,
        /// 26-char header.
        header: [u8; 26],
        /// Three 50-byte rows.
        rows: [[u8; 50]; 3],
    },
    /// `0x43` popup icon/button grid (`F-LIST`, Band, Mode, Meter, AGC, Factory Reset).
    FunctionGrid {
        /// Layout variant.
        layout: GridLayout,
        /// Highlighted cursor index.
        selected_index: u8,
        /// 16-char header.
        header: [u8; 16],
        /// Up to 15 grid button slots.
        slots: [GridSlot; 15],
    },
    /// `0x71` four-line Version Info screen.
    VersionInfo {
        /// 17-char header.
        header: [u8; 17],
        /// Three 20-char lines.
        lines: [[u8; 20]; 3],
    },
    /// `0x72` Service Alignment Mode `ADJ` two-row screen.
    ServiceAdj {
        /// Highlighted row (`0` or `1`).
        selected_row: usize,
        /// `true` when editing the highlighted row.
        editing: bool,
        /// Two quick-adjustment rows.
        rows: [QuickRowBuf; 2],
    },
    /// `0x74` hardware LCD/LED test (`false` = all black/off, `true` = all white/on).
    TestMode(bool),
    /// `0x76` firmware `WRITE MODE` screen.
    WriteMode,
    /// Unframed `0x5a 0x5a` / `0x55` `DSP WRITE MODE` screen.
    DspWriteMode {
        /// `true` after `0x55` blink command arrives.
        blinking: bool,
    },
}

/// Complete `#![no_std]` merged radio display state maintained across all MAIN frames.
#[derive(Debug, Clone, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)]
pub struct RadioState {
    /// `0` = blank, `1` = VFO, `>= 2` = memory channel box.
    pub vfo_mem_kind: u8,
    /// Active main VFO frequency in Hz.
    pub main_freq_hz: Option<u32>,
    /// Sub VFO frequency in Hz.
    pub sub_freq_hz: Option<u32>,
    /// Active main VFO operating mode.
    pub main_mode: Option<OperatingMode>,
    /// Sub VFO operating mode.
    pub sub_mode: Option<OperatingMode>,
    /// `true` when VFO-B is currently the main VFO.
    pub vfo_b_is_main: bool,
    /// `true` when the main area shows [`Self::alpha_tag`] instead of frequency.
    pub main_shows_alpha_tag: bool,
    /// 12-char ASCII alpha tag.
    pub alpha_tag: [u8; 12],
    /// 3-char memory channel number.
    pub mem_channel: [u8; 3],
    /// 15-char sub-row text (e.g., clarifier offset).
    pub sub_text: [u8; 15],
    /// Meter peak-hold, RX/TX selector, and active TX scale.
    pub meter_mode: MeterMode,
    /// Raw meter bar value (`0..=255`).
    pub meter_value: u8,
    /// Three-channel RGB status LEDs from `0x31` / `0x76`.
    pub leds: LedState,
    /// Dial `LOCK` icon state.
    pub dial_locked: bool,
    /// LCD contrast level (`1..=15`).
    pub contrast: u8,
    /// Illumination PWM channel 3 (`1..=15`).
    pub pwm_ch3: u8,
    /// Illumination TMR0 PWM (`1..=15`).
    pub pwm_tmr0: u8,
    /// Illumination TMR1 PWM (`1..=15`).
    pub pwm_tmr1: u8,
    /// Left side badges `L0..L4`.
    pub left_badges: [Badge; 5],
    /// Right side badges `R0..R4`.
    pub right_badges: [Badge; 5],
    /// Bottom softkeys (`[A]`, `[B]`, `[C]`, `[CLAR]/PG`).
    pub softkeys: [Softkey; 4],
    /// Overlay visibility flags.
    pub overlays: OverlayFlags,
    /// Active DSP/SQL popup when `overlays.dsp_popup()` is set.
    pub dsp_popup: Option<DspPopup>,
    /// Active QMB overlay index (`0..=5`) when `overlays.qmb()` is set.
    pub qmb_index: Option<u8>,
    /// Two-line 14-char center toast text.
    pub toast_center: [[u8; 14]; 2],
    /// 10-char top-center alert banner.
    pub toast_top_center: [u8; 10],
    /// 6-char top-right alert banner.
    pub toast_top_right: [u8; 6],
    /// Startup DC supply voltage in decivolts from `0x70` (e.g., `138` = `13.8 V`).
    pub startup_vdd_dv: Option<u16>,
    /// Live DC supply voltage in decivolts from `0x20` patch slot `180..181`, if present.
    pub live_vdd_dv: Option<u16>,
    /// 10-char registered callsign/name from `0x70`.
    pub registered_name: [u8; 10],
    /// Startup splash hold duration in seconds from `0x70`.
    pub startup_hold_seconds: u8,
    /// Active screen body (`Operating`, `Scope`, `MenuList`, `FunctionGrid`, `TextEdit`, etc.).
    pub screen: ScreenView,
    dirty: DirtyFlags,
}

impl RadioState {
    /// Creates a blank initial state with [`DirtyFlags::ALL`] set for the first render pass.
    pub const fn new() -> Self {
        const EMPTY_BADGE: Badge = Badge {
            flags: 0,
            text: [b' '; 3],
        };
        const EMPTY_SOFTKEY: Softkey = Softkey {
            attr: 0,
            chars: [b' '; 5],
        };
        Self {
            vfo_mem_kind: 0,
            main_freq_hz: None,
            sub_freq_hz: None,
            main_mode: None,
            sub_mode: None,
            vfo_b_is_main: false,
            main_shows_alpha_tag: false,
            alpha_tag: [b' '; 12],
            mem_channel: [b' '; 3],
            sub_text: [b' '; 15],
            meter_mode: MeterMode {
                peak_hold: PeakHold::Off,
                is_tx: false,
                tx_scale: TxMeterScale::Po,
            },
            meter_value: 0,
            leds: LedState(0),
            dial_locked: false,
            contrast: 8,
            pwm_ch3: 8,
            pwm_tmr0: 8,
            pwm_tmr1: 8,
            left_badges: [EMPTY_BADGE; 5],
            right_badges: [EMPTY_BADGE; 5],
            softkeys: [EMPTY_SOFTKEY; 4],
            overlays: OverlayFlags(0),
            dsp_popup: None,
            qmb_index: None,
            toast_center: [[b' '; 14]; 2],
            toast_top_center: [b' '; 10],
            toast_top_right: [b' '; 6],
            startup_vdd_dv: None,
            live_vdd_dv: None,
            registered_name: [b' '; 10],
            startup_hold_seconds: 0,
            screen: ScreenView::Operating,
            dirty: DirtyFlags::ALL,
        }
    }

    /// Returns the accumulated dirty flags without clearing them.
    pub const fn dirty(&self) -> DirtyFlags {
        self.dirty
    }

    /// Returns the accumulated dirty flags and clears them to [`DirtyFlags::EMPTY`].
    pub fn take_dirty(&mut self) -> DirtyFlags {
        let out = self.dirty;
        self.dirty = DirtyFlags::EMPTY;
        out
    }

    /// Marks specific regions dirty (e.g., after waking a display from sleep).
    pub fn mark_dirty(&mut self, flags: DirtyFlags) {
        self.dirty.insert(flags);
    }

    /// Returns the best available DC supply voltage in decivolts (`live_vdd_dv` if a
    /// voltmeter patch is active, otherwise `startup_vdd_dv` from `0x70`).
    pub const fn vdd_decivolts(&self) -> Option<u16> {
        match self.live_vdd_dv {
            Some(v) => Some(v),
            None => self.startup_vdd_dv,
        }
    }

    #[allow(clippy::too_many_lines)]
    fn apply_base(&mut self, op: OperatingScreen<'_>) -> DirtyFlags {
        let mut changed = DirtyFlags::EMPTY;

        let vfo_kind = op.vfo_mem_kind();
        let main_freq = op.main_freq_hz();
        let sub_freq = op.sub_freq_hz();
        let shows_alpha = op.main_shows_alpha_tag();
        if self.vfo_mem_kind != vfo_kind
            || self.main_freq_hz != main_freq
            || self.sub_freq_hz != sub_freq
            || self.main_shows_alpha_tag != shows_alpha
            || self.alpha_tag != op.alpha_tag()
            || self.mem_channel != op.mem_channel_text()
            || self.sub_text != op.sub_text_line()
        {
            self.vfo_mem_kind = vfo_kind;
            self.main_freq_hz = main_freq;
            self.sub_freq_hz = sub_freq;
            self.main_shows_alpha_tag = shows_alpha;
            self.alpha_tag.copy_from_slice(op.alpha_tag());
            self.mem_channel.copy_from_slice(op.mem_channel_text());
            self.sub_text.copy_from_slice(op.sub_text_line());
            changed.insert(DirtyFlags::FREQ);
        }

        let main_mode = op.main_mode();
        let sub_mode = op.sub_mode();
        let vfo_b_main = op.vfo_b_is_main();
        if self.main_mode != main_mode
            || self.sub_mode != sub_mode
            || self.vfo_b_is_main != vfo_b_main
        {
            self.main_mode = main_mode;
            self.sub_mode = sub_mode;
            self.vfo_b_is_main = vfo_b_main;
            changed.insert(DirtyFlags::MODE);
        }

        let meter_mode = op.meter_mode();
        let meter_value = op.meter_value();
        if self.meter_mode != meter_mode || self.meter_value != meter_value {
            self.meter_mode = meter_mode;
            self.meter_value = meter_value;
            changed.insert(DirtyFlags::METER);
        }

        let contrast = op.contrast_level();
        let pwm_ch3 = op.pwm_ch3_level();
        let pwm_tmr0 = op.pwm_tmr0_level();
        let pwm_tmr1 = op.pwm_tmr1_level();
        if self.contrast != contrast
            || self.pwm_ch3 != pwm_ch3
            || self.pwm_tmr0 != pwm_tmr0
            || self.pwm_tmr1 != pwm_tmr1
        {
            self.contrast = contrast;
            self.pwm_ch3 = pwm_ch3;
            self.pwm_tmr0 = pwm_tmr0;
            self.pwm_tmr1 = pwm_tmr1;
            changed.insert(DirtyFlags::BRIGHTNESS);
        }

        let mut badges_changed = self.dial_locked != op.dial_locked();
        self.dial_locked = op.dial_locked();
        for i in 0..5 {
            if let Some(b) = op.left_badge(i)
                && self.left_badges[i] != b
            {
                self.left_badges[i] = b;
                badges_changed = true;
            }
            if let Some(b) = op.right_badge(i)
                && self.right_badges[i] != b
            {
                self.right_badges[i] = b;
                badges_changed = true;
            }
        }
        if badges_changed {
            changed.insert(DirtyFlags::BADGES);
        }

        let mut sk_changed = false;
        for (i, slot) in self.softkeys.iter_mut().enumerate() {
            if let Some(sk) = op.softkey(i)
                && *slot != sk
            {
                *slot = sk;
                sk_changed = true;
            }
        }
        if sk_changed {
            changed.insert(DirtyFlags::SOFTKEYS);
        }

        let overlays = op.overlays();
        let dsp_popup = op.dsp_popup();
        let qmb_index = op.qmb_index();
        if self.overlays != overlays
            || self.dsp_popup != dsp_popup
            || self.qmb_index != qmb_index
            || self.toast_center[0] != op.toast_center_line1()
            || self.toast_center[1] != op.toast_center_line2()
            || self.toast_top_center != op.toast_top_center()
            || self.toast_top_right != op.toast_top_right()
        {
            self.overlays = overlays;
            self.dsp_popup = dsp_popup;
            self.qmb_index = qmb_index;
            self.toast_center[0].copy_from_slice(op.toast_center_line1());
            self.toast_center[1].copy_from_slice(op.toast_center_line2());
            self.toast_top_center.copy_from_slice(op.toast_top_center());
            self.toast_top_right.copy_from_slice(op.toast_top_right());
            changed.insert(DirtyFlags::OVERLAYS);
        }

        let live_vdd = op.voltmeter_bcd_decivolts();
        if self.live_vdd_dv != live_vdd {
            self.live_vdd_dv = live_vdd;
            changed.insert(DirtyFlags::STARTUP);
        }

        changed
    }

    fn set_screen(&mut self, next: ScreenView, flag: DirtyFlags) -> DirtyFlags {
        if self.screen == next {
            DirtyFlags::EMPTY
        } else {
            self.screen = next;
            flag
        }
    }

    /// Merges one decoded [`MainFrame`] into `self`, returning the [`DirtyFlags`] raised
    /// by this frame (and accumulating them into [`Self::dirty`]).
    #[allow(clippy::too_many_lines)]
    pub fn apply(&mut self, frame: MainFrame<'_>) -> DirtyFlags {
        let mut changed = DirtyFlags::EMPTY;
        match frame {
            MainFrame::Operating(op) => {
                changed.insert(self.apply_base(op));
                changed.insert(self.set_screen(ScreenView::Operating, DirtyFlags::SCREEN));
            }
            MainFrame::Scope(scope) => {
                changed.insert(self.apply_base(scope.base));
                for (i, slot) in self.softkeys.iter_mut().enumerate().take(3) {
                    if let Some(sk) = scope.softkey(i)
                        && *slot != sk
                    {
                        *slot = sk;
                        changed.insert(DirtyFlags::SOFTKEYS);
                    }
                }
                let mut bins = [0u8; 151];
                bins.copy_from_slice(scope.trace_bins());
                let next = ScreenView::Scope {
                    level_offset: scope.level_offset(),
                    span: scope.span(),
                    rx_freq: scope.rx_freq(),
                    tx_freq: scope.tx_freq(),
                    center_freq: scope.center_freq(),
                    bins,
                };
                let was_scope = matches!(self.screen, ScreenView::Scope { .. });
                if self.screen != next {
                    self.screen = next;
                    changed.insert(DirtyFlags::SCOPE);
                    if !was_scope {
                        changed.insert(DirtyFlags::SCREEN);
                    }
                }
            }
            MainFrame::Leds(leds) => {
                if self.leds != leds {
                    self.leds = leds;
                    changed.insert(DirtyFlags::LEDS);
                }
            }
            MainFrame::MenuList(menu) => {
                changed.insert(self.apply_base(menu.base));
                let mut rows = [MenuRowBuf::default(); 4];
                for (i, slot) in rows.iter_mut().enumerate() {
                    if let Some(r) = menu.row(i) {
                        slot.number.copy_from_slice(r.number());
                        slot.group.copy_from_slice(r.group());
                        slot.title.copy_from_slice(r.title());
                        slot.value.copy_from_slice(r.value());
                    }
                }
                changed.insert(self.set_screen(
                    ScreenView::MenuList {
                        selected_row: menu.selected_row(),
                        editing: menu.invert_selected(),
                        rows,
                    },
                    DirtyFlags::SCREEN,
                ));
            }
            MainFrame::TextEdit(te) => {
                changed.insert(self.apply_base(te.base));
                for (i, slot) in self.softkeys.iter_mut().enumerate().take(3) {
                    if let Some(sk) = te.softkey(i)
                        && *slot != sk
                    {
                        *slot = sk;
                        changed.insert(DirtyFlags::SOFTKEYS);
                    }
                }
                let mut header = [b' '; 26];
                header.copy_from_slice(te.header());
                let mut rows = [[b' '; 50]; 3];
                for (i, row_out) in rows.iter_mut().enumerate() {
                    if let Some(r) = te.row(i) {
                        row_out.copy_from_slice(r);
                    }
                }
                changed.insert(self.set_screen(
                    ScreenView::TextEdit {
                        cursor_pos: te.cursor_pos(),
                        selected_row: te.selected_row(),
                        editing: te.is_text_edit_mode(),
                        blink_cursor: te.blink_cursor(),
                        header,
                        rows,
                    },
                    DirtyFlags::SCREEN,
                ));
            }
            MainFrame::FunctionGrid(grid) => {
                changed.insert(self.apply_base(grid.base));
                let mut header = [b' '; 16];
                header.copy_from_slice(grid.header());
                let mut slots = [GridSlot {
                    attr: 0,
                    chars: [b' '; 5],
                }; 15];
                for (i, slot_out) in slots.iter_mut().enumerate() {
                    if let Some(s) = grid.slot(i) {
                        *slot_out = s;
                    }
                }
                changed.insert(self.set_screen(
                    ScreenView::FunctionGrid {
                        layout: grid.layout(),
                        selected_index: grid.selected_index(),
                        header,
                        slots,
                    },
                    DirtyFlags::SCREEN,
                ));
            }
            MainFrame::StartupMessage(startup) => {
                changed.insert(self.apply_base(startup.base));
                let banner = startup.banner();
                if self.startup_vdd_dv != banner.voltage_decivolts
                    || self.startup_hold_seconds != banner.hold_seconds
                    || self.registered_name != banner.name
                {
                    self.startup_vdd_dv = banner.voltage_decivolts;
                    self.startup_hold_seconds = banner.hold_seconds;
                    self.registered_name.copy_from_slice(banner.name);
                    changed.insert(DirtyFlags::STARTUP);
                }
                changed.insert(self.set_screen(ScreenView::Operating, DirtyFlags::SCREEN));
            }
            MainFrame::VersionInfo(ver) => {
                let mut header = [b' '; 17];
                header.copy_from_slice(ver.header());
                let mut lines = [[b' '; 20]; 3];
                for (i, line_out) in lines.iter_mut().enumerate() {
                    if let Some(l) = ver.line(i) {
                        line_out.copy_from_slice(l);
                    }
                }
                changed.insert(self.set_screen(
                    ScreenView::VersionInfo { header, lines },
                    DirtyFlags::SCREEN,
                ));
            }
            MainFrame::ServiceAdj(adj) => {
                changed.insert(self.apply_base(adj.base));
                let mut rows = [QuickRowBuf::default(); 2];
                for (i, slot) in rows.iter_mut().enumerate() {
                    if let Some(r) = adj.row(i) {
                        slot.col0.copy_from_slice(r.col0());
                        slot.col1.copy_from_slice(r.col1());
                        slot.col2.copy_from_slice(r.col2());
                    }
                }
                changed.insert(self.set_screen(
                    ScreenView::ServiceAdj {
                        selected_row: adj.selected_row(),
                        editing: adj.invert_selected(),
                        rows,
                    },
                    DirtyFlags::SCREEN,
                ));
            }
            MainFrame::TestMode(white) => {
                changed.insert(self.set_screen(ScreenView::TestMode(white), DirtyFlags::SCREEN));
            }
            MainFrame::WriteMode(leds) => {
                if self.leds != leds {
                    self.leds = leds;
                    changed.insert(DirtyFlags::LEDS);
                }
                changed.insert(self.set_screen(ScreenView::WriteMode, DirtyFlags::SCREEN));
            }
            MainFrame::DspWriteMode => {
                changed.insert(self.set_screen(
                    ScreenView::DspWriteMode { blinking: false },
                    DirtyFlags::SCREEN,
                ));
            }
            MainFrame::DspWriteBlink => {
                changed.insert(self.set_screen(
                    ScreenView::DspWriteMode { blinking: true },
                    DirtyFlags::SCREEN,
                ));
            }
        }
        self.dirty.insert(changed);
        changed
    }
}

impl Default for RadioState {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{HeadSession, MockBase, Version};

    #[test]
    fn dirty_flags_track_partial_updates_without_redundant_redraws() {
        let mut base = MockBase::new();
        let mut head = HeadSession::new(Version::STOCK);
        let mut state = RadioState::new();

        assert_eq!(state.take_dirty(), DirtyFlags::ALL);
        assert!(state.dirty().is_empty());

        base.step_with_head(200, &mut head, |f| {
            state.apply(f);
        });
        let initial = state.take_dirty();
        assert!(initial.contains(DirtyFlags::FREQ));
        assert!(initial.contains(DirtyFlags::MODE));
        assert!(initial.contains(DirtyFlags::STARTUP));
        assert_eq!(state.main_freq_hz, Some(14_074_000));
        assert_eq!(state.vdd_decivolts(), Some(138));

        // Meter-only update should only dirty METER, not FREQ or MODE or SCREEN.
        base.set_meter_value(128);
        base.step_with_head(100, &mut head, |f| {
            state.apply(f);
        });
        let meter_only = state.take_dirty();
        assert_eq!(meter_only, DirtyFlags::METER);
        assert_eq!(state.meter_value, 128);

        // LED-only update should only dirty LEDS.
        base.set_busy(true);
        base.step_with_head(30, &mut head, |f| {
            state.apply(f);
        });
        let led_only = state.take_dirty();
        assert_eq!(led_only, DirtyFlags::LEDS);
        assert!(state.leds.busy());
    }
}
