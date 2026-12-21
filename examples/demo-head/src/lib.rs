//! Example hardware-agnostic custom FT-891 control head application (`#![no_std]`).
//!
//! Structure your ESP32 project the same way: keep all protocol, display-model, and
//! extra-knob/button logic in a `#![no_std]` library crate so you can run fast unit tests
//! against [`ft891_head::MockBase`] and live integration tests against real stock
//! `MAIN 01-10` via `ft891-radiosim::VirtualBase`, while your ESP32 binary (or host
//! terminal UI in `examples/tui-head`) is just a thin transport + renderer loop.

#![no_std]

use ft891_cat::{CatCommand, CatMode};
use ft891_head::{
    GridLayout, HeadSession, Key, MainFrame, OperatingMode, OperatingScreen, Softkey, TxMeterScale,
    Version,
};

/// Active screen currently shown by MAIN (`0x20`/`0x21`/`0x40`/`0x42`/`0x43`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActiveScreen {
    /// Standard operating screen (`0x20`).
    #[default]
    Operating,
    /// Spectrum scope (`0x21`).
    Scope {
        /// Span width in kHz (`5`, `10`, `20`, `50`, or `100`).
        span_khz: u16,
        /// 151 unsigned spectrum amplitude bins.
        bins: [u8; 151],
    },
    /// Numbered menu list (`0x40`).
    MenuList {
        /// Highlighted row (`0..=3`).
        selected: usize,
        /// `true` when editing the selected value.
        editing: bool,
        /// Four visible rows: `(number[5], title[15], value[10])`.
        rows: [([u8; 5], [u8; 15], [u8; 10]); 4],
    },
    /// Popup button grid (`0x43`).
    FunctionGrid {
        /// Popup layout variant.
        layout: GridLayout,
        /// Highlighted grid slot index.
        selected: u8,
        /// 16-byte header string.
        header: [u8; 16],
        /// Up to 15 grid slot labels (`len`, `chars[5]`, `inverted`).
        slots: [(u8, [u8; 5], bool); 15],
    },
    /// Three-row list or alpha-tag editor (`0x42`).
    TextEdit {
        /// Highlighted row (`0..=2`).
        selected: usize,
        /// `true` = text-edit mode, `false` = 3-row list.
        editing: bool,
        /// 26-byte header.
        header: [u8; 26],
        /// Three 26-byte display rows.
        rows: [[u8; 26]; 3],
    },
}

/// Compact display state ready to hand to a TFT / OLED / LVGL / terminal renderer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)]
pub struct DisplayModel {
    /// Active VFO frequency in Hz (from `0x20` / `0x70`).
    pub freq_hz: Option<u32>,
    /// Sub VFO frequency in Hz.
    pub sub_freq_hz: Option<u32>,
    /// Active operating mode (from `0x20` / `0x70`).
    pub mode: Option<OperatingMode>,
    /// Raw S/TX meter reading (`0..=255`).
    pub meter: u8,
    /// `true` when meter shows TX scale, `false` for RX S-meter.
    pub is_tx_meter: bool,
    /// Active TX meter scale (`PO`, `ALC`, `SWR`, `COMP`, `ID`).
    pub tx_meter_scale: TxMeterScale,
    /// Dial lock icon state.
    pub dial_locked: bool,
    /// TX LED active (from `0x31`).
    pub tx_led: bool,
    /// RX/BUSY LED active (from `0x31`).
    pub busy_led: bool,
    /// Aux/tone/ZIN LED active (from `0x31`).
    pub aux_led: bool,
    /// Startup supply voltage in decivolts (from `0x70`, e.g., `138` = `13.8 V`).
    pub startup_vdd_dv: Option<u16>,
    /// Four bottom softkey slots (`[A]`, `[B]`, `[C]`, `[CLAR]/PG`).
    pub softkeys: [Option<Softkey>; 4],
    /// Currently active MAIN screen.
    pub screen: ActiveScreen,
}

impl Default for DisplayModel {
    fn default() -> Self {
        Self {
            freq_hz: None,
            sub_freq_hz: None,
            mode: None,
            meter: 0,
            is_tx_meter: false,
            tx_meter_scale: TxMeterScale::Po,
            dial_locked: false,
            tx_led: false,
            busy_led: false,
            aux_led: false,
            startup_vdd_dv: None,
            softkeys: [None; 4],
            screen: ActiveScreen::Operating,
        }
    }
}

impl DisplayModel {
    fn apply_base(&mut self, op: OperatingScreen<'_>) {
        self.freq_hz = op.main_freq_hz();
        self.sub_freq_hz = op.sub_freq_hz();
        self.mode = op.main_mode();
        let mm = op.meter_mode();
        self.is_tx_meter = mm.is_tx;
        self.tx_meter_scale = mm.tx_scale;
        self.meter = op.meter_value();
        self.dial_locked = op.dial_locked();
        for (i, slot) in self.softkeys.iter_mut().enumerate() {
            *slot = op.softkey(i);
        }
    }

    /// Updates the display model from a decoded [`MainFrame`].
    pub fn apply_frame(&mut self, frame: MainFrame<'_>) {
        match frame {
            MainFrame::StartupMessage(s) => {
                self.startup_vdd_dv = s.banner().voltage_decivolts;
                self.apply_base(s.base);
                self.screen = ActiveScreen::Operating;
            }
            MainFrame::Operating(op) => {
                self.apply_base(op);
                self.screen = ActiveScreen::Operating;
            }
            MainFrame::Scope(scope) => {
                self.apply_base(scope.base);
                let mut bins = [0u8; 151];
                bins.copy_from_slice(scope.trace_bins());
                for (i, slot) in self.softkeys.iter_mut().enumerate().take(3) {
                    *slot = scope.softkey(i);
                }
                self.screen = ActiveScreen::Scope {
                    span_khz: scope.span().khz(),
                    bins,
                };
            }
            MainFrame::MenuList(menu) => {
                self.apply_base(menu.base);
                let mut rows = [([b' '; 5], [b' '; 15], [b' '; 10]); 4];
                for (i, row_out) in rows.iter_mut().enumerate() {
                    if let Some(r) = menu.row(i) {
                        row_out.0.copy_from_slice(r.number());
                        row_out.1.copy_from_slice(r.title());
                        row_out.2.copy_from_slice(r.value());
                    }
                }
                self.screen = ActiveScreen::MenuList {
                    selected: menu.selected_row(),
                    editing: menu.invert_selected(),
                    rows,
                };
            }
            MainFrame::FunctionGrid(grid) => {
                self.apply_base(grid.base);
                let mut header = [b' '; 16];
                header.copy_from_slice(grid.header());
                let mut slots = [(0u8, [b' '; 5], false); 15];
                for (i, slot_out) in slots.iter_mut().enumerate() {
                    if let Some(s) = grid.slot(i) {
                        *slot_out = (s.len() as u8, s.chars, s.inverted());
                    }
                }
                self.screen = ActiveScreen::FunctionGrid {
                    layout: grid.layout(),
                    selected: grid.selected_index(),
                    header,
                    slots,
                };
            }
            MainFrame::TextEdit(te) => {
                self.apply_base(te.base);
                let mut header = [b' '; 26];
                header.copy_from_slice(te.header());
                let mut rows = [[b' '; 26]; 3];
                for (i, row_out) in rows.iter_mut().enumerate() {
                    if let Some(r) = te.row(i) {
                        row_out.copy_from_slice(&r[..26]);
                    }
                }
                self.screen = ActiveScreen::TextEdit {
                    selected: te.selected_row(),
                    editing: te.is_text_edit_mode(),
                    header,
                    rows,
                };
            }
            MainFrame::Leds(leds) => {
                self.tx_led = leds.tx();
                self.busy_led = leds.busy();
                self.aux_led = leds.aux();
            }
            _ => {}
        }
    }
}

/// Hardware-agnostic custom control head combining `ft891-head` (panel UART) with
/// Tier-2 `ft891-cat` commands for extra physical knobs and preset buttons.
pub struct DemoHeadApp {
    /// Panel UART protocol session (`115,200 8N2`).
    pub session: HeadSession,
    /// Current decoded display model for your screen renderer.
    pub display: DisplayModel,
    cat_tx_buf: [u8; 64],
    cat_tx_len: usize,
}

impl DemoHeadApp {
    /// Creates a new head reporting custom BCD version `90-01` (`18-03 LCD VERSION`).
    pub fn new() -> Self {
        let ver = Version::from_decimal(90, 1).unwrap_or(Version::STOCK);
        Self {
            session: HeadSession::new(ver),
            display: DisplayModel::default(),
            cat_tx_buf: [0; 64],
            cat_tx_len: 0,
        }
    }

    /// Handles a decoded [`MainFrame`] arriving from MAIN `SCI5`.
    pub fn on_main_frame(&mut self, frame: MainFrame<'_>) {
        self.display.apply_frame(frame);
    }

    /// Stock front-panel button event (carried over `0xe0`).
    pub fn on_panel_key(&mut self, key: Key, pressed: bool) {
        self.session.set_key(key, pressed);
    }

    /// Main VFO encoder event (`+` = CW / up, carried over `0xe1`).
    pub fn on_vfo_encoder(&mut self, delta: i32) {
        self.session.turn_main_dial(delta);
    }

    /// `MULTI` encoder event (`+` = CW / increment, polarity inverted internally).
    pub fn on_multi_encoder(&mut self, detents: i32) {
        self.session.turn_multi(detents);
    }

    /// AF-gain knob / slider (`0..=255`, carried over `0xe0`).
    pub fn on_af_gain(&mut self, val: u8) {
        self.session.set_af_gain(val);
    }

    /// Example **extra physical button** not present on the stock head:
    /// one-touch "20 m POTA SSB" preset (`14.250 MHz`, `USB`, `50 W`) via Tier-2 CAT.
    pub fn press_20m_pota_preset(&mut self) {
        self.queue_cat(CatCommand::SetVfoA(14_250_000));
        self.queue_cat(CatCommand::SetMode(CatMode::Usb));
        self.queue_cat(CatCommand::SetPower(50));
    }

    /// Example **extra physical knob** for direct TX RF power (`5..=100` W) via Tier-2 CAT.
    pub fn set_tx_power_watts(&mut self, watts: u8) {
        self.queue_cat(CatCommand::SetPower(watts.clamp(5, 100)));
    }

    fn queue_cat(&mut self, cmd: CatCommand<'_>) {
        let mut tmp = [0u8; 32];
        if let Some(bytes) = cmd.encode(&mut tmp)
            && self.cat_tx_len + bytes.len() <= self.cat_tx_buf.len()
        {
            self.cat_tx_buf[self.cat_tx_len..self.cat_tx_len + bytes.len()].copy_from_slice(bytes);
            self.cat_tx_len += bytes.len();
        }
    }

    /// Drains any queued Tier-2 CAT bytes into `out` to write to the rear CAT UART.
    pub fn take_cat_tx<'a>(&mut self, out: &'a mut [u8]) -> &'a [u8] {
        let n = self.cat_tx_len.min(out.len());
        out[..n].copy_from_slice(&self.cat_tx_buf[..n]);
        self.cat_tx_buf.copy_within(n..self.cat_tx_len, 0);
        self.cat_tx_len -= n;
        &out[..n]
    }
}

impl Default for DemoHeadApp {
    fn default() -> Self {
        Self::new()
    }
}
