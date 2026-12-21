//! Example hardware-agnostic custom FT-891 control head application (`#![no_std]`).
//!
//! Structure your ESP32 project the same way: keep all protocol, display-model, and
//! extra-knob/button logic in a `#![no_std]` library crate so you can run fast unit tests
//! against [`ft891_head::MockBase`] and live integration tests against real stock
//! `MAIN 01-10` via `ft891-radiosim::VirtualBase`, while your ESP32 binary is just a thin
//! UART + GPIO + TFT loop.

#![no_std]

use ft891_cat::{CatCommand, CatMode};
use ft891_head::{HeadSession, Key, MainFrame, OperatingMode, Version};

/// Compact display state ready to hand to a TFT / OLED / LVGL renderer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DisplayModel {
    /// Active VFO frequency in Hz (from `0x20` / `0x70`).
    pub freq_hz: Option<u32>,
    /// Active operating mode (from `0x20` / `0x70`).
    pub mode: Option<OperatingMode>,
    /// Raw S/TX meter reading (`0..=255`).
    pub meter: u8,
    /// Dial lock icon state.
    pub dial_locked: bool,
    /// TX LED active (from `0x31`).
    pub tx_led: bool,
    /// RX/BUSY LED active (from `0x31`).
    pub busy_led: bool,
    /// Startup supply voltage in decivolts (from `0x70`, e.g., `138` = `13.8 V`).
    pub startup_vdd_dv: Option<u16>,
}

impl DisplayModel {
    /// Updates the display model from a decoded [`MainFrame`].
    pub fn apply_frame(&mut self, frame: MainFrame<'_>) {
        match frame {
            MainFrame::StartupMessage(s) => {
                self.startup_vdd_dv = s.banner().voltage_decivolts;
                self.freq_hz = s.base.main_freq_hz();
                self.mode = s.base.main_mode();
            }
            MainFrame::Operating(op) => {
                self.freq_hz = op.main_freq_hz();
                self.mode = op.main_mode();
                self.meter = op.meter_value();
                self.dial_locked = op.dial_locked();
            }
            MainFrame::Leds(leds) => {
                self.tx_led = leds.tx();
                self.busy_led = leds.busy();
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
