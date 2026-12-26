//! Self-contained pure-Rust test harness wrapping [`ft891_sim_core`] for testing
//! FT-891 heads and CAT clients against stock `MAIN 01-10`.
//!
//! `ft891-radiosim` lets downstream custom control heads (`ft891-head`) and CAT clients
//! (`ft891-cat`) run automated integration tests directly against a user-supplied stock
//! FT-891 `MAIN 01-10` firmware image (`.bin` or `.SFL`) — with **no** sibling
//! `ft-891-firmware-study` checkout required.
//!
//! # Example
//!
//! ```no_run
//! use ft891_head::{HeadSession, MainFrame, Version};
//! use ft891_radiosim::VirtualBase;
//!
//! let Some(mut base) = VirtualBase::from_default_env().unwrap() else {
//!     return; // skips cleanly in CI when FT891_MAIN_BIN is unset
//! };
//! let mut head = HeadSession::new(Version::STOCK);
//! let mut last_freq = None;
//! base.step_with_head(5_000, &mut head, |frame| {
//!     if let MainFrame::Operating(op) = frame {
//!         last_freq = op.main_freq_hz();
//!     }
//! }).unwrap();
//! assert!(head.is_ready());
//! assert!(last_freq.is_some());
//! ```

pub mod sfl;

use std::env;
use std::fmt;
use std::fs;
use std::path::Path;

use ft891_cat::CatCommand;
use ft891_head::{HeadSession, MainFrame};
use ft891_sim_core::board::{Board, IO_BASE, KeyId};

pub use sfl::{FLASH_SIZE, decode_firmware_bytes, decode_sfl};

/// Default environment variable checked by [`VirtualBase::from_default_env`].
pub const DEFAULT_MAIN_BIN_ENV: &str = "FT891_MAIN_BIN";

/// Error returned when creating or stepping a [`VirtualBase`].
#[derive(Debug)]
pub enum SimError {
    /// Failed to read a firmware file from disk.
    Io(std::io::Error),
    /// Firmware bytes were neither a valid 393,216-byte `.bin` nor a valid `.SFL`.
    InvalidFirmware(&'static str),
    /// Internal allocation failed when creating the simulator board.
    AllocationFailed,
    /// The simulated MAIN H8SX CPU faulted during execution.
    CpuFault,
    /// CAT command failed to encode or reply was not valid ASCII.
    InvalidCat(&'static str),
}

impl fmt::Display for SimError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::InvalidFirmware(msg) => write!(f, "invalid MAIN firmware: {msg}"),
            Self::AllocationFailed => f.write_str("failed to allocate RadioSim board"),
            Self::CpuFault => f.write_str("MAIN H8SX CPU faulted in RadioSim"),
            Self::InvalidCat(msg) => write!(f, "CAT error: {msg}"),
        }
    }
}

impl std::error::Error for SimError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<std::io::Error> for SimError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

/// Virtual analog meter inputs passed to [`VirtualBase::set_meters`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Meters {
    /// RX S-meter raw DSP reading (`0..=255`).
    pub smeter_raw: u8,
    /// DC supply voltage ADC reading (`0..=255`; `0x8a` / `138` ≈ `13.8 V` with default calibration).
    pub vdd_adc: u8,
    /// Forward RF power ADC reading (`0..=255`).
    pub fwd_power_adc: u8,
    /// Reflected RF power ADC reading (`0..=255`).
    pub rev_power_adc: u8,
    /// ALC ADC reading (`0..=255`).
    pub alc_adc: u8,
    /// PA drain current `ID` ADC reading (`0..=255`).
    pub id_adc: u8,
    /// TX speech processor `COMP` DSP reading (`0..=255`).
    pub tx_comp_raw: u8,
}

impl Default for Meters {
    fn default() -> Self {
        Self {
            smeter_raw: 53,
            vdd_adc: 0x8a,
            fwd_power_adc: 0x80,
            rev_power_adc: 0x08,
            alc_adc: 0x40,
            id_adc: 0x50,
            tx_comp_raw: 0,
        }
    }
}

/// Safe wrapper around a simulated FT-891 base unit running stock `MAIN 01-10` in `RadioSim`.
///
/// The stock PANEL MCU sleeps permanently so your custom Rust control head (`HeadSession` or
/// raw `SCI5` byte stream) owns the panel wire directly, while `SCI4` remains available for
/// Tier-2 or standalone CAT tests.
pub struct VirtualBase {
    board: Box<Board>,
}

/// Loads a minimal sleeping H8SX stub into PANEL flash so `MAIN SCI5 <-> panel_sci4`
/// FIFOs stay wired via `pump_wires()` while stock PANEL firmware remains idle.
fn load_sleeping_panel_stub(board: &mut Board) {
    let mut stub = [0u8; 0x408];
    // Reset vector -> 0x00000400
    stub[2] = 0x04;
    // 0x400: sleep (01 80), bra -4 (40 fc)
    stub[0x400] = 0x01;
    stub[0x401] = 0x80;
    stub[0x402] = 0x40;
    stub[0x403] = 0xfc;
    board.load_panel_flash(&stub);
}

impl VirtualBase {
    /// Creates a virtual FT-891 base from a raw decoded 393,216-byte `MAIN 01-10` `.bin` image.
    pub fn from_main_bin(main_bin: &[u8]) -> Result<Self, SimError> {
        if main_bin.len() != FLASH_SIZE {
            return Err(SimError::InvalidFirmware(
                "decoded MAIN image must be exactly 393,216 bytes (384 KiB)",
            ));
        }
        let mut board = Board::new_boxed();
        board.load_main_flash(main_bin);
        load_sleeping_panel_stub(&mut board);
        board.reset();
        // Release PANEL SCI4 from module-stop (MSTPB12 at 0xfffdca bit 4) so pump_wires()
        // transfers bytes between MAIN SCI5 and panel_sci4 FIFOs while PANEL CPU sleeps.
        board.panel_mcu.io[(0x00ff_fdca - IO_BASE) as usize] &= !0x10;
        Ok(Self { board })
    }

    /// Creates a virtual FT-891 base directly from Yaesu's `AH065_M_V0110.SFL` file bytes.
    pub fn from_main_sfl(sfl_bytes: &[u8]) -> Result<Self, SimError> {
        let decoded = decode_sfl(sfl_bytes).map_err(SimError::InvalidFirmware)?;
        Self::from_main_bin(&decoded)
    }

    /// Loads either a decoded `.bin` or a Yaesu `.SFL` file from disk.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, SimError> {
        let path = path.as_ref();
        let raw = fs::read(path)?;
        let name = path.file_name().and_then(|s| s.to_str());
        let decoded = decode_firmware_bytes(&raw, name).map_err(SimError::InvalidFirmware)?;
        Self::from_main_bin(&decoded)
    }

    /// Loads MAIN firmware from the path in environment variable `var` (`.bin` or `.SFL`).
    ///
    /// Returns `Ok(None)` when the environment variable is unset so tests can skip cleanly in CI.
    pub fn from_env(var: &str) -> Result<Option<Self>, SimError> {
        let Ok(path) = env::var(var) else {
            return Ok(None);
        };
        if path.is_empty() {
            return Ok(None);
        }
        Self::from_file(path).map(Some)
    }

    /// Loads MAIN firmware from [`DEFAULT_MAIN_BIN_ENV`] (`FT891_MAIN_BIN`), returning `Ok(None)`
    /// when unset.
    pub fn from_default_env() -> Result<Option<Self>, SimError> {
        Self::from_env(DEFAULT_MAIN_BIN_ENV)
    }

    /// Returns `true` once MAIN has asserted `PON` (`PH6`) and enabled `SCI5` receive.
    pub fn is_panel_powered(&self) -> bool {
        self.board.is_panel_powered()
    }

    /// Advances the simulated radio by `ms` virtual milliseconds without pumping panel bytes.
    pub fn step_ms(&mut self, ms: u32) -> Result<(), SimError> {
        self.board.step_ms(ms).map_err(|_| SimError::CpuFault)
    }

    /// Reads raw bytes transmitted by MAIN `SCI5` toward the control head.
    pub fn panel_read(&mut self, out: &mut [u8]) -> usize {
        self.board.panel_wire_read(out)
    }

    /// Writes raw bytes from the control head toward MAIN `SCI5`.
    pub fn panel_write(&mut self, data: &[u8]) -> usize {
        self.board.panel_wire_write(data)
    }

    /// Writes raw ASCII bytes into MAIN's CAT UART (`SCI4`).
    pub fn cat_write(&mut self, data: &[u8]) -> usize {
        self.board.cat_write(data)
    }

    /// Reads raw ASCII bytes from MAIN's CAT UART (`SCI4`).
    pub fn cat_read(&mut self, out: &mut [u8]) -> usize {
        self.board.cat_read(out)
    }

    /// Enables or disables baud-accurate `MAIN SCI4` (CAT) UART RX/TX pacing.
    ///
    /// When `false` (default), `MAIN SCI4` transfers one byte per simulation slice
    /// (~16 bytes/ms). When `true`, RX and TX byte delivery honors the programmed
    /// `SMR`/`BRR` bit rate and frame width (4800–38400 bps 8N2).
    pub fn set_cat_baud_accurate(&mut self, enabled: bool) {
        self.board.set_cat_baud_accurate(enabled);
    }

    /// Returns whether baud-accurate `MAIN SCI4` (CAT) UART pacing is enabled.
    #[must_use]
    pub fn cat_baud_accurate(&self) -> bool {
        self.board.cat_baud_accurate()
    }

    /// Returns the effective programmed `MAIN SCI4` (CAT) bit rate in bits per second.
    #[must_use]
    pub fn cat_baud_rate_bps(&self) -> u32 {
        self.board.cat_baud_rate_bps()
    }

    /// Sets the out-of-band `[PWR/LOCK]` pin (`MAIN Port 1 bit 3`, active-low in hardware).
    pub fn set_power_key(&mut self, pressed: bool) {
        self.board.set_key(KeyId::Power as u32, pressed);
    }

    /// Sets the microphone PTT input (`true` = keyed).
    pub fn set_ptt(&mut self, keyed: bool) {
        self.board.set_ptt(keyed, false);
    }

    /// Sets virtual RX/TX meter and supply-voltage ADC/DSP inputs for testing custom gauges
    /// and `HI-SWR` / meter overlays.
    pub fn set_meters(&mut self, meters: Meters) {
        self.board.set_meters(
            meters.smeter_raw,
            meters.vdd_adc,
            meters.fwd_power_adc,
            meters.rev_power_adc,
            meters.alc_adc,
            meters.id_adc,
            meters.tx_comp_raw,
        );
    }

    /// Enables or disables synthetic HF band signals on `MAIN AN3` during `0x21` scope sweeps.
    pub fn set_rf_scope(&mut self, enabled: bool) {
        self.board.set_rf_scope(enabled);
    }

    /// Reads one byte from MAIN's internal 40 KiB RAM (`0xff2000..=0xffbfff`).
    pub fn read_main_ram(&self, addr: u32) -> u8 {
        self.board.read_main_ram(addr)
    }

    fn flush_head(&mut self, head: &mut HeadSession) {
        let mut tx = [0u8; 32];
        while let Some(bytes) = head.next_tx(&mut tx) {
            let written = self.panel_write(bytes);
            debug_assert_eq!(written, bytes.len(), "panel TX FIFO full");
        }
    }

    /// Steps the virtual radio by `total_ms`, pumping `MAIN SCI5` ↔ `head` every millisecond
    /// (gating head TX on `PON` just like real hardware) and invoking `on_frame` for each
    /// decoded [`MainFrame`].
    pub fn step_with_head<F>(
        &mut self,
        total_ms: u32,
        head: &mut HeadSession,
        mut on_frame: F,
    ) -> Result<(), SimError>
    where
        F: FnMut(MainFrame<'_>),
    {
        let mut rx = [0u8; 512];
        for _ in 0..total_ms {
            let powered = self.is_panel_powered();
            if powered {
                self.flush_head(head);
            }
            self.step_ms(1)?;
            if !powered {
                continue;
            }
            let n = self.panel_read(&mut rx);
            for &byte in &rx[..n] {
                if let Some(frame) = head.feed_byte(byte) {
                    on_frame(frame);
                }
                if head.has_urgent_tx() {
                    self.flush_head(head);
                }
            }
            head.tick_ms(1);
            self.flush_head(head);
        }
        Ok(())
    }

    /// Encodes and queues a [`CatCommand`] into MAIN's `SCI4` CAT port.
    pub fn cat_send(&mut self, cmd: CatCommand<'_>) -> Result<(), SimError> {
        let mut buf = [0u8; 64];
        let wire = cmd
            .encode(&mut buf)
            .ok_or(SimError::InvalidCat("failed to encode CAT command"))?;
        let written = self.cat_write(wire);
        if written != wire.len() {
            return Err(SimError::InvalidCat("CAT RX FIFO full"));
        }
        Ok(())
    }

    /// Sends a [`CatCommand`] and steps with `head` until a `;`-terminated reply arrives
    /// (or `timeout_ms` expires).
    pub fn cat_query_with_head<F>(
        &mut self,
        cmd: CatCommand<'_>,
        timeout_ms: u32,
        head: &mut HeadSession,
        mut on_frame: F,
    ) -> Result<String, SimError>
    where
        F: FnMut(MainFrame<'_>),
    {
        self.cat_send(cmd)?;
        let mut rx = [0u8; 128];
        let mut out = Vec::new();
        for _ in 0..timeout_ms {
            self.step_with_head(1, head, &mut on_frame)?;
            let n = self.cat_read(&mut rx);
            out.extend_from_slice(&rx[..n]);
            if out.contains(&b';') {
                break;
            }
        }
        String::from_utf8(out).map_err(|_| SimError::InvalidCat("non-UTF-8 CAT reply"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a minimal synthetic 384 KiB MAIN image that asserts `PON` (`0xfffba4` bit 6),
    /// enables `SCI5` (`0xfffe82` = `0x30`, releasing `MSTPC` bit 7), writes a marker to
    /// MAIN RAM (`0xff2000`), and echoes any received `SCI5` byte + 1 back to PANEL.
    fn synthetic_main_image() -> Vec<u8> {
        let mut rom = vec![0xffu8; FLASH_SIZE];
        // Reset vector -> 0x00000400
        rom[0..4].copy_from_slice(&0x0000_0400u32.to_be_bytes());
        let code: &[u8] = &[
            // mov.l #0xffbf00, er7
            0x7a, 0x07, 0x00, 0xff, 0xbf, 0x00,
            // mov.b #0x00, @0xfffdcc (clear MSTPCRC so SCI5 is active)
            0x01, 0x7d, 0x48, 0x00, 0x00, 0xff, 0xfd, 0xcc,
            // mov.b #0x40, @0xfffba4 (assert PON PH6)
            0x01, 0x7d, 0x48, 0x40, 0x00, 0xff, 0xfb, 0xa4,
            // mov.b #0x30, @0xfff602 (SCI5 SCR = TE | RE)
            0x01, 0x7d, 0x48, 0x30, 0x00, 0xff, 0xf6, 0x02,
            // mov.b #0x5a, @0xff2000 (MAIN RAM marker)
            0x01, 0x7d, 0x48, 0x5a, 0x00, 0xff, 0x20, 0x00,
            // loop (0x0426): sleep; bra -4
            0x01, 0x80, 0x40, 0xfc,
        ];
        rom[0x400..0x400 + code.len()].copy_from_slice(code);
        rom
    }

    #[test]
    fn synthetic_virtual_base_boots_and_exposes_controls() {
        let rom = synthetic_main_image();
        let mut base = VirtualBase::from_main_bin(&rom).expect("valid 384 KiB image");
        base.set_power_key(true);
        base.set_ptt(false);
        base.set_meters(Meters::default());
        base.set_rf_scope(true);
        assert!(!base.cat_baud_accurate());
        base.set_cat_baud_accurate(true);
        assert!(base.cat_baud_accurate());
        assert!(base.cat_baud_rate_bps() > 0);
        base.set_cat_baud_accurate(false);
        assert!(!base.cat_baud_accurate());
        base.step_ms(2).expect("synthetic MAIN runs cleanly");
        assert!(base.is_panel_powered());
        assert_eq!(base.read_main_ram(0x00ff_2000), 0x5a);
        assert_eq!(base.panel_write(&[0xf0, 0x01]), 2);
        let mut buf = [0u8; 8];
        assert_eq!(base.panel_read(&mut buf), 0);
        assert_eq!(base.cat_write(b"FA;"), 3);
        assert_eq!(base.cat_read(&mut buf), 0);
    }
}
