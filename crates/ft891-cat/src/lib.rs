//! Clean-room `#![no_std]` Tier-2 FT-891 CAT command builder and streaming response parser.
//!
//! Designed to work standalone for general-purpose Rust rig control (desktop, Raspberry Pi,
//! logging, WSPR/digital helpers, `rigctld`-like daemons) **and** as a Tier-2 companion to
//! [`ft891-head`](https://github.com/rwjblue/ft891-rs) on an ESP32 custom control head's
//! second UART (`SCI4`, **8N2**, Menu `05-06` `4800`/`9600`/`19200`/`38400` bps) so extra
//! dedicated knobs and direct buttons (TX power, CW speed, filter width, IF shift, DNR/NB,
//! bands, modes, and numbered `EX` menus) work statelessly without patching MAIN.

#![cfg_attr(not(feature = "std"), no_std)]

pub mod parser;

use core::fmt::{self, Write};

pub use parser::{CatEvent, CatParser, CatResponse};

/// Default factory CAT baud rate (Menu `05-06 CAT RATE`, 8N2).
pub const DEFAULT_CAT_BAUD_RATE: u32 = 4_800;

/// Fastest stock CAT baud rate supported by `MAIN 01-10` (Menu `05-06 CAT RATE`, 8N2).
pub const MAX_CAT_BAUD_RATE: u32 = 38_400;

/// Operating mode codes used by CAT `MD0<mode>;`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CatMode {
    /// `1` — LSB.
    Lsb,
    /// `2` — USB.
    Usb,
    /// `3` — CW-U.
    Cwu,
    /// `4` — FM.
    Fm,
    /// `5` — AM.
    Am,
    /// `6` — RTTY-L.
    RttyL,
    /// `7` — CW-L.
    Cwl,
    /// `8` — DATA-L.
    DataL,
    /// `9` — RTTY-U.
    RttyU,
    /// `B` — FM-N.
    FmN,
    /// `C` — DATA-U.
    DataU,
    /// `D` — AM-N.
    AmN,
}

impl CatMode {
    /// Wire character in `MD0<c>;`.
    pub const fn wire_char(self) -> u8 {
        match self {
            Self::Lsb => b'1',
            Self::Usb => b'2',
            Self::Cwu => b'3',
            Self::Fm => b'4',
            Self::Am => b'5',
            Self::RttyL => b'6',
            Self::Cwl => b'7',
            Self::DataL => b'8',
            Self::RttyU => b'9',
            Self::FmN => b'B',
            Self::DataU => b'C',
            Self::AmN => b'D',
        }
    }

    /// Parses a wire mode byte from `MD0<c>;`.
    pub const fn from_wire_char(c: u8) -> Option<Self> {
        match c {
            b'1' => Some(Self::Lsb),
            b'2' => Some(Self::Usb),
            b'3' => Some(Self::Cwu),
            b'4' => Some(Self::Fm),
            b'5' => Some(Self::Am),
            b'6' => Some(Self::RttyL),
            b'7' => Some(Self::Cwl),
            b'8' => Some(Self::DataL),
            b'9' => Some(Self::RttyU),
            b'B' => Some(Self::FmN),
            b'C' => Some(Self::DataU),
            b'D' => Some(Self::AmN),
            _ => None,
        }
    }
}

/// Meter channel selector for `RM<ch>;`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CatMeter {
    /// `RM1;` — S-meter.
    SMeter = 1,
    /// `RM3;` — COMP.
    Comp = 3,
    /// `RM4;` — ALC.
    Alc = 4,
    /// `RM5;` — Forward RF power (`PO`).
    Po = 5,
    /// `RM6;` — SWR.
    Swr = 6,
    /// `RM7;` — PA drain current (`ID`).
    Id = 7,
}

/// Typed FT-891 CAT command for encoding into a fixed byte buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CatCommand<'a> {
    /// `ID;` — Model ID (`ID0650;`).
    ReadId,
    /// `VERAH065H;` — Board firmware versions (`MAIN`, `DSP`, `LCD`).
    ReadVersions,
    /// `FA;` — Read VFO-A frequency.
    ReadVfoA,
    /// `FA<9 digits>;` — Set VFO-A frequency in Hz (`0..=999_999_999`).
    SetVfoA(u32),
    /// `FB;` — Read VFO-B frequency.
    ReadVfoB,
    /// `FB<9 digits>;` — Set VFO-B frequency in Hz.
    SetVfoB(u32),
    /// `MD0;` — Read active operating mode.
    ReadMode,
    /// `MD0<c>;` — Set active operating mode.
    SetMode(CatMode),
    /// `PC;` — Read TX RF power (`005..=100` W).
    ReadPower,
    /// `PC<005..100>;` — Set TX RF power in watts.
    SetPower(u8),
    /// `KS;` — Read CW keyer speed (`004..=060` WPM).
    ReadKeySpeed,
    /// `KS<004..060>;` — Set CW keyer speed in WPM.
    SetKeySpeed(u8),
    /// `SH0;` — Read filter width code.
    ReadWidth,
    /// `SH0<narrow><00..21>;` — Set filter width (`narrow`: `false`=0, `true`=1).
    SetWidth {
        /// Narrow flag (`0` or `1`).
        narrow: bool,
        /// Width step code (`0..=21`).
        code: u8,
    },
    /// `IS0;` — Read IF shift.
    ReadIfShift,
    /// `IS0<0|1><±nnnn>;` — Set IF shift enable and offset in Hz (`-1200..=1200`).
    SetIfShift {
        /// `true` = shift enabled (`1`), `false` = off (`0`).
        enabled: bool,
        /// Signed offset in Hz.
        offset_hz: i16,
    },
    /// `NA0;` — Read Narrow flag.
    ReadNarrow,
    /// `NA0<0|1>;` — Set Narrow flag.
    SetNarrow(bool),
    /// `NR0<0|1>;` — Set Digital Noise Reduction on/off.
    SetNrEnabled(bool),
    /// `RL0<01..15>;` — Set Digital Noise Reduction level (`1..=15`).
    SetNrLevel(u8),
    /// `NB0<0|1>;` — Set Noise Blanker on/off.
    SetNbEnabled(bool),
    /// `NL0<000..010>;` — Set Noise Blanker level (`0..=10`).
    SetNbLevel(u8),
    /// `PA0<0|1>;` — Set Preamp/IPO (`false`=IPO, `true`=AMP1).
    SetPreamp(bool),
    /// `RA0<0|1>;` — Set RF Attenuator (`false`=off, `true`=on).
    SetAttenuator(bool),
    /// `RG0<000..030>;` — Set RF gain (`0..=30`).
    SetRfGain(u8),
    /// `SQ0<000..100>;` — Set squelch (`0..=100`).
    SetSquelch(u8),
    /// `BS<00..12>;` — Band select (`0..=12`).
    BandSelect(u8),
    /// `SV;` — Swap VFO-A and VFO-B.
    SwapVfo,
    /// `SM0;` — Read S-meter (`0..=255`).
    ReadSMeter,
    /// `RM<ch>;` — Read specific meter (`0..=255`).
    ReadMeter(CatMeter),
    /// `EX<mm><ii>;` — Read numbered menu item (`section` `1..=18`, `item` `1..=99`).
    ReadMenu {
        /// Menu section (`01..=18`).
        section: u8,
        /// Item number within section (`01..=99`).
        item: u8,
    },
    /// `EX<mm><ii><value>;` — Write numbered menu item.
    WriteMenu {
        /// Menu section (`01..=18`).
        section: u8,
        /// Item number within section (`01..=99`).
        item: u8,
        /// ASCII parameter digits/value (without trailing `;`).
        value: &'a str,
    },
}

struct SliceWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> SliceWriter<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn finish(self) -> &'a [u8] {
        &self.buf[..self.pos]
    }
}

impl Write for SliceWriter<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let bytes = s.as_bytes();
        if self.pos + bytes.len() > self.buf.len() {
            return Err(fmt::Error);
        }
        self.buf[self.pos..self.pos + bytes.len()].copy_from_slice(bytes);
        self.pos += bytes.len();
        Ok(())
    }
}

impl CatCommand<'_> {
    /// Encodes the command as ASCII bytes (including trailing `;`) into `out`.
    ///
    /// Returns `None` if `out` is too small or a numeric argument is out of range.
    #[allow(clippy::too_many_lines)]
    pub fn encode<'b>(&self, out: &'b mut [u8]) -> Option<&'b [u8]> {
        let mut w = SliceWriter::new(out);
        let res = match *self {
            Self::ReadId => w.write_str("ID;"),
            Self::ReadVersions => w.write_str("VERAH065H;"),
            Self::ReadVfoA => w.write_str("FA;"),
            Self::SetVfoA(hz) => {
                if hz > 999_999_999 {
                    return None;
                }
                write!(w, "FA{hz:09};")
            }
            Self::ReadVfoB => w.write_str("FB;"),
            Self::SetVfoB(hz) => {
                if hz > 999_999_999 {
                    return None;
                }
                write!(w, "FB{hz:09};")
            }
            Self::ReadMode => w.write_str("MD0;"),
            Self::SetMode(m) => write!(w, "MD0{};", m.wire_char() as char),
            Self::ReadPower => w.write_str("PC;"),
            Self::SetPower(watts) => {
                if !(5..=100).contains(&watts) {
                    return None;
                }
                write!(w, "PC{watts:03};")
            }
            Self::ReadKeySpeed => w.write_str("KS;"),
            Self::SetKeySpeed(wpm) => {
                if !(4..=60).contains(&wpm) {
                    return None;
                }
                write!(w, "KS{wpm:03};")
            }
            Self::ReadWidth => w.write_str("SH0;"),
            Self::SetWidth { narrow, code } => {
                if code > 21 {
                    return None;
                }
                write!(w, "SH0{}{code:02};", u8::from(narrow))
            }
            Self::ReadIfShift => w.write_str("IS0;"),
            Self::SetIfShift { enabled, offset_hz } => {
                if !(-1200..=1200).contains(&offset_hz) {
                    return None;
                }
                let sign = if offset_hz < 0 { '-' } else { '+' };
                let mag = offset_hz.unsigned_abs();
                write!(w, "IS0{}{sign}{mag:04};", u8::from(enabled))
            }
            Self::ReadNarrow => w.write_str("NA0;"),
            Self::SetNarrow(on) => write!(w, "NA0{};", u8::from(on)),
            Self::SetNrEnabled(on) => write!(w, "NR0{};", u8::from(on)),
            Self::SetNrLevel(level) => {
                if !(1..=15).contains(&level) {
                    return None;
                }
                write!(w, "RL0{level:02};")
            }
            Self::SetNbEnabled(on) => write!(w, "NB0{};", u8::from(on)),
            Self::SetNbLevel(level) => {
                if level > 10 {
                    return None;
                }
                write!(w, "NL0{level:03};")
            }
            Self::SetPreamp(on) => write!(w, "PA0{};", u8::from(on)),
            Self::SetAttenuator(on) => write!(w, "RA0{};", u8::from(on)),
            Self::SetRfGain(level) => {
                if level > 30 {
                    return None;
                }
                write!(w, "RG0{level:03};")
            }
            Self::SetSquelch(level) => {
                if level > 100 {
                    return None;
                }
                write!(w, "SQ0{level:03};")
            }
            Self::BandSelect(band) => {
                if band > 12 {
                    return None;
                }
                write!(w, "BS{band:02};")
            }
            Self::SwapVfo => w.write_str("SV;"),
            Self::ReadSMeter => w.write_str("SM0;"),
            Self::ReadMeter(ch) => write!(w, "RM{};", ch as u8),
            Self::ReadMenu { section, item } => {
                if section == 0 || section > 18 || item == 0 || item > 99 {
                    return None;
                }
                write!(w, "EX{section:02}{item:02};")
            }
            Self::WriteMenu {
                section,
                item,
                value,
            } => {
                if section == 0 || section > 18 || item == 0 || item > 99 {
                    return None;
                }
                write!(w, "EX{section:02}{item:02}{value};")
            }
        };
        res.ok()?;
        Some(w.finish())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_common_tier2_cat_commands() {
        let mut buf = [0u8; 32];
        assert_eq!(
            CatCommand::SetVfoA(7_074_000).encode(&mut buf),
            Some(&b"FA007074000;"[..])
        );
        assert_eq!(
            CatCommand::SetMode(CatMode::DataU).encode(&mut buf),
            Some(&b"MD0C;"[..])
        );
        assert_eq!(
            CatCommand::SetPower(25).encode(&mut buf),
            Some(&b"PC025;"[..])
        );
        assert_eq!(
            CatCommand::SetKeySpeed(20).encode(&mut buf),
            Some(&b"KS020;"[..])
        );
        assert_eq!(
            CatCommand::SetIfShift {
                enabled: true,
                offset_hz: -120
            }
            .encode(&mut buf),
            Some(&b"IS01-0120;"[..])
        );
        assert_eq!(
            CatCommand::ReadMenu {
                section: 7,
                item: 11
            }
            .encode(&mut buf),
            Some(&b"EX0711;"[..])
        );
        assert_eq!(CatCommand::SetPower(101).encode(&mut buf), None);
    }
}
