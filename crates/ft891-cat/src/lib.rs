//! Clean-room `#![no_std]` FT-891 CAT command builder and streaming response parser.
//!
//! Designed to work standalone for general-purpose Rust rig control (desktop, Raspberry Pi,
//! logging, WSPR/digital helpers, `rigctld`-like daemons) **and** as a Tier-2 companion to
//! [`ft891-head`](https://github.com/rwjblue/ft891-rs) on an ESP32 custom control head's
//! second UART (`SCI4`, **8N2**, Menu `05-06` `4800`/`9600`/`19200`/`38400` bps) so extra
//! dedicated knobs and direct buttons work statelessly without patching MAIN.

#![cfg_attr(not(feature = "std"), no_std)]

#[cfg(any(feature = "embedded-io", feature = "embedded-io-async"))]
pub mod embedded;
#[cfg(feature = "std")]
pub mod io;
pub mod parser;

use core::fmt::{self, Write};

#[cfg(feature = "embedded-io-async")]
pub use embedded::AsyncCatTransport;
#[cfg(any(feature = "embedded-io", feature = "embedded-io-async"))]
pub use embedded::EmbeddedCatError;
#[cfg(feature = "embedded-io")]
pub use embedded::EmbeddedCatTransport;
#[cfg(feature = "std")]
pub use io::{CatTransport, SplitIo};
pub use parser::{CatEvent, CatParser, CatResponse, RadioInfo};

/// Default factory CAT baud rate (Menu `05-06 CAT RATE`, 8N2).
pub const DEFAULT_CAT_BAUD_RATE: u32 = 4_800;

/// Fastest stock CAT baud rate supported by `MAIN 01-10` (Menu `05-06 CAT RATE`, 8N2).
pub const MAX_CAT_BAUD_RATE: u32 = 38_400;

/// Operating mode codes used by CAT `MD0<mode>;`, `IF;`, and `OI;`.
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

    /// Parses a wire mode byte from `MD0<c>;` or `IF;`.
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

/// Typed FT-891 CAT command for zero-allocation encoding into a fixed byte buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CatCommand<'a> {
    /// `ID;` — Model ID (`ID0650;`).
    ReadId,
    /// `VERAH065H;` — Board firmware versions (`MAIN`, `DSP`, `LCD`).
    ReadVersions,
    /// `IF;` — Active VFO 25-char radio information record.
    ReadInfo,
    /// `OI;` — Opposite VFO 25-char radio information record.
    ReadOppositeInfo,
    /// `FA;` — Read VFO-A frequency.
    ReadVfoA,
    /// `FA<9 digits>;` — Set VFO-A frequency in Hz (`0..=999_999_999`).
    SetVfoA(u32),
    /// `FB;` — Read VFO-B frequency.
    ReadVfoB,
    /// `FB<9 digits>;` — Set VFO-B frequency in Hz.
    SetVfoB(u32),
    /// `AB;` — Copy VFO-A to VFO-B.
    CopyVfoAToB,
    /// `BA;` — Copy VFO-B to VFO-A.
    CopyVfoBToA,
    /// `SV;` — Swap VFO-A and VFO-B.
    SwapVfo,
    /// `VM;` — Toggle VFO/Memory mode.
    ToggleVfoMem,
    /// `BS<00..12>;` — Band select (`0..=12`).
    BandSelect(u8),
    /// `BU0;` — Step band up.
    BandUp,
    /// `BD0;` — Step band down.
    BandDown,
    /// `MD0;` — Read active operating mode.
    ReadMode,
    /// `MD0<c>;` — Set active operating mode.
    SetMode(CatMode),
    /// `TX;` — Read transmit state (`0`=RX, `1`=CAT TX, `2`=Radio TX).
    ReadTx,
    /// `TX<0|1>;` — Key/unkey CAT PTT.
    SetTx(bool),
    /// `MX;` — Read MOX state.
    ReadMox,
    /// `MX<0|1>;` — Set MOX state.
    SetMox(bool),
    /// `AI;` — Read Auto Information state.
    ReadAutoInfo,
    /// `AI<0|1>;` — Enable/disable Auto Information.
    SetAutoInfo(bool),
    /// `ST;` — Read split status.
    ReadSplit,
    /// `ST<0..2>;` — Set split (`0`=off, `1`=on, `2`=on + +5 kHz).
    SetSplit(u8),
    /// `QS;` — Quick Split.
    QuickSplit,
    /// `LK;` — Read dial lock status.
    ReadLock,
    /// `LK<0|1>;` — Set dial lock.
    SetLock(bool),
    /// `FS;` — Read Fast tuning step status.
    ReadFast,
    /// `FS<0|1>;` — Set Fast tuning step.
    SetFast(bool),
    /// `PC;` — Read TX RF power (`005..=100` W).
    ReadPower,
    /// `PC<005..100>;` — Set TX RF power in watts.
    SetPower(u8),
    /// `KS;` — Read CW keyer speed (`004..=060` WPM).
    ReadKeySpeed,
    /// `KS<004..060>;` — Set CW keyer speed in WPM.
    SetKeySpeed(u8),
    /// `KP;` — Read CW pitch code (`00..=75`, corresponding to 300–1050 Hz in 10 Hz steps).
    ReadCwPitch,
    /// `KP<00..75>;` — Set CW pitch code (`0..=75`).
    SetCwPitch(u8),
    /// `KR;` — Read internal CW keyer on/off.
    ReadKeyer,
    /// `KR<0|1>;` — Set internal CW keyer on/off.
    SetKeyer(bool),
    /// `BI;` — Read CW break-in on/off.
    ReadBreakIn,
    /// `BI<0|1>;` — Set CW break-in on/off.
    SetBreakIn(bool),
    /// `SD;` — Read CW break-in delay (`0030..=3000` ms).
    ReadBreakInDelay,
    /// `SD<0030..3000>;` — Set CW break-in delay in ms.
    SetBreakInDelay(u16),
    /// `ZI;` — Invoke CW Zero-In.
    CwZeroIn,
    /// `GT0;` — Read AGC mode (`0..=6`).
    ReadAgc,
    /// `GT0<0..4>;` — Set AGC mode (`0`=off, `1`=fast, `2`=mid, `3`=slow, `4`=auto).
    SetAgc(u8),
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
    /// `BC0;` — Read Auto Notch (`DNF`) on/off.
    ReadAutoNotch,
    /// `BC0<0|1>;` — Set Auto Notch (`DNF`) on/off.
    SetAutoNotch(bool),
    /// `BP0<0|1>;` — Read Manual Notch enable (`freq=false`) or frequency (`freq=true`).
    ReadManualNotch {
        /// `false` = enable (`BP00;`), `true` = frequency (`BP01;`).
        freq: bool,
    },
    /// `BP0<0|1><000..320>;` — Set Manual Notch enable (`0`/`1`) or frequency (`1..=320` × 10 Hz).
    SetManualNotch {
        /// `false` = enable (`0`/`1`), `true` = frequency (`1..=320`).
        freq: bool,
        /// Value (`0..=1` or `1..=320`).
        value: u16,
    },
    /// `NR0;` — Read Digital Noise Reduction on/off.
    ReadNrEnabled,
    /// `NR0<0|1>;` — Set Digital Noise Reduction on/off.
    SetNrEnabled(bool),
    /// `RL0;` — Read Digital Noise Reduction level (`01..=15`).
    ReadNrLevel,
    /// `RL0<01..15>;` — Set Digital Noise Reduction level (`1..=15`).
    SetNrLevel(u8),
    /// `NB0;` — Read Noise Blanker on/off.
    ReadNbEnabled,
    /// `NB0<0|1>;` — Set Noise Blanker on/off.
    SetNbEnabled(bool),
    /// `NL0;` — Read Noise Blanker level (`000..=010`).
    ReadNbLevel,
    /// `NL0<000..010>;` — Set Noise Blanker level (`0..=10`).
    SetNbLevel(u8),
    /// `PA0;` — Read Preamp/IPO state.
    ReadPreamp,
    /// `PA0<0|1>;` — Set Preamp/IPO (`false`=IPO, `true`=AMP1).
    SetPreamp(bool),
    /// `RA0;` — Read RF Attenuator state.
    ReadAttenuator,
    /// `RA0<0|1>;` — Set RF Attenuator (`false`=off, `true`=on).
    SetAttenuator(bool),
    /// `AG0;` — Read AF gain (`000..=255`).
    ReadAfGain,
    /// `AG0<000..255>;` — Set AF gain (`0..=255`).
    SetAfGain(u8),
    /// `RG0;` — Read RF gain (`000..=030`).
    ReadRfGain,
    /// `RG0<000..030>;` — Set RF gain (`0..=30`).
    SetRfGain(u8),
    /// `SQ0;` — Read squelch (`000..=100`).
    ReadSquelch,
    /// `SQ0<000..100>;` — Set squelch (`0..=100`).
    SetSquelch(u8),
    /// `MG;` — Read Mic gain (`000..=100`).
    ReadMicGain,
    /// `MG<000..100>;` — Set Mic gain (`0..=100`).
    SetMicGain(u8),
    /// `ML<0|1>;` — Read TX monitor on/off (`level=false`) or level (`level=true`).
    ReadMonitor {
        /// `false` = on/off (`ML0;`), `true` = level (`ML1;`).
        level: bool,
    },
    /// `ML<0|1><000..100>;` — Set TX monitor on/off (`0`/`1`) or level (`0..=100`).
    SetMonitor {
        /// `false` = on/off, `true` = level.
        level: bool,
        /// `0..=1` or `0..=100`.
        value: u8,
    },
    /// `PL;` — Read speech processor level (`000..=100`).
    ReadProcLevel,
    /// `PL<000..100>;` — Set speech processor level (`0..=100`).
    SetProcLevel(u8),
    /// `PR<0|1>;` — Read speech processor (`eq=false`) or parametric EQ (`eq=true`).
    ReadProcEq {
        /// `false` = speech processor (`PR0;`), `true` = EQ (`PR1;`).
        eq: bool,
    },
    /// `PR<0|1><0|1>;` — Set speech processor or parametric EQ on/off.
    SetProcEq {
        /// `false` = speech processor, `true` = EQ.
        eq: bool,
        /// Enable flag.
        on: bool,
    },
    /// `VX;` — Read VOX on/off.
    ReadVox,
    /// `VX<0|1>;` — Set VOX on/off.
    SetVox(bool),
    /// `VG;` — Read VOX gain (`000..=100`).
    ReadVoxGain,
    /// `VG<000..100>;` — Set VOX gain (`0..=100`).
    SetVoxGain(u8),
    /// `VD;` — Read VOX delay (`0030..=3000` ms).
    ReadVoxDelay,
    /// `VD<0030..3000>;` — Set VOX delay in ms.
    SetVoxDelay(u16),
    /// `AC;` — Read antenna tuner state (`0`=off, `1`=on, `2`=tuning).
    ReadTuner,
    /// `AC00<0..2>;` — Control antenna tuner (`0`=off, `1`=on, `2`=start tune).
    SetTuner(u8),
    /// `BY;` — Read RX busy/squelch status.
    ReadBusy,
    /// `UL;` — Read PLL unlock status.
    ReadPllUnlock,
    /// `PS;` — Read radio power state (`PS1;` when running, `PS0;` in standby).
    ReadPowerState,
    /// `PS0;` — Power radio off into standby.
    PowerOff,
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
            Self::ReadInfo => w.write_str("IF;"),
            Self::ReadOppositeInfo => w.write_str("OI;"),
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
            Self::CopyVfoAToB => w.write_str("AB;"),
            Self::CopyVfoBToA => w.write_str("BA;"),
            Self::SwapVfo => w.write_str("SV;"),
            Self::ToggleVfoMem => w.write_str("VM;"),
            Self::BandSelect(band) => {
                if band > 12 {
                    return None;
                }
                write!(w, "BS{band:02};")
            }
            Self::BandUp => w.write_str("BU0;"),
            Self::BandDown => w.write_str("BD0;"),
            Self::ReadMode => w.write_str("MD0;"),
            Self::SetMode(m) => write!(w, "MD0{};", m.wire_char() as char),
            Self::ReadTx => w.write_str("TX;"),
            Self::SetTx(on) => write!(w, "TX{};", u8::from(on)),
            Self::ReadMox => w.write_str("MX;"),
            Self::SetMox(on) => write!(w, "MX{};", u8::from(on)),
            Self::ReadAutoInfo => w.write_str("AI;"),
            Self::SetAutoInfo(on) => write!(w, "AI{};", u8::from(on)),
            Self::ReadSplit => w.write_str("ST;"),
            Self::SetSplit(mode) => {
                if mode > 2 {
                    return None;
                }
                write!(w, "ST{mode};")
            }
            Self::QuickSplit => w.write_str("QS;"),
            Self::ReadLock => w.write_str("LK;"),
            Self::SetLock(on) => write!(w, "LK{};", u8::from(on)),
            Self::ReadFast => w.write_str("FS;"),
            Self::SetFast(on) => write!(w, "FS{};", u8::from(on)),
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
            Self::ReadCwPitch => w.write_str("KP;"),
            Self::SetCwPitch(code) => {
                if code > 75 {
                    return None;
                }
                write!(w, "KP{code:02};")
            }
            Self::ReadKeyer => w.write_str("KR;"),
            Self::SetKeyer(on) => write!(w, "KR{};", u8::from(on)),
            Self::ReadBreakIn => w.write_str("BI;"),
            Self::SetBreakIn(on) => write!(w, "BI{};", u8::from(on)),
            Self::ReadBreakInDelay => w.write_str("SD;"),
            Self::SetBreakInDelay(ms) => {
                if !(30..=3000).contains(&ms) {
                    return None;
                }
                write!(w, "SD{ms:04};")
            }
            Self::CwZeroIn => w.write_str("ZI;"),
            Self::ReadAgc => w.write_str("GT0;"),
            Self::SetAgc(mode) => {
                if mode > 4 {
                    return None;
                }
                write!(w, "GT0{mode};")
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
            Self::ReadAutoNotch => w.write_str("BC0;"),
            Self::SetAutoNotch(on) => write!(w, "BC0{};", u8::from(on)),
            Self::ReadManualNotch { freq } => write!(w, "BP0{};", u8::from(freq)),
            Self::SetManualNotch { freq, value } => {
                if (!freq && value > 1) || (freq && !(1..=320).contains(&value)) {
                    return None;
                }
                write!(w, "BP0{}{value:03};", u8::from(freq))
            }
            Self::ReadNrEnabled => w.write_str("NR0;"),
            Self::SetNrEnabled(on) => write!(w, "NR0{};", u8::from(on)),
            Self::ReadNrLevel => w.write_str("RL0;"),
            Self::SetNrLevel(level) => {
                if !(1..=15).contains(&level) {
                    return None;
                }
                write!(w, "RL0{level:02};")
            }
            Self::ReadNbEnabled => w.write_str("NB0;"),
            Self::SetNbEnabled(on) => write!(w, "NB0{};", u8::from(on)),
            Self::ReadNbLevel => w.write_str("NL0;"),
            Self::SetNbLevel(level) => {
                if level > 10 {
                    return None;
                }
                write!(w, "NL0{level:03};")
            }
            Self::ReadPreamp => w.write_str("PA0;"),
            Self::SetPreamp(on) => write!(w, "PA0{};", u8::from(on)),
            Self::ReadAttenuator => w.write_str("RA0;"),
            Self::SetAttenuator(on) => write!(w, "RA0{};", u8::from(on)),
            Self::ReadAfGain => w.write_str("AG0;"),
            Self::SetAfGain(level) => write!(w, "AG0{level:03};"),
            Self::ReadRfGain => w.write_str("RG0;"),
            Self::SetRfGain(level) => {
                if level > 30 {
                    return None;
                }
                write!(w, "RG0{level:03};")
            }
            Self::ReadSquelch => w.write_str("SQ0;"),
            Self::SetSquelch(level) => {
                if level > 100 {
                    return None;
                }
                write!(w, "SQ0{level:03};")
            }
            Self::ReadMicGain => w.write_str("MG;"),
            Self::SetMicGain(level) => {
                if level > 100 {
                    return None;
                }
                write!(w, "MG{level:03};")
            }
            Self::ReadMonitor { level } => write!(w, "ML{};", u8::from(level)),
            Self::SetMonitor { level, value } => {
                if (!level && value > 1) || (level && value > 100) {
                    return None;
                }
                write!(w, "ML{}{value:03};", u8::from(level))
            }
            Self::ReadProcLevel => w.write_str("PL;"),
            Self::SetProcLevel(level) => {
                if level > 100 {
                    return None;
                }
                write!(w, "PL{level:03};")
            }
            Self::ReadProcEq { eq } => write!(w, "PR{};", u8::from(eq)),
            Self::SetProcEq { eq, on } => write!(w, "PR{}{};", u8::from(eq), u8::from(on)),
            Self::ReadVox => w.write_str("VX;"),
            Self::SetVox(on) => write!(w, "VX{};", u8::from(on)),
            Self::ReadVoxGain => w.write_str("VG;"),
            Self::SetVoxGain(level) => {
                if level > 100 {
                    return None;
                }
                write!(w, "VG{level:03};")
            }
            Self::ReadVoxDelay => w.write_str("VD;"),
            Self::SetVoxDelay(ms) => {
                if !(30..=3000).contains(&ms) {
                    return None;
                }
                write!(w, "VD{ms:04};")
            }
            Self::ReadTuner => w.write_str("AC;"),
            Self::SetTuner(mode) => {
                if mode > 2 {
                    return None;
                }
                write!(w, "AC00{mode};")
            }
            Self::ReadBusy => w.write_str("BY;"),
            Self::ReadPllUnlock => w.write_str("UL;"),
            Self::ReadPowerState => w.write_str("PS;"),
            Self::PowerOff => w.write_str("PS0;"),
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
    fn encodes_common_and_extended_cat_commands() {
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
            CatCommand::SetBreakInDelay(350).encode(&mut buf),
            Some(&b"SD0350;"[..])
        );
        assert_eq!(
            CatCommand::SetManualNotch {
                freq: true,
                value: 150
            }
            .encode(&mut buf),
            Some(&b"BP01150;"[..])
        );
        assert_eq!(
            CatCommand::SetTuner(2).encode(&mut buf),
            Some(&b"AC002;"[..])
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
