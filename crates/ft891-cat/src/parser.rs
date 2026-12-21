//! Zero-allocation streaming `;`-delimited CAT response parser.

use crate::CatMode;

/// Maximum buffered CAT reply length (excluding `;`).
pub const MAX_CAT_LINE_LEN: usize = 64;

/// Decoded 25-character FT-891 `IF;` / `OI;` radio status record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RadioInfo<'a> {
    /// 3-char memory channel number (`P1`, e.g., `"001"`).
    pub mem_channel: &'a str,
    /// VFO frequency in Hz (`P2`, 9 digits).
    pub freq_hz: u32,
    /// Clarifier offset in Hz (`P3`, `-9999..=+9999`).
    pub clarifier_offset_hz: i16,
    /// RX clarifier enabled (`P4`).
    pub rx_clarifier: bool,
    /// TX clarifier enabled (`P5`).
    pub tx_clarifier: bool,
    /// Operating mode (`P6`).
    pub mode: Option<CatMode>,
    /// VFO / Memory mode code (`P7`: `0`=VFO, `1`=Mem, `2`=MT, `3`=QMB, `4`=QMB-MT).
    pub vfo_mem_mode: u8,
    /// CTCSS / DCS mode (`P8`: `0`=off, `1`=ENC/DEC, `2`=ENC, `3`=DCS ENC/DEC, `4`=DCS ENC).
    pub ctcss_mode: u8,
    /// Repeater shift (`P10`: `0`=simplex, `1`=`+`, `2`=`-`).
    pub repeater_shift: u8,
}

/// Decoded CAT reply returned by [`CatParser::feed_byte`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CatResponse<'a> {
    /// `?;` — Radio rejected the previous command.
    Error,
    /// `ID<4 chars>;` — Model ID (`"0650"` for FT-891).
    Id(&'a str),
    /// `VER ...;` — Firmware version summary (`VERAH065H;`).
    Versions(&'a str),
    /// `IF<25 chars>;` — Active VFO status record.
    Info(RadioInfo<'a>),
    /// `OI<25 chars>;` — Opposite VFO status record.
    OppositeInfo(RadioInfo<'a>),
    /// `FA<9 digits>;` — VFO-A frequency in Hz.
    VfoA(u32),
    /// `FB<9 digits>;` — VFO-B frequency in Hz.
    VfoB(u32),
    /// `MD0<c>;` — Active operating mode.
    Mode(CatMode),
    /// `TX<0..2>;` — Transmit state (`0`=RX, `1`=CAT TX, `2`=Radio TX).
    Tx(u8),
    /// `MX<0|1>;` — MOX state.
    Mox(bool),
    /// `AI<0|1>;` — Auto Information state.
    AutoInfo(bool),
    /// `ST<0|1>;` — Split state.
    Split(bool),
    /// `LK<0|1>;` — Dial lock state.
    Lock(bool),
    /// `FS<0|1>;` — Fast tuning step state.
    Fast(bool),
    /// `PC<3 digits>;` — TX RF power in watts.
    Power(u8),
    /// `KS<3 digits>;` — CW keyer speed in WPM.
    KeySpeed(u8),
    /// `KP<2 digits>;` — CW pitch code (`0..=75`).
    CwPitch(u8),
    /// `KR<0|1>;` — Internal CW keyer on/off.
    Keyer(bool),
    /// `BI<0|1>;` — CW break-in on/off.
    BreakIn(bool),
    /// `SD<4 digits>;` — CW break-in delay in ms.
    BreakInDelay(u16),
    /// `GT0<0..6>;` — AGC mode.
    Agc(u8),
    /// `SH0<narrow><code2>;` — Filter width setting.
    Width {
        /// Narrow flag (`0` or `1`).
        narrow: bool,
        /// Width code (`0..=21`).
        code: u8,
    },
    /// `IS0<0|1><±nnnn>;` — IF shift setting.
    IfShift {
        /// Shift enabled.
        enabled: bool,
        /// Signed offset in Hz.
        offset_hz: i16,
    },
    /// `NA0<0|1>;` — Narrow flag.
    Narrow(bool),
    /// `BC0<0|1>;` — Auto Notch (`DNF`) on/off.
    AutoNotch(bool),
    /// `BP0<0|1><3 digits>;` — Manual Notch enable or frequency.
    ManualNotch {
        /// `false` = enable, `true` = frequency (×10 Hz).
        freq: bool,
        /// Wire value.
        value: u16,
    },
    /// `NR0<0|1>;` — Digital Noise Reduction on/off.
    NrEnabled(bool),
    /// `RL0<2 digits>;` — Digital Noise Reduction level (`1..=15`).
    NrLevel(u8),
    /// `NB0<0|1>;` — Noise Blanker on/off.
    NbEnabled(bool),
    /// `NL0<3 digits>;` — Noise Blanker level (`0..=10`).
    NbLevel(u8),
    /// `PA0<0|1>;` — Preamp/IPO state (`false`=IPO, `true`=AMP1).
    Preamp(bool),
    /// `RA0<0|1>;` — RF Attenuator state.
    Attenuator(bool),
    /// `AG0<3 digits>;` — AF gain (`0..=255`).
    AfGain(u8),
    /// `RG0<3 digits>;` — RF gain (`0..=30`).
    RfGain(u8),
    /// `SQ0<3 digits>;` — Squelch (`0..=100`).
    Squelch(u8),
    /// `MG<3 digits>;` — Mic gain (`0..=100`).
    MicGain(u8),
    /// `ML<0|1><3 digits>;` — TX monitor on/off or level.
    Monitor {
        /// `false` = on/off, `true` = level.
        level: bool,
        /// Value.
        value: u8,
    },
    /// `PL<3 digits>;` — Speech processor level (`0..=100`).
    ProcLevel(u8),
    /// `PR<0|1><0|1>;` — Speech processor or EQ on/off.
    ProcEq {
        /// `false` = processor, `true` = EQ.
        eq: bool,
        /// Enable flag.
        on: bool,
    },
    /// `VX<0|1>;` — VOX on/off.
    Vox(bool),
    /// `VG<3 digits>;` — VOX gain (`0..=100`).
    VoxGain(u8),
    /// `VD<4 digits>;` — VOX delay in ms.
    VoxDelay(u16),
    /// `AC00<0..2>;` — Antenna tuner status.
    Tuner(u8),
    /// `BY<0|1>0;` — RX busy/squelch status.
    Busy(bool),
    /// `UL<0|1>;` — PLL unlock status.
    PllUnlock(bool),
    /// `PS<0|1>;` — Radio power state.
    PowerState(bool),
    /// `SM0<3 digits>;` — S-meter value (`0..=255`).
    SMeter(u8),
    /// `RM<ch><3 digits>;` — Meter channel reading (`0..=255`).
    Meter {
        /// Channel digit (`0..=7`).
        channel: u8,
        /// Reading (`0..=255`).
        value: u8,
    },
    /// `EX<mm><ii><value>;` — Numbered menu item reply.
    Menu {
        /// Menu section (`01..=18`).
        section: u8,
        /// Item number (`01..=99`).
        item: u8,
        /// Raw ASCII value tail.
        value: &'a str,
    },
    /// `CF0<0|1>0;` — Clarifier enable state.
    Clarifier(bool),
    /// `CS<0|1>;` — CW Spot state.
    CwSpot(bool),
    /// `CN0<0|1><3 digits>;` — CTCSS tone or DCS code index.
    ToneNumber {
        /// `false` = CTCSS, `true` = DCS.
        dcs: bool,
        /// Table index.
        index: u8,
    },
    /// `CT0<0..3>;` — CTCSS/DCS mode.
    CtcssMode(u8),
    /// `CO0<0..3><4 digits>;` — Contour / APF setting.
    ContourApf {
        /// Sub-parameter `0..=3`.
        param: u8,
        /// Wire value.
        value: u16,
    },
    /// `DA<c2><k2><l2><t2>;` — Display contrast and dimmers (`1..=15`).
    Dimmer {
        /// Contrast.
        contrast: u8,
        /// Key illumination.
        key: u8,
        /// LCD backlight.
        lcd: u8,
        /// TX/BUSY LED dimmer.
        led: u8,
    },
    /// `KM<1..5><text>;` — CW keyer memory text.
    KeyerMemory {
        /// Channel `1..=5`.
        channel: u8,
        /// Text content.
        text: &'a str,
    },
    /// `LM0<0..5>;` — DVS load/record message state.
    LoadMessage(u8),
    /// `PB0<0..5>;` — DVS playback state.
    Playback(u8),
    /// `MC<ch3>;` — Active memory channel name.
    MemChannel(&'a str),
    /// `MR<25 chars>;` — Memory channel record.
    Memory(RadioInfo<'a>),
    /// `MS<0..4>;` — Active TX meter switch.
    MeterSwitch(u8),
    /// `OS0<0..2>;` — Repeater shift (`0`=simplex, `1`=`+`, `2`=`-`).
    RepeaterShift(u8),
    /// `RI<p><0|1>;` — Radio Info flag (`'0'`=HI-SWR, `'3'`=REC, `'4'`=PLAY, `'A'`=TX, `'B'`=BUSY, `'C'`=SPLIT).
    RadioInfoFlag {
        /// Flag selector character.
        code: char,
        /// Active state.
        active: bool,
    },
    /// `RS<0|1>;` — Radio status (`false`=normal, `true`=menu active).
    RadioStatus(bool),
    /// `SC<0..2>;` — Scan state (`0`=off, `1`=up, `2`=down).
    Scan(u8),
    /// `TS<0|1>;` — TXW state.
    TxWatch(bool),
    /// Any other valid `;`-terminated ASCII reply (without the trailing `;`).
    Raw(&'a str),
}

/// Event yielded by [`CatParser::feed_byte`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CatEvent<'a> {
    /// Complete `;`-terminated CAT response.
    Response(CatResponse<'a>),
    /// Inbound line exceeded [`MAX_CAT_LINE_LEN`] and was discarded until the next `;`.
    Overflow,
}

/// Zero-allocation streaming parser for `;`-terminated FT-891 CAT responses.
#[derive(Debug, Clone)]
pub struct CatParser {
    buf: [u8; MAX_CAT_LINE_LEN],
    len: usize,
    overflowed: bool,
}

impl CatParser {
    /// Creates an empty parser.
    pub const fn new() -> Self {
        Self {
            buf: [0u8; MAX_CAT_LINE_LEN],
            len: 0,
            overflowed: false,
        }
    }

    /// Resets any partial line.
    pub fn reset(&mut self) {
        self.len = 0;
        self.overflowed = false;
    }

    /// Feeds one byte from the CAT UART.
    pub fn feed_byte(&mut self, byte: u8) -> Option<CatEvent<'_>> {
        if byte == b';' {
            if self.overflowed {
                self.len = 0;
                self.overflowed = false;
                return Some(CatEvent::Overflow);
            }
            let n = self.len;
            self.len = 0;
            if n == 0 {
                return None;
            }
            let text = core::str::from_utf8(&self.buf[..n]).ok()?;
            return Some(CatEvent::Response(decode_response(text)));
        }
        if self.overflowed {
            return None;
        }
        if self.len >= MAX_CAT_LINE_LEN {
            self.overflowed = true;
            return None;
        }
        self.buf[self.len] = byte;
        self.len += 1;
        None
    }
}

impl Default for CatParser {
    fn default() -> Self {
        Self::new()
    }
}

fn parse_u32_ascii(s: &str) -> Option<u32> {
    if s.is_empty() {
        return None;
    }
    let mut acc: u32 = 0;
    for &b in s.as_bytes() {
        if !b.is_ascii_digit() {
            return None;
        }
        acc = acc.checked_mul(10)?.checked_add(u32::from(b - b'0'))?;
    }
    Some(acc)
}

fn parse_u16_ascii(s: &str) -> Option<u16> {
    u16::try_from(parse_u32_ascii(s)?).ok()
}

fn parse_u8_ascii(s: &str) -> Option<u8> {
    u8::try_from(parse_u32_ascii(s)?).ok()
}

fn parse_bool01(s: &str) -> Option<bool> {
    match s {
        "0" => Some(false),
        "1" => Some(true),
        _ => None,
    }
}

fn parse_signed4(s: &str) -> Option<i16> {
    if s.len() != 5 {
        return None;
    }
    let sign = match s.as_bytes()[0] {
        b'+' => 1i32,
        b'-' => -1i32,
        _ => return None,
    };
    let mag = i32::from(parse_u16_ascii(&s[1..5])?);
    i16::try_from(sign * mag).ok()
}

fn parse_radio_info(rest: &str) -> Option<RadioInfo<'_>> {
    if rest.len() != 25 || !rest.is_ascii() {
        return None;
    }
    Some(RadioInfo {
        mem_channel: &rest[0..3],
        freq_hz: parse_u32_ascii(&rest[3..12])?,
        clarifier_offset_hz: parse_signed4(&rest[12..17])?,
        rx_clarifier: parse_bool01(&rest[17..18])?,
        tx_clarifier: parse_bool01(&rest[18..19])?,
        mode: CatMode::from_wire_char(rest.as_bytes()[19]),
        vfo_mem_mode: parse_u8_ascii(&rest[20..21])?,
        ctcss_mode: parse_u8_ascii(&rest[21..22])?,
        repeater_shift: parse_u8_ascii(&rest[24..25])?,
    })
}

#[allow(clippy::too_many_lines)]
fn decode_response(line: &str) -> CatResponse<'_> {
    if line == "?" {
        return CatResponse::Error;
    }
    if let Some(rest) = line.strip_prefix("ID") {
        return CatResponse::Id(rest);
    }
    if let Some(rest) = line.strip_prefix("VER ") {
        return CatResponse::Versions(rest);
    }
    if let Some(rest) = line.strip_prefix("IF")
        && let Some(info) = parse_radio_info(rest)
    {
        return CatResponse::Info(info);
    }
    if let Some(rest) = line.strip_prefix("OI")
        && let Some(info) = parse_radio_info(rest)
    {
        return CatResponse::OppositeInfo(info);
    }
    if let Some(rest) = line.strip_prefix("FA")
        && rest.len() == 9
        && let Some(hz) = parse_u32_ascii(rest)
    {
        return CatResponse::VfoA(hz);
    }
    if let Some(rest) = line.strip_prefix("FB")
        && rest.len() == 9
        && let Some(hz) = parse_u32_ascii(rest)
    {
        return CatResponse::VfoB(hz);
    }
    if let Some(rest) = line.strip_prefix("MD0")
        && rest.len() == 1
        && let Some(m) = CatMode::from_wire_char(rest.as_bytes()[0])
    {
        return CatResponse::Mode(m);
    }
    if let Some(rest) = line.strip_prefix("TX")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::Tx(v);
    }
    if let Some(rest) = line.strip_prefix("MX")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Mox(b);
    }
    if let Some(rest) = line.strip_prefix("AI")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::AutoInfo(b);
    }
    if let Some(rest) = line.strip_prefix("ST")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Split(b);
    }
    if let Some(rest) = line.strip_prefix("LK")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Lock(b);
    }
    if let Some(rest) = line.strip_prefix("FS")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Fast(b);
    }
    if let Some(rest) = line.strip_prefix("PC")
        && let Some(w) = parse_u8_ascii(rest)
    {
        return CatResponse::Power(w);
    }
    if let Some(rest) = line.strip_prefix("KS")
        && let Some(wpm) = parse_u8_ascii(rest)
    {
        return CatResponse::KeySpeed(wpm);
    }
    if let Some(rest) = line.strip_prefix("KP")
        && let Some(code) = parse_u8_ascii(rest)
    {
        return CatResponse::CwPitch(code);
    }
    if let Some(rest) = line.strip_prefix("KR")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Keyer(b);
    }
    if let Some(rest) = line.strip_prefix("BI")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::BreakIn(b);
    }
    if let Some(rest) = line.strip_prefix("SD")
        && let Some(ms) = parse_u16_ascii(rest)
    {
        return CatResponse::BreakInDelay(ms);
    }
    if let Some(rest) = line.strip_prefix("GT0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::Agc(v);
    }
    if let Some(rest) = line.strip_prefix("SH0")
        && rest.len() == 3
        && let (Some(narrow), Some(code)) = (parse_bool01(&rest[0..1]), parse_u8_ascii(&rest[1..3]))
    {
        return CatResponse::Width { narrow, code };
    }
    if let Some(rest) = line.strip_prefix("IS0")
        && rest.len() == 6
        && let (Some(enabled), Some(offset_hz)) =
            (parse_bool01(&rest[0..1]), parse_signed4(&rest[1..6]))
    {
        return CatResponse::IfShift { enabled, offset_hz };
    }
    if let Some(rest) = line.strip_prefix("NA0")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Narrow(b);
    }
    if let Some(rest) = line.strip_prefix("BC0")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::AutoNotch(b);
    }
    if let Some(rest) = line.strip_prefix("BP0")
        && rest.len() == 4
        && let (Some(freq), Some(value)) = (parse_bool01(&rest[0..1]), parse_u16_ascii(&rest[1..4]))
    {
        return CatResponse::ManualNotch { freq, value };
    }
    if let Some(rest) = line.strip_prefix("NR0")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::NrEnabled(b);
    }
    if let Some(rest) = line.strip_prefix("RL0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::NrLevel(v);
    }
    if let Some(rest) = line.strip_prefix("NB0")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::NbEnabled(b);
    }
    if let Some(rest) = line.strip_prefix("NL0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::NbLevel(v);
    }
    if let Some(rest) = line.strip_prefix("PA0")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Preamp(b);
    }
    if let Some(rest) = line.strip_prefix("RA0")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Attenuator(b);
    }
    if let Some(rest) = line.strip_prefix("AG0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::AfGain(v);
    }
    if let Some(rest) = line.strip_prefix("RG0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::RfGain(v);
    }
    if let Some(rest) = line.strip_prefix("SQ0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::Squelch(v);
    }
    if let Some(rest) = line.strip_prefix("MG")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::MicGain(v);
    }
    if let Some(rest) = line.strip_prefix("ML")
        && rest.len() == 4
        && let (Some(level), Some(value)) = (parse_bool01(&rest[0..1]), parse_u8_ascii(&rest[1..4]))
    {
        return CatResponse::Monitor { level, value };
    }
    if let Some(rest) = line.strip_prefix("PL")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::ProcLevel(v);
    }
    if let Some(rest) = line.strip_prefix("PR")
        && rest.len() == 2
        && let (Some(eq), Some(on)) = (parse_bool01(&rest[0..1]), parse_bool01(&rest[1..2]))
    {
        return CatResponse::ProcEq { eq, on };
    }
    if let Some(rest) = line.strip_prefix("VX")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::Vox(b);
    }
    if let Some(rest) = line.strip_prefix("VG")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::VoxGain(v);
    }
    if let Some(rest) = line.strip_prefix("VD")
        && let Some(ms) = parse_u16_ascii(rest)
    {
        return CatResponse::VoxDelay(ms);
    }
    if let Some(rest) = line.strip_prefix("AC00")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::Tuner(v);
    }
    if let Some(rest) = line.strip_prefix("BY")
        && rest.len() == 2
        && let Some(b) = parse_bool01(&rest[0..1])
    {
        return CatResponse::Busy(b);
    }
    if let Some(rest) = line.strip_prefix("UL")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::PllUnlock(b);
    }
    if let Some(rest) = line.strip_prefix("PS")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::PowerState(b);
    }
    if let Some(rest) = line.strip_prefix("SM0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::SMeter(v);
    }
    if let Some(rest) = line.strip_prefix("RM")
        && rest.len() == 4
        && let (Some(channel), Some(value)) =
            (parse_u8_ascii(&rest[0..1]), parse_u8_ascii(&rest[1..4]))
    {
        return CatResponse::Meter { channel, value };
    }
    if let Some(rest) = line.strip_prefix("EX")
        && rest.len() >= 4
        && let (Some(section), Some(item)) =
            (parse_u8_ascii(&rest[0..2]), parse_u8_ascii(&rest[2..4]))
    {
        return CatResponse::Menu {
            section,
            item,
            value: &rest[4..],
        };
    }
    if let Some(rest) = line.strip_prefix("CF0")
        && rest.len() == 2
        && let Some(b) = parse_bool01(&rest[0..1])
    {
        return CatResponse::Clarifier(b);
    }
    if let Some(rest) = line.strip_prefix("CS")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::CwSpot(b);
    }
    if let Some(rest) = line.strip_prefix("CN0")
        && rest.len() == 4
        && let (Some(dcs), Some(index)) = (parse_bool01(&rest[0..1]), parse_u8_ascii(&rest[1..4]))
    {
        return CatResponse::ToneNumber { dcs, index };
    }
    if let Some(rest) = line.strip_prefix("CT0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::CtcssMode(v);
    }
    if let Some(rest) = line.strip_prefix("CO0")
        && rest.len() == 5
        && let (Some(param), Some(value)) =
            (parse_u8_ascii(&rest[0..1]), parse_u16_ascii(&rest[1..5]))
    {
        return CatResponse::ContourApf { param, value };
    }
    if let Some(rest) = line.strip_prefix("DA")
        && rest.len() == 8
        && let (Some(contrast), Some(key), Some(lcd), Some(led)) = (
            parse_u8_ascii(&rest[0..2]),
            parse_u8_ascii(&rest[2..4]),
            parse_u8_ascii(&rest[4..6]),
            parse_u8_ascii(&rest[6..8]),
        )
    {
        return CatResponse::Dimmer {
            contrast,
            key,
            lcd,
            led,
        };
    }
    if let Some(rest) = line.strip_prefix("KM")
        && !rest.is_empty()
        && let Some(channel) = parse_u8_ascii(&rest[0..1])
    {
        return CatResponse::KeyerMemory {
            channel,
            text: &rest[1..],
        };
    }
    if let Some(rest) = line.strip_prefix("LM0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::LoadMessage(v);
    }
    if let Some(rest) = line.strip_prefix("PB0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::Playback(v);
    }
    if let Some(rest) = line.strip_prefix("MC")
        && rest.len() == 3
    {
        return CatResponse::MemChannel(rest);
    }
    if let Some(rest) = line.strip_prefix("MR")
        && let Some(info) = parse_radio_info(rest)
    {
        return CatResponse::Memory(info);
    }
    if let Some(rest) = line.strip_prefix("MS")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::MeterSwitch(v);
    }
    if let Some(rest) = line.strip_prefix("OS0")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::RepeaterShift(v);
    }
    if let Some(rest) = line.strip_prefix("RI")
        && rest.len() == 2
        && let Some(active) = parse_bool01(&rest[1..2])
    {
        return CatResponse::RadioInfoFlag {
            code: rest.as_bytes()[0] as char,
            active,
        };
    }
    if let Some(rest) = line.strip_prefix("RS")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::RadioStatus(b);
    }
    if let Some(rest) = line.strip_prefix("SC")
        && let Some(v) = parse_u8_ascii(rest)
    {
        return CatResponse::Scan(v);
    }
    if let Some(rest) = line.strip_prefix("TS")
        && let Some(b) = parse_bool01(rest)
    {
        return CatResponse::TxWatch(b);
    }
    CatResponse::Raw(line)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed_str<'a>(p: &'a mut CatParser, s: &str) -> Option<CatEvent<'a>> {
        let bytes = s.as_bytes();
        let (&last, prefix) = bytes.split_last()?;
        for &b in prefix {
            assert!(p.feed_byte(b).is_none());
        }
        p.feed_byte(last)
    }

    #[test]
    fn decodes_standard_and_if_cat_responses() {
        let mut p = CatParser::new();
        assert_eq!(
            feed_str(&mut p, "FA007074000;"),
            Some(CatEvent::Response(CatResponse::VfoA(7_074_000)))
        );
        assert_eq!(
            feed_str(&mut p, "MD03;"),
            Some(CatEvent::Response(CatResponse::Mode(CatMode::Cwu)))
        );
        assert_eq!(
            feed_str(&mut p, "PC050;"),
            Some(CatEvent::Response(CatResponse::Power(50)))
        );
        assert_eq!(
            feed_str(&mut p, "IS01-0120;"),
            Some(CatEvent::Response(CatResponse::IfShift {
                enabled: true,
                offset_hz: -120
            }))
        );
        assert_eq!(
            feed_str(&mut p, "IF001014074000+005010200000;"),
            Some(CatEvent::Response(CatResponse::Info(RadioInfo {
                mem_channel: "001",
                freq_hz: 14_074_000,
                clarifier_offset_hz: 50,
                rx_clarifier: true,
                tx_clarifier: false,
                mode: Some(CatMode::Usb),
                vfo_mem_mode: 0,
                ctcss_mode: 0,
                repeater_shift: 0,
            })))
        );
        assert_eq!(
            feed_str(&mut p, "EX07111;"),
            Some(CatEvent::Response(CatResponse::Menu {
                section: 7,
                item: 11,
                value: "1"
            }))
        );
        assert_eq!(
            feed_str(&mut p, "?;"),
            Some(CatEvent::Response(CatResponse::Error))
        );
    }
}
