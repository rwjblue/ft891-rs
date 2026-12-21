//! Zero-copy typed decoders for all 11 MAIN → Head framed commands and control signals.

use crate::wire::main_cmd;

/// Decoded MAIN → Head frame borrowing its payload slice directly from the parser buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MainFrame<'a> {
    /// `0x20` — Standard operating screen (182 B payload).
    Operating(OperatingScreen<'a>),
    /// `0x21` — Spectrum scope screen (182 B base + 184 B scope).
    Scope(ScopeScreen<'a>),
    /// `0x31` — Immediate RGB status LED update (1 B payload).
    Leds(LedState),
    /// `0x40` — Numbered menu list (182 B base + 202 B menu list).
    MenuList(MenuListScreen<'a>),
    /// `0x42` — Three-row list or alpha-tag text editor (182 B base + 196 B edit block).
    TextEdit(TextEditScreen<'a>),
    /// `0x43` — Popup icon/button grid (`F-LIST`, Band, Mode, Meter, AGC, Factory Reset).
    FunctionGrid(FunctionGridScreen<'a>),
    /// `0x70` — Startup splash banner + BCD voltage + initial operating & scope state.
    StartupMessage(StartupMessageScreen<'a>),
    /// `0x71` — Four-line Version Info text screen (100 B payload).
    VersionInfo(VersionInfoScreen<'a>),
    /// `0x72` — Service Alignment Mode `ADJ` two-row quick-adjustment screen.
    ServiceAdj(ServiceAdjScreen<'a>),
    /// `0x74` — Hardware LCD/LED test (`false` = all black/off, `true` = all white/on).
    TestMode(bool),
    /// `0x76` — Firmware `WRITE MODE` screen + LED bits.
    WriteMode(LedState),
    /// Unframed `0x5a 0x5a` — `DSP WRITE MODE` steady screen.
    DspWriteMode,
    /// Unframed `0x55` — `DSP WRITE MODE` error blink.
    DspWriteBlink,
}

impl<'a> MainFrame<'a> {
    /// Decodes a checksum-verified framed MAIN packet from `(cmd, payload)`.
    pub fn decode(cmd: u8, payload: &'a [u8]) -> Option<Self> {
        match cmd {
            main_cmd::OPERATING if payload.len() == 182 => {
                Some(Self::Operating(OperatingScreen { base: payload }))
            }
            main_cmd::SCOPE if payload.len() == 366 => Some(Self::Scope(ScopeScreen {
                base: OperatingScreen {
                    base: &payload[..182],
                },
                scope: &payload[182..366],
            })),
            main_cmd::LEDS if payload.len() == 1 => Some(Self::Leds(LedState(payload[0]))),
            main_cmd::MENU_LIST if payload.len() == 384 => Some(Self::MenuList(MenuListScreen {
                base: OperatingScreen {
                    base: &payload[..182],
                },
                ext: &payload[182..384],
            })),
            main_cmd::TEXT_EDIT if payload.len() == 378 => Some(Self::TextEdit(TextEditScreen {
                base: OperatingScreen {
                    base: &payload[..182],
                },
                ext: &payload[182..378],
            })),
            main_cmd::FUNCTION_GRID if payload.len() == 291 => {
                Some(Self::FunctionGrid(FunctionGridScreen {
                    base: OperatingScreen {
                        base: &payload[..182],
                    },
                    ext: &payload[182..291],
                }))
            }
            main_cmd::STARTUP_MESSAGE if payload.len() == 379 => {
                Some(Self::StartupMessage(StartupMessageScreen {
                    base: OperatingScreen {
                        base: &payload[..182],
                    },
                    banner: &payload[182..195],
                    scope: &payload[195..379],
                }))
            }
            main_cmd::VERSION_INFO if payload.len() == 100 => {
                Some(Self::VersionInfo(VersionInfoScreen { data: payload }))
            }
            main_cmd::SERVICE_ADJ if payload.len() == 240 => {
                Some(Self::ServiceAdj(ServiceAdjScreen {
                    base: OperatingScreen {
                        base: &payload[..182],
                    },
                    ext: &payload[182..240],
                }))
            }
            main_cmd::TEST_MODE if payload.len() == 1 => Some(Self::TestMode(payload[0] != 0)),
            main_cmd::WRITE_MODE if payload.len() == 1 => {
                Some(Self::WriteMode(LedState(payload[0])))
            }
            _ => None,
        }
    }
}

/// Operating mode index carried in `op_vfoa_mode` / `op_vfob_mode` (`0..=10`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum OperatingMode {
    /// Lower sideband (`LSB`).
    Lsb = 0,
    /// Upper sideband (`USB`).
    Usb = 1,
    /// CW upper sideband (`CWU`).
    Cwu = 2,
    /// CW lower sideband (`CWL`).
    Cwl = 3,
    /// Amplitude modulation (`AM`).
    Am = 4,
    /// Frequency modulation (`FM`).
    Fm = 5,
    /// RTTY LSB (`R-L`).
    RttyL = 6,
    /// RTTY USB (`R-U`).
    RttyU = 7,
    /// DATA LSB (`D-L`).
    DataL = 8,
    /// DATA USB (`D-U`).
    DataU = 9,
    /// Blank / unspecified mode slot (`10`).
    Blank = 10,
}

impl OperatingMode {
    /// Decodes a raw mode byte (`0..=10`).
    pub const fn from_raw(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Lsb),
            1 => Some(Self::Usb),
            2 => Some(Self::Cwu),
            3 => Some(Self::Cwl),
            4 => Some(Self::Am),
            5 => Some(Self::Fm),
            6 => Some(Self::RttyL),
            7 => Some(Self::RttyU),
            8 => Some(Self::DataL),
            9 => Some(Self::DataU),
            10 => Some(Self::Blank),
            _ => None,
        }
    }

    /// Returns the 3-character display label matching stock PANEL (`0x5cce`).
    pub const fn label(self) -> &'static str {
        match self {
            Self::Lsb => "LSB",
            Self::Usb => "USB",
            Self::Cwu => "CWU",
            Self::Cwl => "CWL",
            Self::Am => "AM ",
            Self::Fm => "FM ",
            Self::RttyL => "R-L",
            Self::RttyU => "R-U",
            Self::DataL => "D-L",
            Self::DataU => "D-U",
            Self::Blank => "   ",
        }
    }
}

/// Three-channel front-panel status LED byte from command `0x31` or `0x76`.
///
/// Verified live against stock `MAIN 01-10` in `RadioSim`:
/// - Bit 6 (`0x40`) → `PANEL 0xfffba6` bit 6: **TX (red)**
/// - Bit 5 (`0x20`) → `PANEL 0xfffba6` bit 7: **RX / BUSY (green)**
/// - Bit 7 (`0x80`) → `PANEL 0xfffba6` bit 5: **Aux / CW ZIN / tone (blue)**
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LedState(pub u8);

impl LedState {
    /// Bit 6 (`0x40`): TX (red) indicator.
    pub const fn tx(self) -> bool {
        (self.0 & 0x40) != 0
    }

    /// Bit 5 (`0x20`): RX / BUSY / PLL-unlock (green) indicator.
    pub const fn busy(self) -> bool {
        (self.0 & 0x20) != 0
    }

    /// Bit 7 (`0x80`): Aux / CW ZIN / FM tone-match (blue) indicator.
    pub const fn aux(self) -> bool {
        (self.0 & 0x80) != 0
    }

    /// Raw masked byte (`bits 7..5`).
    pub const fn raw(self) -> u8 {
        self.0 & 0xe0
    }
}

/// Meter peak-hold setting decoded from `op_meter_mode` bits `7..6`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeakHold {
    /// Peak hold disabled.
    Off,
    /// 0.5 second hold.
    HalfSec,
    /// 1.0 second hold.
    OneSec,
    /// 2.0 second hold.
    TwoSec,
}

/// TX meter scale decoded from `op_meter_mode` bits `2..0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxMeterScale {
    /// Forward RF output power (`PO`).
    Po,
    /// Automatic Level Control (`ALC`).
    Alc,
    /// Standing Wave Ratio (`SWR`).
    Swr,
    /// Speech processor compression (`COMP`).
    Comp,
    /// PA drain current (`ID`).
    Id,
    /// Unrecognized scale code (`5..=7`).
    Other(u8),
}

/// Decoded `op_meter_mode` (base payload offset `12`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MeterMode {
    /// Peak hold duration.
    pub peak_hold: PeakHold,
    /// `true` when transmitting (TX scale active), `false` when receiving (S-meter).
    pub is_tx: bool,
    /// Active TX meter scale (meaningful when `is_tx` is `true`).
    pub tx_scale: TxMeterScale,
}

impl MeterMode {
    /// Decodes raw `op_meter_mode` byte.
    pub const fn from_raw(raw: u8) -> Self {
        let peak_hold = match (raw >> 6) & 0x03 {
            0 => PeakHold::Off,
            1 => PeakHold::HalfSec,
            2 => PeakHold::OneSec,
            _ => PeakHold::TwoSec,
        };
        let is_tx = (raw & 0x10) != 0;
        let tx_scale = match raw & 0x07 {
            0 => TxMeterScale::Po,
            1 => TxMeterScale::Alc,
            2 => TxMeterScale::Swr,
            3 => TxMeterScale::Comp,
            4 => TxMeterScale::Id,
            other => TxMeterScale::Other(other),
        };
        Self {
            peak_hold,
            is_tx,
            tx_scale,
        }
    }
}

/// Overlay visibility flags (`op_overlay_flags`, base payload offset `7`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OverlayFlags(pub u8);

impl OverlayFlags {
    /// Bit 6: QMB banner overlay (highest priority in stock PANEL).
    pub const fn qmb(self) -> bool {
        (self.0 & 0x40) != 0
    }

    /// Bit 5: DSP / SQL adjustment popup overlay.
    pub const fn dsp_popup(self) -> bool {
        (self.0 & 0x20) != 0
    }

    /// Bit 4: Top-right toast width (`true` = 5 chars, `false` = 6 chars).
    pub const fn top_right_five_chars(self) -> bool {
        (self.0 & 0x10) != 0
    }

    /// Bit 3: Place 2-line center toast on the lower rows instead of upper rows.
    pub const fn center_toast_lower(self) -> bool {
        (self.0 & 0x08) != 0
    }

    /// Bit 2: Top-right alert toast (`REC`, `PLAY`, `TOT`, `APO`).
    pub const fn top_right_toast(self) -> bool {
        (self.0 & 0x04) != 0
    }

    /// Bit 1: Top-center alert toast (`HI-SWR`, `WAIT`).
    pub const fn top_center_toast(self) -> bool {
        (self.0 & 0x02) != 0
    }

    /// Bit 0: Two-line center toast box.
    pub const fn center_toast(self) -> bool {
        (self.0 & 0x01) != 0
    }
}

/// DSP / SQL popup kind (`op_dsp_popup_kind`, base payload offset `8`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DspPopupKind {
    /// IF SHIFT (signed 16-bit Hz).
    Shift = 0,
    /// Filter WIDTH (unsigned 16-bit Hz).
    Width = 1,
    /// Manual NOTCH (unsigned 16-bit × 10 Hz).
    Notch = 2,
    /// Digital Noise Reduction level (`1..=15`).
    Dnr = 3,
    /// CONTOUR type A / notch (unsigned 16-bit × 10 Hz).
    ContourA = 4,
    /// CONTOUR type B / peak (unsigned 16-bit × 10 Hz).
    ContourB = 5,
    /// CW Audio Peak Filter offset (signed 8-bit × 10 Hz).
    Apf = 6,
    /// Squelch level (`0..=100`).
    Sql = 7,
}

/// Decoded DSP/SQL popup with scaled units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DspPopup {
    /// IF SHIFT in Hz (signed).
    ShiftHz(i16),
    /// Filter WIDTH in Hz.
    WidthHz(u16),
    /// Manual NOTCH frequency in Hz (wire value × 10).
    NotchHz(u32),
    /// DNR level (`0..=15`).
    DnrLevel(u8),
    /// CONTOUR type A frequency in Hz (wire value × 10).
    ContourAHz(u32),
    /// CONTOUR type B frequency in Hz (wire value × 10).
    ContourBHz(u32),
    /// CW APF offset in Hz (signed wire byte × 10).
    ApfOffsetHz(i16),
    /// Squelch level (`0..=100`).
    SqlLevel(u8),
}

impl DspPopup {
    /// Decodes `(kind, val_hi, val_lo)` into a typed value with physical units.
    pub const fn decode(kind: u8, val_hi: u8, val_lo: u8) -> Self {
        let raw_u16 = u16::from_be_bytes([val_hi, val_lo]);
        match kind {
            0 => Self::ShiftHz(raw_u16 as i16),
            1 => Self::WidthHz(raw_u16),
            2 => Self::NotchHz((raw_u16 as u32) * 10),
            3 => Self::DnrLevel(if val_lo > 15 { 15 } else { val_lo }),
            4 => Self::ContourAHz((raw_u16 as u32) * 10),
            5 => Self::ContourBHz((raw_u16 as u32) * 10),
            6 => Self::ApfOffsetHz((val_lo as i8 as i16) * 10),
            _ => Self::SqlLevel(if val_lo > 100 { 100 } else { val_lo }),
        }
    }

    /// Returns the discriminant kind.
    pub const fn kind(self) -> DspPopupKind {
        match self {
            Self::ShiftHz(_) => DspPopupKind::Shift,
            Self::WidthHz(_) => DspPopupKind::Width,
            Self::NotchHz(_) => DspPopupKind::Notch,
            Self::DnrLevel(_) => DspPopupKind::Dnr,
            Self::ContourAHz(_) => DspPopupKind::ContourA,
            Self::ContourBHz(_) => DspPopupKind::ContourB,
            Self::ApfOffsetHz(_) => DspPopupKind::Apf,
            Self::SqlLevel(_) => DspPopupKind::Sql,
        }
    }
}

/// One 4-byte side badge record (`L0..L4` or `R0..R4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Badge {
    /// Raw style flags byte.
    pub flags: u8,
    /// Three ASCII label bytes (padded with spaces/zeros).
    pub text: [u8; 3],
}

impl Badge {
    /// Parses a 4-byte badge record.
    pub const fn from_bytes(raw: [u8; 4]) -> Self {
        Self {
            flags: raw[0],
            text: [raw[1], raw[2], raw[3]],
        }
    }

    /// Bit 7: badge slot is visible.
    pub const fn visible(self) -> bool {
        (self.flags & 0x80) != 0
    }

    /// Bit 6: badge renders filled / inverted.
    pub const fn inverted(self) -> bool {
        (self.flags & 0x40) != 0
    }

    /// Bit 5: 2-character centered style.
    pub const fn centered_two_char(self) -> bool {
        (self.flags & 0x20) != 0
    }

    /// Returns the label bytes as UTF-8 if valid ASCII/UTF-8.
    pub fn as_str(&self) -> Option<&str> {
        core::str::from_utf8(&self.text).ok()
    }
}

/// One 6-byte bottom softkey record (`[attr, c0..c4]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Softkey {
    /// Raw attribute byte (bit 7 = inverted, bit 6 = blink, bits 2..0 = length).
    pub attr: u8,
    /// Up to 5 character bytes.
    pub chars: [u8; 5],
}

impl Softkey {
    /// Parses a 6-byte softkey slot.
    pub const fn from_bytes(raw: [u8; 6]) -> Self {
        Self {
            attr: raw[0],
            chars: [raw[1], raw[2], raw[3], raw[4], raw[5]],
        }
    }

    /// Bit 7: active / inverted box.
    pub const fn inverted(self) -> bool {
        (self.attr & 0x80) != 0
    }

    /// Bit 6: blinking softkey box.
    pub const fn blink(self) -> bool {
        (self.attr & 0x40) != 0
    }

    /// Character count (`0..=5`, capped to `5`).
    pub const fn len(self) -> usize {
        let n = (self.attr & 0x07) as usize;
        if n > 5 { 5 } else { n }
    }

    /// Returns `true` if the softkey label is empty.
    pub const fn is_empty(self) -> bool {
        self.len() == 0
    }

    /// Returns the active label bytes (`0..len`).
    pub fn label_bytes(&self) -> &[u8] {
        &self.chars[..self.len()]
    }

    /// Returns `true` if this softkey is the special left-arrow (`0x86`) or right-arrow (`0x87`) glyph.
    pub const fn arrow_glyph(self) -> Option<u8> {
        if self.len() == 1 && (self.chars[0] == 0x86 || self.chars[0] == 0x87) {
            Some(self.chars[0])
        } else {
            None
        }
    }

    /// Returns the label as `&str` when valid ASCII/UTF-8 (arrow glyphs `0x86`/`0x87` return `None`).
    pub fn as_str(&self) -> Option<&str> {
        core::str::from_utf8(self.label_bytes()).ok()
    }
}

/// View over the shared 182-byte base operating payload (`0x20` and prefix of `0x21`/`0x40`/`0x42`/`0x43`/`0x70`/`0x72`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OperatingScreen<'a> {
    base: &'a [u8],
}

impl<'a> OperatingScreen<'a> {
    /// Raw 182-byte base payload slice.
    pub const fn raw(&self) -> &'a [u8] {
        self.base
    }

    /// Offset `0`: `0` = blank, `1` = VFO indicator, `>= 2` = memory channel box.
    pub const fn vfo_mem_kind(&self) -> u8 {
        self.base[0]
    }

    /// Offset `1`: VFO-A operating mode.
    pub const fn vfo_a_mode(&self) -> Option<OperatingMode> {
        OperatingMode::from_raw(self.base[1])
    }

    /// Offset `2`: VFO-B operating mode.
    pub const fn vfo_b_mode(&self) -> Option<OperatingMode> {
        OperatingMode::from_raw(self.base[2])
    }

    /// Offset `3` bit 7: `true` if VFO-B is currently the main VFO.
    pub const fn vfo_b_is_main(&self) -> bool {
        (self.base[3] & 0x80) != 0
    }

    /// Effective main-VFO operating mode (accounts for `vfo_b_is_main`).
    pub const fn main_mode(&self) -> Option<OperatingMode> {
        if self.vfo_b_is_main() {
            self.vfo_b_mode()
        } else {
            self.vfo_a_mode()
        }
    }

    /// Effective sub-VFO operating mode.
    pub const fn sub_mode(&self) -> Option<OperatingMode> {
        if self.vfo_b_is_main() {
            self.vfo_a_mode()
        } else {
            self.vfo_b_mode()
        }
    }

    /// Offset `4` bits 7..4: LCD contrast level (`1..=15`).
    pub const fn contrast_level(&self) -> u8 {
        self.base[4] >> 4
    }

    /// Offset `4` bits 3..0: backlight / illumination PWM ch3 (`1..=15`).
    pub const fn pwm_ch3_level(&self) -> u8 {
        self.base[4] & 0x0f
    }

    /// Offset `5` bits 7..4: TMR0 PWM level (`1..=15`).
    pub const fn pwm_tmr0_level(&self) -> u8 {
        self.base[5] >> 4
    }

    /// Offset `5` bits 3..0: TMR1 PWM level (`1..=15`).
    pub const fn pwm_tmr1_level(&self) -> u8 {
        self.base[5] & 0x0f
    }

    /// Offset `7`: overlay visibility flags.
    pub const fn overlays(&self) -> OverlayFlags {
        OverlayFlags(self.base[7])
    }

    /// Offsets `8..10`: active DSP/SQL popup if `overlays().dsp_popup()` is set.
    pub const fn dsp_popup(&self) -> Option<DspPopup> {
        if self.overlays().dsp_popup() {
            Some(DspPopup::decode(self.base[8], self.base[9], self.base[10]))
        } else {
            None
        }
    }

    /// Offset `11`: QMB index (`0..=5`) if `overlays().qmb()` is set.
    pub const fn qmb_index(&self) -> Option<u8> {
        if self.overlays().qmb() {
            Some(self.base[11])
        } else {
            None
        }
    }

    /// Offset `12`: meter peak-hold, RX/TX selector, and TX scale.
    pub const fn meter_mode(&self) -> MeterMode {
        MeterMode::from_raw(self.base[12])
    }

    /// Offset `13`: raw meter bar value (`0..=255`).
    pub const fn meter_value(&self) -> u8 {
        self.base[13]
    }

    /// Offset `14` bit 7: return to scope screen after `0x70` hold expires.
    pub const fn return_to_scope(&self) -> bool {
        (self.base[14] & 0x80) != 0
    }

    /// Offsets `16..18`: 3-char memory channel number text.
    pub fn mem_channel_text(&self) -> &'a [u8] {
        &self.base[16..19]
    }

    /// Offset `19`: raw main-frequency formatting flags.
    pub const fn main_freq_flags(&self) -> u8 {
        self.base[19]
    }

    /// Offset `19` bit 0: `true` if main area shows 12-char alpha tag instead of frequency.
    pub const fn main_shows_alpha_tag(&self) -> bool {
        (self.base[19] & 0x01) != 0
    }

    /// Offsets `20..23`: raw 4-byte packed-BCD main frequency (8 digits, MSN first, 1 Hz LSD).
    pub const fn main_freq_bcd(&self) -> [u8; 4] {
        [self.base[20], self.base[21], self.base[22], self.base[23]]
    }

    /// Decoded main VFO frequency in Hz (from 8 packed-BCD digits, 1 Hz LSD, e.g. `07 07 40 00` = `7_074_000` Hz).
    pub const fn main_freq_hz(&self) -> Option<u32> {
        decode_freq_bcd_hz(self.main_freq_bcd())
    }

    /// Offsets `24..35`: 12-char ASCII alpha tag.
    pub fn alpha_tag(&self) -> &'a [u8] {
        &self.base[24..36]
    }

    /// Offset `36`: raw sub-frequency formatting flags.
    pub const fn sub_freq_flags(&self) -> u8 {
        self.base[36]
    }

    /// Offsets `37..40`: raw 4-byte packed-BCD sub frequency (8 digits, 1 Hz LSD).
    pub const fn sub_freq_bcd(&self) -> [u8; 4] {
        [self.base[37], self.base[38], self.base[39], self.base[40]]
    }

    /// Decoded sub VFO frequency in Hz (from 8 packed-BCD digits, 1 Hz LSD).
    pub const fn sub_freq_hz(&self) -> Option<u32> {
        decode_freq_bcd_hz(self.sub_freq_bcd())
    }

    /// Offsets `41..55`: 15-char sub-row text line (e.g., Clarifier offset when `sub_freq_flags() & 1 != 0`).
    pub fn sub_text_line(&self) -> &'a [u8] {
        &self.base[41..56]
    }

    /// Left side badge `L0..L4` (`index` in `0..5`).
    pub const fn left_badge(&self, index: usize) -> Option<Badge> {
        if index >= 5 {
            return None;
        }
        let off = 56 + index * 4;
        Some(Badge::from_bytes([
            self.base[off],
            self.base[off + 1],
            self.base[off + 2],
            self.base[off + 3],
        ]))
    }

    /// Offset `76` bit 7: `LOCK` icon active.
    pub const fn dial_locked(&self) -> bool {
        (self.base[76] & 0x80) != 0
    }

    /// Right side badge `R0..R4` (`index` in `0..5`).
    pub const fn right_badge(&self, index: usize) -> Option<Badge> {
        if index >= 5 {
            return None;
        }
        let off = 80 + index * 4;
        Some(Badge::from_bytes([
            self.base[off],
            self.base[off + 1],
            self.base[off + 2],
            self.base[off + 3],
        ]))
    }

    /// Bottom softkey `0..4` (`0=[A]`, `1=[B]`, `2=[C]`, `3=[CLAR]/PG`).
    pub const fn softkey(&self, index: usize) -> Option<Softkey> {
        if index >= 4 {
            return None;
        }
        let off = 100 + index * 6;
        Some(Softkey::from_bytes([
            self.base[off],
            self.base[off + 1],
            self.base[off + 2],
            self.base[off + 3],
            self.base[off + 4],
            self.base[off + 5],
        ]))
    }

    /// Offsets `124..137`: 14-char top line of two-line center toast.
    pub fn toast_center_line1(&self) -> &'a [u8] {
        &self.base[124..138]
    }

    /// Offsets `138..151`: 14-char bottom line of two-line center toast.
    pub fn toast_center_line2(&self) -> &'a [u8] {
        &self.base[138..152]
    }

    /// Offsets `152..161`: 10-char top-center alert banner.
    pub fn toast_top_center(&self) -> &'a [u8] {
        &self.base[152..162]
    }

    /// Offsets `162..167`: 6-char top-right alert banner.
    pub fn toast_top_right(&self) -> &'a [u8] {
        &self.base[162..168]
    }

    /// Offsets `168..169`: patch extension slot (used by `dual-tx-meter`; zero on stock MAIN).
    pub const fn dual_tx_meter_slot(&self) -> [u8; 2] {
        [self.base[168], self.base[169]]
    }

    /// Offsets `180..181`: patch extension slot carrying 2-byte BCD supply voltage in decivolts
    /// when the `voltmeter` MAIN patch is installed (zero on stock MAIN).
    pub const fn voltmeter_bcd_decivolts(&self) -> Option<u16> {
        let hi = self.base[180];
        let lo = self.base[181];
        if hi == 0 && lo == 0 {
            return None;
        }
        decode_voltage_bcd_decivolts(hi, lo)
    }
}

/// Spectrum scope span code decoded from `scope_span_code`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScopeSpan {
    /// 5 kHz span (`0x0177`).
    Khz5,
    /// 10 kHz span (`0x02ee`).
    Khz10,
    /// 20 kHz span (`0x05dc`).
    Khz20,
    /// 50 kHz span (`0x0ea6`).
    Khz50,
    /// 100 kHz span (any other code).
    Khz100,
}

impl ScopeSpan {
    /// Decodes a 16-bit big-endian span code.
    pub const fn from_raw(code: u16) -> Self {
        match code {
            0x0177 => Self::Khz5,
            0x02ee => Self::Khz10,
            0x05dc => Self::Khz20,
            0x0ea6 => Self::Khz50,
            _ => Self::Khz100,
        }
    }

    /// Span width in kHz.
    pub const fn khz(self) -> u16 {
        match self {
            Self::Khz5 => 5,
            Self::Khz10 => 10,
            Self::Khz20 => 20,
            Self::Khz50 => 50,
            Self::Khz100 => 100,
        }
    }
}

/// `0x21` spectrum scope screen (182 B base + 184 B scope extension).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScopeScreen<'a> {
    /// Shared 182-byte base operating payload.
    pub base: OperatingScreen<'a>,
    scope: &'a [u8],
}

impl<'a> ScopeScreen<'a> {
    /// Vertical baseline offset (`0`, `1`, or `2`).
    pub const fn level_offset(&self) -> u8 {
        self.scope[0]
    }

    /// Scope frequency span.
    pub const fn span(&self) -> ScopeSpan {
        ScopeSpan::from_raw(u16::from_be_bytes([self.scope[1], self.scope[2]]))
    }

    /// 32-bit big-endian RX marker frequency.
    pub const fn rx_freq(&self) -> u32 {
        u32::from_be_bytes([self.scope[3], self.scope[4], self.scope[5], self.scope[6]])
    }

    /// 32-bit big-endian TX marker frequency.
    pub const fn tx_freq(&self) -> u32 {
        u32::from_be_bytes([self.scope[7], self.scope[8], self.scope[9], self.scope[10]])
    }

    /// 32-bit big-endian scope center frequency.
    pub const fn center_freq(&self) -> u32 {
        u32::from_be_bytes([
            self.scope[11],
            self.scope[12],
            self.scope[13],
            self.scope[14],
        ])
    }

    /// The 151 unsigned spectrum trace amplitude bins.
    pub fn trace_bins(&self) -> &'a [u8] {
        &self.scope[15..166]
    }

    /// Scope bottom softkey `0..3`.
    pub const fn softkey(&self, index: usize) -> Option<Softkey> {
        if index >= 3 {
            return None;
        }
        let off = 166 + index * 6;
        Some(Softkey::from_bytes([
            self.scope[off],
            self.scope[off + 1],
            self.scope[off + 2],
            self.scope[off + 3],
            self.scope[off + 4],
            self.scope[off + 5],
        ]))
    }
}

/// One 50-byte row inside a `0x40` numbered menu list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MenuRow<'a> {
    row: &'a [u8],
}

impl<'a> MenuRow<'a> {
    /// 5-char menu number (e.g., `07-11`).
    pub fn number(&self) -> &'a [u8] {
        &self.row[0..5]
    }

    /// 10-char menu group name.
    pub fn group(&self) -> &'a [u8] {
        &self.row[5..15]
    }

    /// 15-char item title.
    pub fn title(&self) -> &'a [u8] {
        &self.row[15..30]
    }

    /// 10-char live value string rendered by stock PANEL (MAIN stages up to 15 bytes at `35..50`).
    pub fn value(&self) -> &'a [u8] {
        &self.row[35..45]
    }
}

/// `0x40` numbered menu list screen (4 visible rows).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MenuListScreen<'a> {
    /// Shared 182-byte base operating payload.
    pub base: OperatingScreen<'a>,
    ext: &'a [u8],
}

impl<'a> MenuListScreen<'a> {
    /// Highlighted visible row index (`0..=3`).
    pub const fn selected_row(&self) -> usize {
        (self.ext[0] & 0x03) as usize
    }

    /// Bit 3: `true` when editing/inverting the selected row's value.
    pub const fn invert_selected(&self) -> bool {
        (self.ext[0] & 0x08) != 0
    }

    /// Returns visible row `0..4`.
    pub fn row(&self, index: usize) -> Option<MenuRow<'a>> {
        if index >= 4 {
            return None;
        }
        let start = 2 + index * 50;
        Some(MenuRow {
            row: &self.ext[start..start + 50],
        })
    }
}

/// `0x42` dual-mode 3-row list / alpha-tag text editor screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TextEditScreen<'a> {
    /// Shared 182-byte base operating payload.
    pub base: OperatingScreen<'a>,
    ext: &'a [u8],
}

impl<'a> TextEditScreen<'a> {
    /// Cursor index (`0..=49`) in text-edit mode.
    pub const fn cursor_pos(&self) -> u8 {
        self.ext[0] & 0x3f
    }

    /// Selected row (`0..=2`) in 3-row list mode.
    pub const fn selected_row(&self) -> usize {
        (self.ext[1] & 0x03) as usize
    }

    /// `true` = 2-line alpha-tag editor; `false` = 3-row memory/QMB list.
    pub const fn is_text_edit_mode(&self) -> bool {
        (self.ext[1] & 0x08) != 0
    }

    /// `true` if the text-edit cursor should blink.
    pub const fn blink_cursor(&self) -> bool {
        (self.ext[1] & 0x10) != 0
    }

    /// 26-char screen header.
    pub fn header(&self) -> &'a [u8] {
        &self.ext[2..28]
    }

    /// One of the three 50-byte text rows (`0..3`).
    pub fn row(&self, index: usize) -> Option<&'a [u8]> {
        if index >= 3 {
            return None;
        }
        let start = 28 + index * 50;
        Some(&self.ext[start..start + 50])
    }

    /// Bottom softkey `0..3`.
    pub const fn softkey(&self, index: usize) -> Option<Softkey> {
        if index >= 3 {
            return None;
        }
        let off = 178 + index * 6;
        Some(Softkey::from_bytes([
            self.ext[off],
            self.ext[off + 1],
            self.ext[off + 2],
            self.ext[off + 3],
            self.ext[off + 4],
            self.ext[off + 5],
        ]))
    }
}

/// Popup grid layout type (`fgrid_layout_id`, `0..=10`) inside command `0x43`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GridLayout {
    /// `F-LIST` function grid page `0..=5`.
    FunctionList(u8),
    /// Band select (`6`).
    BandSelect,
    /// Mode select (`7`).
    ModeSelect,
    /// Meter select (`8`).
    MeterSelect,
    /// AGC select (`9`).
    AgcSelect,
    /// Factory reset confirmation (`10`).
    FactoryReset,
}

impl GridLayout {
    /// Decodes `fgrid_layout_id` (clamped at 10 as in stock PANEL).
    pub const fn from_raw(id: u8) -> Self {
        match id {
            0..=5 => Self::FunctionList(id),
            6 => Self::BandSelect,
            7 => Self::ModeSelect,
            8 => Self::MeterSelect,
            9 => Self::AgcSelect,
            _ => Self::FactoryReset,
        }
    }
}

/// One 6-byte grid button slot inside command `0x43`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GridSlot {
    /// Attribute byte (bit 7 = inverted/active, bit 5 = Band Select decimal dot, bits 2..0 = length).
    pub attr: u8,
    /// Up to 5 ASCII characters.
    pub chars: [u8; 5],
}

impl GridSlot {
    /// Parses a 6-byte grid button record.
    pub const fn from_bytes(raw: [u8; 6]) -> Self {
        Self {
            attr: raw[0],
            chars: [raw[1], raw[2], raw[3], raw[4], raw[5]],
        }
    }

    /// Bit 7: inverted / active.
    pub const fn inverted(self) -> bool {
        (self.attr & 0x80) != 0
    }

    /// Bit 5: Band Select inserts a decimal dot between digits (e.g., `18` → `1.8`).
    pub const fn has_decimal_dot(self) -> bool {
        (self.attr & 0x20) != 0
    }

    /// Label character count (`0..=5`).
    pub const fn len(self) -> usize {
        let n = (self.attr & 0x07) as usize;
        if n > 5 { 5 } else { n }
    }

    /// Returns `true` if slot is empty.
    pub const fn is_empty(self) -> bool {
        self.len() == 0
    }

    /// Active label bytes.
    pub fn label_bytes(&self) -> &[u8] {
        &self.chars[..self.len()]
    }

    /// Active label as `&str` if valid UTF-8.
    pub fn as_str(&self) -> Option<&str> {
        core::str::from_utf8(self.label_bytes()).ok()
    }
}

/// `0x43` popup icon/button grid screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FunctionGridScreen<'a> {
    /// Shared 182-byte base operating payload.
    pub base: OperatingScreen<'a>,
    ext: &'a [u8],
}

impl<'a> FunctionGridScreen<'a> {
    /// Highlighted cursor index.
    pub const fn selected_index(&self) -> u8 {
        self.ext[0]
    }

    /// Popup layout variant (`0..=10`).
    pub const fn layout(&self) -> GridLayout {
        GridLayout::from_raw(self.ext[1])
    }

    /// 16-char popup header string.
    pub fn header(&self) -> &'a [u8] {
        &self.ext[3..19]
    }

    /// Grid button slot `0..15`.
    pub const fn slot(&self, index: usize) -> Option<GridSlot> {
        if index >= 15 {
            return None;
        }
        let off = 19 + index * 6;
        Some(GridSlot::from_bytes([
            self.ext[off],
            self.ext[off + 1],
            self.ext[off + 2],
            self.ext[off + 3],
            self.ext[off + 4],
            self.ext[off + 5],
        ]))
    }
}

/// Decoded 13-byte startup banner inside `0x70`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StartupBanner<'a> {
    /// Hold duration in seconds (`bits 3..0`).
    pub hold_seconds: u8,
    /// Bit 7: flashing indicator enabled (stock uses 5 s hold).
    pub flashing_indicator: bool,
    /// 10-character registered callsign/name.
    pub name: &'a [u8],
    /// Startup DC supply voltage in decivolts (e.g., `138` = `13.8 V`), if valid BCD.
    pub voltage_decivolts: Option<u16>,
}

/// `0x70` power-on startup message screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StartupMessageScreen<'a> {
    /// Initial 182-byte base operating state.
    pub base: OperatingScreen<'a>,
    banner: &'a [u8],
    scope: &'a [u8],
}

impl<'a> StartupMessageScreen<'a> {
    /// Startup banner flags, callsign/name, and BCD supply voltage.
    pub fn banner(&self) -> StartupBanner<'a> {
        let flags = self.banner[0];
        StartupBanner {
            hold_seconds: flags & 0x0f,
            flashing_indicator: (flags & 0x80) != 0,
            name: &self.banner[1..11],
            voltage_decivolts: decode_voltage_bcd_decivolts(self.banner[11], self.banner[12]),
        }
    }

    /// Initial 184-byte spectrum scope block bundled into `0x70`.
    pub const fn scope(&self) -> ScopeScreen<'a> {
        ScopeScreen {
            base: self.base,
            scope: self.scope,
        }
    }
}

/// `0x71` four-line Version Info screen (100 B payload).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VersionInfoScreen<'a> {
    data: &'a [u8],
}

impl<'a> VersionInfoScreen<'a> {
    /// 17-char header line (`0..17`).
    pub fn header(&self) -> &'a [u8] {
        &self.data[0..17]
    }

    /// 20-char line `0..3` (`0` = `20..40`, `1` = `40..60`, `2` = `60..80`).
    pub fn line(&self, index: usize) -> Option<&'a [u8]> {
        match index {
            0 => Some(&self.data[20..40]),
            1 => Some(&self.data[40..60]),
            2 => Some(&self.data[60..80]),
            _ => None,
        }
    }
}

/// One row of a `0x72` Service Alignment `ADJ` screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuickRow<'a> {
    row: &'a [u8],
}

impl<'a> QuickRow<'a> {
    /// 5-char left column.
    pub fn col0(&self) -> &'a [u8] {
        &self.row[0..5]
    }

    /// 17-char center label column.
    pub fn col1(&self) -> &'a [u8] {
        &self.row[5..22]
    }

    /// 3-char right value column.
    pub fn col2(&self) -> &'a [u8] {
        &self.row[25..28]
    }
}

/// `0x72` Service Alignment Mode `ADJ` two-row quick-adjustment screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ServiceAdjScreen<'a> {
    /// Shared 182-byte base operating payload.
    pub base: OperatingScreen<'a>,
    ext: &'a [u8],
}

impl<'a> ServiceAdjScreen<'a> {
    /// Selected row (`0` or `1`).
    pub const fn selected_row(&self) -> usize {
        (self.ext[0] & 0x01) as usize
    }

    /// Bit 3: invert selected row.
    pub const fn invert_selected(&self) -> bool {
        (self.ext[0] & 0x08) != 0
    }

    /// Row `0` or `1`.
    pub fn row(&self, index: usize) -> Option<QuickRow<'a>> {
        match index {
            0 => Some(QuickRow {
                row: &self.ext[2..30],
            }),
            1 => Some(QuickRow {
                row: &self.ext[30..58],
            }),
            _ => None,
        }
    }
}

/// Decodes 8 packed-BCD digits (MSN first, 1 Hz LSD; nibbles `> 9` treated as blank/zero) to Hz.
///
/// Verified against stock `MAIN 01-10` in `RadioSim`: `7,074,000 Hz` encodes as `[0x07, 0x07, 0x40, 0x00]`.
pub const fn decode_freq_bcd_hz(bcd: [u8; 4]) -> Option<u32> {
    let mut acc: u32 = 0;
    let mut any_digit = false;
    let mut i = 0;
    while i < 4 {
        let hi = bcd[i] >> 4;
        let lo = bcd[i] & 0x0f;
        acc = acc.saturating_mul(10);
        if hi <= 9 {
            acc = acc.saturating_add(hi as u32);
            any_digit = true;
        }
        acc = acc.saturating_mul(10);
        if lo <= 9 {
            acc = acc.saturating_add(lo as u32);
            any_digit = true;
        }
        i += 1;
    }
    if any_digit { Some(acc) } else { None }
}

/// Decodes two packed-BCD voltage bytes (`[tens_ones, tenths_x]` or `[0x01, 0x38]` → `138` = `13.8 V`).
///
/// Stock MAIN formats `vdd_decivolts` (e.g., `138`) via `bin16_to_bcd` into two bytes:
/// `hi = 0x01` (hundreds/tens), `lo = 0x38` (ones/tenths), representing `13.8 V` = `138` dV.
pub const fn decode_voltage_bcd_decivolts(hi: u8, lo: u8) -> Option<u16> {
    let d0 = hi >> 4;
    let d1 = hi & 0x0f;
    let d2 = lo >> 4;
    let d3 = lo & 0x0f;
    if d0 > 9 || d1 > 9 || d2 > 9 || d3 > 9 {
        return None;
    }
    Some((d0 as u16) * 1000 + (d1 as u16) * 100 + (d2 as u16) * 10 + (d3 as u16))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_bcd_frequency_and_voltage() {
        assert_eq!(
            decode_freq_bcd_hz([0x07, 0x07, 0x40, 0x00]),
            Some(7_074_000)
        );
        assert_eq!(
            decode_freq_bcd_hz([0x14, 0x07, 0x40, 0x00]),
            Some(14_074_000)
        );
        assert_eq!(decode_freq_bcd_hz([0xff, 0xff, 0xff, 0xff]), None);
        assert_eq!(decode_voltage_bcd_decivolts(0x01, 0x38), Some(138));
        assert_eq!(decode_voltage_bcd_decivolts(0x0a, 0x38), None);
    }

    #[test]
    fn decodes_dsp_popups() {
        assert_eq!(DspPopup::decode(0, 0xff, 0x9c), DspPopup::ShiftHz(-100));
        assert_eq!(DspPopup::decode(1, 0x01, 0xf4), DspPopup::WidthHz(500));
        assert_eq!(DspPopup::decode(2, 0x00, 0x64), DspPopup::NotchHz(1000));
        assert_eq!(DspPopup::decode(3, 0x00, 0x08), DspPopup::DnrLevel(8));
        assert_eq!(DspPopup::decode(6, 0x00, 0xf6), DspPopup::ApfOffsetHz(-100));
        assert_eq!(DspPopup::decode(7, 0x00, 0x32), DspPopup::SqlLevel(50));
    }
}
