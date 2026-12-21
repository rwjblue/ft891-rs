//! Zero-allocation streaming `;`-delimited CAT response parser.

use crate::CatMode;

/// Maximum buffered CAT reply length (excluding `;`).
pub const MAX_CAT_LINE_LEN: usize = 64;

/// Decoded CAT reply returned by [`CatParser::feed_byte`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CatResponse<'a> {
    /// `?;` — Radio rejected the previous command.
    Error,
    /// `ID<4 chars>;` — Model ID (`"0650"` for FT-891).
    Id(&'a str),
    /// `VER ...;` — Firmware version summary (`VERAH065H;`).
    Versions(&'a str),
    /// `FA<9 digits>;` — VFO-A frequency in Hz.
    VfoA(u32),
    /// `FB<9 digits>;` — VFO-B frequency in Hz.
    VfoB(u32),
    /// `MD0<c>;` — Active operating mode.
    Mode(CatMode),
    /// `PC<3 digits>;` — TX RF power in watts.
    Power(u8),
    /// `KS<3 digits>;` — CW keyer speed in WPM.
    KeySpeed(u8),
    /// `SH0<narrow><code2>;` — Filter width setting.
    Width {
        /// Narrow flag (`0` or `1`).
        narrow: bool,
        /// Width code (`0..=21`).
        code: u8,
    },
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
    let mut acc: u32 = 0;
    if s.is_empty() {
        return None;
    }
    for &b in s.as_bytes() {
        if !b.is_ascii_digit() {
            return None;
        }
        acc = acc.checked_mul(10)?.checked_add(u32::from(b - b'0'))?;
    }
    Some(acc)
}

fn parse_u8_ascii(s: &str) -> Option<u8> {
    u8::try_from(parse_u32_ascii(s)?).ok()
}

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
    if let Some(rest) = line.strip_prefix("FA") {
        if rest.len() == 9 {
            if let Some(hz) = parse_u32_ascii(rest) {
                return CatResponse::VfoA(hz);
            }
        }
    }
    if let Some(rest) = line.strip_prefix("FB") {
        if rest.len() == 9 {
            if let Some(hz) = parse_u32_ascii(rest) {
                return CatResponse::VfoB(hz);
            }
        }
    }
    if let Some(rest) = line.strip_prefix("MD0") {
        if rest.len() == 1 {
            if let Some(m) = CatMode::from_wire_char(rest.as_bytes()[0]) {
                return CatResponse::Mode(m);
            }
        }
    }
    if let Some(rest) = line.strip_prefix("PC") {
        if let Some(w) = parse_u8_ascii(rest) {
            return CatResponse::Power(w);
        }
    }
    if let Some(rest) = line.strip_prefix("KS") {
        if let Some(wpm) = parse_u8_ascii(rest) {
            return CatResponse::KeySpeed(wpm);
        }
    }
    if let Some(rest) = line.strip_prefix("SH0") {
        if rest.len() == 3 {
            let narrow = match rest.as_bytes()[0] {
                b'0' => Some(false),
                b'1' => Some(true),
                _ => None,
            };
            if let (Some(narrow), Some(code)) = (narrow, parse_u8_ascii(&rest[1..3])) {
                return CatResponse::Width { narrow, code };
            }
        }
    }
    if let Some(rest) = line.strip_prefix("SM0") {
        if let Some(v) = parse_u8_ascii(rest) {
            return CatResponse::SMeter(v);
        }
    }
    if let Some(rest) = line.strip_prefix("RM") {
        if rest.len() == 4 {
            if let (Some(channel), Some(value)) =
                (parse_u8_ascii(&rest[0..1]), parse_u8_ascii(&rest[1..4]))
            {
                return CatResponse::Meter { channel, value };
            }
        }
    }
    if let Some(rest) = line.strip_prefix("EX") {
        if rest.len() >= 4 {
            if let (Some(section), Some(item)) =
                (parse_u8_ascii(&rest[0..2]), parse_u8_ascii(&rest[2..4]))
            {
                return CatResponse::Menu {
                    section,
                    item,
                    value: &rest[4..],
                };
            }
        }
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
    fn decodes_standard_cat_responses() {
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
