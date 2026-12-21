//! Human-readable JSONL wire capture recorder & replayer (`std` feature, zero external deps).
//!
//! Records timestamped `MAIN ↔ PANEL` UART byte chunks as one JSON object per line:
//!
//! ```json
//! {"t_us":12500,"dir":"m2p","hex":"314071"}
//! {"t_us":12840,"dir":"p2m","hex":"06"}
//! ```
//!
//! Captures recorded on a real FT-891 bench separation cable can be replayed directly into
//! [`crate::PassiveTap`] or unit tests.

use std::fmt::Write as _;
use std::io::{self, Write};

use crate::tap::WireDirection;

/// One timestamped wire chunk in a separation-cable capture log.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CaptureRecord {
    /// Monotonic capture timestamp in microseconds.
    pub timestamp_us: u64,
    /// Bus direction (`m2p` or `p2m`).
    pub dir: WireDirection,
    /// Raw UART bytes observed.
    pub bytes: Vec<u8>,
}

/// Formats `bytes` as lowercase hex.
pub fn encode_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        let _ = write!(out, "{b:02x}");
    }
    out
}

/// Decodes a hex string (ignoring ASCII whitespace, colons, or commas) into bytes.
pub fn decode_hex(input: &str) -> Option<Vec<u8>> {
    let mut nibbles = Vec::with_capacity(input.len());
    for b in input.bytes() {
        if b.is_ascii_whitespace() || b == b':' || b == b',' {
            continue;
        }
        let v = match b {
            b'0'..=b'9' => b - b'0',
            b'a'..=b'f' => b - b'a' + 10,
            b'A'..=b'F' => b - b'A' + 10,
            _ => return None,
        };
        nibbles.push(v);
    }
    if nibbles.len() % 2 != 0 {
        return None;
    }
    let mut out = Vec::with_capacity(nibbles.len() / 2);
    for pair in nibbles.chunks_exact(2) {
        out.push((pair[0] << 4) | pair[1]);
    }
    Some(out)
}

/// Writes one [`CaptureRecord`] as a single JSONL line.
pub fn write_capture_line<W: Write>(w: &mut W, rec: &CaptureRecord) -> io::Result<()> {
    let dir = match rec.dir {
        WireDirection::MainToPanel => "m2p",
        WireDirection::PanelToMain => "p2m",
    };
    let hex = encode_hex(&rec.bytes);
    writeln!(
        w,
        r#"{{"t_us":{},"dir":"{dir}","hex":"{hex}"}}"#,
        rec.timestamp_us
    )
}

/// Parses one JSONL line produced by [`write_capture_line`].
pub fn parse_capture_line(line: &str) -> Option<CaptureRecord> {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return None;
    }
    let t_us = extract_u64(trimmed, r#""t_us":"#)?;
    let dir_str = extract_str(trimmed, r#""dir":""#)?;
    let dir = match dir_str {
        "m2p" => WireDirection::MainToPanel,
        "p2m" => WireDirection::PanelToMain,
        _ => return None,
    };
    let hex_str = extract_str(trimmed, r#""hex":""#)?;
    let bytes = decode_hex(hex_str)?;
    Some(CaptureRecord {
        timestamp_us: t_us,
        dir,
        bytes,
    })
}

fn extract_u64(haystack: &str, needle: &str) -> Option<u64> {
    let idx = haystack.find(needle)? + needle.len();
    let rest = haystack[idx..].trim_start();
    let end = rest
        .bytes()
        .position(|b| !b.is_ascii_digit())
        .unwrap_or(rest.len());
    rest[..end].parse().ok()
}

fn extract_str<'a>(haystack: &'a str, needle: &str) -> Option<&'a str> {
    let idx = haystack.find(needle)? + needle.len();
    let rest = &haystack[idx..];
    let end = rest.find('"')?;
    Some(&rest[..end])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrips_jsonl_capture_records() {
        let rec = CaptureRecord {
            timestamp_us: 42_195,
            dir: WireDirection::MainToPanel,
            bytes: vec![0x31, 0x40, 0x71],
        };
        let mut buf = Vec::new();
        write_capture_line(&mut buf, &rec).unwrap();
        let line = String::from_utf8(buf).unwrap();
        assert_eq!(line.trim(), r#"{"t_us":42195,"dir":"m2p","hex":"314071"}"#);
        assert_eq!(parse_capture_line(&line), Some(rec));
    }
}
