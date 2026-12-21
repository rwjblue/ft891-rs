//! Clean-room Yaesu FT-891 `.SFL` container decoder (MIT).
//!
//! Decodes a Yaesu `.SFL` file into a raw 393,216-byte (`0x60000`) H8SX/1653R flash image
//! using the 43-byte additive stream cipher and Motorola S-record framing documented in
//! `fventuri/ft891-internals` and `fventuri/891flash`.

/// Exact decoded flash size of an FT-891 MAIN or PANEL H8SX/1653R image (384 KiB).
pub const FLASH_SIZE: usize = 393_216;

const SFL_CIPHER_TABLE: [u8; 43] = [
    0x1e, 0x27, 0x1b, 0x12, 0x11, 0x16, 0x19, 0x17, 0x24, 0x25, 0x29, 0x1c, 0x0d, 0x0b, 0x06, 0x04,
    0x03, 0x01, 0x02, 0x05, 0x07, 0x0c, 0x0e, 0x0f, 0x18, 0x1d, 0x20, 0x22, 0x2a, 0x2b, 0x08, 0x09,
    0x0a, 0x10, 0x13, 0x14, 0x15, 0x1a, 0x1f, 0x21, 0x28, 0x23, 0x26,
];

fn parse_hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'A'..=b'F' => Some(b - b'A' + 10),
        b'a'..=b'f' => Some(b - b'a' + 10),
        _ => None,
    }
}

fn parse_hex_byte(bytes: &[u8], pos: usize) -> Option<u8> {
    let hi = parse_hex_nibble(*bytes.get(pos)?)?;
    let lo = parse_hex_nibble(*bytes.get(pos + 1)?)?;
    Some((hi << 4) | lo)
}

enum Srec {
    Skip,
    End,
    Data { addr: usize, data: Vec<u8> },
}

fn parse_srec(rec: &[u8]) -> Result<Srec, &'static str> {
    if rec.len() < 4 || rec[0] != b'S' {
        return Err("invalid S-record header");
    }
    let rtype = rec[1];
    let count = usize::from(parse_hex_byte(rec, 2).ok_or("invalid S-record byte count")?);
    if count < 2 || rec.len() < 4 + count * 2 {
        return Err("truncated S-record");
    }

    let mut sum = count as u8;
    for i in 0..count {
        let b = parse_hex_byte(rec, 4 + i * 2).ok_or("invalid hex in S-record")?;
        sum = sum.wrapping_add(b);
    }
    if sum != 0xff {
        return Err("bad S-record checksum");
    }

    match rtype {
        b'7' | b'8' | b'9' => Ok(Srec::End),
        b'1' | b'2' | b'3' => {
            let addr_bytes = match rtype {
                b'1' => 2usize,
                b'2' => 3usize,
                _ => 4usize,
            };
            if count < addr_bytes + 1 {
                return Err("invalid S-record data length");
            }
            let data_len = count - addr_bytes - 1;
            let mut addr = 0usize;
            for i in 0..addr_bytes {
                let b = parse_hex_byte(rec, 4 + i * 2).ok_or("invalid address hex")?;
                addr = (addr << 8) | usize::from(b);
            }
            let mut data = Vec::with_capacity(data_len);
            let data_start = 4 + addr_bytes * 2;
            for i in 0..data_len {
                data.push(parse_hex_byte(rec, data_start + i * 2).ok_or("invalid data hex")?);
            }
            Ok(Srec::Data { addr, data })
        }
        _ => Ok(Srec::Skip),
    }
}

/// Decodes a Yaesu `.SFL` file into a 393,216-byte flash image (erased gaps filled with `0xff`).
pub fn decode_sfl(raw: &[u8]) -> Result<Vec<u8>, &'static str> {
    let mut image = vec![0xffu8; FLASH_SIZE];
    let mut ctr = 0usize;
    let mut vs_seen = false;
    let mut data_records = 0usize;
    let mut decoded = Vec::new();

    for line in raw.split(|&b| b == b'\n') {
        let line = line.strip_suffix(b"\r").unwrap_or(line);
        if line.is_empty() || line[0] == b';' {
            continue;
        }
        decoded.clear();
        let enc_slice = if let Some(rest) = line.strip_prefix(b"VS") {
            vs_seen = true;
            decoded.extend_from_slice(b"S0");
            rest
        } else if vs_seen {
            line
        } else {
            continue;
        };

        for &b in enc_slice {
            decoded.push(b.wrapping_sub(SFL_CIPHER_TABLE[ctr]));
            ctr = (ctr + 1) % SFL_CIPHER_TABLE.len();
        }

        match parse_srec(&decoded)? {
            Srec::Skip => {}
            Srec::End => {
                if data_records == 0 {
                    return Err("SFL ended before any firmware data records");
                }
                return Ok(image);
            }
            Srec::Data { addr, data } => {
                data_records += 1;
                if addr >= FLASH_SIZE || data.len() > FLASH_SIZE - addr {
                    return Err("S-record address outside 384 KiB flash");
                }
                image[addr..addr + data.len()].copy_from_slice(&data);
            }
        }
    }

    if !vs_seen {
        return Err("no VS header found (not a valid Yaesu .SFL file)");
    }
    if data_records == 0 {
        return Err("SFL contained no firmware data records");
    }
    Ok(image)
}

/// Decodes either a raw 393,216-byte `.bin` image or a Yaesu `.SFL` container automatically.
pub fn decode_firmware_bytes(
    raw: &[u8],
    filename_hint: Option<&str>,
) -> Result<Vec<u8>, &'static str> {
    let is_sfl_name = filename_hint
        .is_some_and(|n| n.len() >= 4 && n[n.len() - 4..].eq_ignore_ascii_case(".sfl"));
    if raw.len() == FLASH_SIZE && !is_sfl_name {
        return Ok(raw.to_vec());
    }
    if raw.len() >= 4 && raw[..4] == [0x50, 0x4b, 0x03, 0x04] {
        return Err("input looks like a .ZIP archive; extract AH065_M_V0110.SFL first");
    }
    decode_sfl(raw)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn encode_synthetic_sfl(records: &[&str]) -> Vec<u8> {
        let mut out = Vec::new();
        let mut ctr = 0usize;
        for (idx, rec) in records.iter().enumerate() {
            let body = if idx == 0 {
                out.extend_from_slice(b"VS");
                &rec.as_bytes()[2..]
            } else {
                rec.as_bytes()
            };
            for &b in body {
                out.push(b.wrapping_add(SFL_CIPHER_TABLE[ctr]));
                ctr = (ctr + 1) % SFL_CIPHER_TABLE.len();
            }
            out.extend_from_slice(b"\r\n");
        }
        out
    }

    #[test]
    fn decodes_synthetic_sfl_roundtrip() {
        // S0030000FC (empty header), S30900000000DEADBEEF??, S70500000000FA
        // S3 count = 4 (addr) + 4 (data) + 1 (sum) = 9
        // sum = 0x09 + 0x00*4 + 0xDE + 0xAD + 0xBE + 0xEF = 0x2FD -> ~0xFD = 0x02
        let sfl = encode_synthetic_sfl(&["S0030000FC", "S30900000000DEADBEEFBE", "S70500000000FA"]);
        let bin = decode_sfl(&sfl).expect("synthetic SFL should decode");
        assert_eq!(bin.len(), FLASH_SIZE);
        assert_eq!(&bin[0..4], &[0xde, 0xad, 0xbe, 0xef]);
        assert_eq!(bin[4], 0xff);
    }
}
