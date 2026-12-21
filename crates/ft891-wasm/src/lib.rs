//! Zero-dependency WebAssembly decoder exposing `ft891-head` and `ft891-cat` to the browser.
//!
//! Powers the interactive Wire-Frame & CAT Inspector on the `ft891-rs` GitHub Pages site
//! without duplicating any protocol decoding logic in JavaScript.

use core::fmt::Write as _;

use ft891_cat::{CatEvent, CatParser};
use ft891_head::{
    ControlReport, EncoderReport, HeadFrame, HeadParseEvent, HeadParser, Key, KeyMask, MainFrame,
    OperatingMode, ParseEvent, Parser, ReadyFrame, Version,
};

fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            c if c.is_ascii_control() => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out
}

fn clean_str(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|&b| {
            if (0x20..=0x7e).contains(&b) {
                b as char
            } else {
                ' '
            }
        })
        .collect::<String>()
        .trim()
        .into()
}

#[allow(clippy::too_many_lines)]
fn format_main_frame_json(frame: &MainFrame<'_>) -> String {
    match frame {
        MainFrame::Operating(op) => {
            let freq = op
                .main_freq_hz()
                .map_or_else(|| "null".into(), |hz| format!("{hz}"));
            let sub = op
                .sub_freq_hz()
                .map_or_else(|| "null".into(), |hz| format!("{hz}"));
            let mode = op.main_mode().map_or("---", OperatingMode::label);
            let mm = op.meter_mode();
            let mut sks = Vec::new();
            for i in 0..4 {
                if let Some(sk) = op.softkey(i) {
                    let lbl = sk.as_str().unwrap_or("");
                    sks.push(format!("\"{}\"", escape_json(lbl)));
                }
            }
            format!(
                r#"{{"kind":"Operating","cmd":"0x20","freq_hz":{freq},"sub_freq_hz":{sub},"mode":"{mode}","meter":{},"is_tx":{},"dial_locked":{},"softkeys":[{}]}}"#,
                op.meter_value(),
                mm.is_tx,
                op.dial_locked(),
                sks.join(",")
            )
        }
        MainFrame::Scope(scope) => {
            let freq = scope
                .base
                .main_freq_hz()
                .map_or_else(|| "null".into(), |hz| format!("{hz}"));
            let mode = scope.base.main_mode().map_or("---", OperatingMode::label);
            let bins: Vec<String> = scope.trace_bins().iter().map(|b| format!("{b}")).collect();
            format!(
                r#"{{"kind":"Scope","cmd":"0x21","freq_hz":{freq},"mode":"{mode}","span_khz":{},"bins":[{}]}}"#,
                scope.span().khz(),
                bins.join(",")
            )
        }
        MainFrame::Leds(l) => format!(
            r#"{{"kind":"Leds","cmd":"0x31","tx":{},"busy":{},"aux":{},"raw":"{:#04x}"}}"#,
            l.tx(),
            l.busy(),
            l.aux(),
            l.raw()
        ),
        MainFrame::MenuList(m) => {
            let mut rows = Vec::new();
            for i in 0..4 {
                if let Some(r) = m.row(i) {
                    rows.push(format!(
                        r#"{{"number":"{}","title":"{}","value":"{}"}}"#,
                        escape_json(&clean_str(r.number())),
                        escape_json(&clean_str(r.title())),
                        escape_json(&clean_str(r.value())),
                    ));
                }
            }
            format!(
                r#"{{"kind":"MenuList","cmd":"0x40","selected":{},"editing":{},"rows":[{}]}}"#,
                m.selected_row(),
                m.invert_selected(),
                rows.join(",")
            )
        }
        MainFrame::TextEdit(t) => format!(
            r#"{{"kind":"TextEdit","cmd":"0x42","editing":{},"selected":{},"header":"{}"}}"#,
            t.is_text_edit_mode(),
            t.selected_row(),
            escape_json(&clean_str(t.header()))
        ),
        MainFrame::FunctionGrid(g) => {
            let mut slots = Vec::new();
            for i in 0..15 {
                if let Some(s) = g.slot(i)
                    && !s.is_empty()
                {
                    slots.push(format!(r#""{}""#, escape_json(s.as_str().unwrap_or("?"))));
                }
            }
            format!(
                r#"{{"kind":"FunctionGrid","cmd":"0x43","layout":"{:?}","selected":{},"header":"{}","slots":[{}]}}"#,
                g.layout(),
                g.selected_index(),
                escape_json(&clean_str(g.header())),
                slots.join(",")
            )
        }
        MainFrame::StartupMessage(s) => {
            let b = s.banner();
            let vdd = b
                .voltage_decivolts
                .map_or_else(|| "null".into(), |dv| format!("{dv}"));
            format!(
                r#"{{"kind":"StartupMessage","cmd":"0x70","name":"{}","vdd_dv":{vdd},"hold_s":{}}}"#,
                escape_json(&clean_str(b.name)),
                b.hold_seconds
            )
        }
        MainFrame::VersionInfo(v) => format!(
            r#"{{"kind":"VersionInfo","cmd":"0x71","header":"{}"}}"#,
            escape_json(&clean_str(v.header()))
        ),
        MainFrame::ServiceAdj(a) => format!(
            r#"{{"kind":"ServiceAdj","cmd":"0x72","selected":{}}}"#,
            a.selected_row()
        ),
        MainFrame::TestMode(w) => format!(r#"{{"kind":"TestMode","cmd":"0x74","white":{w}}}"#),
        MainFrame::WriteMode(l) => format!(
            r#"{{"kind":"WriteMode","cmd":"0x76","tx":{},"busy":{}}}"#,
            l.tx(),
            l.busy()
        ),
        MainFrame::DspWriteMode => r#"{"kind":"DspWriteMode","cmd":"0x5a 0x5a"}"#.into(),
        MainFrame::DspWriteBlink => r#"{"kind":"DspWriteBlink","cmd":"0x55"}"#.into(),
    }
}

/// Decodes a raw `MAIN → PANEL` byte stream into a JSON array of parsed events.
#[must_use]
pub fn decode_main_stream_json(bytes: &[u8]) -> String {
    let mut parser = Parser::new();
    let mut events = Vec::new();
    for &b in bytes {
        if let Some(ev) = parser.feed_byte(b) {
            let item = match ev {
                ParseEvent::Ack => r#"{"kind":"Ack","cmd":"0x06"}"#.into(),
                ParseEvent::Nak => r#"{"kind":"Nak","cmd":"0x15"}"#.into(),
                ParseEvent::Frame(f) => format_main_frame_json(&f),
                ParseEvent::ChecksumError {
                    cmd,
                    expected,
                    actual,
                } => format!(
                    r#"{{"kind":"ChecksumError","cmd":"{cmd:#04x}","expected":"{expected:#04x}","actual":"{actual:#04x}"}}"#
                ),
            };
            events.push(item);
        }
    }
    format!("[{}]", events.join(","))
}

fn pressed_keys_json(mask: KeyMask) -> String {
    const ALL_KEYS: [(Key, &str); 13] = [
        (Key::Multi, "MULTI"),
        (Key::F, "F"),
        (Key::A, "A"),
        (Key::B, "B"),
        (Key::Clar, "CLAR"),
        (Key::C, "C"),
        (Key::Qmb, "QMB"),
        (Key::MemToA, "M->A"),
        (Key::AToMem, "A->M"),
        (Key::Vm, "V/M"),
        (Key::AB, "A/B"),
        (Key::Band, "BAND"),
        (Key::Fast, "FAST"),
    ];
    let names: Vec<String> = ALL_KEYS
        .iter()
        .filter(|(k, _)| mask.is_pressed(*k))
        .map(|(_, name)| format!(r#""{name}""#))
        .collect();
    format!("[{}]", names.join(","))
}

/// Decodes a raw `PANEL → MAIN` byte stream into a JSON array of parsed events.
#[must_use]
pub fn decode_head_stream_json(bytes: &[u8]) -> String {
    let mut parser = HeadParser::new();
    let mut events = Vec::new();
    for &b in bytes {
        if let Some(ev) = parser.feed_byte(b) {
            let item = match ev {
                HeadParseEvent::Ack => r#"{"kind":"Ack","cmd":"0x06"}"#.into(),
                HeadParseEvent::Nak => r#"{"kind":"Nak","cmd":"0x15"}"#.into(),
                HeadParseEvent::Frame(HeadFrame::Ready(r)) => format!(
                    r#"{{"kind":"Ready","cmd":"0xf0","version":"{:02x}-{:02x}","af_gain":{},"enc3":{},"keys":{}}}"#,
                    r.version.major_bcd,
                    r.version.minor_bcd,
                    r.af_gain,
                    r.enc3,
                    pressed_keys_json(r.keys)
                ),
                HeadParseEvent::Frame(HeadFrame::Controls(c)) => format!(
                    r#"{{"kind":"Controls","cmd":"0xe0","af_gain":{},"enc3":{},"discrete":{},"keys":{}}}"#,
                    c.af_gain,
                    c.enc3,
                    c.discrete_bit4,
                    pressed_keys_json(c.keys)
                ),
                HeadParseEvent::Frame(HeadFrame::Encoders(e)) => format!(
                    r#"{{"kind":"Encoders","cmd":"0xe1","enc1_main":{},"enc2_multi":{}}}"#,
                    e.enc1, e.enc2
                ),
                HeadParseEvent::ChecksumError {
                    cmd,
                    expected,
                    actual,
                } => format!(
                    r#"{{"kind":"ChecksumError","cmd":"{cmd:#04x}","expected":"{expected:#04x}","actual":"{actual:#04x}"}}"#
                ),
            };
            events.push(item);
        }
    }
    format!("[{}]", events.join(","))
}

/// Decodes an ASCII FT-891 CAT response stream into a JSON array of typed descriptions.
#[must_use]
pub fn decode_cat_stream_json(ascii: &str) -> String {
    let mut parser = CatParser::new();
    let mut events = Vec::new();
    for b in ascii.bytes() {
        if let Some(ev) = parser.feed_byte(b) {
            match ev {
                CatEvent::Response(r) => {
                    events.push(format!(r#""{}""#, escape_json(&format!("{r:?}"))));
                }
                CatEvent::Overflow => events.push(r#""Overflow""#.into()),
            }
        }
    }
    format!("[{}]", events.join(","))
}

fn to_hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        let _ = write!(s, "{b:02x}");
    }
    s
}

/// Generates checksum-valid sample hex frames for the browser inspector UI.
#[must_use]
pub fn sample_frames_json() -> String {
    // 1. Stock 0xf0 ready
    let mut f0 = [0u8; 16];
    let f0_len = ReadyFrame::default().encode(&mut f0).unwrap_or(0);
    let f0_bytes = &f0[..f0_len];

    // 2. 0xe0 [BAND] pressed + AF=0x80
    let mut e0 = [0u8; 8];
    let e0_len = ControlReport {
        keys: KeyMask::RELEASED.with(Key::Band, true),
        af_gain: 0x80,
        enc3: 0x10,
        discrete_bit4: false,
        ext_byte: 0,
    }
    .encode(&mut e0);
    let e0_bytes = &e0[..e0_len];

    // 3. 0xe1 dial +5, multi +1 (wire -1 = 0xff)
    let mut e1 = [0u8; 4];
    let e1_len = EncoderReport {
        enc1: 0x05,
        enc2: 0xff,
    }
    .encode(&mut e1);
    let e1_bytes = &e1[..e1_len];

    // 4. 0x31 TX LED on (0x40)
    let led_tx = [0x31u8, 0x40, 0x71];

    // 5. 0x20 Operating screen: 14.074 MHz USB, S9 (140), LOCK
    let mut op_payload = [0u8; 182];
    op_payload[0] = 1;
    op_payload[1] = OperatingMode::Usb as u8;
    op_payload[2] = OperatingMode::Lsb as u8;
    op_payload[4] = 0x88;
    op_payload[5] = 0x88;
    op_payload[13] = 140;
    op_payload[19] = 0xf0;
    op_payload[20..24].copy_from_slice(&[0x14, 0x07, 0x40, 0x00]);
    op_payload[36] = 0xf0;
    op_payload[37..41].copy_from_slice(&[0x07, 0x07, 0x40, 0x00]);
    op_payload[76] = 0x80;
    op_payload[100..106].copy_from_slice(&[3, b'S', b'F', b'T', b' ', b' ']);
    op_payload[106..112].copy_from_slice(&[3, b'S', b'C', b'P', b' ', b' ']);
    op_payload[112..118].copy_from_slice(&[2, b'N', b'B', b' ', b' ', b' ']);
    let mut op_wire = [0u8; 184];
    let op_len = ft891_head::wire::encode_frame(0x20, &op_payload, &mut op_wire).unwrap_or(0);
    let op_bytes = &op_wire[..op_len];

    // 6. 0x21 Spectrum Scope with synthetic HF peaks
    let mut sc_payload = [0u8; 366];
    sc_payload[..182].copy_from_slice(&op_payload);
    sc_payload[183] = 0x05;
    sc_payload[184] = 0xdc; // 20 kHz span
    for i in 0..151 {
        let base = 24u8 + ((i * 7) % 19) as u8;
        let peak = if (35..43).contains(&i) {
            160
        } else if (72..79).contains(&i) {
            220
        } else if (112..118).contains(&i) {
            135
        } else {
            0
        };
        sc_payload[182 + 15 + i] = base.saturating_add(peak);
    }
    let mut sc_wire = [0u8; 368];
    let sc_len = ft891_head::wire::encode_frame(0x21, &sc_payload, &mut sc_wire).unwrap_or(0);
    let sc_bytes = &sc_wire[..sc_len];

    // Suppress unused import lint if Version only needed in docs/tests
    let _ = Version::STOCK;

    format!(
        r#"{{"f0_ready":"{}","e0_band":"{}","e1_encoders":"{}","led_tx":"{}","op_20m":"{}","scope_20m":"{}","cat_sample":"ID0650;FA014074000;MD02;IF001014074000+000000200000;EX07111;"}}"#,
        to_hex(f0_bytes),
        to_hex(e0_bytes),
        to_hex(e1_bytes),
        to_hex(&led_tx),
        to_hex(op_bytes),
        to_hex(sc_bytes)
    )
}

#[cfg(target_arch = "wasm32")]
mod wasm_abi {
    use super::*;
    use core::ptr::addr_of_mut;

    const IN_CAP: usize = 4096;
    const OUT_CAP: usize = 16384;

    static mut IN_BUF: [u8; IN_CAP] = [0; IN_CAP];
    static mut OUT_BUF: [u8; OUT_CAP] = [0; OUT_CAP];

    fn write_out(s: &str) -> usize {
        let bytes = s.as_bytes();
        let n = bytes.len().min(OUT_CAP);
        unsafe {
            let dst = (*addr_of_mut!(OUT_BUF)).as_mut_ptr();
            core::ptr::copy_nonoverlapping(bytes.as_ptr(), dst, n);
        }
        n
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn in_ptr() -> *mut u8 {
        unsafe { (*addr_of_mut!(IN_BUF)).as_mut_ptr() }
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn in_cap() -> usize {
        IN_CAP
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn out_ptr() -> *const u8 {
        unsafe { (*addr_of_mut!(OUT_BUF)).as_ptr() }
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn decode_main(len: usize) -> usize {
        let n = len.min(IN_CAP);
        let slice = unsafe { core::slice::from_raw_parts((*addr_of_mut!(IN_BUF)).as_ptr(), n) };
        write_out(&decode_main_stream_json(slice))
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn decode_head(len: usize) -> usize {
        let n = len.min(IN_CAP);
        let slice = unsafe { core::slice::from_raw_parts((*addr_of_mut!(IN_BUF)).as_ptr(), n) };
        write_out(&decode_head_stream_json(slice))
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn decode_cat(len: usize) -> usize {
        let n = len.min(IN_CAP);
        let slice = unsafe { core::slice::from_raw_parts((*addr_of_mut!(IN_BUF)).as_ptr(), n) };
        let text = core::str::from_utf8(slice).unwrap_or("");
        write_out(&decode_cat_stream_json(text))
    }

    #[unsafe(no_mangle)]
    pub extern "C" fn sample_frames() -> usize {
        write_out(&sample_frames_json())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_main_head_and_cat_streams_to_json() {
        let main_json = decode_main_stream_json(&[0x31, 0x40, 0x71, 0x06]);
        assert!(main_json.contains(r#""kind":"Leds""#));
        assert!(main_json.contains(r#""tx":true"#));
        assert!(main_json.contains(r#""kind":"Ack""#));

        let mut f0 = [0u8; 16];
        let n = ReadyFrame::default().encode(&mut f0).unwrap();
        let head_json = decode_head_stream_json(&f0[..n]);
        assert!(head_json.contains(r#""kind":"Ready""#));
        assert!(head_json.contains(r#""version":"01-01""#));

        let cat_json = decode_cat_stream_json("FA014074000;MD02;");
        assert!(cat_json.contains("VfoA(14074000)"));
        assert!(cat_json.contains("Mode(Usb)"));

        let samples = sample_frames_json();
        assert!(samples.contains("f0_ready"));
        assert!(samples.contains("scope_20m"));
    }
}
