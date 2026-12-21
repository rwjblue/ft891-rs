//! Head → MAIN packet builders (`0xf0` startup ready, `0xe0` control report, `0xe1` encoders).

use crate::keys::KeyMask;
use crate::wire::{encode_frame, head_cmd};

/// Packed-BCD PANEL firmware version sent in `0xf0` bytes `0..1`.
///
/// Stock `MAIN 01-10` validates both bytes with `panel_rx_validate_bcd_ver` (`0x026228`):
/// every nibble must be in `0..=9` or MAIN silently rejects the `0xf0` startup frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Version {
    /// Major version in packed BCD (stock `0x01` → `01`).
    pub major_bcd: u8,
    /// Minor version in packed BCD (stock `0x01` → `01`).
    pub minor_bcd: u8,
}

impl Version {
    /// Stock `PANEL 01-01` version (`0x01, 0x01`).
    pub const STOCK: Self = Self {
        major_bcd: 0x01,
        minor_bcd: 0x01,
    };

    /// Constructs a validated packed-BCD version from decimal `major` and `minor` (`0..=99`).
    pub const fn from_decimal(major: u8, minor: u8) -> Option<Self> {
        if major > 99 || minor > 99 {
            return None;
        }
        Some(Self {
            major_bcd: ((major / 10) << 4) | (major % 10),
            minor_bcd: ((minor / 10) << 4) | (minor % 10),
        })
    }

    /// Returns `true` if every nibble in both bytes is `<= 9` (accepted by stock MAIN).
    pub const fn is_valid_bcd(self) -> bool {
        (self.major_bcd >> 4) <= 9
            && (self.major_bcd & 0x0f) <= 9
            && (self.minor_bcd >> 4) <= 9
            && (self.minor_bcd & 0x0f) <= 9
    }
}

impl Default for Version {
    fn default() -> Self {
        Self::STOCK
    }
}

/// `0xf0` startup ready frame (14 B payload, 16 B on the wire).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReadyFrame {
    /// Packed-BCD PANEL version (shown in Menu `18-03 LCD VERSION`).
    pub version: Version,
    /// Initial debounced key state (send [`KeyMask::RELEASED`] for normal boot).
    pub keys: KeyMask,
    /// Initial AF-gain ADC reading (`0..=255`; MAIN clamps `< 8` to mute).
    pub af_gain: u8,
    /// Initial RF/SQL encoder (`enc3`) baseline counter byte.
    pub enc3: u8,
    /// Initial discrete input bit (`PANEL 0xfffba2` bit 4 → inverted MAIN `PM4`).
    pub discrete_bit4: bool,
    /// Initial MAIN VFO dial (`enc1`) baseline counter byte.
    pub enc1: u8,
    /// Initial `MULTI` knob (`enc2`) baseline counter byte.
    pub enc2: u8,
}

impl ReadyFrame {
    /// Encodes the 16-byte wire frame into `out`.
    ///
    /// Returns `None` if `version` is not valid packed BCD.
    pub fn encode(&self, out: &mut [u8; 16]) -> Option<usize> {
        if !self.version.is_valid_bcd() {
            return None;
        }
        let [k0, k1] = self.keys.to_wire_bytes();
        let payload = [
            self.version.major_bcd,
            self.version.minor_bcd,
            0x00,
            0x00,
            0x00,
            0x00,
            k0,
            k1,
            self.af_gain,
            self.enc3,
            u8::from(self.discrete_bit4),
            0x00,
            self.enc1,
            self.enc2,
        ];
        encode_frame(head_cmd::READY, &payload, out)
    }
}

impl Default for ReadyFrame {
    fn default() -> Self {
        Self {
            version: Version::STOCK,
            keys: KeyMask::RELEASED,
            af_gain: 0x80,
            enc3: 0,
            discrete_bit4: false,
            enc1: 0,
            enc2: 0,
        }
    }
}

/// `0xe0` control report (6 B payload, 8 B on the wire, ACK'd by MAIN).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlReport {
    /// Active-low 13-key mask.
    pub keys: KeyMask,
    /// AF gain (`0..=255`; MAIN uses a `> 3` deadband and clamps `< 8` to mute).
    pub af_gain: u8,
    /// Wrapping 8-bit RF/SQL encoder counter (`+` = CW / increment, `-` = CCW / decrement).
    pub enc3: u8,
    /// Discrete input bit (`0xe0` byte 4 bit 0 → inverted MAIN `PM4`).
    pub discrete_bit4: bool,
    /// Unused padding byte (`0x00` on stock MAIN; available for patched MAIN extensions).
    pub ext_byte: u8,
}

impl ControlReport {
    /// Encodes the 8-byte wire frame into `out`.
    pub fn encode(&self, out: &mut [u8; 8]) -> usize {
        let [k0, k1] = self.keys.to_wire_bytes();
        let payload = [
            k0,
            k1,
            self.af_gain,
            self.enc3,
            u8::from(self.discrete_bit4),
            self.ext_byte,
        ];
        encode_frame(head_cmd::CONTROL, &payload, out).unwrap_or(0)
    }
}

impl Default for ControlReport {
    fn default() -> Self {
        Self {
            keys: KeyMask::RELEASED,
            af_gain: 0x80,
            enc3: 0,
            discrete_bit4: false,
            ext_byte: 0,
        }
    }
}

/// `0xe1` fast rotary encoder report (2 B payload, 4 B on the wire, fire-and-forget).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EncoderReport {
    /// MAIN VFO dial wrapping counter (`+` = CW / frequency up).
    pub enc1: u8,
    /// `MULTI` knob wrapping counter (**inverted**: `-` = CW / increment, `+` = CCW / decrement).
    pub enc2: u8,
}

impl EncoderReport {
    /// Encodes the 4-byte wire frame into `out`.
    pub fn encode(&self, out: &mut [u8; 4]) -> usize {
        let payload = [self.enc1, self.enc2];
        encode_frame(head_cmd::ENCODERS, &payload, out).unwrap_or(0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Key;

    #[test]
    fn encodes_stock_ready_frame_byte_for_byte() {
        let mut buf = [0u8; 16];
        let n = ReadyFrame::default().encode(&mut buf).unwrap();
        assert_eq!(n, 16);
        assert_eq!(
            buf,
            [
                0xf0, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00, 0x00,
                0x00, 0x70
            ]
        );
    }

    #[test]
    fn rejects_non_bcd_version() {
        let bad = ReadyFrame {
            version: Version {
                major_bcd: 0x0a,
                minor_bcd: 0x01,
            },
            ..ReadyFrame::default()
        };
        let mut buf = [0u8; 16];
        assert!(bad.encode(&mut buf).is_none());
        assert_eq!(
            Version::from_decimal(90, 1),
            Some(Version {
                major_bcd: 0x90,
                minor_bcd: 0x01
            })
        );
        assert!(Version::from_decimal(100, 0).is_none());
    }

    #[test]
    fn encodes_control_and_encoder_reports() {
        let mut cbuf = [0u8; 8];
        let ctrl = ControlReport {
            keys: KeyMask::RELEASED.with(Key::F, true),
            af_gain: 0x40,
            enc3: 0x02,
            discrete_bit4: false,
            ext_byte: 0,
        };
        assert_eq!(ctrl.encode(&mut cbuf), 8);
        assert_eq!(cbuf, [0xe0, 0xfd, 0xff, 0x40, 0x02, 0x00, 0x00, 0x1e]);

        let mut ebuf = [0u8; 4];
        let enc = EncoderReport {
            enc1: 0x05,
            enc2: 0xfc,
        };
        assert_eq!(enc.encode(&mut ebuf), 4);
        assert_eq!(ebuf, [0xe1, 0x05, 0xfc, 0xe2]);
    }
}
