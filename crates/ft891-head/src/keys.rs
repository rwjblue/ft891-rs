//! Front-panel 13-key active-low bitmask for `0xf0` and `0xe0` frames.
//!
//! Note that `[PWR/LOCK]` is **not** carried on the UART; it connects directly to
//! MAIN `Port 1 bit 3` (`IRQ3` / `power_button_task`).

/// The 13 front-panel pushbuttons carried over the MAIN ↔ PANEL UART (`0xe0` bytes `0..1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Key {
    /// `MULTI` knob push (`0xe0` byte 0, bit 0).
    Multi = 0,
    /// `[F]` function/menu button (`0xe0` byte 0, bit 1).
    F = 1,
    /// `[A]` softkey (`0xe0` byte 0, bit 2).
    A = 2,
    /// `[B]` softkey (`0xe0` byte 0, bit 3).
    B = 3,
    /// `[CLAR]` clarifier button (`0xe0` byte 0, bit 4).
    Clar = 4,
    /// `[C]` softkey (`0xe0` byte 0, bit 5).
    C = 5,
    /// `[QMB]` Quick Memory Bank button (`0xe0` byte 0, bit 6).
    Qmb = 6,
    /// `[M→A]` memory-to-VFO button (`0xe0` byte 0, bit 7).
    MemToA = 7,
    /// `[A→M]` VFO-to-memory button (`0xe0` byte 1, bit 0).
    AToMem = 8,
    /// `[V/M]` VFO/Memory toggle (`0xe0` byte 1, bit 1).
    Vm = 9,
    /// `[A/B]` VFO-A / VFO-B swap (`0xe0` byte 1, bit 2).
    AB = 10,
    /// `[BAND]` (`BAND`/`MODE` in manual, `0xe0` byte 1, bit 3).
    Band = 11,
    /// `[FAST]` fast-tuning toggle (`0xe0` byte 1, bit 4).
    Fast = 12,
}

impl Key {
    /// Returns `(byte_index, bit_mask)` within the 2-byte `0xe0` key mask.
    pub const fn byte_and_mask(self) -> (usize, u8) {
        let id = self as u8;
        if id < 8 {
            (0, 1u8 << id)
        } else {
            (1, 1u8 << (id - 8))
        }
    }
}

/// Active-low 2-byte key state transmitted in `0xf0` (`6..7`) and `0xe0` (`0..1`).
///
/// A `1` bit means **released** and a `0` bit means **pressed**. The unused upper
/// 3 bits of byte 1 (`0xe0`) are always forced to `1` so MAIN's inversion (`^ 0xff`)
/// yields zeros in those bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeyMask {
    bytes: [u8; 2],
}

impl KeyMask {
    /// All 13 keys released (`[0xff, 0xff]`).
    pub const RELEASED: Self = Self {
        bytes: [0xff, 0xff],
    };

    /// Creates a new mask with all keys released.
    pub const fn new() -> Self {
        Self::RELEASED
    }

    /// Creates a mask from raw active-low wire bytes (automatically setting unused bits `1[5..7]`).
    pub const fn from_wire_bytes(port0: u8, port1: u8) -> Self {
        Self {
            bytes: [port0, port1 | 0xe0],
        }
    }

    /// Boot chord `[F] + [C]` held at power-on to enter `DSP WRITE MODE`.
    pub const fn dsp_write_mode_chord() -> Self {
        Self::RELEASED.with(Key::F, true).with(Key::C, true)
    }

    /// Returns a new mask with `key` set to `pressed`.
    #[must_use]
    pub const fn with(mut self, key: Key, pressed: bool) -> Self {
        let (idx, mask) = key.byte_and_mask();
        if pressed {
            self.bytes[idx] &= !mask;
        } else {
            self.bytes[idx] |= mask;
        }
        self.bytes[1] |= 0xe0;
        self
    }

    /// Mutates `key` state (`true` = pressed, `false` = released).
    pub fn set(&mut self, key: Key, pressed: bool) {
        *self = self.with(key, pressed);
    }

    /// Returns `true` if `key` is currently pressed (active-low bit is `0`).
    pub const fn is_pressed(self, key: Key) -> bool {
        let (idx, mask) = key.byte_and_mask();
        (self.bytes[idx] & mask) == 0
    }

    /// Returns `true` if any key is pressed.
    pub const fn any_pressed(self) -> bool {
        self.bytes[0] != 0xff || (self.bytes[1] | 0xe0) != 0xff
    }

    /// Returns the raw active-low `[port0, port1]` bytes for the wire.
    pub const fn to_wire_bytes(self) -> [u8; 2] {
        [self.bytes[0], self.bytes[1] | 0xe0]
    }
}

impl Default for KeyMask {
    fn default() -> Self {
        Self::RELEASED
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn active_low_key_bits_match_spec() {
        let mut mask = KeyMask::new();
        assert_eq!(mask.to_wire_bytes(), [0xff, 0xff]);
        assert!(!mask.any_pressed());

        mask.set(Key::F, true);
        assert_eq!(mask.to_wire_bytes(), [0xfd, 0xff]);
        assert!(mask.is_pressed(Key::F));
        assert!(mask.any_pressed());

        mask.set(Key::Band, true);
        mask.set(Key::Fast, true);
        assert_eq!(mask.to_wire_bytes(), [0xfd, 0xe7]);

        let dsp_chord = KeyMask::dsp_write_mode_chord();
        assert_eq!(dsp_chord.to_wire_bytes(), [0xdd, 0xff]);
    }
}
