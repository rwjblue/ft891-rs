//! Wire constants, fixed command lengths, and checksum helpers for MAIN ↔ PANEL UART.

/// Normal operating UART baud rate (`MAIN SCI5` ↔ `PANEL SCI4`: 8N2, `BRR=5` at 22.1184 MHz).
pub const BAUD_RATE: u32 = 115_200;

/// PANEL firmware-update passthrough bridge baud rate (`8N2`, `BRR=0x23`).
pub const UPDATE_BRIDGE_BAUD_RATE: u32 = 19_200;

/// Single-byte positive acknowledgement (`ACK`).
pub const ACK: u8 = 0x06;

/// Single-byte negative acknowledgement (`NAK`; sent by PANEL, never by MAIN).
pub const NAK: u8 = 0x15;

/// Unframed DSP firmware update entry sync byte (sent twice+ by MAIN before normal frames).
pub const DSP_WRITE_SYNC: u8 = 0x5a;

/// Unframed DSP firmware update error-blink byte.
pub const DSP_WRITE_BLINK: u8 = 0x55;

/// Largest MAIN → Head wire frame (`0x40` numbered menu: 1 cmd + 384 payload + 1 sum8).
pub const MAX_MAIN_FRAME_WIRE_LEN: usize = 386;

/// Largest MAIN → Head payload (`0x40` numbered menu).
pub const MAX_MAIN_PAYLOAD_LEN: usize = 384;

/// Largest Head → MAIN wire frame (`0xf0` startup ready: 1 cmd + 14 payload + 1 sum8).
pub const MAX_HEAD_FRAME_WIRE_LEN: usize = 16;

/// Head → MAIN opcodes.
pub mod head_cmd {
    /// Boot ready + BCD version + initial controls (14 B payload, 16 B wire, ACK'd).
    pub const READY: u8 = 0xf0;
    /// Keys, AF gain ADC (`AN0`), RF/SQL (`enc3`), discrete bit (6 B payload, 8 B wire, ACK'd).
    pub const CONTROL: u8 = 0xe0;
    /// Fast rotary encoders `enc1` (MAIN dial) and `enc2` (`MULTI`) (2 B payload, 4 B wire, no ACK).
    pub const ENCODERS: u8 = 0xe1;
}

/// MAIN → Head opcodes (`PANEL rx_cmd_ids` at `0x008b7a`).
pub mod main_cmd {
    /// Normal operating screen (182 B payload, 184 B wire).
    pub const OPERATING: u8 = 0x20;
    /// Spectrum scope screen (366 B payload, 368 B wire).
    pub const SCOPE: u8 = 0x21;
    /// Status LEDs (1 B payload, 3 B wire).
    pub const LEDS: u8 = 0x31;
    /// Numbered menu list (384 B payload, 386 B wire).
    pub const MENU_LIST: u8 = 0x40;
    /// 3-row list / alpha-tag text editor (378 B payload, 380 B wire).
    pub const TEXT_EDIT: u8 = 0x42;
    /// Popup icon/button grid (291 B payload, 293 B wire).
    pub const FUNCTION_GRID: u8 = 0x43;
    /// Power-on startup message + initial operating & scope state (379 B payload, 381 B wire).
    pub const STARTUP_MESSAGE: u8 = 0x70;
    /// Four-line Version Info text screen (100 B payload, 102 B wire).
    pub const VERSION_INFO: u8 = 0x71;
    /// Service Alignment Mode `ADJ` quick-list (240 B payload, 242 B wire).
    pub const SERVICE_ADJ: u8 = 0x72;
    /// Hardware LCD/LED test mode (1 B payload, 3 B wire).
    pub const TEST_MODE: u8 = 0x74;
    /// Firmware `WRITE MODE` screen + LEDs (1 B payload, 3 B wire).
    pub const WRITE_MODE: u8 = 0x76;
}

/// Returns the expected payload length (excluding opcode and checksum) for a MAIN → Head opcode.
pub const fn main_payload_len(cmd: u8) -> Option<usize> {
    match cmd {
        main_cmd::OPERATING => Some(182),
        main_cmd::SCOPE => Some(366),
        main_cmd::LEDS | main_cmd::TEST_MODE | main_cmd::WRITE_MODE => Some(1),
        main_cmd::MENU_LIST => Some(384),
        main_cmd::TEXT_EDIT => Some(378),
        main_cmd::FUNCTION_GRID => Some(291),
        main_cmd::STARTUP_MESSAGE => Some(379),
        main_cmd::VERSION_INFO => Some(100),
        main_cmd::SERVICE_ADJ => Some(240),
        _ => None,
    }
}

/// Returns the expected payload length (excluding opcode and checksum) for a Head → MAIN opcode.
pub const fn head_payload_len(cmd: u8) -> Option<usize> {
    match cmd {
        head_cmd::READY => Some(14),
        head_cmd::CONTROL => Some(6),
        head_cmd::ENCODERS => Some(2),
        _ => None,
    }
}

/// Computes the 8-bit modular sum checksum `(cmd + sum(payload)) & 0xff`.
pub fn checksum(cmd: u8, payload: &[u8]) -> u8 {
    let mut sum = cmd;
    let mut i = 0;
    while i < payload.len() {
        sum = sum.wrapping_add(payload[i]);
        i += 1;
    }
    sum
}

/// Encodes `[cmd][payload][sum8]` into `out`, returning total wire length.
///
/// Returns `None` if `out.len() < payload.len() + 2`.
pub fn encode_frame(cmd: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    let total = payload.len() + 2;
    if out.len() < total {
        return None;
    }
    out[0] = cmd;
    out[1..=payload.len()].copy_from_slice(payload);
    out[total - 1] = checksum(cmd, payload);
    Some(total)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksum_matches_known_f0_frame() {
        let payload = [
            0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00,
        ];
        assert_eq!(checksum(head_cmd::READY, &payload), 0x70);
    }

    #[test]
    fn all_eleven_main_opcodes_have_known_lengths() {
        assert_eq!(main_payload_len(0x20), Some(182));
        assert_eq!(main_payload_len(0x21), Some(366));
        assert_eq!(main_payload_len(0x31), Some(1));
        assert_eq!(main_payload_len(0x40), Some(384));
        assert_eq!(main_payload_len(0x42), Some(378));
        assert_eq!(main_payload_len(0x43), Some(291));
        assert_eq!(main_payload_len(0x70), Some(379));
        assert_eq!(main_payload_len(0x71), Some(100));
        assert_eq!(main_payload_len(0x72), Some(240));
        assert_eq!(main_payload_len(0x74), Some(1));
        assert_eq!(main_payload_len(0x76), Some(1));
        assert_eq!(main_payload_len(0x99), None);
    }
}
