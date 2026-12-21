//! ESP32-S3 (`esp-hal`) custom FT-891 control head template.
//!
//! Demonstrates:
//! - UART1 at **115,200 baud, 8N2** wired to FT-891 `MAIN SCI5` (via level shifter!)
//! - Immediate `0xf0` boot handshake (before any slow TFT initialization)
//! - Non-blocking `< 5 ms` ACK turnaround via `ft891_head::HeadSession`
//! - Optional UART2 at **38,400 baud, 8N2** wired to FT-891 rear CAT (`SCI4`) for
//!   Tier-2 dedicated extra knobs (e.g., TX Power, CW Speed, Filter Width)

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::{Config as UartConfig, DataBits, Parity, StopBits, Uart};
use esp_println::println;
use ft891_cat::{CatCommand, CatEvent, CatParser};
use ft891_head::{BAUD_RATE, HeadSession, Key, MainFrame, Version};

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    // 1. Configure MAIN <-> Head link: 115,200 baud, 8N2 (CRITICAL: 2 stop bits!).
    let panel_cfg = UartConfig::default()
        .with_baudrate(BAUD_RATE)
        .with_data_bits(DataBits::_8)
        .with_parity(Parity::None)
        .with_stop_bits(StopBits::_2);

    // Replace GPIO17/18 with your PCB pins (level-shifted if FT-891 bus is 5 V!).
    let mut panel_uart = Uart::new(peripherals.UART1, panel_cfg)
        .expect("UART1 init")
        .with_tx(peripherals.GPIO17)
        .with_rx(peripherals.GPIO18);

    // 2. Optional Tier-2 CAT UART (Menu 05-06 = 38400 bps, 8N2) for extra knobs/buttons.
    let cat_cfg = UartConfig::default()
        .with_baudrate(ft891_cat::MAX_CAT_BAUD_RATE)
        .with_data_bits(DataBits::_8)
        .with_parity(Parity::None)
        .with_stop_bits(StopBits::_2);

    let mut cat_uart = Uart::new(peripherals.UART2, cat_cfg)
        .expect("UART2 init")
        .with_tx(peripherals.GPIO15)
        .with_rx(peripherals.GPIO16);

    // 3. Start HeadSession immediately so 0xf0 completes well inside MAIN's ~5 s boot window.
    //    Use Version::STOCK (01-01) or any valid packed BCD (e.g. Version::from_decimal(90, 1)).
    let mut head = HeadSession::new(Version::STOCK);
    let mut cat_parser = CatParser::new();

    let mut rx_chunk = [0u8; 64];
    let mut tx_buf = [0u8; 32];
    let mut cat_rx = [0u8; 64];
    let mut cat_tx = [0u8; 32];
    let mut last_tick = Instant::now();

    loop {
        // --- Fast path: drain panel UART RX and send urgent 0x06 ACKs (< 5 ms!) ---
        if let Ok(n) = panel_uart.read_buffered(&mut rx_chunk) {
            for &byte in &rx_chunk[..n] {
                if let Some(frame) = head.feed_byte(byte) {
                    match frame {
                        MainFrame::Operating(op) => {
                            if let (Some(hz), Some(mode)) = (op.main_freq_hz(), op.main_mode()) {
                                // Hand a compact snapshot to your TFT/LVGL display task here.
                                println!("VFO {} Hz  {}  MTR={}", hz, mode.label(), op.meter_value());
                            }
                        }
                        MainFrame::Scope(scope) => {
                            // 151 spectrum trace bins in `scope.trace_bins()`
                            let _span_khz = scope.span().khz();
                        }
                        MainFrame::Leds(leds) => {
                            let _tx_led = leds.tx();
                            let _rx_led = leds.busy();
                        }
                        MainFrame::MenuList(menu) => {
                            if let Some(row) = menu.row(menu.selected_row()) {
                                let _ = row.number();
                            }
                        }
                        _ => {}
                    }
                }

                // Flush ACK immediately before processing more work.
                if head.has_urgent_tx() {
                    if let Some(bytes) = head.next_tx(&mut tx_buf) {
                        let _ = panel_uart.write(bytes);
                    }
                }
            }
        }

        // --- 1 ms tick & control polling ---
        let now = Instant::now();
        if now - last_tick >= Duration::from_millis(1) {
            last_tick = now;
            head.tick_ms(1);

            // Poll your physical GPIOs / PCNT rotary encoders / ADC here:
            // head.set_key(Key::Band, band_btn_pressed);
            // head.turn_main_dial(vfo_delta);
            // head.turn_multi(multi_detents); // +1 = CW, polarity handled internally
            // head.turn_rf_sql(rf_sql_detents);
            // head.set_af_gain(af_pot_u8);
            let _ = Key::Band;

            while let Some(bytes) = head.next_tx(&mut tx_buf) {
                let _ = panel_uart.write(bytes);
            }
        }

        // --- Optional Tier-2 CAT loop for extra dedicated knobs/buttons ---
        if let Ok(n) = cat_uart.read_buffered(&mut cat_rx) {
            for &byte in &cat_rx[..n] {
                if let Some(CatEvent::Response(resp)) = cat_parser.feed_byte(byte) {
                    println!("CAT: {:?}", resp);
                }
            }
        }

        // Example: when an extra dedicated "25W" button is pressed on the custom head:
        if false {
            if let Some(cmd) = CatCommand::SetPower(25).encode(&mut cat_tx) {
                let _ = cat_uart.write(cmd);
            }
        }
    }
}
