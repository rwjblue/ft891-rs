//! ESP32-S3 (`esp-hal`) custom FT-891 control head template.
//!
//! Demonstrates:
//! - UART1 at **115,200 baud, 8N2** wired to FT-891 `MAIN SCI5` via a level shifter
//! - Waiting for MAIN `PON` before sending the first `0xf0` (avoids MAIN's boot discard latch)
//! - Non-blocking `< 5 ms` ACK turnaround via [`ft891_head::HeadSession`]
//! - Stateful [`ft891_head::RadioState`] + [`ft891_head::DirtyFlags`] for fast partial SPI TFT redraws
//! - Out-of-band open-drain `[PWR/LOCK]` GPIO control (`MAIN Port 1 bit 3`)
//! - Optional UART2 at **38,400 baud, 8N2** wired to FT-891 rear CAT (`SCI4`) for Tier-2 extra knobs
//!
//! See `docs/hardware-interface.md` before connecting any ESP32 pin to a physical FT-891!

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull};
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::{Config as UartConfig, DataBits, Parity, StopBits, Uart};
use esp_println::println;
use ft891_cat::{CatCommand, CatEvent, CatParser};
use ft891_head::{
    BAUD_RATE, DirtyFlags, HeadSession, Key, RadioState, ScreenView, Version,
};

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    // 0. Keep Wi-Fi / BLE completely disabled during HF operation to avoid birdies.
    // 1. Sense MAIN PON (via voltage divider / level shifter) so TX stays idle high until MAIN is ready.
    let pon_sense = Input::new(
        peripherals.GPIO4,
        InputConfig::default().with_pull(Pull::Down),
    );

    // 2. Open-drain driver for out-of-band [PWR/LOCK] (drives an external N-MOSFET pulling MAIN P1.3 low).
    //    Active-low on the radio side -> drive MOSFET gate LOW to release, HIGH to press.
    let mut pwr_lock_fet = Output::new(peripherals.GPIO5, Level::Low, OutputConfig::default());

    // 3. Configure MAIN <-> Head link: 115,200 baud, 8N2 (CRITICAL: 2 stop bits!).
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

    // 4. Optional Tier-2 CAT UART (Menu 05-06 = 38400 bps, 8N2) for extra knobs/buttons.
    let cat_cfg = UartConfig::default()
        .with_baudrate(ft891_cat::MAX_CAT_BAUD_RATE)
        .with_data_bits(DataBits::_8)
        .with_parity(Parity::None)
        .with_stop_bits(StopBits::_2);

    let mut cat_uart = Uart::new(peripherals.UART2, cat_cfg)
        .expect("UART2 init")
        .with_tx(peripherals.GPIO15)
        .with_rx(peripherals.GPIO16);

    // 5. Wait for PON before transmitting 0xf0 so we never wedge MAIN's boot RX discard latch.
    while pon_sense.is_low() {
        // Idle while radio is powered off / initializing FRAM.
    }

    // 6. Start HeadSession immediately so 0xf0 completes well inside MAIN's ~5 s boot window.
    //    Report custom BCD version `90-01` (shows up in Menu 18-03 LCD VERSION and VERAH065H;).
    let custom_ver = Version::from_decimal(90, 1).unwrap_or(Version::STOCK);
    let mut head = HeadSession::new(custom_ver);
    let mut radio = RadioState::new();
    let mut cat_parser = CatParser::new();

    let mut rx_chunk = [0u8; 64];
    let mut tx_buf = [0u8; 32];
    let mut cat_rx = [0u8; 64];
    let mut cat_tx = [0u8; 32];
    let mut last_tick = Instant::now();
    let mut last_draw = Instant::now();

    loop {
        // --- Fast path: drain panel UART RX and send urgent 0x06 ACKs (< 5 ms!) ---
        if let Ok(n) = panel_uart.read_buffered(&mut rx_chunk) {
            for &byte in &rx_chunk[..n] {
                if let Some(frame) = head.feed_byte(byte) {
                    radio.apply(frame);
                }
                if head.has_urgent_tx()
                    && let Some(bytes) = head.next_tx(&mut tx_buf)
                {
                    let _ = panel_uart.write(bytes);
                }
            }
        }

        // --- 1 ms tick & physical control polling ---
        let now = Instant::now();
        if now - last_tick >= Duration::from_millis(1) {
            last_tick = now;
            head.tick_ms(1);

            // Poll physical GPIOs / PCNT quadrature encoders / ADC here:
            // head.set_key(Key::Band, band_btn_pressed);
            // head.turn_main_dial(vfo_delta);
            // head.turn_multi(multi_detents); // +1 = CW, polarity inverted internally
            // head.turn_rf_sql(rf_sql_detents);
            // head.set_af_gain(af_pot_u8);
            // pwr_lock_fet.set_level(if lock_btn_pressed { Level::High } else { Level::Low });
            let _ = Key::Band;
            pwr_lock_fet.set_low();

            while let Some(bytes) = head.next_tx(&mut tx_buf) {
                let _ = panel_uart.write(bytes);
            }
        }

        // --- Partial SPI TFT / OLED redraw driven by DirtyFlags (max ~30 fps) ---
        if now - last_draw >= Duration::from_millis(33) {
            let dirty = radio.take_dirty();
            if dirty.any() {
                last_draw = now;
                render_dirty_widgets(&radio, dirty);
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

        // Example: extra dedicated "25W" button sends stateless Tier-2 CAT without patching MAIN.
        if false
            && let Some(cmd) = CatCommand::SetPower(25).encode(&mut cat_tx)
        {
            let _ = cat_uart.write(cmd);
        }
    }
}

fn render_dirty_widgets(radio: &RadioState, dirty: DirtyFlags) {
    if dirty.intersects(DirtyFlags::FREQ.union(DirtyFlags::MODE))
        && let (Some(hz), Some(mode)) = (radio.main_freq_hz, radio.main_mode)
    {
        // Repaint only the large VFO frequency & mode banner on your TFT.
        println!("VFO {} Hz  {}", hz, mode.label());
    }
    if dirty.contains(DirtyFlags::METER) {
        // Repaint only the S/TX bar graph.
        let _bar = radio.meter_value;
    }
    if dirty.contains(DirtyFlags::SCOPE)
        && let ScreenView::Scope { span, bins, .. } = &radio.screen
    {
        // Repaint only the 151-bin spectrum trace / waterfall region.
        let _span_khz = span.khz();
        let _peak = bins.iter().copied().max().unwrap_or(0);
    }
    if dirty.contains(DirtyFlags::LEDS) {
        // Drive discrete NeoPixel / RGB LEDs from radio.leds.tx() / .busy() / .aux().
        let _tx = radio.leds.tx();
    }
}
