# ESP32 Custom FT-891 Control Head Template (`esp-hal`)

This standalone example demonstrates how to run `ft891-head` (`#![no_std]`) and `ft891-cat` (`#![no_std]`) on an **ESP32-S3** (adaptable to ESP32 / ESP32-C6) talking directly to an FT-891 base unit.

## Hardware warnings before wiring

1. **Level shifting is mandatory if the radio runs at 5 V:** ESP32 GPIOs are **3.3 V only** and are **not 5 V tolerant**. Measure the FT-891 separation cable `TXD`/`RXD` idle voltages with an oscilloscope first and insert a level shifter + series resistors / ESD diodes before connecting.
2. **Hardwire `[PWR/LOCK]` separately:** `[PWR/LOCK]` does not travel over UART — wire a momentary pushbutton (or open-drain MOSFET/optocoupler) to the separation cable's power-switch line (`MAIN Port 1 bit 3` / `IRQ3`).
3. **Keep Wi-Fi and BLE off during HF operation:** Leave wireless radios uninitialized or behind a physical toggle switch to avoid birdies on HF receive.
4. **Never block the `< 5 ms` ACK path:** Run UART RX + `session.feed_byte()` + `session.next_tx()` in a dedicated fast loop or interrupt/core separate from SPI TFT/LVGL rendering.

## Building (requires `espup` / `espflash`)

Install the ESP Rust toolchain (`espup install` + `. ~/export-esp.sh`), update the chip feature in `Cargo.toml` if not using `esp32s3`, and run:

```sh
cargo build --release --target xtensa-esp32s3-none-elf
```
