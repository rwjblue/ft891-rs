# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `#![no_std]` zero-allocation `ft891-head` crate implementing the FT-891 MAIN ↔ PANEL `115,200 8N2` UART protocol, typed zero-copy decoders for all 11 MAIN display/LED commands (`0x20`, `0x21`, `0x31`, `0x40`, `0x42`, `0x43`, `0x70`, `0x71`, `0x72`, `0x74`, `0x76`) plus unframed DSP update codes (`0x5a`/`0x55`), head-to-MAIN builders (`0xf0`, `0xe0`, `0xe1`), sans-I/O `HeadSession`, optional `std::io` `HeadTransport`, and pure-Rust `MockBase` for zero-firmware testing.
- Standalone `#![no_std]` `ft891-cat` crate implementing an FT-891 CAT command encoder (~40 commands), streaming `;`-delimited response parser (including `IF;`/`OI;` `RadioInfo`), and optional `std::io` `CatTransport` for general-purpose Rust rig control and Tier-2 custom-head extra knobs/buttons.
- Self-contained `ft891-radiosim` test crate wrapping a vendored MIT copy of `RadioSim` (`VirtualBase`, supporting both decoded `.bin` and Yaesu `.SFL` images, virtual meters, and synthetic RF scope) with live `MAIN 01-10` integration suites for panel screens, boot chords, timeouts, and CAT commands.
- `examples/demo-head` runnable `#![no_std]` example tested against both `MockBase` and `VirtualBase`, `examples/tui-head` interactive terminal control head binary, and `examples/esp32-head` `esp-hal` ESP32-S3 template.
