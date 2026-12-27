# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Changed

- Updated `ft891-radiosim` to `ft891-sim-core` `0.4` (`0.4.0`).

## [0.1.4] - 2026-12-26

### Added

- Exposed opt-in baud-accurate `MAIN SCI4` (CAT) UART pacing (`VirtualBase::set_cat_baud_accurate`, `cat_baud_accurate`, and `cat_baud_rate_bps`) in `ft891-radiosim` and added a live stock `MAIN 01-10` CI workflow job backed by `rwjblue/ft-891-private-fixtures` when `FT891_STOCK_TOKEN` is configured.

### Changed

- Updated `ft891-radiosim` to `ft891-sim-core` `0.3` (`0.3.0`).

## [0.1.3] - 2026-12-25

### Changed

- Updated `ft891-radiosim` to `ft891-sim-core` `0.2`.

## [0.1.2] - 2026-12-24

### Changed

- Replaced the vendored C99 `RadioSim` sources, `cc` build script, and FFI bridge in `ft891-radiosim` with the pure-Rust `#![forbid(unsafe_code)]` `ft891-sim-core` crate, making the entire `ft891-rs` workspace 100% pure safe Rust with no C toolchain dependency ([#1](https://github.com/rwjblue/ft891-rs/pull/1)).

## [0.1.1] - 2026-12-23

### Changed

- Automated crates.io release workflow with retry-safe workspace publishing via Trusted Publishing (OIDC) and updated GitHub Actions runtimes; published `0.1.1` to verify end-to-end automated releases.

## [0.1.0] - 2026-12-23

### Added

- `#![no_std]` zero-allocation `ft891-head` crate implementing the FT-891 MAIN ↔ PANEL `115,200 8N2` UART protocol, typed zero-copy decoders for all 11 MAIN display/LED commands (`0x20`–`0x76`) plus unframed DSP update codes (`0x5a`/`0x55`), head-to-MAIN builders (`0xf0`, `0xe0`, `0xe1`), sans-I/O `HeadSession`, stateful `RadioState` + `DirtyFlags`, `HeadParser` + `PassiveTap` zero-TX sniffer, `BridgeSession` inline MITM enhancer, optional `embedded-io`/`embedded-io-async` and `std::io` `HeadTransport`, JSONL wire capture, and pure-Rust `MockBase`.
- Standalone `#![no_std]` `ft891-cat` crate covering the complete documented FT-891 CAT command set and streaming `;`-delimited response parser (including `IF;`/`OI;` `RadioInfo`), optional `embedded-io`/`embedded-io-async`, `std::io` `CatTransport`, and high-level `Ft891Client` facade.
- Self-contained `ft891-radiosim` test crate wrapping a vendored MIT copy of `RadioSim` (`VirtualBase`, supporting both decoded `.bin` and Yaesu `.SFL` images, virtual meters, and synthetic RF scope) with live `MAIN 01-10` integration suites for panel screens, boot chords, timeouts, inline MITM bridging, and CAT parity.
- `#![no_std]` zero-allocation `ft891-tft-ui` (`embedded-graphics` 320×240 `Rgb565` color TFT renderer with `DirtyFlags` partial redraws and a 32-row rolling spectrum waterfall) plus `examples/tft-preview` BMP screenshot generator.
- `crates/ft891-wasm`, `site/index.html`, and `.github/workflows/pages.yml` publishing Rustdoc and a zero-dependency WebAssembly Wire-Frame & CAT Inspector to GitHub Pages.
- Runnable examples, tools, and guides: `examples/demo-head` (`#![no_std]` app), `examples/tui-head` (full-screen `ratatui` terminal radio over USB CAT, Panel UART, `RadioSim`, or `MockBase`), `examples/ft891-probe` (bench wire sniffer & ACK latency profiler with capture/replay tests), `examples/ft891-catd` (Hamlib `rigctld`-compatible TCP server with loopback TCP integration tests), `examples/esp32-head` (`esp-hal` ESP32-S3 template), `docs/hardware-interface.md`, and `docs/cat-quirks.md`.

[Unreleased]: https://github.com/rwjblue/ft891-rs/compare/v0.1.4...HEAD
[0.1.4]: https://github.com/rwjblue/ft891-rs/compare/v0.1.3...v0.1.4
[0.1.3]: https://github.com/rwjblue/ft891-rs/compare/v0.1.2...v0.1.3
[0.1.2]: https://github.com/rwjblue/ft891-rs/compare/v0.1.1...v0.1.2
[0.1.1]: https://github.com/rwjblue/ft891-rs/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/rwjblue/ft891-rs/releases/tag/v0.1.0
