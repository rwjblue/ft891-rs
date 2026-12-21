# ft891-rs

- Core crates (`crates/ft891-head`, `crates/ft891-cat`, `examples/demo-head`) must remain `#![no_std]`, zero-allocation, and free of external runtime dependencies by default so they build cleanly on ESP32 (`esp-hal` / `esp-idf-hal`), bare-metal MCUs, and `std` hosts.
- `crates/ft891-radiosim/vendor/sim-core/` holds a pinned clean-room MIT copy of `ft-891-firmware-study/sim/core/` (recorded in `crates/ft891-radiosim/VENDOR.toml`). Refresh it only with `mise run sync-radiosim`; never edit vendored C files by hand.
- Never commit Yaesu firmware binaries (`.bin`, `.sfl`, `.dat`, `.zip`), disassembly, Ghidra exports, or verbatim manual text. Live `RadioSim` tests load stock `MAIN 01-10` strictly via `FT891_MAIN_BIN` outside this checkout and skip cleanly when unset.
- Run `mise run check` before committing (`cargo fmt --check`, `#![no_std]` check, `cargo clippy -- -D warnings`, and `cargo test --workspace`).
- Run `FT891_MAIN_BIN=/path/to/AH065_M_V0110.bin mise run sim-test` when changing protocol framing, timing, encoder polarities, CAT commands, or `ft891-radiosim`.
- Keep wire protocol details aligned with [ft-891-firmware-study `docs/main-panel-protocol.md`](../ft-891-firmware-study/docs/main-panel-protocol.md).
