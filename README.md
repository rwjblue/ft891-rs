# ft891-rs

Clean-room Rust workspace for the **Yaesu FT-891**: `#![no_std]` control-head UART protocol (`ESP32` and desktop/Pi), standalone `#![no_std]` CAT rig-control client, and a self-contained `RadioSim` test harness.

The MAIN ↔ PANEL wire specification and hardware evaluation live in [ft-891-firmware-study `docs/main-panel-protocol.md`](https://github.com/rwjblue/ft-891-firmware-study/blob/main/docs/main-panel-protocol.md).

## Workspace crates

| Path | Description |
| --- | --- |
| `crates/ft891-head` | `#![no_std]`, zero-allocation MAIN ↔ PANEL UART protocol (`115,200 8N2`): streaming `Parser`/`HeadParser`, typed zero-copy decoders for all 11 MAIN commands (`0x20`–`0x76`) + unframed DSP write codes (`0x5a`/`0x55`), `0xf0`/`0xe0`/`0xe1` builders, 13-key active-low `KeyMask`, sans-I/O `HeadSession` (`< 5 ms` ACK priority, `< 5 s` boot handshake, auto-inverted `MULTI` polarity), stateful `RadioState` + per-region `DirtyFlags`, `PassiveTap` zero-TX sniffer, `BridgeSession` inline MITM enhancer, optional `embedded-io`/`embedded-io-async` and `std::io` `HeadTransport`, JSONL wire capture, and pure-Rust `MockBase`. |
| `crates/ft891-cat` | Standalone `#![no_std]`, zero-allocation FT-891 CAT command encoder & streaming `;`-framed response parser covering the full documented FT-891 CAT command set, plus optional `embedded-io`/`embedded-io-async`, `std::io` `CatTransport`, and high-level `Ft891Client`. |
| `crates/ft891-radiosim` | Self-contained `[dev-dependencies]` test harness wrapping a pinned MIT copy of `ft-891-firmware-study`'s C99 H8SX `RadioSim` core (`VirtualBase`, supporting both decoded `.bin` and Yaesu `.SFL` files, virtual meters, and synthetic RF scope). Lets downstream custom heads and CAT apps run integration tests directly against real stock `MAIN 01-10` with no sibling checkout required. |
| `crates/ft891-tft-ui` | `#![no_std]`, zero-allocation `embedded-graphics` 320×240 `Rgb565` color TFT renderer (`TftRenderer`) with `DirtyFlags` partial redraws, segmented S/TX meter, 151-bin spectrum + 32-row rolling waterfall, menu/grid/list views, and softkey bar. |
| `crates/ft891-wasm` | Zero-dependency WebAssembly build of `ft891-head` + `ft891-cat` powering the interactive browser Wire-Frame & CAT Inspector in `site/index.html` (deployed via GitHub Pages). |
| `examples/demo-head` | Runnable `#![no_std]` custom control head example tested against both `MockBase` (instant, zero firmware) and `VirtualBase` (real stock `MAIN 01-10`). |
| `examples/tui-head` | Full-screen `ratatui` terminal radio & custom control head supporting USB CAT (`--cat`), active/passive Panel UART (`--panel`), live `RadioSim` (`--main`), and `MockBase`. |
| `examples/tft-preview` | Desktop screenshot generator writing 320×240 RGB BMP previews (`operating.bmp`, `scope_waterfall.bmp`, `band_popup.bmp`) from `ft891-tft-ui` driven by `MockBase` or live `MAIN 01-10`. |
| `examples/ft891-probe` | Bench separation-cable sniffer, ACK latency profiler (`min/avg/max µs` vs 5 ms budget), and JSONL capture/replay CLI. |
| `examples/ft891-catd` | Hamlib `rigctld`-compatible TCP CAT server/multiplexer for Raspberry Pi, desktop, or live `RadioSim` (`--sim`). |
| `examples/esp32-head` | `esp-hal` ESP32-S3 template showing `115,200 8N2` UART setup, `PON` gating, open-drain `[PWR/LOCK]`, `RadioState` + `DirtyFlags` partial TFT redraws, and optional Tier-2 CAT. See [docs/hardware-interface.md](docs/hardware-interface.md) and [docs/cat-quirks.md](docs/cat-quirks.md). |

## Adding to your project

```toml
[dependencies]
# For a custom control head (ESP32 or host):
ft891-head = { version = "0.1", default-features = false }
# Standalone CAT rig control, or Tier-2 extra knobs/buttons on a custom head:
ft891-cat = { version = "0.1", default-features = false }
# Optional 320x240 color TFT renderer:
ft891-tft-ui = "0.1"

[dev-dependencies]
# Optional: run tests directly against real stock MAIN 01-10 (.bin or .SFL)
ft891-radiosim = "0.1"
```

## Quickstart

See [examples/demo-head/src/lib.rs](examples/demo-head/src/lib.rs) and [examples/demo-head/tests/head_tests.rs](examples/demo-head/tests/head_tests.rs) for the recommended split between a `#![no_std]` app core (testable on your laptop with `MockBase` and `VirtualBase`) and a thin ESP32 hardware shell ([examples/esp32-head/src/main.rs](examples/esp32-head/src/main.rs)).

```rust
use ft891_head::{HeadSession, Key, MainFrame, MockBase, Version};

let mut base = MockBase::new();
let mut head = HeadSession::new(Version::STOCK);
let mut freq_hz = None;

base.step_with_head(200, &mut head, |frame| {
    if let MainFrame::Operating(op) = frame {
        freq_hz = op.main_freq_hz();
    }
});

head.set_key(Key::Band, false);
head.turn_main_dial(5); // +5 CW = frequency UP
head.turn_multi(1);     // +1 CW = increment/scroll down (polarity handled internally)
assert!(head.is_ready());
assert_eq!(freq_hz, Some(14_074_000));
```

## Hardware safety notes

> **Bench verification required before connecting an ESP32 to a physical FT-891.**
>
> This SDK is verified against stock `MAIN 01-10` and `PANEL 01-01` firmware and in H8SX CPU simulation, **not** yet on a live physical separation cable. Before wiring external hardware to your radio:
> 1. **Check logic levels:** ESP32 GPIOs are **3.3 V only (not 5 V tolerant)**. Measure `TXD`/`RXD` idle voltages on an oscilloscope and add level shifting + series protection if the radio runs at 5 V.
> 2. **Wire `[PWR/LOCK]` separately:** The power/lock switch does **not** travel over the UART — it connects directly to MAIN `Port 1 bit 3` (`IRQ3`).
> 3. **Keep TX idle high until `PON`:** Stock `MAIN 01-10` does not reset its SCI5 discard state during the boot `0xf0` wait; wait for `PON` before sending the first `0xf0`.
> 4. **Verify supply rail voltage & current** before drawing TFT + ESP32 power from the chassis, and **keep Wi-Fi/BLE off** by default during HF operation.

## Local development and tests

```sh
mise run check
```

To try the full-screen terminal radio, bench probe, or `rigctld` TCP server right away:

```sh
cargo run -p ft891-tui-head                                      # MockBase (zero hardware)
cargo run -p ft891-tui-head -- --cat /dev/cu.SLAB_USBtoUART      # Stock FT-891 via rear USB
FT891_MAIN_BIN=/path/to/AH065_M_V0110.SFL cargo run -p ft891-tui-head
cargo run -p ft891-probe -- --self-test -v                       # Bench sniffer & ACK profiler
cargo run -p ft891-catd -- --sim /path/to/AH065_M_V0110.SFL      # rigctld on 127.0.0.1:4532
mise run build-pages                                             # Build dist/ (WASM inspector + Rustdoc)
```

To run the live `RadioSim` integration tests against your own stock `AH065_M_V0110.bin` or `AH065_M_V0110.SFL` (kept strictly outside this checkout):

```sh
FT891_MAIN_BIN=/path/to/AH065_M_V0110.bin mise run sim-test
```

To refresh the vendored MIT `sim/core/` C99 sources from a local `ft-891-firmware-study` checkout:

```sh
mise run sync-radiosim
```

See [CHANGELOG.md](CHANGELOG.md) for unreleased and released changes and [RELEASE.md](RELEASE.md) for the crate publishing workflow. MIT licensed; not affiliated with Yaesu.
