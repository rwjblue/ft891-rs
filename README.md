# ft891-rs

Clean-room Rust workspace for the **Yaesu FT-891**: `#![no_std]` control-head UART protocol (`ESP32` and desktop/Pi), standalone `#![no_std]` CAT rig-control client, and a self-contained `RadioSim` test harness.

The MAIN ↔ PANEL wire specification and hardware evaluation live in [ft-891-firmware-study `docs/main-panel-protocol.md`](https://github.com/rwjblue/ft-891-firmware-study/blob/main/docs/main-panel-protocol.md).

## Workspace crates

| Path | Description |
| --- | --- |
| `crates/ft891-head` | `#![no_std]`, zero-allocation MAIN ↔ PANEL UART protocol (`115,200 8N2`): streaming `Parser`, typed zero-copy decoders for all 11 MAIN commands (`0x20`–`0x76`) + unframed DSP write codes (`0x5a`/`0x55`), `0xf0`/`0xe0`/`0xe1` builders, 13-key active-low `KeyMask`, sans-I/O `HeadSession` (`< 5 ms` ACK priority, `< 5 s` boot handshake, auto-inverted `MULTI` polarity), optional `std::io` `HeadTransport`, and pure-Rust `MockBase` for zero-firmware unit testing. |
| `crates/ft891-cat` | Standalone `#![no_std]`, zero-allocation FT-891 CAT command encoder & streaming `;`-framed response parser (~40 commands including `IF`/`OI`, `FA`/`FB`, `MD`, `TX`/`MX`, `AI`, `ST`/`QS`, `LK`/`FS`, `PC`, `KS`/`KP`/`KR`/`BI`/`SD`/`ZI`, `GT`, `SH`/`IS`/`NA`, `BC`/`BP`, `NR`/`RL`, `NB`/`NL`, `PA`/`RA`/`AG`/`RG`/`SQ`/`MG`/`ML`/`PL`/`PR`/`VX`/`VG`/`VD`, `AC`, `BY`/`UL`/`PS`, `BS`/`BU`/`BD`, `SM`/`RM`, `EX`, `ID`, `VERAH065H;`) plus optional `std::io` `CatTransport`. |
| `crates/ft891-radiosim` | Self-contained `[dev-dependencies]` test harness wrapping a pinned MIT copy of `ft-891-firmware-study`'s C99 H8SX `RadioSim` core (`VirtualBase`, supporting both decoded `.bin` and Yaesu `.SFL` files, virtual meters, and synthetic RF scope). Lets downstream custom heads and CAT apps run integration tests directly against real stock `MAIN 01-10` with no sibling checkout required. |
| `examples/demo-head` | Runnable `#![no_std]` custom control head example tested against both `MockBase` (instant, zero firmware) and `VirtualBase` (real stock `MAIN 01-10`). |
| `examples/tui-head` | Interactive terminal control head rendering `DemoHeadApp` (frequency, mode, S/TX meter, 151-bin spectrum scope sparkline, menus, popups, softkeys) against either `MockBase` or live stock `MAIN 01-10` via `VirtualBase`. |
| `examples/esp32-head` | `esp-hal` ESP32-S3 template showing `115,200 8N2` UART setup, `< 5 ms` ACK loop, rotary encoders, and optional Tier-2 CAT on a second UART. |

## Adding to your project

```toml
[dependencies]
# For a custom control head (ESP32 or host):
ft891-head = { git = "https://github.com/rwjblue/ft891-rs", default-features = false }
# Standalone CAT rig control, or Tier-2 extra knobs/buttons on a custom head:
ft891-cat = { git = "https://github.com/rwjblue/ft891-rs", default-features = false }

[dev-dependencies]
# Optional: run tests directly against real stock MAIN 01-10 (.bin or .SFL)
ft891-radiosim = { git = "https://github.com/rwjblue/ft891-rs" }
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

To try the interactive terminal control head right away (zero firmware required with `MockBase`, or live against your own `AH065_M_V0110.SFL`/`.bin`):

```sh
cargo run -p ft891-tui-head
FT891_MAIN_BIN=/path/to/AH065_M_V0110.SFL cargo run -p ft891-tui-head
```

To run the live `RadioSim` integration tests against your own stock `AH065_M_V0110.bin` or `AH065_M_V0110.SFL` (kept strictly outside this checkout):

```sh
FT891_MAIN_BIN=/path/to/AH065_M_V0110.bin mise run sim-test
```

To refresh the vendored MIT `sim/core/` C99 sources from a local `ft-891-firmware-study` checkout:

```sh
mise run sync-radiosim
```

See [CHANGELOG.md](CHANGELOG.md) for unreleased and released changes. MIT licensed; not affiliated with Yaesu.
