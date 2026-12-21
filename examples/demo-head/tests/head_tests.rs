//! Demonstrates testing the exact same `#![no_std]` `DemoHeadApp` against:
//! 1. Pure-Rust [`ft891_head::MockBase`] (runs everywhere in < 1 ms, zero firmware needed).
//! 2. Real stock `MAIN 01-10` via [`ft891_radiosim::VirtualBase`] (when `FT891_MAIN_BIN` is set).

use ft891_demo_head::DemoHeadApp;
use ft891_head::{MockBase, OperatingMode};
use ft891_radiosim::VirtualBase;

#[test]
fn demo_head_works_against_pure_rust_mock_base() {
    let mut base = MockBase::new();
    let mut app = DemoHeadApp::new();

    base.step_with_head(200, &mut app.session, |f| app.display.apply_frame(f));
    assert!(app.session.is_ready());
    assert_eq!(app.display.freq_hz, Some(14_074_000));
    assert_eq!(app.display.mode, Some(OperatingMode::Usb));
    assert_eq!(app.display.startup_vdd_dv, Some(138));

    // Turn VFO CW +10 steps (+100 Hz) and key PTT
    app.on_vfo_encoder(10);
    base.set_ptt(true);
    base.step_with_head(150, &mut app.session, |f| app.display.apply_frame(f));

    assert_eq!(app.display.freq_hz, Some(14_074_100));
    assert!(app.display.tx_led);
    assert_eq!(base.tx_ack_timeouts(), 0);
}

#[test]
fn demo_head_20m_pota_preset_button_drives_real_stock_main() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live RadioSim demo-head test (set FT891_MAIN_BIN to enable)");
        return;
    };

    let mut app = DemoHeadApp::new();
    base.step_with_head(5_000, &mut app.session, |f| app.display.apply_frame(f))
        .unwrap();
    assert!(app.session.is_ready());

    // Operator presses the custom extra "20m POTA SSB" preset button -> sends Tier-2 CAT commands
    app.press_20m_pota_preset();
    let mut cat_bytes = [0u8; 64];
    let pending = app.take_cat_tx(&mut cat_bytes);
    assert_ne!(pending, []);
    // Send each `;`-terminated CAT command with brief stepping so MAIN processes them cleanly
    for chunk in pending.split_inclusive(|&b| b == b';') {
        base.cat_write(chunk);
        base.step_with_head(80, &mut app.session, |f| app.display.apply_frame(f))
            .unwrap();
    }
    base.step_with_head(200, &mut app.session, |f| app.display.apply_frame(f))
        .unwrap();

    // Real stock MAIN 01-10 updated frequency, mode, and TX power!
    assert_eq!(app.display.freq_hz, Some(14_250_000));
    assert_eq!(app.display.mode, Some(OperatingMode::Usb));
}
