//! End-to-end integration test driving real stock `MAIN 01-10` via [`ft891_radiosim::VirtualBase`].
//!
//! Skips cleanly when `FT891_MAIN_BIN` is unset so CI passes offline without vendor firmware.

use ft891_cat::{CatCommand, CatEvent, CatMode, CatParser, CatResponse};
use ft891_head::{GridLayout, HeadSession, Key, LedState, MainFrame, OperatingMode, Version};
use ft891_radiosim::VirtualBase;

#[derive(Default)]
struct ObservedHead {
    main_freq_hz: Option<u32>,
    main_mode: Option<OperatingMode>,
    dial_locked: bool,
    saw_startup_banner: bool,
    startup_voltage_dv: Option<u16>,
    grid_layout: Option<GridLayout>,
    menu_number: Option<[u8; 5]>,
    leds: Option<LedState>,
}

impl ObservedHead {
    fn on_frame(&mut self, frame: MainFrame<'_>) {
        match frame {
            MainFrame::StartupMessage(s) => {
                self.saw_startup_banner = true;
                self.startup_voltage_dv = s.banner().voltage_decivolts;
                self.main_freq_hz = s.base.main_freq_hz();
                self.main_mode = s.base.main_mode();
            }
            MainFrame::Operating(op) => {
                self.main_freq_hz = op.main_freq_hz();
                self.main_mode = op.main_mode();
                self.dial_locked = op.dial_locked();
            }
            MainFrame::FunctionGrid(grid) => {
                self.grid_layout = Some(grid.layout());
            }
            MainFrame::MenuList(menu) => {
                if let Some(row) = menu.row(menu.selected_row()) {
                    let mut num = [0u8; 5];
                    num.copy_from_slice(row.number());
                    self.menu_number = Some(num);
                }
            }
            MainFrame::Leds(leds) => {
                self.leds = Some(leds);
            }
            _ => {}
        }
    }
}

#[test]
#[allow(clippy::too_many_lines)]
fn custom_rust_head_drives_stock_main_end_to_end() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live RadioSim test (set FT891_MAIN_BIN to enable)");
        return;
    };

    let custom_ver = Version::from_decimal(90, 1).unwrap();
    let mut head = HeadSession::new(custom_ver);
    let mut obs = ObservedHead::default();

    // Cold boot with blank FRAM + 3 s startup splash hold completes within ~5 s virtual.
    base.step_with_head(5_000, &mut head, |f| obs.on_frame(f))
        .unwrap();

    assert!(head.is_ready(), "MAIN did not ACK our 0xf0 ready frame");
    assert!(obs.saw_startup_banner, "MAIN did not emit 0x70 startup");
    assert!(obs.startup_voltage_dv.is_some());

    // Verify MAIN stored our custom BCD version and reports it over CAT VERAH065H;
    assert_eq!(base.read_main_ram(0x00ff_2006), 0x90);
    assert_eq!(base.read_main_ram(0x00ff_2007), 0x01);
    let ver_reply = base
        .cat_query_with_head(CatCommand::ReadVersions, 100, &mut head, |f| {
            obs.on_frame(f);
        })
        .unwrap();
    assert!(
        ver_reply.contains("LCD90-01"),
        "expected custom LCD90-01 in VERAH065H; reply, got {ver_reply:?}"
    );

    // Tier-2 CAT: set 14.074 MHz USB, 25 W, 22 WPM and confirm CAT + 0x20 agree
    base.cat_send(CatCommand::SetVfoA(14_074_000)).unwrap();
    base.step_with_head(80, &mut head, |f| obs.on_frame(f))
        .unwrap();
    base.cat_send(CatCommand::SetMode(CatMode::Usb)).unwrap();
    base.step_with_head(80, &mut head, |f| obs.on_frame(f))
        .unwrap();
    base.cat_send(CatCommand::SetPower(25)).unwrap();
    base.step_with_head(80, &mut head, |f| obs.on_frame(f))
        .unwrap();
    base.cat_send(CatCommand::SetKeySpeed(22)).unwrap();
    base.step_with_head(200, &mut head, |f| obs.on_frame(f))
        .unwrap();

    let fa_reply = base
        .cat_query_with_head(CatCommand::ReadVfoA, 100, &mut head, |f| obs.on_frame(f))
        .unwrap();
    let mut cat_p = CatParser::new();
    let parsed_fa = fa_reply
        .as_bytes()
        .iter()
        .find_map(|&b| match cat_p.feed_byte(b) {
            Some(CatEvent::Response(CatResponse::VfoA(hz))) => Some(hz),
            _ => None,
        });
    assert_eq!(parsed_fa, Some(14_074_000));
    assert_eq!(obs.main_freq_hz, Some(14_074_000));
    assert_eq!(obs.main_mode, Some(OperatingMode::Usb));

    // 1. VFO dial CW (+5) -> frequency increases
    head.turn_main_dial(5);
    base.step_with_head(200, &mut head, |f| obs.on_frame(f))
        .unwrap();
    assert!(obs.main_freq_hz.unwrap() > 14_074_000);

    // 2. AF gain + RF/SQL over 0xe0
    head.set_af_gain(0xc0);
    head.turn_rf_sql(-2);
    base.step_with_head(150, &mut head, |f| obs.on_frame(f))
        .unwrap();
    assert_eq!(base.read_main_ram(0x00ff_2474), 0xc0);

    // 3. [BAND] key -> 0x43 BandSelect grid
    head.set_key(Key::Band, true);
    base.step_with_head(60, &mut head, |f| obs.on_frame(f))
        .unwrap();
    head.set_key(Key::Band, false);
    base.step_with_head(200, &mut head, |f| obs.on_frame(f))
        .unwrap();
    assert_eq!(obs.grid_layout, Some(GridLayout::BandSelect));
    head.set_key(Key::Band, true);
    base.step_with_head(60, &mut head, |f| obs.on_frame(f))
        .unwrap();
    head.set_key(Key::Band, false);
    base.step_with_head(150, &mut head, |f| obs.on_frame(f))
        .unwrap();

    // 4. Hold [F] -> 0x40 menu list, turn MULTI CW (+1) -> scrolls down
    head.set_key(Key::F, true);
    base.step_with_head(1_200, &mut head, |f| obs.on_frame(f))
        .unwrap();
    head.set_key(Key::F, false);
    base.step_with_head(200, &mut head, |f| obs.on_frame(f))
        .unwrap();
    let initial_menu = obs.menu_number.expect("holding [F] should open 0x40 menu");
    head.turn_multi(1);
    base.step_with_head(200, &mut head, |f| obs.on_frame(f))
        .unwrap();
    assert!(obs.menu_number.unwrap() > initial_menu);
    head.set_key(Key::F, true);
    base.step_with_head(60, &mut head, |f| obs.on_frame(f))
        .unwrap();
    head.set_key(Key::F, false);
    base.step_with_head(200, &mut head, |f| obs.on_frame(f))
        .unwrap();

    // 5. Out-of-band [PWR/LOCK] toggles dial_locked
    assert!(!obs.dial_locked);
    base.set_power_key(true);
    base.step_with_head(80, &mut head, |f| obs.on_frame(f))
        .unwrap();
    base.set_power_key(false);
    base.step_with_head(200, &mut head, |f| obs.on_frame(f))
        .unwrap();
    assert!(obs.dial_locked);

    // 6. PTT lights TX LED (0x40) in 0x31
    base.set_ptt(true);
    base.step_with_head(250, &mut head, |f| obs.on_frame(f))
        .unwrap();
    assert!(obs.leds.is_some_and(LedState::tx));
    base.set_ptt(false);
    base.step_with_head(250, &mut head, |f| obs.on_frame(f))
        .unwrap();
    assert!(!obs.leds.is_some_and(LedState::tx));
}
