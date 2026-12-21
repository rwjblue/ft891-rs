//! Live `RadioSim` tests for spectrum scope (`0x21`), popup grids (`0x43`),
//! 3-row memory list (`0x42`), live meters, `[F]+[C]` DSP Write Mode boot chord (`0x5a 0x5a`),
//! and the 5-second silent-head timeout.

use ft891_head::{GridLayout, HeadSession, Key, KeyMask, MainFrame, Version};
use ft891_radiosim::{Meters, VirtualBase};

fn tap_key<F>(
    base: &mut VirtualBase,
    head: &mut HeadSession,
    key: Key,
    settle_ms: u32,
    mut on_frame: F,
) where
    F: FnMut(MainFrame<'_>),
{
    head.set_key(key, true);
    base.step_with_head(60, head, &mut on_frame).unwrap();
    head.set_key(key, false);
    base.step_with_head(settle_ms, head, &mut on_frame).unwrap();
}

#[test]
#[allow(clippy::too_many_lines)]
fn f_list_mode_select_memory_list_scope_and_meters_against_real_main() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live screens RadioSim test (set FT891_MAIN_BIN to enable)");
        return;
    };

    let mut head = HeadSession::new(Version::STOCK);
    let mut last_grid: Option<GridLayout> = None;
    let mut last_meter = 0u8;
    let mut saw_scope = false;
    let mut scope_has_signal = false;
    let mut softkey_labels: [[u8; 5]; 3] = [[0; 5]; 3];

    base.step_with_head(5_000, &mut head, |f| {
        if let MainFrame::Operating(op) = f {
            for (i, slot) in softkey_labels.iter_mut().enumerate() {
                if let Some(sk) = op.softkey(i) {
                    *slot = sk.chars;
                }
            }
        }
    })
    .unwrap();
    assert!(head.is_ready());

    // 1. Short press [F] -> opens 0x43 F-LIST page 0; second press advances to page 1
    tap_key(&mut base, &mut head, Key::F, 200, |f| {
        if let MainFrame::FunctionGrid(g) = f {
            last_grid = Some(g.layout());
        }
    });
    assert_eq!(last_grid, Some(GridLayout::FunctionList(0)));

    tap_key(&mut base, &mut head, Key::F, 200, |f| {
        if let MainFrame::FunctionGrid(g) = f {
            last_grid = Some(g.layout());
        }
    });
    assert_eq!(last_grid, Some(GridLayout::FunctionList(1)));

    // Turning the main dial dismisses F-LIST back to 0x20 operating screen
    let mut returned_to_op = false;
    head.turn_main_dial(1);
    base.step_with_head(200, &mut head, |f| {
        if matches!(f, MainFrame::Operating(_)) {
            returned_to_op = true;
        }
    })
    .unwrap();
    assert!(returned_to_op, "tuning main dial should dismiss F-LIST");

    // 2. Long-press [BAND] -> opens 0x43 ModeSelect popup
    last_grid = None;
    head.set_key(Key::Band, true);
    base.step_with_head(1_200, &mut head, |f| {
        if let MainFrame::FunctionGrid(g) = f {
            last_grid = Some(g.layout());
        }
    })
    .unwrap();
    head.set_key(Key::Band, false);
    base.step_with_head(150, &mut head, |f| {
        if let MainFrame::FunctionGrid(g) = f {
            last_grid = Some(g.layout());
        }
    })
    .unwrap();
    assert_eq!(last_grid, Some(GridLayout::ModeSelect));
    tap_key(&mut base, &mut head, Key::Band, 150, |_| {});

    // 3. Short press [A->M] -> opens 0x42 3-row memory list screen; [V/M] exits
    let mut saw_memory_list = false;
    tap_key(&mut base, &mut head, Key::AToMem, 250, |f| {
        if let MainFrame::TextEdit(te) = f {
            assert!(
                !te.is_text_edit_mode(),
                "A->M opens 3-row list, not tag edit"
            );
            saw_memory_list = true;
        }
    });
    assert!(
        saw_memory_list,
        "pressing [A->M] should emit 0x42 memory list"
    );

    let mut exited_mem_list = false;
    tap_key(&mut base, &mut head, Key::Vm, 250, |f| {
        if matches!(f, MainFrame::Operating(_)) {
            exited_mem_list = true;
        }
    });
    assert!(
        exited_mem_list,
        "pressing [V/M] should exit 0x42 memory list"
    );

    // 4. Drive S-meter low -> high via VirtualBase::set_meters and confirm 0x20 tracks it
    let mut low_meter: Option<u8> = None;
    base.set_meters(Meters {
        smeter_raw: 0,
        ..Meters::default()
    });
    base.step_with_head(500, &mut head, |f| {
        if let MainFrame::Operating(op) = f {
            low_meter = Some(op.meter_value());
        }
    })
    .unwrap();
    base.set_meters(Meters {
        smeter_raw: 220,
        ..Meters::default()
    });
    base.step_with_head(500, &mut head, |f| {
        if let MainFrame::Operating(op) = f {
            last_meter = op.meter_value();
        }
    })
    .unwrap();
    assert!(low_meter.is_some_and(|v| v < 30), "got {low_meter:?}");
    assert!(last_meter > 150, "got {last_meter}");

    // 5. Trigger spectrum scope (0x21) via SCP softkey and verify 151-bin synthetic RF trace
    let scp_key = [Key::A, Key::B, Key::C]
        .into_iter()
        .zip(softkey_labels.iter())
        .find(|(_, chars)| chars.starts_with(b"SCP"))
        .map(|(k, _)| k)
        .expect("default stock softkey A/B/C should include SCP");
    base.set_rf_scope(true);
    tap_key(&mut base, &mut head, scp_key, 800, |f| {
        if let MainFrame::Scope(scope) = f {
            saw_scope = true;
            assert_eq!(scope.trace_bins().len(), 151);
            if scope.trace_bins().iter().any(|&v| v > 0) {
                scope_has_signal = true;
            }
        }
    });
    assert!(
        saw_scope,
        "pressing SCP softkey should emit 0x21 Scope frames"
    );
    assert!(
        scope_has_signal,
        "synthetic RF scope should produce non-zero spectrum trace bins"
    );
}

#[test]
fn fc_boot_chord_enters_dsp_write_mode_0x5a() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live DSP boot chord test (set FT891_MAIN_BIN to enable)");
        return;
    };

    let mut head =
        HeadSession::with_initial_controls(Version::STOCK, KeyMask::dsp_write_mode_chord(), 0x80);
    let mut saw_dsp_write_mode = false;
    base.step_with_head(2_500, &mut head, |f| {
        if matches!(f, MainFrame::DspWriteMode) {
            saw_dsp_write_mode = true;
        }
    })
    .unwrap();

    assert!(
        saw_dsp_write_mode,
        "booting with [F]+[C] held in 0xf0 must emit unframed 0x5a 0x5a DspWriteMode"
    );
}

#[test]
fn silent_head_times_out_into_panel_update_bridge() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live 5s boot timeout test (set FT891_MAIN_BIN to enable)");
        return;
    };

    // Wait for PON + SCI5 init, then stay completely silent for 5.5 s
    for _ in 0..3_000 {
        base.step_ms(1).unwrap();
        if base.is_panel_powered() {
            break;
        }
    }
    assert!(base.is_panel_powered());
    base.step_ms(5_500).unwrap();

    // Stock MAIN sets boot_update_bridge_flags (0xff204c) bit 1 (0x02) on 5 s timeout
    let bridge_flags = base.read_main_ram(0x00ff_204c);
    assert_ne!(
        bridge_flags & 0x02,
        0,
        "silent head must trigger 19,200 8N2 PANEL update bridge (0xff204c={bridge_flags:#04x})"
    );
}
