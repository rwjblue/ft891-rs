//! Live integration tests verifying `ft891-cat` commands and responses against real stock `MAIN 01-10`.

use ft891_cat::{CatCommand, CatEvent, CatMeter, CatMode, CatParser, CatResponse};
use ft891_head::{HeadSession, Version};
use ft891_radiosim::VirtualBase;

fn parse_single<'a>(parser: &'a mut CatParser, reply: &str) -> CatResponse<'a> {
    parser.reset();
    let bytes = reply.as_bytes();
    let (&last, prefix) = bytes.split_last().expect("empty CAT reply");
    for &b in prefix {
        assert!(
            parser.feed_byte(b).is_none(),
            "unexpected extra ';' in CAT reply {reply:?}"
        );
    }
    match parser.feed_byte(last) {
        Some(CatEvent::Response(r)) => r,
        other => panic!("unexpected CAT event for {reply:?}: {other:?}"),
    }
}

#[test]
#[allow(clippy::too_many_lines)]
fn cat_commands_roundtrip_against_real_stock_main() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live CAT RadioSim test (set FT891_MAIN_BIN to enable)");
        return;
    };

    let mut head = HeadSession::new(Version::STOCK);
    base.step_with_head(5_000, &mut head, |_| {}).unwrap();
    assert!(head.is_ready());

    let mut p = CatParser::new();

    // ID, PowerState, Busy, PLL unlock
    let id = base
        .cat_query_with_head(CatCommand::ReadId, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &id), CatResponse::Id("0650"));

    let ps = base
        .cat_query_with_head(CatCommand::ReadPowerState, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &ps), CatResponse::PowerState(true));

    let ul = base
        .cat_query_with_head(CatCommand::ReadPllUnlock, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &ul), CatResponse::PllUnlock(false));

    let by = base
        .cat_query_with_head(CatCommand::ReadBusy, 100, &mut head, |_| {})
        .unwrap();
    assert!(matches!(parse_single(&mut p, &by), CatResponse::Busy(_)));

    // Frequency, Mode, IF; and OI;
    for cmd in [
        CatCommand::SetVfoA(14_250_000),
        CatCommand::SetMode(CatMode::Usb),
        CatCommand::SetVfoB(7_074_000),
    ] {
        base.cat_send(cmd).unwrap();
        base.step_with_head(80, &mut head, |_| {}).unwrap();
    }
    let if_raw = base
        .cat_query_with_head(CatCommand::ReadInfo, 100, &mut head, |_| {})
        .unwrap();
    match parse_single(&mut p, &if_raw) {
        CatResponse::Info(info) => {
            assert_eq!(info.freq_hz, 14_250_000);
            assert_eq!(info.mode, Some(CatMode::Usb));
            assert_eq!(info.clarifier_offset_hz, 0);
        }
        other => panic!("expected CatResponse::Info from {if_raw:?}, got {other:?}"),
    }
    let oi_raw = base
        .cat_query_with_head(CatCommand::ReadOppositeInfo, 100, &mut head, |_| {})
        .unwrap();
    match parse_single(&mut p, &oi_raw) {
        CatResponse::OppositeInfo(info) => assert_eq!(info.freq_hz, 7_074_000),
        other => panic!("expected CatResponse::OppositeInfo from {oi_raw:?}, got {other:?}"),
    }

    // CW commands (KR/BI/SD require CW mode on stock MAIN 01-10)
    base.cat_send(CatCommand::SetMode(CatMode::Cwu)).unwrap();
    base.step_with_head(80, &mut head, |_| {}).unwrap();
    for cmd in [
        CatCommand::SetPower(35),
        CatCommand::SetKeySpeed(24),
        CatCommand::SetCwPitch(30),
        CatCommand::SetKeyer(true),
        CatCommand::SetBreakIn(true),
        CatCommand::SetBreakInDelay(400),
    ] {
        base.cat_send(cmd).unwrap();
        base.step_with_head(60, &mut head, |_| {}).unwrap();
        let mut buf = [0u8; 32];
        let n = base.cat_read(&mut buf);
        assert_eq!(
            n,
            0,
            "unexpected CAT error reply {:?} for {cmd:?}",
            String::from_utf8_lossy(&buf[..n])
        );
    }
    let r = base
        .cat_query_with_head(CatCommand::ReadPower, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &r), CatResponse::Power(35));
    let r = base
        .cat_query_with_head(CatCommand::ReadKeySpeed, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &r), CatResponse::KeySpeed(24));
    let r = base
        .cat_query_with_head(CatCommand::ReadCwPitch, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &r), CatResponse::CwPitch(30));
    let r = base
        .cat_query_with_head(CatCommand::ReadKeyer, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &r), CatResponse::Keyer(true));
    let r = base
        .cat_query_with_head(CatCommand::ReadBreakIn, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &r), CatResponse::BreakIn(true));
    let r = base
        .cat_query_with_head(CatCommand::ReadBreakInDelay, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &r), CatResponse::BreakInDelay(400));

    // DSP & frontend: Narrow, NR, NB, Preamp, Attenuator, AF/RF/SQL, IF Shift, Lock, Fast, Split
    for cmd in [
        CatCommand::SetNarrow(true),
        CatCommand::SetNrEnabled(true),
        CatCommand::SetNrLevel(7),
        CatCommand::SetNbEnabled(true),
        CatCommand::SetNbLevel(5),
        CatCommand::SetPreamp(true),
        CatCommand::SetAttenuator(true),
        CatCommand::SetAfGain(180),
        CatCommand::SetRfGain(22),
        CatCommand::SetSquelch(30),
        CatCommand::SetIfShift {
            enabled: true,
            offset_hz: -200,
        },
        CatCommand::SetLock(true),
        CatCommand::SetFast(true),
        CatCommand::SetSplit(1),
    ] {
        base.cat_send(cmd).unwrap();
        base.step_with_head(60, &mut head, |_| {}).unwrap();
    }

    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadNarrow, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Narrow(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadNrEnabled, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::NrEnabled(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadNrLevel, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::NrLevel(7)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadNbEnabled, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::NbEnabled(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadNbLevel, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::NbLevel(5)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadPreamp, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Preamp(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadAttenuator, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Attenuator(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadAfGain, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::AfGain(180)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadRfGain, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::RfGain(22)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadSquelch, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Squelch(30)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadIfShift, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::IfShift {
            enabled: true,
            offset_hz: -200
        }
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadLock, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Lock(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadFast, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Fast(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadSplit, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Split(true)
    );

    // S-meter, RM meter, and EX menu read
    let sm = base
        .cat_query_with_head(CatCommand::ReadSMeter, 100, &mut head, |_| {})
        .unwrap();
    assert!(matches!(parse_single(&mut p, &sm), CatResponse::SMeter(_)));

    let rm = base
        .cat_query_with_head(CatCommand::ReadMeter(CatMeter::Po), 100, &mut head, |_| {})
        .unwrap();
    assert!(matches!(
        parse_single(&mut p, &rm),
        CatResponse::Meter { channel: 5, .. }
    ));

    let ex = base
        .cat_query_with_head(
            CatCommand::ReadMenu {
                section: 7,
                item: 11,
            },
            100,
            &mut head,
            |_| {},
        )
        .unwrap();
    assert!(matches!(
        parse_single(&mut p, &ex),
        CatResponse::Menu {
            section: 7,
            item: 11,
            ..
        }
    ));

    // Extended CAT parity commands: Clarifier (CF/RU/RC), Dimmer (DA), Meter Switch (MS),
    // Radio Info Flag (RI), Radio Status (RS), Scan (SC), TXW (TS), and undocumented ID0891;
    for cmd in [
        CatCommand::SetClarifier(true),
        CatCommand::ClarifierUp(150),
        CatCommand::SetDimmer {
            contrast: 10,
            key: 8,
            lcd: 12,
            led: 9,
        },
        CatCommand::SetMeterSwitch(3),
    ] {
        base.cat_send(cmd).unwrap();
        base.step_with_head(80, &mut head, |_| {}).unwrap();
    }
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadClarifier, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Clarifier(true)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadDimmer, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Dimmer {
            contrast: 10,
            key: 8,
            lcd: 12,
            led: 9
        }
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadMeterSwitch, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::MeterSwitch(3)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadRadioStatus, 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::RadioStatus(false)
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::ReadRadioInfoFlag('C'), 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::RadioInfoFlag {
            code: 'C',
            active: true
        }
    );
    assert_eq!(
        parse_single(
            &mut p,
            &base
                .cat_query_with_head(CatCommand::Raw("ID0891"), 100, &mut head, |_| {})
                .unwrap()
        ),
        CatResponse::Id("08910110")
    );
}

struct SimCatPort {
    base: VirtualBase,
    head: HeadSession,
}

impl std::io::Write for SimCatPort {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.base.cat_write(buf);
        self.base
            .step_with_head(80, &mut self.head, |_| {})
            .map_err(std::io::Error::other)?;
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl std::io::Read for SimCatPort {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let n = self.base.cat_read(buf);
        if n == 0 {
            self.base
                .step_with_head(20, &mut self.head, |_| {})
                .map_err(std::io::Error::other)?;
            let m = self.base.cat_read(buf);
            if m == 0 {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::WouldBlock,
                    "pending",
                ));
            }
            Ok(m)
        } else {
            Ok(n)
        }
    }
}

#[test]
fn ft891_client_facade_drives_real_stock_main() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live Ft891Client RadioSim test (set FT891_MAIN_BIN to enable)");
        return;
    };
    let mut head = HeadSession::new(Version::STOCK);
    base.step_with_head(5_000, &mut head, |_| {}).unwrap();
    assert!(head.is_ready());

    let mut rig = ft891_cat::Ft891Client::new(SimCatPort { base, head });
    assert_eq!(rig.id().unwrap(), "0650");
    rig.set_vfo_a(14_074_000).unwrap();
    rig.set_mode(CatMode::Usb).unwrap();
    rig.set_power(45).unwrap();
    assert_eq!(rig.vfo_a().unwrap(), 14_074_000);
    assert_eq!(rig.mode().unwrap(), CatMode::Usb);
    assert_eq!(rig.power().unwrap(), 45);
    let info = rig.info().unwrap();
    assert_eq!(info.freq_hz, 14_074_000);
    assert_eq!(info.mode, Some(CatMode::Usb));
}

#[test]
fn baud_accurate_cat_roundtrip_against_real_stock_main() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live baud-accurate CAT RadioSim test (set FT891_MAIN_BIN to enable)");
        return;
    };
    let mut head = HeadSession::new(Version::STOCK);
    base.step_with_head(5_000, &mut head, |_| {}).unwrap();
    assert!(head.is_ready());

    base.set_cat_baud_accurate(true);
    assert!(base.cat_baud_accurate());
    // Stock FRAM boots Menu 05-06 CAT RATE at 4800 bps (BRR=0x8e -> 4833 bps @ 22.1184 MHz).
    assert!((4700..=4900).contains(&base.cat_baud_rate_bps()));

    let mut p = CatParser::new();
    let id_4800 = base
        .cat_query_with_head(CatCommand::ReadId, 200, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &id_4800), CatResponse::Id("0650"));

    // Switch Menu 05-06 CAT RATE to 38400 bps (EX05063;) and verify live BRR update.
    base.cat_write(b"EX05063;");
    base.step_with_head(150, &mut head, |_| {}).unwrap();
    let mut drain = [0u8; 32];
    assert_eq!(base.cat_read(&mut drain), 0);
    assert_eq!(base.cat_baud_rate_bps(), 38_400);

    let id_38400 = base
        .cat_query_with_head(CatCommand::ReadId, 100, &mut head, |_| {})
        .unwrap();
    assert_eq!(parse_single(&mut p, &id_38400), CatResponse::Id("0650"));
}
