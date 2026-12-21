//! Bench wire sniffer, ACK latency profiler, and JSONL capture tool for the FT-891
//! MAIN ↔ PANEL `115,200 8N2` separation cable.
//!
//! Modes:
//! - `--self-test [--record out.jsonl]` — runs an offline bench verification against `MockBase`
//!   (or live `VirtualBase` if `FT891_MAIN_BIN` is set), decoding frames and reporting ACK stats.
//! - `--replay <file.jsonl>` — replays a saved JSONL capture through `PassiveTap` and prints
//!   a decoded frame timeline + ACK latency histogram.
//! - `--main-rx <port> [--panel-rx <port>] [--record out.jsonl]` — passively sniffs a real
//!   FT-891 separation cable at `115,200 8N2` with zero TX!

use std::env;
use std::fs::File;
use std::io::{self, BufRead, BufReader, BufWriter, Read, Write};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use ft891_head::{
    BAUD_RATE, CaptureRecord, HeadParseEvent, HeadSession, MainFrame, MockBase, ParseEvent,
    PassiveTap, Version, WireDirection, parse_capture_line, write_capture_line,
};
use ft891_radiosim::VirtualBase;
use serialport::{DataBits, Parity, StopBits};

#[derive(Default)]
struct LatencyStats {
    pending_main_frame_us: Option<u64>,
    samples_us: Vec<u64>,
    over_budget: u64,
}

impl LatencyStats {
    fn on_main_frame(&mut self, ts_us: u64) {
        self.pending_main_frame_us = Some(ts_us);
    }

    fn on_head_ack(&mut self, ts_us: u64) {
        if let Some(start) = self.pending_main_frame_us.take() {
            let delta = ts_us.saturating_sub(start);
            self.samples_us.push(delta);
            if delta > 5_000 {
                self.over_budget += 1;
            }
        }
    }

    fn print_summary(&self, tap: &PassiveTap) {
        let s = tap.stats();
        println!(
            "Summary: main_frames={} head_frames={} main_acks={} head_acks={} checksum_errors={}",
            s.main_frames, s.head_frames, s.main_acks, s.head_acks, s.checksum_errors
        );
        if let Some(ver) = tap.head_version() {
            println!(
                "Observed head version: {:02x}-{:02x}",
                ver.major_bcd, ver.minor_bcd
            );
        }
        if let Some(freq) = tap.state().main_freq_hz {
            let mode = tap
                .state()
                .main_mode
                .map_or("---", ft891_head::OperatingMode::label);
            println!("Last VFO: {freq} Hz ({mode})");
        }
        if !self.samples_us.is_empty() {
            let min = self.samples_us.iter().copied().min().unwrap_or(0);
            let max = self.samples_us.iter().copied().max().unwrap_or(0);
            let avg = self.samples_us.iter().sum::<u64>() / (self.samples_us.len() as u64);
            println!(
                "ACK latency (n={}): min={min} µs, avg={avg} µs, max={max} µs, >5000 µs={}",
                self.samples_us.len(),
                self.over_budget
            );
        }
    }
}

fn describe_main_frame(frame: &MainFrame<'_>) -> String {
    match frame {
        MainFrame::Operating(op) => format!(
            "0x20 Operating freq={:?} mode={:?} mtr={}",
            op.main_freq_hz(),
            op.main_mode(),
            op.meter_value()
        ),
        MainFrame::Scope(s) => format!(
            "0x21 Scope span={}kHz peak={}",
            s.span().khz(),
            s.trace_bins().iter().copied().max().unwrap_or(0)
        ),
        MainFrame::Leds(l) => format!("0x31 Leds tx={} busy={} aux={}", l.tx(), l.busy(), l.aux()),
        MainFrame::MenuList(m) => format!("0x40 MenuList sel={}", m.selected_row()),
        MainFrame::TextEdit(t) => format!("0x42 TextEdit edit={}", t.is_text_edit_mode()),
        MainFrame::FunctionGrid(g) => format!("0x43 Grid {:?}", g.layout()),
        MainFrame::StartupMessage(s) => format!(
            "0x70 Startup vdd={:?}dV hold={}s",
            s.banner().voltage_decivolts,
            s.banner().hold_seconds
        ),
        MainFrame::VersionInfo(_) => "0x71 VersionInfo".to_string(),
        MainFrame::ServiceAdj(_) => "0x72 ServiceAdj".to_string(),
        MainFrame::TestMode(w) => format!("0x74 TestMode white={w}"),
        MainFrame::WriteMode(l) => format!("0x76 WriteMode leds={:#04x}", l.raw()),
        MainFrame::DspWriteMode => "0x5a 0x5a DspWriteMode".to_string(),
        MainFrame::DspWriteBlink => "0x55 DspWriteBlink".to_string(),
    }
}

fn process_chunk(tap: &mut PassiveTap, lat: &mut LatencyStats, rec: &CaptureRecord, verbose: bool) {
    match rec.dir {
        WireDirection::MainToPanel => {
            for &b in &rec.bytes {
                if let Some((ev, _)) = tap.feed_main_byte(b) {
                    match ev {
                        ParseEvent::Frame(f) => {
                            lat.on_main_frame(rec.timestamp_us);
                            if verbose {
                                println!(
                                    "[{:>9} µs] M->P {}",
                                    rec.timestamp_us,
                                    describe_main_frame(&f)
                                );
                            }
                        }
                        ParseEvent::Ack if verbose => {
                            println!("[{:>9} µs] M->P ACK", rec.timestamp_us);
                        }
                        ParseEvent::ChecksumError {
                            cmd,
                            expected,
                            actual,
                        } => {
                            println!(
                                "[{:>9} µs] M->P CHECKSUM ERR cmd={cmd:#04x} exp={expected:#04x} got={actual:#04x}",
                                rec.timestamp_us
                            );
                        }
                        _ => {}
                    }
                }
            }
        }
        WireDirection::PanelToMain => {
            for &b in &rec.bytes {
                if let Some(ev) = tap.feed_head_byte(b) {
                    match ev {
                        HeadParseEvent::Ack => {
                            lat.on_head_ack(rec.timestamp_us);
                            if verbose {
                                println!("[{:>9} µs] P->M ACK", rec.timestamp_us);
                            }
                        }
                        HeadParseEvent::Frame(f) if verbose => {
                            println!("[{:>9} µs] P->M {f:?}", rec.timestamp_us);
                        }
                        HeadParseEvent::ChecksumError {
                            cmd,
                            expected,
                            actual,
                        } => {
                            println!(
                                "[{:>9} µs] P->M CHECKSUM ERR cmd={cmd:#04x} exp={expected:#04x} got={actual:#04x}",
                                rec.timestamp_us
                            );
                        }
                        _ => {}
                    }
                }
            }
        }
    }
}

fn run_replay(path: &str, verbose: bool) -> Result<(), String> {
    let file = File::open(path).map_err(|e| format!("open {path}: {e}"))?;
    let mut tap = PassiveTap::new();
    let mut lat = LatencyStats::default();
    for line in BufReader::new(file).lines() {
        let line = line.map_err(|e| e.to_string())?;
        if let Some(rec) = parse_capture_line(&line) {
            process_chunk(&mut tap, &mut lat, &rec, verbose);
        }
    }
    lat.print_summary(&tap);
    Ok(())
}

#[allow(clippy::too_many_lines)]
fn run_self_test(record_path: Option<&str>, verbose: bool) -> Result<(), String> {
    let mut tap = PassiveTap::new();
    let mut lat = LatencyStats::default();
    let mut writer = match record_path {
        Some(p) => Some(BufWriter::new(File::create(p).map_err(|e| e.to_string())?)),
        None => None,
    };

    let mut head = HeadSession::new(Version::from_decimal(90, 1).unwrap_or(Version::STOCK));
    let mut tx = [0u8; 32];

    if let Some(mut base) = VirtualBase::from_default_env().map_err(|e| e.to_string())? {
        println!("Self-test backend: RadioSim (real stock MAIN 01-10)");
        let mut rx = [0u8; 512];
        for ms in 0u64..5_200 {
            let powered = base.is_panel_powered();
            if powered {
                while let Some(bytes) = head.next_tx(&mut tx) {
                    base.panel_write(bytes);
                    let rec = CaptureRecord {
                        timestamp_us: ms * 1_000,
                        dir: WireDirection::PanelToMain,
                        bytes: bytes.to_vec(),
                    };
                    if let Some(w) = writer.as_mut() {
                        write_capture_line(w, &rec).map_err(|e| e.to_string())?;
                    }
                    process_chunk(&mut tap, &mut lat, &rec, verbose);
                }
            }
            base.step_ms(1).map_err(|e| e.to_string())?;
            if !powered {
                continue;
            }
            let n = base.panel_read(&mut rx);
            if n > 0 {
                let rec = CaptureRecord {
                    timestamp_us: ms * 1_000 + 200,
                    dir: WireDirection::MainToPanel,
                    bytes: rx[..n].to_vec(),
                };
                if let Some(w) = writer.as_mut() {
                    write_capture_line(w, &rec).map_err(|e| e.to_string())?;
                }
                process_chunk(&mut tap, &mut lat, &rec, verbose);
                for &b in &rx[..n] {
                    let _ = head.feed_byte(b);
                    if head.has_urgent_tx()
                        && let Some(ack) = head.next_tx(&mut tx)
                    {
                        base.panel_write(ack);
                        let ack_rec = CaptureRecord {
                            timestamp_us: ms * 1_000 + 450,
                            dir: WireDirection::PanelToMain,
                            bytes: ack.to_vec(),
                        };
                        if let Some(w) = writer.as_mut() {
                            write_capture_line(w, &ack_rec).map_err(|e| e.to_string())?;
                        }
                        process_chunk(&mut tap, &mut lat, &ack_rec, verbose);
                    }
                }
            }
            head.tick_ms(1);
            tap.tick_ms(1);
        }
    } else {
        println!("Self-test backend: MockBase (pure Rust)");
        let mut base = MockBase::new();
        for ms in 0u64..200 {
            while let Some(bytes) = head.next_tx(&mut tx) {
                for &b in bytes {
                    base.feed_byte(b);
                }
                let rec = CaptureRecord {
                    timestamp_us: ms * 1_000,
                    dir: WireDirection::PanelToMain,
                    bytes: bytes.to_vec(),
                };
                if let Some(w) = writer.as_mut() {
                    write_capture_line(w, &rec).map_err(|e| e.to_string())?;
                }
                process_chunk(&mut tap, &mut lat, &rec, verbose);
            }
            base.tick_1ms();
            let mut m2p = Vec::new();
            while let Some(b) = base.pop_tx_byte() {
                m2p.push(b);
            }
            if !m2p.is_empty() {
                let rec = CaptureRecord {
                    timestamp_us: ms * 1_000 + 200,
                    dir: WireDirection::MainToPanel,
                    bytes: m2p.clone(),
                };
                if let Some(w) = writer.as_mut() {
                    write_capture_line(w, &rec).map_err(|e| e.to_string())?;
                }
                process_chunk(&mut tap, &mut lat, &rec, verbose);
                for b in m2p {
                    let _ = head.feed_byte(b);
                    if head.has_urgent_tx()
                        && let Some(ack) = head.next_tx(&mut tx)
                    {
                        for &ab in ack {
                            base.feed_byte(ab);
                        }
                        let ack_rec = CaptureRecord {
                            timestamp_us: ms * 1_000 + 450,
                            dir: WireDirection::PanelToMain,
                            bytes: ack.to_vec(),
                        };
                        if let Some(w) = writer.as_mut() {
                            write_capture_line(w, &ack_rec).map_err(|e| e.to_string())?;
                        }
                        process_chunk(&mut tap, &mut lat, &ack_rec, verbose);
                    }
                }
            }
            head.tick_ms(1);
            tap.tick_ms(1);
        }
    }

    if let Some(mut w) = writer {
        w.flush().map_err(|e| e.to_string())?;
    }
    lat.print_summary(&tap);
    Ok(())
}

fn run_live_sniff(
    main_rx_path: &str,
    panel_rx_path: Option<&str>,
    record_path: Option<&str>,
    verbose: bool,
) -> Result<(), String> {
    let mut main_rx = serialport::new(main_rx_path, BAUD_RATE)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::Two)
        .timeout(Duration::from_millis(5))
        .open()
        .map_err(|e| format!("open {main_rx_path}: {e}"))?;
    let mut panel_rx = match panel_rx_path {
        Some(p) => Some(
            serialport::new(p, BAUD_RATE)
                .data_bits(DataBits::Eight)
                .parity(Parity::None)
                .stop_bits(StopBits::Two)
                .timeout(Duration::from_millis(5))
                .open()
                .map_err(|e| format!("open {p}: {e}"))?,
        ),
        None => None,
    };
    let mut writer = match record_path {
        Some(p) => Some(BufWriter::new(File::create(p).map_err(|e| e.to_string())?)),
        None => None,
    };

    let mut tap = PassiveTap::new();
    let mut lat = LatencyStats::default();
    let start = Instant::now();
    let mut buf = [0u8; 512];
    println!("Passively sniffing MAIN->PANEL on {main_rx_path} (115,200 8N2, Ctrl-C to stop)...");
    loop {
        match main_rx.read(&mut buf) {
            Ok(n) if n > 0 => {
                let rec = CaptureRecord {
                    timestamp_us: start.elapsed().as_micros() as u64,
                    dir: WireDirection::MainToPanel,
                    bytes: buf[..n].to_vec(),
                };
                if let Some(w) = writer.as_mut() {
                    write_capture_line(w, &rec).map_err(|e| e.to_string())?;
                }
                process_chunk(&mut tap, &mut lat, &rec, verbose);
            }
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) => {}
            Err(e) => return Err(e.to_string()),
        }
        if let Some(p_rx) = panel_rx.as_mut() {
            match p_rx.read(&mut buf) {
                Ok(n) if n > 0 => {
                    let rec = CaptureRecord {
                        timestamp_us: start.elapsed().as_micros() as u64,
                        dir: WireDirection::PanelToMain,
                        bytes: buf[..n].to_vec(),
                    };
                    if let Some(w) = writer.as_mut() {
                        write_capture_line(w, &rec).map_err(|e| e.to_string())?;
                    }
                    process_chunk(&mut tap, &mut lat, &rec, verbose);
                }
                Ok(_) => {}
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                    ) => {}
                Err(e) => return Err(e.to_string()),
            }
        }
        tap.tick_ms(5);
    }
}

fn main() -> ExitCode {
    let mut main_rx: Option<String> = None;
    let mut panel_rx: Option<String> = None;
    let mut replay: Option<String> = None;
    let mut record: Option<String> = None;
    let mut verbose = false;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--main-rx" => main_rx = args.next(),
            "--panel-rx" => panel_rx = args.next(),
            "--replay" => replay = args.next(),
            "--record" => record = args.next(),
            "--self-test" => {}
            "-v" | "--verbose" => verbose = true,
            "-h" | "--help" => {
                println!(
                    "Usage: ft891-probe [--self-test | --replay <file.jsonl> | --main-rx <port> [--panel-rx <port>]] [--record <out.jsonl>] [-v]"
                );
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::FAILURE;
            }
        }
    }

    let res = if let Some(path) = replay {
        run_replay(&path, verbose)
    } else if let Some(port) = main_rx {
        run_live_sniff(&port, panel_rx.as_deref(), record.as_deref(), verbose)
    } else {
        run_self_test(record.as_deref(), verbose)
    };

    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn self_test_records_and_replays_clean_jsonl_capture() {
        let tmp = env::temp_dir().join(format!("ft891-probe-test-{}.jsonl", std::process::id()));
        let tmp_str = tmp.to_str().unwrap();

        run_self_test(Some(tmp_str), false).unwrap();

        let file = File::open(&tmp).unwrap();
        let mut tap = PassiveTap::new();
        let mut lat = LatencyStats::default();
        let mut records = 0usize;
        for line in BufReader::new(file).lines() {
            let line = line.unwrap();
            if let Some(rec) = parse_capture_line(&line) {
                records += 1;
                process_chunk(&mut tap, &mut lat, &rec, false);
            }
        }
        let _ = std::fs::remove_file(&tmp);

        assert!(records >= 4, "expected captured wire chunks, got {records}");
        assert!(tap.stats().main_frames >= 2);
        assert!(tap.stats().head_frames >= 1);
        assert!(tap.stats().head_acks >= 2);
        assert_eq!(tap.stats().checksum_errors, 0);
        assert_eq!(lat.over_budget, 0);
        assert_ne!(lat.samples_us.len(), 0);
    }
}
