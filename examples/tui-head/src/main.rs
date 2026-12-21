//! Interactive terminal custom FT-891 control head.
//!
//! Renders the `#![no_std]` [`ft891_demo_head::DemoHeadApp`] display model in your terminal
//! against either:
//! - Pure-Rust [`ft891_head::MockBase`] (default when `FT891_MAIN_BIN` is unset or `--mock` is passed)
//! - Real stock `MAIN 01-10` firmware via [`ft891_radiosim::VirtualBase`] (when `FT891_MAIN_BIN` is
//!   set or `--main <path>` is passed)
//!
//! Supports both an interactive prompt and non-interactive `--script "cmd1,cmd2,..."` playback.

use std::env;
use std::fmt::Write as _;
use std::io::{self, BufRead, Write};
use std::process::ExitCode;

use ft891_demo_head::{ActiveScreen, DemoHeadApp, DisplayModel};
use ft891_head::{Key, MockBase, TxMeterScale};
use ft891_radiosim::{Meters, VirtualBase};

enum Backend {
    Mock {
        base: Box<MockBase>,
        ptt: bool,
    },
    RadioSim {
        base: Box<VirtualBase>,
        ptt: bool,
        meters: Meters,
    },
}

impl Backend {
    fn label(&self) -> &'static str {
        match self {
            Self::Mock { .. } => "MockBase (pure Rust)",
            Self::RadioSim { .. } => "RadioSim (real stock MAIN 01-10)",
        }
    }

    fn step(&mut self, ms: u32, app: &mut DemoHeadApp) -> Result<(), String> {
        let mut cat_buf = [0u8; 64];
        let pending = app.take_cat_tx(&mut cat_buf);
        if !pending.is_empty()
            && let Self::RadioSim { base, .. } = self
        {
            for chunk in pending.split_inclusive(|&b| b == b';') {
                base.cat_write(chunk);
                base.step_with_head(80, &mut app.session, |f| app.display.apply_frame(f))
                    .map_err(|e| e.to_string())?;
            }
        }
        match self {
            Self::Mock { base, .. } => {
                base.step_with_head(ms, &mut app.session, |f| app.display.apply_frame(f));
                Ok(())
            }
            Self::RadioSim { base, .. } => base
                .step_with_head(ms, &mut app.session, |f| app.display.apply_frame(f))
                .map_err(|e| e.to_string()),
        }
    }

    fn tap_key(&mut self, app: &mut DemoHeadApp, key: Key, settle_ms: u32) -> Result<(), String> {
        app.on_panel_key(key, true);
        self.step(60, app)?;
        app.on_panel_key(key, false);
        self.step(settle_ms, app)
    }

    fn hold_key(&mut self, app: &mut DemoHeadApp, key: Key, hold_ms: u32) -> Result<(), String> {
        app.on_panel_key(key, true);
        self.step(hold_ms, app)?;
        app.on_panel_key(key, false);
        self.step(200, app)
    }

    fn toggle_lock(&mut self, app: &mut DemoHeadApp) -> Result<(), String> {
        match self {
            Self::Mock { base, .. } => {
                base.toggle_lock();
                self.step(100, app)
            }
            Self::RadioSim { base, .. } => {
                base.set_power_key(true);
                base.step_with_head(80, &mut app.session, |f| app.display.apply_frame(f))
                    .map_err(|e| e.to_string())?;
                base.set_power_key(false);
                base.step_with_head(200, &mut app.session, |f| app.display.apply_frame(f))
                    .map_err(|e| e.to_string())
            }
        }
    }

    fn toggle_ptt(&mut self, app: &mut DemoHeadApp) -> Result<(), String> {
        match self {
            Self::Mock { base, ptt } => {
                *ptt = !*ptt;
                base.set_ptt(*ptt);
                if *ptt {
                    base.set_meter_value(160);
                } else {
                    base.set_meter_value(40);
                }
            }
            Self::RadioSim { base, ptt, .. } => {
                *ptt = !*ptt;
                base.set_ptt(*ptt);
            }
        }
        self.step(250, app)
    }

    fn set_smeter(&mut self, value: u8, app: &mut DemoHeadApp) -> Result<(), String> {
        match self {
            Self::Mock { base, .. } => {
                base.set_meter_value(value);
                base.set_busy(value > 20);
                self.step(100, app)
            }
            Self::RadioSim { base, meters, .. } => {
                meters.smeter_raw = value;
                base.set_meters(*meters);
                self.step(400, app)
            }
        }
    }
}

fn format_freq(hz: Option<u32>) -> String {
    match hz {
        Some(f) => {
            let mhz = f / 1_000_000;
            let khz = (f / 1_000) % 1_000;
            let rem = f % 1_000;
            format!("{mhz:>2}.{khz:03}.{rem:03} MHz")
        }
        None => "--.---.--- MHz".to_string(),
    }
}

fn clean_ascii(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|&b| {
            if (0x20..=0x7e).contains(&b) {
                b as char
            } else {
                ' '
            }
        })
        .collect::<String>()
        .trim_end()
        .to_string()
}

fn meter_bar(value: u8, width: usize) -> String {
    let filled = (usize::from(value) * width) / 255;
    let mut s = String::with_capacity(width);
    for i in 0..width {
        s.push(if i < filled { '█' } else { '░' });
    }
    s
}

fn scope_sparkline(bins: &[u8; 151], width: usize) -> String {
    const BLOCKS: [char; 8] = ['▁', '▂', '▃', '▄', '▅', '▆', '▇', '█'];
    let mut out = String::with_capacity(width);
    for col in 0..width {
        let start = col * bins.len() / width;
        let end = ((col + 1) * bins.len() / width)
            .max(start + 1)
            .min(bins.len());
        let peak = bins[start..end].iter().copied().max().unwrap_or(0);
        let idx = (usize::from(peak) * (BLOCKS.len() - 1)) / 255;
        out.push(BLOCKS[idx]);
    }
    out
}

const INNER_W: usize = 60;

fn box_line(out: &mut String, text: &str) {
    let mut cell = String::with_capacity(INNER_W);
    let mut count = 0usize;
    for ch in text.chars() {
        if count == INNER_W {
            break;
        }
        cell.push(ch);
        count += 1;
    }
    while count < INNER_W {
        cell.push(' ');
        count += 1;
    }
    let _ = writeln!(out, "│ {cell} │");
}

fn render_active_screen(out: &mut String, screen: &ActiveScreen) {
    match screen {
        ActiveScreen::Operating => {}
        ActiveScreen::Scope { span_khz, bins } => {
            let _ = writeln!(
                out,
                "├──────────────────────────────────────────────────────────────┤"
            );
            box_line(
                out,
                &format!("SCOPE (+/-{:>2} kHz, 151 bins)", span_khz / 2),
            );
            box_line(out, &scope_sparkline(bins, INNER_W));
        }
        ActiveScreen::MenuList {
            selected,
            editing,
            rows,
        } => {
            let _ = writeln!(
                out,
                "├──────────────────────────────────────────────────────────────┤"
            );
            box_line(
                out,
                &format!("MENU LIST ({})", if *editing { "EDIT" } else { "BROWSE" }),
            );
            for (i, (num, title, val)) in rows.iter().enumerate() {
                let mark = if i == *selected { '>' } else { ' ' };
                box_line(
                    out,
                    &format!(
                        "{mark} {}  {:<15}  {}",
                        clean_ascii(num),
                        clean_ascii(title),
                        clean_ascii(val)
                    ),
                );
            }
        }
        ActiveScreen::FunctionGrid {
            layout,
            selected,
            header,
            slots,
        } => {
            let _ = writeln!(
                out,
                "├──────────────────────────────────────────────────────────────┤"
            );
            box_line(
                out,
                &format!(
                    "POPUP: {} ({layout:?}, sel={selected})",
                    clean_ascii(header)
                ),
            );
            let labels: Vec<String> = slots
                .iter()
                .enumerate()
                .filter(|(_, (len, _, _))| *len > 0)
                .take(8)
                .map(|(i, (len, chars, inv))| {
                    let txt = clean_ascii(&chars[..usize::from(*len)]);
                    if *inv {
                        format!("[*{txt}*]")
                    } else if i == usize::from(*selected) {
                        format!(">{txt}<")
                    } else {
                        format!("[{txt}]")
                    }
                })
                .collect();
            box_line(out, &labels.join(" "));
        }
        ActiveScreen::TextEdit {
            selected,
            editing,
            header,
            rows,
        } => {
            let _ = writeln!(
                out,
                "├──────────────────────────────────────────────────────────────┤"
            );
            box_line(
                out,
                &format!(
                    "{}: {}",
                    if *editing { "EDIT" } else { "LIST" },
                    clean_ascii(header)
                ),
            );
            for (i, row) in rows.iter().enumerate() {
                let mark = if i == *selected { '>' } else { ' ' };
                box_line(out, &format!("{mark} {}", clean_ascii(row)));
            }
        }
    }
}

fn render_display(backend_name: &str, ready: bool, d: &DisplayModel) -> String {
    let mut out = String::new();
    let tx = if d.tx_led { "[TX]" } else { " tx " };
    let rx = if d.busy_led { "[BUSY]" } else { " busy " };
    let lock = if d.dial_locked { "[LOCK]" } else { "      " };
    let vdd = match d.startup_vdd_dv {
        Some(dv) => format!("{}.{}V", dv / 10, dv % 10),
        None => "--.-V".to_string(),
    };
    let mode = d.mode.map_or("---", ft891_head::OperatingMode::label);
    let meter_tag = if d.is_tx_meter {
        match d.tx_meter_scale {
            TxMeterScale::Po => "PO  ",
            TxMeterScale::Alc => "ALC ",
            TxMeterScale::Swr => "SWR ",
            TxMeterScale::Comp => "COMP",
            TxMeterScale::Id => "ID  ",
            TxMeterScale::Other(_) => "TX  ",
        }
    } else {
        "S   "
    };

    let _ = writeln!(
        out,
        "┌──────────────────────────────────────────────────────────────┐"
    );
    box_line(&mut out, &format!("FT-891 Custom Head | {backend_name}"));
    let _ = writeln!(
        out,
        "├──────────────────────────────────────────────────────────────┤"
    );
    box_line(
        &mut out,
        &format!(
            "{tx} {rx} {lock}   VDD {vdd:<5}   LINK: {}",
            if ready {
                "ONLINE (90-01)"
            } else {
                "BOOTING..."
            }
        ),
    );
    box_line(
        &mut out,
        &format!(
            "VFO-A: {}  MODE: {mode}  SUB: {}",
            format_freq(d.freq_hz),
            format_freq(d.sub_freq_hz)
        ),
    );
    box_line(
        &mut out,
        &format!(
            "{meter_tag} [{}] ({:>3}/255)",
            meter_bar(d.meter, 34),
            d.meter
        ),
    );

    render_active_screen(&mut out, &d.screen);

    let sk_labels: Vec<String> = d
        .softkeys
        .iter()
        .enumerate()
        .map(|(i, sk)| {
            let name = ["A", "B", "C", "D"][i];
            match sk {
                Some(s) if !s.is_empty() => {
                    let lbl = s.as_str().unwrap_or("<?>");
                    if s.inverted() {
                        format!("{name}:[*{lbl}*]")
                    } else {
                        format!("{name}:[{lbl}]")
                    }
                }
                _ => format!("{name}:[---]"),
            }
        })
        .collect();
    let _ = writeln!(
        out,
        "├──────────────────────────────────────────────────────────────┤"
    );
    box_line(&mut out, &sk_labels.join("   "));
    let _ = writeln!(
        out,
        "└──────────────────────────────────────────────────────────────┘"
    );
    out
}

fn execute_command(
    cmd: &str,
    backend: &mut Backend,
    app: &mut DemoHeadApp,
) -> Result<bool, String> {
    let parts: Vec<&str> = cmd.split_whitespace().collect();
    let Some(&head) = parts.first() else {
        return Ok(true);
    };
    match head {
        "q" | "quit" | "exit" => return Ok(false),
        "+" => {
            app.on_vfo_encoder(1);
            backend.step(150, app)?;
        }
        "++" => {
            app.on_vfo_encoder(10);
            backend.step(150, app)?;
        }
        "-" => {
            app.on_vfo_encoder(-1);
            backend.step(150, app)?;
        }
        "--" => {
            app.on_vfo_encoder(-10);
            backend.step(150, app)?;
        }
        "m" => {
            app.on_multi_encoder(1);
            backend.step(200, app)?;
        }
        "M" => {
            app.on_multi_encoder(-1);
            backend.step(200, app)?;
        }
        "push" => backend.tap_key(app, Key::Multi, 200)?,
        "f" => backend.tap_key(app, Key::F, 200)?,
        "menu" => backend.hold_key(app, Key::F, 1_200)?,
        "b" => backend.tap_key(app, Key::Band, 200)?,
        "mode" => backend.hold_key(app, Key::Band, 1_200)?,
        "a" => backend.tap_key(app, Key::A, 300)?,
        "sb" | "scope" => backend.tap_key(app, Key::B, 800)?,
        "c" => backend.tap_key(app, Key::C, 300)?,
        "mem" => backend.tap_key(app, Key::AToMem, 250)?,
        "vm" => backend.tap_key(app, Key::Vm, 250)?,
        "lock" => backend.toggle_lock(app)?,
        "ptt" => backend.toggle_ptt(app)?,
        "pota" => {
            app.press_20m_pota_preset();
            backend.step(250, app)?;
        }
        "pwr" => {
            let watts = parts
                .get(1)
                .and_then(|s| s.parse::<u8>().ok())
                .ok_or_else(|| "usage: pwr <5..100>".to_string())?;
            app.set_tx_power_watts(watts);
            backend.step(250, app)?;
        }
        "smeter" => {
            let val = parts
                .get(1)
                .and_then(|s| s.parse::<u8>().ok())
                .ok_or_else(|| "usage: smeter <0..255>".to_string())?;
            backend.set_smeter(val, app)?;
        }
        "step" => {
            let ms = parts
                .get(1)
                .and_then(|s| s.parse::<u32>().ok())
                .unwrap_or(200);
            backend.step(ms, app)?;
        }
        "h" | "help" | "?" => {
            println!(
                "Commands: + ++ - -- (VFO) | m M push (MULTI) | f menu b mode a sb c mem vm | lock ptt | smeter <0..255> | pota | pwr <5..100> | step <ms> | q"
            );
        }
        other => {
            return Err(format!("unknown command {other:?} (type 'help')"));
        }
    }
    Ok(true)
}

fn parse_backend_and_script() -> Result<(Backend, Option<String>), String> {
    let mut force_mock = false;
    let mut main_path: Option<String> = None;
    let mut script: Option<String> = None;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--mock" => force_mock = true,
            "--main" => {
                main_path = Some(args.next().ok_or("--main requires a firmware path")?);
            }
            "--script" => {
                script = Some(
                    args.next()
                        .ok_or("--script requires comma-separated commands")?,
                );
            }
            "--help" | "-h" => {
                println!(
                    "Usage: ft891-tui-head [--mock | --main <AH065_M_V0110.SFL|.bin>] [--script \"cmd1,cmd2,...\"]"
                );
                std::process::exit(0);
            }
            other => return Err(format!("unknown argument: {other}")),
        }
    }

    let backend = if force_mock {
        Backend::Mock {
            base: Box::new(MockBase::new()),
            ptt: false,
        }
    } else if let Some(path) = main_path {
        let base = VirtualBase::from_file(path).map_err(|e| e.to_string())?;
        Backend::RadioSim {
            base: Box::new(base),
            ptt: false,
            meters: Meters::default(),
        }
    } else if let Some(base) = VirtualBase::from_default_env().map_err(|e| e.to_string())? {
        Backend::RadioSim {
            base: Box::new(base),
            ptt: false,
            meters: Meters::default(),
        }
    } else {
        Backend::Mock {
            base: Box::new(MockBase::new()),
            ptt: false,
        }
    };

    Ok((backend, script))
}

fn main() -> ExitCode {
    let (mut backend, script) = match parse_backend_and_script() {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::FAILURE;
        }
    };

    let mut app = DemoHeadApp::new();
    let boot_ms = match backend {
        Backend::Mock { .. } => 250,
        Backend::RadioSim { .. } => 5_000,
    };
    if let Err(e) = backend.step(boot_ms, &mut app) {
        eprintln!("boot error: {e}");
        return ExitCode::FAILURE;
    }

    print!(
        "{}",
        render_display(backend.label(), app.session.is_ready(), &app.display)
    );

    if let Some(script_str) = script {
        for raw_cmd in script_str.split(',') {
            let cmd = raw_cmd.trim();
            if cmd.is_empty() {
                continue;
            }
            println!("> {cmd}");
            match execute_command(cmd, &mut backend, &mut app) {
                Ok(true) => {
                    print!(
                        "{}",
                        render_display(backend.label(), app.session.is_ready(), &app.display)
                    );
                }
                Ok(false) => break,
                Err(e) => {
                    eprintln!("script command failed: {e}");
                    return ExitCode::FAILURE;
                }
            }
        }
        return ExitCode::SUCCESS;
    }

    println!("Type 'help' for controls, 'q' to quit.");
    let stdin = io::stdin();
    let mut stdout = io::stdout();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        match execute_command(line.trim(), &mut backend, &mut app) {
            Ok(true) => {
                print!(
                    "{}",
                    render_display(backend.label(), app.session.is_ready(), &app.display)
                );
                let _ = write!(stdout, "ft891> ");
                let _ = stdout.flush();
            }
            Ok(false) => break,
            Err(e) => {
                eprintln!("{e}");
                let _ = write!(stdout, "ft891> ");
                let _ = stdout.flush();
            }
        }
    }

    ExitCode::SUCCESS
}
