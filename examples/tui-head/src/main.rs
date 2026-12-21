//! Full-screen `ratatui` terminal radio and custom FT-891 control head.
//!
//! Supports four backends from one binary:
//! - `--mock` (pure-Rust `MockBase`, default when `FT891_MAIN_BIN` is unset)
//! - `--main <AH065_M_V0110.SFL|.bin>` (or `FT891_MAIN_BIN` env) — live stock `MAIN 01-10` in `RadioSim`
//! - `--cat <serial-port>` (`--baud 38400`) — control any unmodified stock FT-891 via rear USB CAT
//! - `--panel <serial-port>` (`--passive` for zero-TX tap) — live `115,200 8N2` head UART
//!
//! Pass `--script "pota,smeter 220,scope,q"` for non-interactive rendering via `TestBackend`.

use std::env;
use std::io;
use std::process::ExitCode;
use std::time::Duration;

use crossterm::event::{self, Event, KeyCode, KeyEventKind};
use crossterm::terminal::{
    EnterAlternateScreen, LeaveAlternateScreen, disable_raw_mode, enable_raw_mode,
};
use ft891_cat::{CatCommand, CatMode, Ft891Client};
use ft891_head::{
    BAUD_RATE, HeadSession, HeadTransport, Key, LedState, MockBase, OperatingMode, PassiveTap,
    RadioState, ScreenView, TxMeterScale, Version,
};
use ft891_radiosim::{Meters, VirtualBase};
use ratatui::Terminal;
use ratatui::backend::{CrosstermBackend, TestBackend};
use ratatui::layout::{Constraint, Direction, Layout};
use ratatui::style::{Color, Modifier, Style};
use ratatui::text::{Line, Span};
use ratatui::widgets::{Block, Borders, Gauge, Paragraph, Sparkline};
use serialport::{DataBits, Parity, SerialPort, StopBits};

enum RadioBackend {
    Mock {
        base: Box<MockBase>,
        head: Box<HeadSession>,
        ptt: bool,
    },
    RadioSim {
        base: Box<VirtualBase>,
        head: Box<HeadSession>,
        ptt: bool,
        meters: Meters,
    },
    CatSerial {
        client: Box<Ft891Client<Box<dyn SerialPort>>>,
        port_name: String,
        ptt: bool,
    },
    PanelActive {
        transport: Box<HeadTransport<Box<dyn SerialPort>>>,
        port_name: String,
    },
    PanelPassive {
        port: Box<dyn SerialPort>,
        tap: Box<PassiveTap>,
        port_name: String,
    },
}

fn cat_mode_to_operating(m: CatMode) -> OperatingMode {
    match m {
        CatMode::Lsb => OperatingMode::Lsb,
        CatMode::Usb => OperatingMode::Usb,
        CatMode::Cwu => OperatingMode::Cwu,
        CatMode::Cwl => OperatingMode::Cwl,
        CatMode::Am | CatMode::AmN => OperatingMode::Am,
        CatMode::Fm | CatMode::FmN => OperatingMode::Fm,
        CatMode::RttyL => OperatingMode::RttyL,
        CatMode::RttyU => OperatingMode::RttyU,
        CatMode::DataL => OperatingMode::DataL,
        CatMode::DataU => OperatingMode::DataU,
    }
}

impl RadioBackend {
    fn label(&self) -> String {
        match self {
            Self::Mock { .. } => "MockBase (pure Rust)".to_string(),
            Self::RadioSim { .. } => "RadioSim (real stock MAIN 01-10)".to_string(),
            Self::CatSerial { port_name, .. } => format!("USB CAT ({port_name})"),
            Self::PanelActive { port_name, .. } => format!("Panel Head UART ({port_name})"),
            Self::PanelPassive { port_name, .. } => format!("Passive Wire Tap ({port_name})"),
        }
    }

    fn link_ready(&self) -> bool {
        match self {
            Self::Mock { head, .. } | Self::RadioSim { head, .. } => head.is_ready(),
            Self::CatSerial { .. } => true,
            Self::PanelActive { transport, .. } => transport.session().is_ready(),
            Self::PanelPassive { tap, .. } => tap.stats().main_frames > 0,
        }
    }

    fn step(&mut self, ms: u32, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { base, head, .. } => {
                base.step_with_head(ms, head, |f| {
                    radio.apply(f);
                });
                Ok(())
            }
            Self::RadioSim { base, head, .. } => base
                .step_with_head(ms, head, |f| {
                    radio.apply(f);
                })
                .map_err(|e| e.to_string()),
            Self::CatSerial { client, .. } => {
                if let Ok(info) = client.info() {
                    radio.main_freq_hz = Some(info.freq_hz);
                    radio.main_mode = info.mode.map(cat_mode_to_operating);
                }
                if let Ok(sm) = client.s_meter() {
                    radio.meter_value = sm;
                }
                if let Ok(tx) = client.tx() {
                    radio.leds = LedState(if tx != 0 { 0x40 } else { 0x00 });
                    radio.meter_mode.is_tx = tx != 0;
                }
                if let Ok(lk) = client.lock() {
                    radio.dial_locked = lk;
                }
                Ok(())
            }
            Self::PanelActive { transport, .. } => {
                transport
                    .step(ms, |f| {
                        radio.apply(f);
                    })
                    .map_err(|e| e.to_string())?;
                Ok(())
            }
            Self::PanelPassive { port, tap, .. } => {
                let mut buf = [0u8; 256];
                match port.read(&mut buf) {
                    Ok(n) => {
                        for &b in &buf[..n] {
                            let _ = tap.feed_main_byte(b);
                        }
                        *radio = tap.state().clone();
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                        ) => {}
                    Err(e) => return Err(e.to_string()),
                }
                Ok(())
            }
        }
    }

    fn turn_vfo(&mut self, delta: i32, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { head, .. } | Self::RadioSim { head, .. } => {
                head.turn_main_dial(delta);
                self.step(150, radio)
            }
            Self::PanelActive { transport, .. } => {
                transport.session_mut().turn_main_dial(delta);
                self.step(20, radio)
            }
            Self::CatSerial { client, .. } => {
                let cur = radio.main_freq_hz.unwrap_or(14_074_000);
                let next = (i64::from(cur) + i64::from(delta) * 100).clamp(30_000, 56_000_000);
                client.set_vfo_a(next as u32).map_err(|e| e.to_string())?;
                self.step(20, radio)
            }
            Self::PanelPassive { .. } => Ok(()),
        }
    }

    fn turn_multi(&mut self, delta: i32, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { head, .. } | Self::RadioSim { head, .. } => {
                head.turn_multi(delta);
                self.step(200, radio)
            }
            Self::PanelActive { transport, .. } => {
                transport.session_mut().turn_multi(delta);
                self.step(20, radio)
            }
            Self::CatSerial { .. } | Self::PanelPassive { .. } => Ok(()),
        }
    }

    fn tap_key(&mut self, key: Key, settle_ms: u32, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { head, .. } | Self::RadioSim { head, .. } => {
                head.set_key(key, true);
                self.step(60, radio)?;
                if let Self::Mock { head, .. } | Self::RadioSim { head, .. } = self {
                    head.set_key(key, false);
                }
                self.step(settle_ms, radio)
            }
            Self::PanelActive { transport, .. } => {
                transport.session_mut().set_key(key, true);
                transport.flush_tx().map_err(|e| e.to_string())?;
                std::thread::sleep(Duration::from_millis(60));
                transport.session_mut().set_key(key, false);
                transport.flush_tx().map_err(|e| e.to_string())?;
                Ok(())
            }
            Self::CatSerial { .. } | Self::PanelPassive { .. } => Ok(()),
        }
    }

    fn hold_key(&mut self, key: Key, hold_ms: u32, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { head, .. } | Self::RadioSim { head, .. } => {
                head.set_key(key, true);
                self.step(hold_ms, radio)?;
                if let Self::Mock { head, .. } | Self::RadioSim { head, .. } = self {
                    head.set_key(key, false);
                }
                self.step(200, radio)
            }
            Self::PanelActive { transport, .. } => {
                transport.session_mut().set_key(key, true);
                transport.flush_tx().map_err(|e| e.to_string())?;
                std::thread::sleep(Duration::from_millis(u64::from(hold_ms)));
                transport.session_mut().set_key(key, false);
                transport.flush_tx().map_err(|e| e.to_string())?;
                Ok(())
            }
            Self::CatSerial { .. } | Self::PanelPassive { .. } => Ok(()),
        }
    }

    fn toggle_lock(&mut self, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { base, .. } => {
                base.toggle_lock();
                self.step(100, radio)
            }
            Self::RadioSim { base, head, .. } => {
                base.set_power_key(true);
                base.step_with_head(80, head, |f| {
                    radio.apply(f);
                })
                .map_err(|e| e.to_string())?;
                base.set_power_key(false);
                base.step_with_head(200, head, |f| {
                    radio.apply(f);
                })
                .map_err(|e| e.to_string())
            }
            Self::CatSerial { client, .. } => {
                client
                    .set_lock(!radio.dial_locked)
                    .map_err(|e| e.to_string())?;
                self.step(20, radio)
            }
            Self::PanelActive { .. } | Self::PanelPassive { .. } => Ok(()),
        }
    }

    fn toggle_ptt(&mut self, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { base, ptt, .. } => {
                *ptt = !*ptt;
                base.set_ptt(*ptt);
                base.set_meter_value(if *ptt { 160 } else { 40 });
                self.step(250, radio)
            }
            Self::RadioSim { base, ptt, .. } => {
                *ptt = !*ptt;
                base.set_ptt(*ptt);
                self.step(250, radio)
            }
            Self::CatSerial { client, ptt, .. } => {
                *ptt = !*ptt;
                client.set_tx(*ptt).map_err(|e| e.to_string())?;
                self.step(20, radio)
            }
            Self::PanelActive { .. } | Self::PanelPassive { .. } => Ok(()),
        }
    }

    fn set_smeter(&mut self, value: u8, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::Mock { base, .. } => {
                base.set_meter_value(value);
                base.set_busy(value > 20);
                self.step(100, radio)
            }
            Self::RadioSim { base, meters, .. } => {
                meters.smeter_raw = value;
                base.set_meters(*meters);
                self.step(400, radio)
            }
            Self::CatSerial { .. } | Self::PanelActive { .. } | Self::PanelPassive { .. } => Ok(()),
        }
    }

    fn apply_pota_preset(&mut self, radio: &mut RadioState) -> Result<(), String> {
        match self {
            Self::RadioSim { base, head, .. } => {
                for cmd in [
                    CatCommand::SetVfoA(14_250_000),
                    CatCommand::SetMode(CatMode::Usb),
                    CatCommand::SetPower(50),
                ] {
                    base.cat_send(cmd).map_err(|e| e.to_string())?;
                    base.step_with_head(80, head, |f| {
                        radio.apply(f);
                    })
                    .map_err(|e| e.to_string())?;
                }
                self.step(200, radio)
            }
            Self::CatSerial { client, .. } => {
                client.set_vfo_a(14_250_000).map_err(|e| e.to_string())?;
                client.set_mode(CatMode::Usb).map_err(|e| e.to_string())?;
                client.set_power(50).map_err(|e| e.to_string())?;
                self.step(20, radio)
            }
            Self::Mock { base, .. } => {
                base.set_vfo_a_hz(14_250_000);
                base.set_mode(OperatingMode::Usb);
                self.step(100, radio)
            }
            Self::PanelActive { .. } | Self::PanelPassive { .. } => Ok(()),
        }
    }
}

fn format_freq(hz: Option<u32>) -> String {
    match hz {
        Some(f) => format!(
            "{:>2}.{:03}.{:03} MHz",
            f / 1_000_000,
            (f / 1_000) % 1_000,
            f % 1_000
        ),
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

#[allow(clippy::too_many_lines)]
fn draw_ui(f: &mut ratatui::Frame<'_>, backend_name: &str, ready: bool, r: &RadioState) {
    let chunks = Layout::default()
        .direction(Direction::Vertical)
        .constraints([
            Constraint::Length(3),
            Constraint::Length(4),
            Constraint::Length(3),
            Constraint::Min(6),
            Constraint::Length(3),
        ])
        .split(f.area());

    let tx_badge = if r.leds.tx() {
        Span::styled(
            " TX ",
            Style::default()
                .bg(Color::Red)
                .fg(Color::White)
                .add_modifier(Modifier::BOLD),
        )
    } else {
        Span::styled(" tx ", Style::default().fg(Color::DarkGray))
    };
    let rx_badge = if r.leds.busy() {
        Span::styled(
            " BUSY ",
            Style::default()
                .bg(Color::Green)
                .fg(Color::Black)
                .add_modifier(Modifier::BOLD),
        )
    } else {
        Span::styled(" busy ", Style::default().fg(Color::DarkGray))
    };
    let lock_badge = if r.dial_locked {
        Span::styled(
            " LOCK ",
            Style::default()
                .bg(Color::Yellow)
                .fg(Color::Black)
                .add_modifier(Modifier::BOLD),
        )
    } else {
        Span::raw("      ")
    };
    let vdd = r.vdd_decivolts().map_or_else(
        || "--.-V".to_string(),
        |dv| format!("{}.{}V", dv / 10, dv % 10),
    );
    let status = Line::from(vec![
        Span::styled(
            format!(" FT-891 │ {backend_name} │ "),
            Style::default()
                .fg(Color::Cyan)
                .add_modifier(Modifier::BOLD),
        ),
        tx_badge,
        Span::raw(" "),
        rx_badge,
        Span::raw(" "),
        lock_badge,
        Span::raw(format!("  VDD {vdd}  ")),
        Span::styled(
            if ready { "ONLINE" } else { "BOOTING" },
            Style::default().fg(if ready { Color::Green } else { Color::Yellow }),
        ),
    ]);
    f.render_widget(
        Paragraph::new(status).block(Block::default().borders(Borders::ALL)),
        chunks[0],
    );

    let mode = r.main_mode.map_or("---", OperatingMode::label);
    let vfo_lines = vec![
        Line::from(vec![
            Span::styled(" VFO-A: ", Style::default().fg(Color::Gray)),
            Span::styled(
                format_freq(r.main_freq_hz),
                Style::default()
                    .fg(Color::White)
                    .add_modifier(Modifier::BOLD),
            ),
            Span::raw("   "),
            Span::styled(
                format!(" {mode} "),
                Style::default()
                    .bg(Color::Blue)
                    .fg(Color::White)
                    .add_modifier(Modifier::BOLD),
            ),
            Span::raw("   SUB: "),
            Span::styled(
                format_freq(r.sub_freq_hz),
                Style::default().fg(Color::DarkGray),
            ),
        ]),
        Line::from(Span::styled(
            " Keys: ↑/↓ tune │ ←/→ MULTI │ f F-LIST │ F Menu │ b Band │ m Mode │ s Scope │ l Lock │ p PTT │ 1 POTA │ q Quit",
            Style::default().fg(Color::DarkGray),
        )),
    ];
    f.render_widget(
        Paragraph::new(vfo_lines).block(Block::default().borders(Borders::ALL).title("Frequency")),
        chunks[1],
    );

    let meter_title = if r.meter_mode.is_tx {
        match r.meter_mode.tx_scale {
            TxMeterScale::Po => "TX PO",
            TxMeterScale::Alc => "TX ALC",
            TxMeterScale::Swr => "TX SWR",
            TxMeterScale::Comp => "TX COMP",
            TxMeterScale::Id => "TX ID",
            TxMeterScale::Other(_) => "TX",
        }
    } else {
        "S-Meter"
    };
    let ratio = f64::from(r.meter_value) / 255.0;
    let gauge = Gauge::default()
        .block(Block::default().borders(Borders::ALL).title(meter_title))
        .gauge_style(Style::default().fg(if r.meter_mode.is_tx {
            Color::Red
        } else {
            Color::Green
        }))
        .ratio(ratio)
        .label(format!("{}/255", r.meter_value));
    f.render_widget(gauge, chunks[2]);

    match &r.screen {
        ScreenView::Operating => {
            let mut lines = Vec::new();
            let left: Vec<String> = r
                .left_badges
                .iter()
                .filter(|b| b.visible())
                .filter_map(|b| {
                    b.as_str()
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .map(str::to_string)
                })
                .collect();
            let right: Vec<String> = r
                .right_badges
                .iter()
                .filter(|b| b.visible())
                .filter_map(|b| {
                    b.as_str()
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .map(str::to_string)
                })
                .collect();
            lines.push(Line::from(format!(" Left badges:  {}", left.join("  "))));
            lines.push(Line::from(format!(" Right badges: {}", right.join("  "))));
            if let Some(dsp) = r.dsp_popup {
                lines.push(Line::from(format!(" DSP Popup:    {dsp:?}")));
            }
            if r.overlays.center_toast() {
                lines.push(Line::from(format!(
                    " Toast:        {} / {}",
                    clean_ascii(&r.toast_center[0]),
                    clean_ascii(&r.toast_center[1])
                )));
            }
            f.render_widget(
                Paragraph::new(lines).block(
                    Block::default()
                        .borders(Borders::ALL)
                        .title("Operating Status"),
                ),
                chunks[3],
            );
        }
        ScreenView::Scope { span, bins, .. } => {
            let data: Vec<u64> = bins.iter().map(|&v| u64::from(v)).collect();
            let spark = Sparkline::default()
                .block(Block::default().borders(Borders::ALL).title(format!(
                    "Spectrum Scope (+/-{} kHz, 151 bins)",
                    span.khz() / 2
                )))
                .data(&data)
                .max(255)
                .style(Style::default().fg(Color::Cyan));
            f.render_widget(spark, chunks[3]);
        }
        ScreenView::MenuList {
            selected_row,
            editing,
            rows,
        } => {
            let lines: Vec<Line<'_>> = rows
                .iter()
                .enumerate()
                .map(|(i, row)| {
                    let mark = if i == *selected_row { ">" } else { " " };
                    let text = format!(
                        " {mark} {}  {:<15}  {}",
                        clean_ascii(&row.number),
                        clean_ascii(&row.title),
                        clean_ascii(&row.value)
                    );
                    let style = if i == *selected_row {
                        Style::default()
                            .fg(Color::Yellow)
                            .add_modifier(Modifier::BOLD)
                    } else {
                        Style::default()
                    };
                    Line::from(Span::styled(text, style))
                })
                .collect();
            let title = if *editing {
                "Menu List (EDIT)"
            } else {
                "Menu List (BROWSE)"
            };
            f.render_widget(
                Paragraph::new(lines).block(Block::default().borders(Borders::ALL).title(title)),
                chunks[3],
            );
        }
        ScreenView::FunctionGrid {
            layout,
            selected_index,
            header,
            slots,
        } => {
            let items: Vec<String> = slots
                .iter()
                .enumerate()
                .filter(|(_, s)| !s.is_empty())
                .map(|(i, s)| {
                    let lbl = s.as_str().unwrap_or("?");
                    if s.inverted() {
                        format!("[*{lbl}*]")
                    } else if i == usize::from(*selected_index) {
                        format!(">{lbl}<")
                    } else {
                        format!("[{lbl}]")
                    }
                })
                .collect();
            let text = vec![
                Line::from(format!(" Layout: {layout:?} (sel={selected_index})")),
                Line::from(format!(" {}", items.join("  "))),
            ];
            f.render_widget(
                Paragraph::new(text).block(
                    Block::default()
                        .borders(Borders::ALL)
                        .title(format!("Popup: {}", clean_ascii(header))),
                ),
                chunks[3],
            );
        }
        ScreenView::TextEdit {
            selected_row,
            editing,
            header,
            rows,
            ..
        } => {
            let lines: Vec<Line<'_>> = rows
                .iter()
                .enumerate()
                .map(|(i, row)| {
                    let mark = if i == *selected_row { ">" } else { " " };
                    Line::from(format!(" {mark} {}", clean_ascii(&row[..26])))
                })
                .collect();
            let kind = if *editing { "Text Edit" } else { "List" };
            f.render_widget(
                Paragraph::new(lines).block(
                    Block::default()
                        .borders(Borders::ALL)
                        .title(format!("{kind}: {}", clean_ascii(header))),
                ),
                chunks[3],
            );
        }
        other => {
            f.render_widget(
                Paragraph::new(format!(" {other:?}")).block(
                    Block::default()
                        .borders(Borders::ALL)
                        .title("Special Screen"),
                ),
                chunks[3],
            );
        }
    }

    let sk_spans: Vec<Span<'_>> = r
        .softkeys
        .iter()
        .enumerate()
        .flat_map(|(i, sk)| {
            let name = ["A", "B", "C", "D"][i];
            let lbl = if sk.is_empty() {
                "---"
            } else {
                sk.as_str().unwrap_or("<?>")
            };
            let style = if sk.inverted() {
                Style::default()
                    .bg(Color::Cyan)
                    .fg(Color::Black)
                    .add_modifier(Modifier::BOLD)
            } else {
                Style::default().fg(Color::White)
            };
            vec![
                Span::raw(format!(" {name}:")),
                Span::styled(format!("[{lbl}]"), style),
                Span::raw("   "),
            ]
        })
        .collect();
    f.render_widget(
        Paragraph::new(Line::from(sk_spans))
            .block(Block::default().borders(Borders::ALL).title("Softkeys")),
        chunks[4],
    );
}

fn execute_script_cmd(
    cmd: &str,
    backend: &mut RadioBackend,
    radio: &mut RadioState,
) -> Result<bool, String> {
    let parts: Vec<&str> = cmd.split_whitespace().collect();
    let Some(&head) = parts.first() else {
        return Ok(true);
    };
    match head {
        "q" | "quit" => return Ok(false),
        "+" => backend.turn_vfo(1, radio)?,
        "++" => backend.turn_vfo(10, radio)?,
        "-" => backend.turn_vfo(-1, radio)?,
        "--" => backend.turn_vfo(-10, radio)?,
        "m" => backend.turn_multi(1, radio)?,
        "M" => backend.turn_multi(-1, radio)?,
        "f" => backend.tap_key(Key::F, 200, radio)?,
        "menu" => backend.hold_key(Key::F, 1_200, radio)?,
        "b" => backend.tap_key(Key::Band, 200, radio)?,
        "mode" => backend.hold_key(Key::Band, 1_200, radio)?,
        "scope" | "sb" => backend.tap_key(Key::B, 800, radio)?,
        "mem" => backend.tap_key(Key::AToMem, 250, radio)?,
        "vm" => backend.tap_key(Key::Vm, 250, radio)?,
        "lock" => backend.toggle_lock(radio)?,
        "ptt" => backend.toggle_ptt(radio)?,
        "pota" => backend.apply_pota_preset(radio)?,
        "smeter" => {
            let v = parts
                .get(1)
                .and_then(|s| s.parse::<u8>().ok())
                .ok_or("usage: smeter <0..255>")?;
            backend.set_smeter(v, radio)?;
        }
        other => return Err(format!("unknown script command {other:?}")),
    }
    Ok(true)
}

fn open_serial_8n2(path: &str, baud: u32) -> Result<Box<dyn SerialPort>, String> {
    serialport::new(path, baud)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::Two)
        .timeout(Duration::from_millis(20))
        .open()
        .map_err(|e| format!("failed to open {path} at {baud} 8N2: {e}"))
}

fn parse_args() -> Result<(RadioBackend, Option<String>), String> {
    let mut force_mock = false;
    let mut main_path: Option<String> = None;
    let mut cat_port: Option<String> = None;
    let mut panel_port: Option<String> = None;
    let mut passive = false;
    let mut baud = ft891_cat::MAX_CAT_BAUD_RATE;
    let mut script: Option<String> = None;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--mock" => force_mock = true,
            "--passive" => passive = true,
            "--main" => main_path = Some(args.next().ok_or("--main requires a firmware path")?),
            "--cat" => cat_port = Some(args.next().ok_or("--cat requires a serial port path")?),
            "--panel" => {
                panel_port = Some(args.next().ok_or("--panel requires a serial port path")?);
            }
            "--baud" => {
                baud = args
                    .next()
                    .ok_or("--baud requires a number")?
                    .parse()
                    .map_err(|_| "invalid --baud value")?;
            }
            "--script" => {
                script = Some(args.next().ok_or("--script requires commands")?);
            }
            "-h" | "--help" => {
                println!(
                    "Usage: ft891-tui-head [--mock | --main <SFL/bin> | --cat <port> [--baud 38400] | --panel <port> [--passive]] [--script \"cmd1,cmd2,...\"]"
                );
                std::process::exit(0);
            }
            other => return Err(format!("unknown argument: {other}")),
        }
    }

    let ver = Version::from_decimal(90, 1).unwrap_or(Version::STOCK);
    let backend = if let Some(port_name) = cat_port {
        let port = open_serial_8n2(&port_name, baud)?;
        RadioBackend::CatSerial {
            client: Box::new(Ft891Client::new(port)),
            port_name,
            ptt: false,
        }
    } else if let Some(port_name) = panel_port {
        let port = open_serial_8n2(&port_name, BAUD_RATE)?;
        if passive {
            RadioBackend::PanelPassive {
                port,
                tap: Box::new(PassiveTap::new()),
                port_name,
            }
        } else {
            RadioBackend::PanelActive {
                transport: Box::new(HeadTransport::new(port, HeadSession::new(ver))),
                port_name,
            }
        }
    } else if force_mock {
        RadioBackend::Mock {
            base: Box::new(MockBase::new()),
            head: Box::new(HeadSession::new(ver)),
            ptt: false,
        }
    } else if let Some(path) = main_path {
        let base = VirtualBase::from_file(path).map_err(|e| e.to_string())?;
        RadioBackend::RadioSim {
            base: Box::new(base),
            head: Box::new(HeadSession::new(ver)),
            ptt: false,
            meters: Meters::default(),
        }
    } else if let Some(base) = VirtualBase::from_default_env().map_err(|e| e.to_string())? {
        RadioBackend::RadioSim {
            base: Box::new(base),
            head: Box::new(HeadSession::new(ver)),
            ptt: false,
            meters: Meters::default(),
        }
    } else {
        RadioBackend::Mock {
            base: Box::new(MockBase::new()),
            head: Box::new(HeadSession::new(ver)),
            ptt: false,
        }
    };

    Ok((backend, script))
}

fn render_test_frame(backend_name: &str, ready: bool, radio: &RadioState) -> String {
    let mut term = Terminal::new(TestBackend::new(84, 20)).expect("test backend");
    term.draw(|f| draw_ui(f, backend_name, ready, radio))
        .expect("draw");
    let buf = term.backend().buffer();
    let mut out = String::new();
    for y in 0..buf.area.height {
        let mut line = String::new();
        for x in 0..buf.area.width {
            line.push_str(buf[(x, y)].symbol());
        }
        out.push_str(line.trim_end());
        out.push('\n');
    }
    out
}

fn run_interactive(backend: &mut RadioBackend, radio: &mut RadioState) -> Result<(), String> {
    enable_raw_mode().map_err(|e| e.to_string())?;
    let mut stdout = io::stdout();
    crossterm::execute!(stdout, EnterAlternateScreen).map_err(|e| e.to_string())?;
    let mut terminal = Terminal::new(CrosstermBackend::new(stdout)).map_err(|e| e.to_string())?;

    let result = (|| -> Result<(), String> {
        loop {
            let label = backend.label();
            let ready = backend.link_ready();
            terminal
                .draw(|f| draw_ui(f, &label, ready, radio))
                .map_err(|e| e.to_string())?;

            if event::poll(Duration::from_millis(50)).map_err(|e| e.to_string())?
                && let Event::Key(key) = event::read().map_err(|e| e.to_string())?
                && key.kind == KeyEventKind::Press
            {
                match key.code {
                    KeyCode::Char('q') | KeyCode::Esc => break,
                    KeyCode::Up | KeyCode::Char('+') => backend.turn_vfo(1, radio)?,
                    KeyCode::Down | KeyCode::Char('-') => backend.turn_vfo(-1, radio)?,
                    KeyCode::PageUp => backend.turn_vfo(10, radio)?,
                    KeyCode::PageDown => backend.turn_vfo(-10, radio)?,
                    KeyCode::Right => backend.turn_multi(1, radio)?,
                    KeyCode::Left => backend.turn_multi(-1, radio)?,
                    KeyCode::Char('f') => backend.tap_key(Key::F, 200, radio)?,
                    KeyCode::Char('F') => backend.hold_key(Key::F, 1_200, radio)?,
                    KeyCode::Char('b') => backend.tap_key(Key::Band, 200, radio)?,
                    KeyCode::Char('m') => backend.hold_key(Key::Band, 1_200, radio)?,
                    KeyCode::Char('s') => backend.tap_key(Key::B, 800, radio)?,
                    KeyCode::Char('l') => backend.toggle_lock(radio)?,
                    KeyCode::Char('p') => backend.toggle_ptt(radio)?,
                    KeyCode::Char('1') => backend.apply_pota_preset(radio)?,
                    _ => {}
                }
            }
            backend.step(30, radio)?;
        }
        Ok(())
    })();

    let _ = disable_raw_mode();
    let _ = crossterm::execute!(terminal.backend_mut(), LeaveAlternateScreen);
    let _ = terminal.show_cursor();
    result
}

fn main() -> ExitCode {
    let (mut backend, script) = match parse_args() {
        Ok(v) => v,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::FAILURE;
        }
    };
    let mut radio = RadioState::new();
    let boot_ms = match backend {
        RadioBackend::RadioSim { .. } => 5_000,
        RadioBackend::Mock { .. } => 250,
        _ => 50,
    };
    if let Err(e) = backend.step(boot_ms, &mut radio) {
        eprintln!("boot error: {e}");
        return ExitCode::FAILURE;
    }

    if let Some(script_str) = script {
        for raw_cmd in script_str.split(',') {
            let cmd = raw_cmd.trim();
            if cmd.is_empty() {
                continue;
            }
            match execute_script_cmd(cmd, &mut backend, &mut radio) {
                Ok(true) => {}
                Ok(false) => break,
                Err(e) => {
                    eprintln!("script error on {cmd:?}: {e}");
                    return ExitCode::FAILURE;
                }
            }
        }
        print!(
            "{}",
            render_test_frame(&backend.label(), backend.link_ready(), &radio)
        );
        return ExitCode::SUCCESS;
    }

    if let Err(e) = run_interactive(&mut backend, &mut radio) {
        eprintln!("runtime error: {e}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}
