//! Hamlib `rigctld`-compatible TCP CAT server and multiplexer for the Yaesu FT-891.
//!
//! Run on a Raspberry Pi or desktop to share one FT-891 over LAN (`rigctl -m 2 -r host:4532`,
//! WSJT-X, `Ham2K` `HaLo`/`PoLo`, loggers) OR point it at `--sim AH065_M_V0110.SFL` to expose real
//! stock `MAIN 01-10` firmware running in `RadioSim` as a network rig!

use std::env;
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::process::ExitCode;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use ft891_cat::{CatCommand, CatMode, Ft891Client};
use ft891_head::{HeadSession, Version};
use ft891_radiosim::VirtualBase;
use serialport::{DataBits, Parity, SerialPort, StopBits};

trait RigBackend: Send {
    fn get_freq(&mut self) -> Result<u32, String>;
    fn set_freq(&mut self, hz: u32) -> Result<(), String>;
    fn get_mode(&mut self) -> Result<CatMode, String>;
    fn set_mode(&mut self, mode: CatMode) -> Result<(), String>;
    fn get_ptt(&mut self) -> Result<bool, String>;
    fn set_ptt(&mut self, on: bool) -> Result<(), String>;
    fn get_power(&mut self) -> Result<u8, String>;
    fn set_power(&mut self, watts: u8) -> Result<(), String>;
    fn get_smeter(&mut self) -> Result<u8, String>;
    fn get_split(&mut self) -> Result<bool, String>;
    fn set_split(&mut self, on: bool) -> Result<(), String>;
    fn raw_cat(&mut self, cmd: &str) -> Result<String, String>;
}

struct MockRig {
    freq_hz: u32,
    mode: CatMode,
    ptt: bool,
    power_w: u8,
    smeter: u8,
    split: bool,
}

impl Default for MockRig {
    fn default() -> Self {
        Self {
            freq_hz: 14_074_000,
            mode: CatMode::Usb,
            ptt: false,
            power_w: 50,
            smeter: 80,
            split: false,
        }
    }
}

impl RigBackend for MockRig {
    fn get_freq(&mut self) -> Result<u32, String> {
        Ok(self.freq_hz)
    }
    fn set_freq(&mut self, hz: u32) -> Result<(), String> {
        self.freq_hz = hz;
        Ok(())
    }
    fn get_mode(&mut self) -> Result<CatMode, String> {
        Ok(self.mode)
    }
    fn set_mode(&mut self, mode: CatMode) -> Result<(), String> {
        self.mode = mode;
        Ok(())
    }
    fn get_ptt(&mut self) -> Result<bool, String> {
        Ok(self.ptt)
    }
    fn set_ptt(&mut self, on: bool) -> Result<(), String> {
        self.ptt = on;
        Ok(())
    }
    fn get_power(&mut self) -> Result<u8, String> {
        Ok(self.power_w)
    }
    fn set_power(&mut self, watts: u8) -> Result<(), String> {
        self.power_w = watts.clamp(5, 100);
        Ok(())
    }
    fn get_smeter(&mut self) -> Result<u8, String> {
        Ok(self.smeter)
    }
    fn get_split(&mut self) -> Result<bool, String> {
        Ok(self.split)
    }
    fn set_split(&mut self, on: bool) -> Result<(), String> {
        self.split = on;
        Ok(())
    }
    fn raw_cat(&mut self, cmd: &str) -> Result<String, String> {
        if cmd.trim() == "ID;" {
            Ok("ID0650;".to_string())
        } else {
            Ok("?;".to_string())
        }
    }
}

struct SerialRig {
    client: Ft891Client<Box<dyn SerialPort>>,
}

impl RigBackend for SerialRig {
    fn get_freq(&mut self) -> Result<u32, String> {
        self.client.vfo_a().map_err(|e| e.to_string())
    }
    fn set_freq(&mut self, hz: u32) -> Result<(), String> {
        self.client.set_vfo_a(hz).map_err(|e| e.to_string())
    }
    fn get_mode(&mut self) -> Result<CatMode, String> {
        self.client.mode().map_err(|e| e.to_string())
    }
    fn set_mode(&mut self, mode: CatMode) -> Result<(), String> {
        self.client.set_mode(mode).map_err(|e| e.to_string())
    }
    fn get_ptt(&mut self) -> Result<bool, String> {
        self.client.tx().map(|v| v != 0).map_err(|e| e.to_string())
    }
    fn set_ptt(&mut self, on: bool) -> Result<(), String> {
        self.client.set_tx(on).map_err(|e| e.to_string())
    }
    fn get_power(&mut self) -> Result<u8, String> {
        self.client.power().map_err(|e| e.to_string())
    }
    fn set_power(&mut self, watts: u8) -> Result<(), String> {
        self.client.set_power(watts).map_err(|e| e.to_string())
    }
    fn get_smeter(&mut self) -> Result<u8, String> {
        self.client.s_meter().map_err(|e| e.to_string())
    }
    fn get_split(&mut self) -> Result<bool, String> {
        self.client.split().map_err(|e| e.to_string())
    }
    fn set_split(&mut self, on: bool) -> Result<(), String> {
        self.client
            .set_split(u8::from(on))
            .map_err(|e| e.to_string())
    }
    fn raw_cat(&mut self, cmd: &str) -> Result<String, String> {
        let trimmed = cmd.trim().trim_end_matches(';');
        self.client
            .send(CatCommand::Raw(trimmed))
            .map_err(|e| e.to_string())?;
        let mut buf = [0u8; 128];
        let mut out = Vec::new();
        for _ in 0..25 {
            match self.client.transport_mut().port_mut().read(&mut buf) {
                Ok(n) if n > 0 => {
                    out.extend_from_slice(&buf[..n]);
                    if out.contains(&b';') {
                        break;
                    }
                }
                _ => thread::sleep(Duration::from_millis(10)),
            }
        }
        Ok(String::from_utf8_lossy(&out).into_owned())
    }
}

struct SimCatPort {
    base: VirtualBase,
    head: HeadSession,
}

impl Write for SimCatPort {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.base.cat_write(buf);
        self.base
            .step_with_head(80, &mut self.head, |_| {})
            .map_err(io::Error::other)?;
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Read for SimCatPort {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let n = self.base.cat_read(buf);
        if n == 0 {
            self.base
                .step_with_head(20, &mut self.head, |_| {})
                .map_err(io::Error::other)?;
            let m = self.base.cat_read(buf);
            if m == 0 {
                return Err(io::Error::new(io::ErrorKind::WouldBlock, "pending"));
            }
            Ok(m)
        } else {
            Ok(n)
        }
    }
}

struct SimRig {
    client: Ft891Client<SimCatPort>,
}

impl RigBackend for SimRig {
    fn get_freq(&mut self) -> Result<u32, String> {
        self.client.vfo_a().map_err(|e| e.to_string())
    }
    fn set_freq(&mut self, hz: u32) -> Result<(), String> {
        self.client.set_vfo_a(hz).map_err(|e| e.to_string())
    }
    fn get_mode(&mut self) -> Result<CatMode, String> {
        self.client.mode().map_err(|e| e.to_string())
    }
    fn set_mode(&mut self, mode: CatMode) -> Result<(), String> {
        self.client.set_mode(mode).map_err(|e| e.to_string())
    }
    fn get_ptt(&mut self) -> Result<bool, String> {
        self.client.tx().map(|v| v != 0).map_err(|e| e.to_string())
    }
    fn set_ptt(&mut self, on: bool) -> Result<(), String> {
        self.client.set_tx(on).map_err(|e| e.to_string())
    }
    fn get_power(&mut self) -> Result<u8, String> {
        self.client.power().map_err(|e| e.to_string())
    }
    fn set_power(&mut self, watts: u8) -> Result<(), String> {
        self.client.set_power(watts).map_err(|e| e.to_string())
    }
    fn get_smeter(&mut self) -> Result<u8, String> {
        self.client.s_meter().map_err(|e| e.to_string())
    }
    fn get_split(&mut self) -> Result<bool, String> {
        self.client.split().map_err(|e| e.to_string())
    }
    fn set_split(&mut self, on: bool) -> Result<(), String> {
        self.client
            .set_split(u8::from(on))
            .map_err(|e| e.to_string())
    }
    fn raw_cat(&mut self, cmd: &str) -> Result<String, String> {
        let trimmed = cmd.trim().trim_end_matches(';');
        self.client
            .send(CatCommand::Raw(trimmed))
            .map_err(|e| e.to_string())?;
        let mut buf = [0u8; 128];
        let n = self
            .client
            .transport_mut()
            .port_mut()
            .read(&mut buf)
            .unwrap_or(0);
        Ok(String::from_utf8_lossy(&buf[..n]).into_owned())
    }
}

fn mode_to_hamlib(m: CatMode) -> &'static str {
    match m {
        CatMode::Lsb => "LSB",
        CatMode::Usb => "USB",
        CatMode::Cwu => "CW",
        CatMode::Cwl => "CWR",
        CatMode::Am | CatMode::AmN => "AM",
        CatMode::Fm | CatMode::FmN => "FM",
        CatMode::RttyL => "RTTY",
        CatMode::RttyU => "RTTYR",
        CatMode::DataL => "PKTLSB",
        CatMode::DataU => "PKTUSB",
    }
}

fn hamlib_to_mode(s: &str) -> Option<CatMode> {
    match s.to_ascii_uppercase().as_str() {
        "LSB" => Some(CatMode::Lsb),
        "USB" => Some(CatMode::Usb),
        "CW" => Some(CatMode::Cwu),
        "CWR" => Some(CatMode::Cwl),
        "AM" => Some(CatMode::Am),
        "FM" => Some(CatMode::Fm),
        "RTTY" => Some(CatMode::RttyL),
        "RTTYR" => Some(CatMode::RttyU),
        "PKTLSB" => Some(CatMode::DataL),
        "PKTUSB" => Some(CatMode::DataU),
        _ => None,
    }
}

fn handle_rigctld_line(line: &str, rig: &mut dyn RigBackend) -> Option<String> {
    let parts: Vec<&str> = line.split_whitespace().collect();
    let cmd = *parts.first()?;
    match cmd {
        "q" | "Q" | "\\quit" => None,
        "f" | "\\get_freq" => match rig.get_freq() {
            Ok(hz) => Some(format!("{hz}\n")),
            Err(_) => Some("RPRT -1\n".to_string()),
        },
        "F" | "\\set_freq" => {
            let hz = parts
                .get(1)
                .and_then(|s| s.parse::<f64>().ok())
                .map(|f| f as u32);
            match hz.and_then(|v| rig.set_freq(v).ok()) {
                Some(()) => Some("RPRT 0\n".to_string()),
                None => Some("RPRT -1\n".to_string()),
            }
        }
        "m" | "\\get_mode" => match rig.get_mode() {
            Ok(m) => Some(format!("{}\n2400\n", mode_to_hamlib(m))),
            Err(_) => Some("RPRT -1\n".to_string()),
        },
        "M" | "\\set_mode" => {
            let mode = parts.get(1).and_then(|s| hamlib_to_mode(s));
            match mode.and_then(|m| rig.set_mode(m).ok()) {
                Some(()) => Some("RPRT 0\n".to_string()),
                None => Some("RPRT -1\n".to_string()),
            }
        }
        "t" | "\\get_ptt" => match rig.get_ptt() {
            Ok(on) => Some(format!("{}\n", u8::from(on))),
            Err(_) => Some("RPRT -1\n".to_string()),
        },
        "T" | "\\set_ptt" => {
            let on = parts.get(1).is_some_and(|&s| s != "0");
            match rig.set_ptt(on) {
                Ok(()) => Some("RPRT 0\n".to_string()),
                Err(_) => Some("RPRT -1\n".to_string()),
            }
        }
        "s" | "\\get_split_vfo" => match rig.get_split() {
            Ok(on) => Some(format!("{}\nVFOB\n", u8::from(on))),
            Err(_) => Some("RPRT -1\n".to_string()),
        },
        "S" | "\\set_split_vfo" => {
            let on = parts.get(1).is_some_and(|&s| s != "0");
            match rig.set_split(on) {
                Ok(()) => Some("RPRT 0\n".to_string()),
                Err(_) => Some("RPRT -1\n".to_string()),
            }
        }
        "v" | "\\get_vfo" => Some("VFOA\n".to_string()),
        "\\chk_vfo" => Some("0\n".to_string()),
        "l" | "\\get_level" => match parts.get(1).copied().unwrap_or("") {
            "STRENGTH" => match rig.get_smeter() {
                Ok(raw) => {
                    let db = (i32::from(raw) * 114 / 255) - 54;
                    Some(format!("{db}\n"))
                }
                Err(_) => Some("RPRT -1\n".to_string()),
            },
            "RFPOWER" => match rig.get_power() {
                Ok(w) => Some(format!("{:.2}\n", f64::from(w) / 100.0)),
                Err(_) => Some("RPRT -1\n".to_string()),
            },
            _ => Some("RPRT -1\n".to_string()),
        },
        "L" | "\\set_level" => {
            if parts.get(1) == Some(&"RFPOWER")
                && let Some(val) = parts.get(2).and_then(|s| s.parse::<f64>().ok())
            {
                let watts = (val * 100.0).round().clamp(5.0, 100.0) as u8;
                match rig.set_power(watts) {
                    Ok(()) => Some("RPRT 0\n".to_string()),
                    Err(_) => Some("RPRT -1\n".to_string()),
                }
            } else {
                Some("RPRT -1\n".to_string())
            }
        }
        "w" | "\\send_cmd" => {
            let raw = line.strip_prefix(cmd).unwrap_or("").trim();
            match rig.raw_cat(raw) {
                Ok(reply) => Some(format!("{reply}\n")),
                Err(_) => Some("RPRT -1\n".to_string()),
            }
        }
        _ => Some("RPRT -4\n".to_string()),
    }
}

fn handle_client(mut stream: TcpStream, rig: &Arc<Mutex<Box<dyn RigBackend>>>) {
    let Ok(cloned) = stream.try_clone() else {
        return;
    };
    let reader = BufReader::new(cloned);
    for line in reader.lines() {
        let Ok(line) = line else { break };
        let reply = {
            let Ok(mut guard) = rig.lock() else { break };
            handle_rigctld_line(&line, guard.as_mut())
        };
        let Some(resp) = reply else { break };
        if stream.write_all(resp.as_bytes()).is_err() {
            break;
        }
    }
}

fn main() -> ExitCode {
    let mut listen = "127.0.0.1:4532".to_string();
    let mut serial: Option<String> = None;
    let mut sim_path: Option<String> = None;
    let mut baud = ft891_cat::MAX_CAT_BAUD_RATE;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--listen" => {
                if let Some(v) = args.next() {
                    listen = v;
                }
            }
            "--serial" => serial = args.next(),
            "--sim" => sim_path = args.next(),
            "--baud" => {
                if let Some(Ok(v)) = args.next().map(|s| s.parse()) {
                    baud = v;
                }
            }
            "--mock" => {}
            "-h" | "--help" => {
                println!(
                    "Usage: ft891-catd [--listen 127.0.0.1:4532] [--serial <port> [--baud 38400] | --sim <AH065_M_V0110.SFL> | --mock]"
                );
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::FAILURE;
            }
        }
    }

    let backend: Box<dyn RigBackend> = if let Some(path) = serial {
        match serialport::new(&path, baud)
            .data_bits(DataBits::Eight)
            .parity(Parity::None)
            .stop_bits(StopBits::Two)
            .timeout(Duration::from_millis(20))
            .open()
        {
            Ok(port) => {
                println!("ft891-catd backend: serial {path} ({baud} 8N2)");
                Box::new(SerialRig {
                    client: Ft891Client::new(port),
                })
            }
            Err(e) => {
                eprintln!("failed to open {path}: {e}");
                return ExitCode::FAILURE;
            }
        }
    } else if let Some(path) = sim_path {
        let mut base = match VirtualBase::from_file(&path) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("failed to load {path}: {e}");
                return ExitCode::FAILURE;
            }
        };
        let mut head = HeadSession::new(Version::STOCK);
        if let Err(e) = base.step_with_head(5_000, &mut head, |_| {}) {
            eprintln!("RadioSim boot error: {e}");
            return ExitCode::FAILURE;
        }
        println!("ft891-catd backend: RadioSim ({path})");
        Box::new(SimRig {
            client: Ft891Client::new(SimCatPort { base, head }),
        })
    } else {
        println!("ft891-catd backend: MockRig");
        Box::new(MockRig::default())
    };

    let listener = match TcpListener::bind(&listen) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("bind {listen} failed: {e}");
            return ExitCode::FAILURE;
        }
    };
    println!("Listening for Hamlib rigctld clients on {listen}...");
    let shared = Arc::new(Mutex::new(backend));
    for stream in listener.incoming().flatten() {
        let rig = Arc::clone(&shared);
        thread::spawn(move || handle_client(stream, &rig));
    }
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rigctld_protocol_handles_freq_mode_power_ptt_and_raw_cat() {
        let mut rig = MockRig::default();
        assert_eq!(
            handle_rigctld_line("f", &mut rig).as_deref(),
            Some("14074000\n")
        );
        assert_eq!(
            handle_rigctld_line("F 7074000", &mut rig).as_deref(),
            Some("RPRT 0\n")
        );
        assert_eq!(
            handle_rigctld_line("f", &mut rig).as_deref(),
            Some("7074000\n")
        );
        assert_eq!(
            handle_rigctld_line("M PKTUSB 2400", &mut rig).as_deref(),
            Some("RPRT 0\n")
        );
        assert_eq!(
            handle_rigctld_line("m", &mut rig).as_deref(),
            Some("PKTUSB\n2400\n")
        );
        assert_eq!(
            handle_rigctld_line("L RFPOWER 0.25", &mut rig).as_deref(),
            Some("RPRT 0\n")
        );
        assert_eq!(
            handle_rigctld_line("l RFPOWER", &mut rig).as_deref(),
            Some("0.25\n")
        );
        assert_eq!(
            handle_rigctld_line("T 1", &mut rig).as_deref(),
            Some("RPRT 0\n")
        );
        assert_eq!(handle_rigctld_line("t", &mut rig).as_deref(), Some("1\n"));
        assert_eq!(
            handle_rigctld_line("w ID;", &mut rig).as_deref(),
            Some("ID0650;\n")
        );
        assert_eq!(handle_rigctld_line("q", &mut rig), None);
    }

    fn send_recv(stream: &mut TcpStream, reader: &mut BufReader<TcpStream>, cmd: &str) -> String {
        stream.write_all(cmd.as_bytes()).unwrap();
        stream.write_all(b"\n").unwrap();
        stream.flush().unwrap();
        let mut line = String::new();
        reader.read_line(&mut line).unwrap();
        line
    }

    #[test]
    fn tcp_rigctld_multiplexes_multiple_clients_against_mock() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let shared: Arc<Mutex<Box<dyn RigBackend>>> =
            Arc::new(Mutex::new(Box::new(MockRig::default())));

        let server_rig = Arc::clone(&shared);
        let server = thread::spawn(move || {
            for stream in listener.incoming().take(2).flatten() {
                let rig = Arc::clone(&server_rig);
                thread::spawn(move || handle_client(stream, &rig));
            }
        });

        let mut c1 = TcpStream::connect(addr).unwrap();
        let mut r1 = BufReader::new(c1.try_clone().unwrap());
        let mut c2 = TcpStream::connect(addr).unwrap();
        let mut r2 = BufReader::new(c2.try_clone().unwrap());

        assert_eq!(send_recv(&mut c1, &mut r1, "F 14250000"), "RPRT 0\n");
        assert_eq!(send_recv(&mut c2, &mut r2, "f"), "14250000\n");
        assert_eq!(send_recv(&mut c2, &mut r2, "L RFPOWER 0.40"), "RPRT 0\n");
        assert_eq!(send_recv(&mut c1, &mut r1, "l RFPOWER"), "0.40\n");
        assert_eq!(send_recv(&mut c1, &mut r1, "w ID;"), "ID0650;\n");

        c1.write_all(b"q\n").unwrap();
        c2.write_all(b"q\n").unwrap();
        server.join().unwrap();
    }

    #[test]
    fn tcp_rigctld_drives_real_stock_main_over_loopback() {
        let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
            eprintln!("skipping live TCP rigctld RadioSim test (set FT891_MAIN_BIN to enable)");
            return;
        };
        let mut head = HeadSession::new(Version::STOCK);
        base.step_with_head(5_000, &mut head, |_| {}).unwrap();
        assert!(head.is_ready());

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let shared: Arc<Mutex<Box<dyn RigBackend>>> = Arc::new(Mutex::new(Box::new(SimRig {
            client: Ft891Client::new(SimCatPort { base, head }),
        })));

        let server_rig = Arc::clone(&shared);
        let server = thread::spawn(move || {
            if let Ok((stream, _)) = listener.accept() {
                handle_client(stream, &server_rig);
            }
        });

        let mut c = TcpStream::connect(addr).unwrap();
        let mut r = BufReader::new(c.try_clone().unwrap());

        assert_eq!(send_recv(&mut c, &mut r, "F 14250000"), "RPRT 0\n");
        assert_eq!(send_recv(&mut c, &mut r, "M USB 2400"), "RPRT 0\n");
        assert_eq!(send_recv(&mut c, &mut r, "L RFPOWER 0.45"), "RPRT 0\n");
        assert_eq!(send_recv(&mut c, &mut r, "f"), "14250000\n");
        assert_eq!(send_recv(&mut c, &mut r, "m"), "USB\n");
        let mut bw = String::new();
        r.read_line(&mut bw).unwrap();
        assert_eq!(bw, "2400\n");
        assert_eq!(send_recv(&mut c, &mut r, "l RFPOWER"), "0.45\n");
        assert_eq!(send_recv(&mut c, &mut r, "w ID;"), "ID0650;\n");

        c.write_all(b"q\n").unwrap();
        server.join().unwrap();
    }
}
