//! High-level ergonomic `std` CAT client facade ([`Ft891Client`]).
//!
//! Wraps [`CatTransport`] with typed request/response helpers (`vfo_a()`, `set_vfo_a(hz)`,
//! `mode()`, `set_mode(...)`, `info()`, `power()`, `s_meter()`, etc.) so desktop,
//! Raspberry Pi, logging, and rig-control apps don't need manual buffer or parser plumbing.

use std::fmt;
use std::io::{self, Read, Write};
use std::time::Duration;

use crate::{CatCommand, CatEvent, CatMeter, CatMode, CatResponse, CatTransport, RadioInfo};

/// Owned counterpart to [`RadioInfo`] returned by [`Ft891Client::info`] and [`Ft891Client::opposite_info`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OwnedRadioInfo {
    /// 3-char memory channel number (`P1`, e.g., `"001"`).
    pub mem_channel: String,
    /// VFO frequency in Hz (`P2`).
    pub freq_hz: u32,
    /// Clarifier offset in Hz (`P3`, `-9999..=+9999`).
    pub clarifier_offset_hz: i16,
    /// RX clarifier enabled (`P4`).
    pub rx_clarifier: bool,
    /// TX clarifier enabled (`P5`).
    pub tx_clarifier: bool,
    /// Operating mode (`P6`).
    pub mode: Option<CatMode>,
    /// VFO / Memory mode code (`P7`).
    pub vfo_mem_mode: u8,
    /// CTCSS / DCS mode (`P8`).
    pub ctcss_mode: u8,
    /// Repeater shift (`P10`: `0`=simplex, `1`=`+`, `2`=`-`).
    pub repeater_shift: u8,
}

impl From<RadioInfo<'_>> for OwnedRadioInfo {
    fn from(info: RadioInfo<'_>) -> Self {
        Self {
            mem_channel: info.mem_channel.to_string(),
            freq_hz: info.freq_hz,
            clarifier_offset_hz: info.clarifier_offset_hz,
            rx_clarifier: info.rx_clarifier,
            tx_clarifier: info.tx_clarifier,
            mode: info.mode,
            vfo_mem_mode: info.vfo_mem_mode,
            ctcss_mode: info.ctcss_mode,
            repeater_shift: info.repeater_shift,
        }
    }
}

/// Error returned by [`Ft891Client`] operations.
#[derive(Debug)]
pub enum CatError {
    /// Underlying serial / TCP I/O error.
    Io(io::Error),
    /// Radio replied `?;` (invalid command or disallowed in current mode/state).
    Rejected,
    /// No matching CAT reply arrived before the configured timeout.
    Timeout,
}

impl fmt::Display for CatError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "CAT I/O error: {e}"),
            Self::Rejected => f.write_str("radio rejected CAT command (?;)"),
            Self::Timeout => f.write_str("timed out waiting for CAT reply"),
        }
    }
}

impl std::error::Error for CatError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for CatError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

/// Ergonomic typed CAT client for the Yaesu FT-891 over any `Read + Write` stream.
#[derive(Debug)]
pub struct Ft891Client<S> {
    transport: CatTransport<S>,
    timeout: Duration,
}

impl<S> Ft891Client<S> {
    /// Wraps `port` in a new [`Ft891Client`] with a default 500 ms query timeout.
    pub const fn new(port: S) -> Self {
        Self {
            transport: CatTransport::new(port),
            timeout: Duration::from_millis(500),
        }
    }

    /// Sets the per-query reply timeout.
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Borrows the underlying [`CatTransport`].
    pub const fn transport(&self) -> &CatTransport<S> {
        &self.transport
    }

    /// Mutably borrows the underlying [`CatTransport`].
    pub fn transport_mut(&mut self) -> &mut CatTransport<S> {
        &mut self.transport
    }

    /// Consumes the client and returns the inner stream.
    pub fn into_inner(self) -> S {
        self.transport.into_inner()
    }
}

impl<S: Read + Write> Ft891Client<S> {
    /// Sends a fire-and-forget CAT write command (no reply expected on success).
    pub fn send(&mut self, cmd: CatCommand<'_>) -> Result<(), CatError> {
        self.transport.send(cmd)?;
        Ok(())
    }

    fn query<T>(
        &mut self,
        cmd: CatCommand<'_>,
        mut map: impl FnMut(CatResponse<'_>) -> Option<T>,
    ) -> Result<T, CatError> {
        let mut rejected = false;
        let res = self
            .transport
            .query_until(cmd, self.timeout, |ev| match ev {
                CatEvent::Response(CatResponse::Error) => {
                    rejected = true;
                    None
                }
                CatEvent::Response(r) => map(r),
                CatEvent::Overflow => None,
            })?;
        if let Some(val) = res {
            Ok(val)
        } else if rejected {
            Err(CatError::Rejected)
        } else {
            Err(CatError::Timeout)
        }
    }

    /// Reads radio model ID (`ID;` → `"0650"`).
    pub fn id(&mut self) -> Result<String, CatError> {
        self.query(CatCommand::ReadId, |r| match r {
            CatResponse::Id(s) => Some(s.to_string()),
            _ => None,
        })
    }

    /// Reads board firmware versions (`VERAH065H;`).
    pub fn versions(&mut self) -> Result<String, CatError> {
        self.query(CatCommand::ReadVersions, |r| match r {
            CatResponse::Versions(s) => Some(s.to_string()),
            _ => None,
        })
    }

    /// Reads active VFO 25-char radio information record (`IF;`).
    pub fn info(&mut self) -> Result<OwnedRadioInfo, CatError> {
        self.query(CatCommand::ReadInfo, |r| match r {
            CatResponse::Info(i) => Some(i.into()),
            _ => None,
        })
    }

    /// Reads opposite VFO 25-char radio information record (`OI;`).
    pub fn opposite_info(&mut self) -> Result<OwnedRadioInfo, CatError> {
        self.query(CatCommand::ReadOppositeInfo, |r| match r {
            CatResponse::OppositeInfo(i) => Some(i.into()),
            _ => None,
        })
    }

    /// Reads VFO-A frequency in Hz (`FA;`).
    pub fn vfo_a(&mut self) -> Result<u32, CatError> {
        self.query(CatCommand::ReadVfoA, |r| match r {
            CatResponse::VfoA(hz) => Some(hz),
            _ => None,
        })
    }

    /// Sets VFO-A frequency in Hz (`FA<9 digits>;`).
    pub fn set_vfo_a(&mut self, hz: u32) -> Result<(), CatError> {
        self.send(CatCommand::SetVfoA(hz))
    }

    /// Reads VFO-B frequency in Hz (`FB;`).
    pub fn vfo_b(&mut self) -> Result<u32, CatError> {
        self.query(CatCommand::ReadVfoB, |r| match r {
            CatResponse::VfoB(hz) => Some(hz),
            _ => None,
        })
    }

    /// Sets VFO-B frequency in Hz (`FB<9 digits>;`).
    pub fn set_vfo_b(&mut self, hz: u32) -> Result<(), CatError> {
        self.send(CatCommand::SetVfoB(hz))
    }

    /// Reads active operating mode (`MD0;`).
    pub fn mode(&mut self) -> Result<CatMode, CatError> {
        self.query(CatCommand::ReadMode, |r| match r {
            CatResponse::Mode(m) => Some(m),
            _ => None,
        })
    }

    /// Sets active operating mode (`MD0<c>;`).
    pub fn set_mode(&mut self, mode: CatMode) -> Result<(), CatError> {
        self.send(CatCommand::SetMode(mode))
    }

    /// Reads TX RF power in watts (`PC;`).
    pub fn power(&mut self) -> Result<u8, CatError> {
        self.query(CatCommand::ReadPower, |r| match r {
            CatResponse::Power(w) => Some(w),
            _ => None,
        })
    }

    /// Sets TX RF power in watts (`5..=100`, `PC<005..100>;`).
    pub fn set_power(&mut self, watts: u8) -> Result<(), CatError> {
        self.send(CatCommand::SetPower(watts))
    }

    /// Reads transmit state (`TX;`: `0`=RX, `1`=CAT TX, `2`=Radio TX).
    pub fn tx(&mut self) -> Result<u8, CatError> {
        self.query(CatCommand::ReadTx, |r| match r {
            CatResponse::Tx(v) => Some(v),
            _ => None,
        })
    }

    /// Keys or unkeys CAT PTT (`TX<0|1>;`).
    pub fn set_tx(&mut self, on: bool) -> Result<(), CatError> {
        self.send(CatCommand::SetTx(on))
    }

    /// Reads S-meter (`SM0;`, `0..=255`).
    pub fn s_meter(&mut self) -> Result<u8, CatError> {
        self.query(CatCommand::ReadSMeter, |r| match r {
            CatResponse::SMeter(v) => Some(v),
            _ => None,
        })
    }

    /// Reads a specific meter channel (`RM<ch>;`, `0..=255`).
    pub fn meter(&mut self, ch: CatMeter) -> Result<u8, CatError> {
        self.query(CatCommand::ReadMeter(ch), |r| match r {
            CatResponse::Meter { channel, value } if channel == ch as u8 => Some(value),
            _ => None,
        })
    }

    /// Reads dial lock state (`LK;`).
    pub fn lock(&mut self) -> Result<bool, CatError> {
        self.query(CatCommand::ReadLock, |r| match r {
            CatResponse::Lock(b) => Some(b),
            _ => None,
        })
    }

    /// Sets dial lock state (`LK<0|1>;`).
    pub fn set_lock(&mut self, on: bool) -> Result<(), CatError> {
        self.send(CatCommand::SetLock(on))
    }

    /// Reads split state (`ST;`).
    pub fn split(&mut self) -> Result<bool, CatError> {
        self.query(CatCommand::ReadSplit, |r| match r {
            CatResponse::Split(b) => Some(b),
            _ => None,
        })
    }

    /// Sets split state (`ST<0..2>;`).
    pub fn set_split(&mut self, mode: u8) -> Result<(), CatError> {
        self.send(CatCommand::SetSplit(mode))
    }

    /// Reads CW keyer speed in WPM (`KS;`).
    pub fn key_speed(&mut self) -> Result<u8, CatError> {
        self.query(CatCommand::ReadKeySpeed, |r| match r {
            CatResponse::KeySpeed(w) => Some(w),
            _ => None,
        })
    }

    /// Sets CW keyer speed in WPM (`4..=60`, `KS<004..060>;`).
    pub fn set_key_speed(&mut self, wpm: u8) -> Result<(), CatError> {
        self.send(CatCommand::SetKeySpeed(wpm))
    }

    /// Reads a numbered menu setting (`EX<mm><ii>;`).
    pub fn read_menu(&mut self, section: u8, item: u8) -> Result<String, CatError> {
        self.query(CatCommand::ReadMenu { section, item }, |r| match r {
            CatResponse::Menu {
                section: s,
                item: i,
                value,
            } if s == section && i == item => Some(value.to_string()),
            _ => None,
        })
    }

    /// Writes a numbered menu setting (`EX<mm><ii><value>;`).
    pub fn write_menu(&mut self, section: u8, item: u8, value: &str) -> Result<(), CatError> {
        self.send(CatCommand::WriteMenu {
            section,
            item,
            value,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::ErrorKind;

    struct FakeRig {
        rx: Vec<u8>,
    }

    impl Read for FakeRig {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            if self.rx.is_empty() {
                return Err(io::Error::new(ErrorKind::WouldBlock, "empty"));
            }
            let n = buf.len().min(self.rx.len());
            buf[..n].copy_from_slice(&self.rx[..n]);
            self.rx.drain(..n);
            Ok(n)
        }
    }

    impl Write for FakeRig {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            match buf {
                b"ID;" => self.rx.extend_from_slice(b"ID0650;"),
                b"FA;" => self.rx.extend_from_slice(b"FA014074000;"),
                b"MD0;" => self.rx.extend_from_slice(b"MD02;"),
                b"PC;" => self.rx.extend_from_slice(b"PC050;"),
                b"SM0;" => self.rx.extend_from_slice(b"SM0123;"),
                b"IF;" => self.rx.extend_from_slice(b"IF001014074000+000000200000;"),
                _ => {}
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn client_queries_typed_values() {
        let mut rig = Ft891Client::new(FakeRig { rx: Vec::new() });
        assert_eq!(rig.id().unwrap(), "0650");
        assert_eq!(rig.vfo_a().unwrap(), 14_074_000);
        assert_eq!(rig.mode().unwrap(), CatMode::Usb);
        assert_eq!(rig.power().unwrap(), 50);
        assert_eq!(rig.s_meter().unwrap(), 123);
        let info = rig.info().unwrap();
        assert_eq!(info.freq_hz, 14_074_000);
        assert_eq!(info.mode, Some(CatMode::Usb));
    }
}
