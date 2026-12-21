//! Ergonomic `std::io` transport wrapper around [`CatCommand`] and [`CatParser`].
//!
//! Available when the `std` feature is enabled (default). Works with any
//! [`Read`](std::io::Read) + [`Write`](std::io::Write) stream such as a serial port
//! opened on the FT-891's USB Enhanced COM port (`SCI4`, 8N2, 4,800–38,400 bps).

use std::io::{self, ErrorKind, Read, Write};
use std::time::{Duration, Instant};

use crate::{CatCommand, CatEvent, CatParser};

/// Combines separate [`Read`] and [`Write`] handles into a single bidirectional stream
/// suitable for [`CatTransport`].
#[derive(Debug)]
pub struct SplitIo<R, W> {
    /// Receive half.
    pub reader: R,
    /// Transmit half.
    pub writer: W,
}

impl<R, W> SplitIo<R, W> {
    /// Creates a new combined stream from separate reader and writer halves.
    pub const fn new(reader: R, writer: W) -> Self {
        Self { reader, writer }
    }
}

impl<R: Read, W> Read for SplitIo<R, W> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.reader.read(buf)
    }
}

impl<R, W: Write> Write for SplitIo<R, W> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.writer.write(buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.writer.flush()
    }
}

/// Bridges [`CatCommand`] encoding and [`CatParser`] streaming decoding to any
/// `std::io::Read + std::io::Write` byte stream.
#[derive(Debug)]
pub struct CatTransport<S> {
    port: S,
    parser: CatParser,
    rx_buf: [u8; 128],
}

impl<S> CatTransport<S> {
    /// Wraps `port` in a new [`CatTransport`] with a fresh [`CatParser`].
    pub const fn new(port: S) -> Self {
        Self {
            port,
            parser: CatParser::new(),
            rx_buf: [0u8; 128],
        }
    }

    /// Borrows the underlying [`CatParser`].
    pub const fn parser(&self) -> &CatParser {
        &self.parser
    }

    /// Mutably borrows the underlying [`CatParser`].
    pub fn parser_mut(&mut self) -> &mut CatParser {
        &mut self.parser
    }

    /// Borrows the underlying transport stream.
    pub const fn port(&self) -> &S {
        &self.port
    }

    /// Mutably borrows the underlying transport stream.
    pub fn port_mut(&mut self) -> &mut S {
        &mut self.port
    }

    /// Consumes the transport and returns the inner stream.
    pub fn into_inner(self) -> S {
        self.port
    }
}

impl<S: Read + Write> CatTransport<S> {
    /// Encodes `cmd` and writes the full `;`-terminated ASCII command to the port.
    ///
    /// Returns [`ErrorKind::InvalidInput`] if a command parameter is out of range.
    pub fn send(&mut self, cmd: CatCommand<'_>) -> io::Result<()> {
        let mut buf = [0u8; 64];
        let wire = cmd.encode(&mut buf).ok_or_else(|| {
            io::Error::new(
                ErrorKind::InvalidInput,
                "CAT command argument out of range or buffer too small",
            )
        })?;
        self.port.write_all(wire)?;
        self.port.flush()
    }

    /// Performs one non-blocking / timeout-aware read from the port, invoking `on_event`
    /// for each complete `;`-terminated [`CatEvent`] decoded.
    ///
    /// `ErrorKind::WouldBlock` and `ErrorKind::TimedOut` are treated as zero bytes available
    /// (`Ok(0)`).
    pub fn poll<F>(&mut self, mut on_event: F) -> io::Result<usize>
    where
        F: FnMut(CatEvent<'_>),
    {
        let n = match self.port.read(&mut self.rx_buf) {
            Ok(n) => n,
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                return Ok(0);
            }
            Err(e) => return Err(e),
        };
        for i in 0..n {
            if let Some(event) = self.parser.feed_byte(self.rx_buf[i]) {
                on_event(event);
            }
        }
        Ok(n)
    }

    /// Sends `cmd` and polls until `extract` returns `Some(value)` or `timeout` elapses.
    ///
    /// Returns `Ok(None)` if the timeout expires (or the stream hits EOF) before a matching
    /// response arrives. Useful for request/reply CAT queries over serial ports with short
    /// read timeouts or non-blocking I/O.
    pub fn query_until<T, F>(
        &mut self,
        cmd: CatCommand<'_>,
        timeout: Duration,
        mut extract: F,
    ) -> io::Result<Option<T>>
    where
        F: FnMut(CatEvent<'_>) -> Option<T>,
    {
        self.send(cmd)?;
        let deadline = Instant::now() + timeout;
        loop {
            match self.port.read(&mut self.rx_buf) {
                Ok(0) => return Ok(None),
                Ok(n) => {
                    for i in 0..n {
                        if let Some(event) = self.parser.feed_byte(self.rx_buf[i])
                            && let Some(val) = extract(event)
                        {
                            return Ok(Some(val));
                        }
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => {
                    if Instant::now() >= deadline {
                        return Ok(None);
                    }
                    std::thread::sleep(Duration::from_millis(1));
                }
                Err(e) if e.kind() == ErrorKind::TimedOut => {
                    if Instant::now() >= deadline {
                        return Ok(None);
                    }
                }
                Err(e) => return Err(e),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CatMode, CatResponse};

    struct LoopbackCat {
        rx_queue: Vec<u8>,
        tx_log: Vec<u8>,
    }

    impl Read for LoopbackCat {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            if self.rx_queue.is_empty() {
                return Err(io::Error::new(ErrorKind::WouldBlock, "empty"));
            }
            let n = buf.len().min(self.rx_queue.len());
            buf[..n].copy_from_slice(&self.rx_queue[..n]);
            self.rx_queue.drain(..n);
            Ok(n)
        }
    }

    impl Write for LoopbackCat {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.tx_log.extend_from_slice(buf);
            if buf == b"FA;" {
                self.rx_queue.extend_from_slice(b"FA014074000;");
            } else if buf == b"MD0;" {
                self.rx_queue.extend_from_slice(b"MD02;");
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn cat_transport_queries_and_handles_invalid_commands() {
        let mock = LoopbackCat {
            rx_queue: Vec::new(),
            tx_log: Vec::new(),
        };
        let mut cat = CatTransport::new(mock);

        let freq = cat
            .query_until(
                CatCommand::ReadVfoA,
                Duration::from_millis(50),
                |ev| match ev {
                    CatEvent::Response(CatResponse::VfoA(hz)) => Some(hz),
                    _ => None,
                },
            )
            .unwrap();
        assert_eq!(freq, Some(14_074_000));

        let mode = cat
            .query_until(
                CatCommand::ReadMode,
                Duration::from_millis(50),
                |ev| match ev {
                    CatEvent::Response(CatResponse::Mode(m)) => Some(m),
                    _ => None,
                },
            )
            .unwrap();
        assert_eq!(mode, Some(CatMode::Usb));

        // Out-of-range command returns InvalidInput without touching wire
        let err = cat.send(CatCommand::SetPower(200)).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::InvalidInput);
        assert_eq!(cat.port().tx_log, b"FA;MD0;");

        // Poll when empty handles WouldBlock cleanly
        assert_eq!(cat.poll(|_| {}).unwrap(), 0);
    }
}
