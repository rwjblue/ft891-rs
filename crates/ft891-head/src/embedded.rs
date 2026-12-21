//! Optional `embedded-io` and `embedded-io-async` transport wrappers around [`HeadSession`].
//!
//! Enable `features = ["embedded-io"]` or `features = ["embedded-io-async"]` (with
//! `default-features = false` on `#![no_std]` targets like ESP32, RP2040, or STM32) to
//! hook [`HeadSession`] directly to any HAL UART implementing the standard Rust embedded
//! I/O traits.

#[cfg(feature = "embedded-io")]
use embedded_io::{Read as EmbeddedRead, ReadReady, Write as EmbeddedWrite};
#[cfg(feature = "embedded-io-async")]
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};

use crate::{HeadSession, MAX_HEAD_FRAME_WIRE_LEN, MainFrame};

/// Blocking `embedded-io` transport adapter for [`HeadSession`].
///
/// Uses [`ReadReady::read_ready`] so polling never stalls the control loop, and flushes
/// urgent `ACK`/`NAK` replies immediately upon frame decoding to satisfy MAIN's `< 5 ms`
/// ACK budget.
#[cfg(feature = "embedded-io")]
#[derive(Debug)]
pub struct EmbeddedHeadTransport<S> {
    uart: S,
    session: HeadSession,
    rx_buf: [u8; 64],
}

#[cfg(feature = "embedded-io")]
impl<S> EmbeddedHeadTransport<S> {
    /// Wraps a HAL UART `uart` and [`HeadSession`].
    pub const fn new(uart: S, session: HeadSession) -> Self {
        Self {
            uart,
            session,
            rx_buf: [0u8; 64],
        }
    }

    /// Borrows the underlying [`HeadSession`].
    pub const fn session(&self) -> &HeadSession {
        &self.session
    }

    /// Mutably borrows the underlying [`HeadSession`].
    pub fn session_mut(&mut self) -> &mut HeadSession {
        &mut self.session
    }

    /// Borrows the underlying UART.
    pub const fn uart(&self) -> &S {
        &self.uart
    }

    /// Mutably borrows the underlying UART.
    pub fn uart_mut(&mut self) -> &mut S {
        &mut self.uart
    }

    /// Consumes the transport and returns `(uart, session)`.
    pub fn into_parts(self) -> (S, HeadSession) {
        (self.uart, self.session)
    }
}

#[cfg(feature = "embedded-io")]
impl<S> EmbeddedHeadTransport<S>
where
    S: EmbeddedRead + ReadReady + EmbeddedWrite,
{
    /// Drains all pending [`HeadSession`] TX bytes into the UART and flushes.
    pub fn flush_tx(&mut self) -> Result<usize, S::Error> {
        let mut frame = [0u8; MAX_HEAD_FRAME_WIRE_LEN];
        let mut total = 0usize;
        while let Some(bytes) = self.session.next_tx(&mut frame) {
            self.uart.write_all(bytes)?;
            total += bytes.len();
        }
        if total > 0 {
            self.uart.flush()?;
        }
        Ok(total)
    }

    /// Reads all currently buffered UART RX bytes (without blocking), feeding them into
    /// [`HeadSession`] and flushing urgent `ACK`/`NAK` bytes immediately.
    pub fn poll_rx<F>(&mut self, mut on_frame: F) -> Result<usize, S::Error>
    where
        F: FnMut(MainFrame<'_>),
    {
        let mut total = 0usize;
        while self.uart.read_ready()? {
            let n = self.uart.read(&mut self.rx_buf)?;
            if n == 0 {
                break;
            }
            total += n;
            for i in 0..n {
                if let Some(frame) = self.session.feed_byte(self.rx_buf[i]) {
                    on_frame(frame);
                }
                if self.session.has_urgent_tx() {
                    self.flush_tx()?;
                }
            }
        }
        Ok(total)
    }

    /// Runs one tick of the head transport loop: flushes TX, polls buffered RX, advances
    /// timers by `elapsed_ms`, and flushes any newly scheduled reports/retries.
    pub fn step<F>(&mut self, elapsed_ms: u8, on_frame: F) -> Result<usize, S::Error>
    where
        F: FnMut(MainFrame<'_>),
    {
        self.flush_tx()?;
        let rx = self.poll_rx(on_frame)?;
        if elapsed_ms > 0 {
            self.session.tick_ms(elapsed_ms);
            self.flush_tx()?;
        }
        Ok(rx)
    }
}

/// Async `embedded-io-async` transport adapter for Embassy / async ESP32 / RP2040 UARTs.
#[cfg(feature = "embedded-io-async")]
#[derive(Debug)]
pub struct AsyncHeadTransport<S> {
    uart: S,
    session: HeadSession,
    rx_buf: [u8; 64],
}

#[cfg(feature = "embedded-io-async")]
impl<S> AsyncHeadTransport<S> {
    /// Wraps an async HAL UART and [`HeadSession`].
    pub const fn new(uart: S, session: HeadSession) -> Self {
        Self {
            uart,
            session,
            rx_buf: [0u8; 64],
        }
    }

    /// Borrows the underlying [`HeadSession`].
    pub const fn session(&self) -> &HeadSession {
        &self.session
    }

    /// Mutably borrows the underlying [`HeadSession`].
    pub fn session_mut(&mut self) -> &mut HeadSession {
        &mut self.session
    }

    /// Consumes the transport and returns `(uart, session)`.
    pub fn into_parts(self) -> (S, HeadSession) {
        (self.uart, self.session)
    }
}

#[cfg(feature = "embedded-io-async")]
impl<S> AsyncHeadTransport<S>
where
    S: AsyncRead + AsyncWrite,
{
    /// Asynchronously drains all queued [`HeadSession`] TX packets into the UART.
    pub async fn flush_tx(&mut self) -> Result<usize, S::Error> {
        let mut frame = [0u8; MAX_HEAD_FRAME_WIRE_LEN];
        let mut total = 0usize;
        while let Some(bytes) = self.session.next_tx(&mut frame) {
            self.uart.write_all(bytes).await?;
            total += bytes.len();
        }
        if total > 0 {
            self.uart.flush().await?;
        }
        Ok(total)
    }

    /// Awaits one chunk of UART RX bytes, decodes any complete [`MainFrame`]s, and
    /// immediately sends urgent `ACK`/`NAK` replies.
    pub async fn recv_chunk<F>(&mut self, mut on_frame: F) -> Result<usize, S::Error>
    where
        F: FnMut(MainFrame<'_>),
    {
        let n = self.uart.read(&mut self.rx_buf).await?;
        for i in 0..n {
            if let Some(frame) = self.session.feed_byte(self.rx_buf[i]) {
                on_frame(frame);
            }
            if self.session.has_urgent_tx() {
                self.flush_tx().await?;
            }
        }
        Ok(n)
    }
}

#[cfg(all(test, feature = "embedded-io"))]
mod tests {
    use core::convert::Infallible;
    use embedded_io::{ErrorType, Read, ReadReady, Write};

    use super::*;
    use crate::{MockBase, Version};

    struct MockEmbeddedUart(MockBase);

    impl ErrorType for MockEmbeddedUart {
        type Error = Infallible;
    }

    impl ReadReady for MockEmbeddedUart {
        fn read_ready(&mut self) -> Result<bool, Self::Error> {
            Ok(true)
        }
    }

    impl Read for MockEmbeddedUart {
        fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
            let mut n = 0;
            while n < buf.len() {
                let Some(b) = self.0.pop_tx_byte() else {
                    break;
                };
                buf[n] = b;
                n += 1;
            }
            Ok(n)
        }
    }

    impl Write for MockEmbeddedUart {
        fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            for &b in buf {
                self.0.feed_byte(b);
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    #[test]
    fn embedded_io_head_transport_completes_handshake() {
        let mut t = EmbeddedHeadTransport::new(
            MockEmbeddedUart(MockBase::new()),
            HeadSession::new(Version::STOCK),
        );
        let mut freq = None;
        for _ in 0..120 {
            t.uart_mut().0.tick_1ms();
            t.step(1, |f| {
                if let MainFrame::Operating(op) = f {
                    freq = op.main_freq_hz();
                }
            })
            .unwrap();
        }
        assert!(t.session().is_ready());
        assert_eq!(freq, Some(14_074_000));
    }
}
