//! Optional `embedded-io` and `embedded-io-async` transport wrappers for [`CatCommand`] and [`CatParser`].

#[cfg(feature = "embedded-io")]
use embedded_io::{Read as EmbeddedRead, ReadReady, Write as EmbeddedWrite};
#[cfg(feature = "embedded-io-async")]
use embedded_io_async::{Read as AsyncRead, Write as AsyncWrite};

use crate::{CatCommand, CatEvent, CatParser};

/// Error returned by embedded CAT transport operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EmbeddedCatError<E> {
    /// Command parameter was out of range or failed to encode.
    InvalidCommand,
    /// Underlying HAL UART I/O error.
    Io(E),
}

/// Blocking `embedded-io` CAT transport for `#![no_std]` MCUs (ESP32, RP2040, STM32).
#[cfg(feature = "embedded-io")]
#[derive(Debug)]
pub struct EmbeddedCatTransport<S> {
    uart: S,
    parser: CatParser,
    rx_buf: [u8; 64],
}

#[cfg(feature = "embedded-io")]
impl<S> EmbeddedCatTransport<S> {
    /// Wraps a HAL UART in a new [`EmbeddedCatTransport`].
    pub const fn new(uart: S) -> Self {
        Self {
            uart,
            parser: CatParser::new(),
            rx_buf: [0u8; 64],
        }
    }

    /// Borrows the underlying UART.
    pub const fn uart(&self) -> &S {
        &self.uart
    }

    /// Mutably borrows the underlying UART.
    pub fn uart_mut(&mut self) -> &mut S {
        &mut self.uart
    }

    /// Consumes the transport and returns the inner UART.
    pub fn into_inner(self) -> S {
        self.uart
    }
}

#[cfg(feature = "embedded-io")]
impl<S> EmbeddedCatTransport<S>
where
    S: EmbeddedRead + ReadReady + EmbeddedWrite,
{
    /// Encodes and writes one `;`-terminated [`CatCommand`] to the UART.
    pub fn send(&mut self, cmd: CatCommand<'_>) -> Result<(), EmbeddedCatError<S::Error>> {
        let mut buf = [0u8; 64];
        let wire = cmd
            .encode(&mut buf)
            .ok_or(EmbeddedCatError::InvalidCommand)?;
        self.uart.write_all(wire).map_err(EmbeddedCatError::Io)?;
        self.uart.flush().map_err(EmbeddedCatError::Io)
    }

    /// Drains all currently buffered UART RX bytes without blocking and invokes `on_event`
    /// for each complete `;`-terminated [`CatEvent`].
    pub fn poll<F>(&mut self, mut on_event: F) -> Result<usize, S::Error>
    where
        F: FnMut(CatEvent<'_>),
    {
        let mut total = 0usize;
        while self.uart.read_ready()? {
            let n = self.uart.read(&mut self.rx_buf)?;
            if n == 0 {
                break;
            }
            total += n;
            for i in 0..n {
                if let Some(ev) = self.parser.feed_byte(self.rx_buf[i]) {
                    on_event(ev);
                }
            }
        }
        Ok(total)
    }
}

/// Async `embedded-io-async` CAT transport for Embassy / async embedded UARTs.
#[cfg(feature = "embedded-io-async")]
#[derive(Debug)]
pub struct AsyncCatTransport<S> {
    uart: S,
    parser: CatParser,
    rx_buf: [u8; 64],
}

#[cfg(feature = "embedded-io-async")]
impl<S> AsyncCatTransport<S> {
    /// Wraps an async HAL UART in a new [`AsyncCatTransport`].
    pub const fn new(uart: S) -> Self {
        Self {
            uart,
            parser: CatParser::new(),
            rx_buf: [0u8; 64],
        }
    }

    /// Consumes the transport and returns the inner UART.
    pub fn into_inner(self) -> S {
        self.uart
    }
}

#[cfg(feature = "embedded-io-async")]
impl<S> AsyncCatTransport<S>
where
    S: AsyncRead + AsyncWrite,
{
    /// Asynchronously encodes and writes a [`CatCommand`] to the UART.
    pub async fn send(&mut self, cmd: CatCommand<'_>) -> Result<(), EmbeddedCatError<S::Error>> {
        let mut buf = [0u8; 64];
        let wire = cmd
            .encode(&mut buf)
            .ok_or(EmbeddedCatError::InvalidCommand)?;
        self.uart
            .write_all(wire)
            .await
            .map_err(EmbeddedCatError::Io)?;
        self.uart.flush().await.map_err(EmbeddedCatError::Io)
    }

    /// Awaits one chunk of UART RX bytes and delivers decoded [`CatEvent`]s.
    pub async fn recv_chunk<F>(&mut self, mut on_event: F) -> Result<usize, S::Error>
    where
        F: FnMut(CatEvent<'_>),
    {
        let n = self.uart.read(&mut self.rx_buf).await?;
        for i in 0..n {
            if let Some(ev) = self.parser.feed_byte(self.rx_buf[i]) {
                on_event(ev);
            }
        }
        Ok(n)
    }
}
