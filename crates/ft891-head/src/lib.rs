//! Clean-room `#![no_std]` SDK for the Yaesu FT-891 MAIN ↔ PANEL serial protocol.
//!
//! The FT-891 control head communicates with the MAIN chassis over an asynchronous
//! UART (`MAIN SCI5` ↔ `PANEL SCI4`) at **115,200 baud, 8N2** (not I2C).
//!
//! # Architecture
//!
//! This crate is strictly `#![no_std]`, zero-allocation, and sans-I/O so it runs
//! unchanged on ESP32 (`esp-hal` / Embassy / `esp-idf-hal`), RP2040/STM32, and
//! desktop/Raspberry Pi hosts:
//!
//! - [`wire`] — UART constants, checksums, and fixed frame lengths.
//! - [`keys`] — Active-low 13-key front-panel matrix (`Key`, `KeyMask`).
//! - [`tx`] — Head → MAIN packet encoders (`0xf0` ready, `0xe0` controls, `0xe1` encoders).
//! - [`rx`] — Zero-copy typed decoders for all 11 MAIN → Head commands plus unframed DSP update codes.
//! - [`parser`] — Streaming byte-at-a-time parser with timeout resync.
//! - [`session`] — Sans-I/O [`HeadSession`] handling `< 5 s` boot handshake, `< 5 ms` ACK
//!   priority, `0xe0` retries, `0xe1` fire-and-forget pacing, and `MULTI` polarity inversion.

#![cfg_attr(not(feature = "std"), no_std)]

pub mod bridge;
#[cfg(feature = "std")]
pub mod capture;
#[cfg(any(feature = "embedded-io", feature = "embedded-io-async"))]
pub mod embedded;
#[cfg(feature = "std")]
pub mod io;
pub mod keys;
pub mod mock;
pub mod parser;
pub mod rx;
pub mod session;
pub mod state;
pub mod tap;
pub mod tx;
pub mod wire;

pub use bridge::BridgeSession;
#[cfg(feature = "std")]
pub use capture::{CaptureRecord, decode_hex, encode_hex, parse_capture_line, write_capture_line};
#[cfg(feature = "embedded-io-async")]
pub use embedded::AsyncHeadTransport;
#[cfg(feature = "embedded-io")]
pub use embedded::EmbeddedHeadTransport;
#[cfg(feature = "std")]
pub use io::{HeadTransport, SplitIo};
pub use keys::{Key, KeyMask};
pub use mock::MockBase;
pub use parser::{ParseEvent, Parser};
pub use rx::{
    Badge, DspPopup, DspPopupKind, FunctionGridScreen, GridLayout, GridSlot, LedState, MainFrame,
    MenuListScreen, MenuRow, MeterMode, OperatingMode, OperatingScreen, OverlayFlags, PeakHold,
    QuickRow, ScopeScreen, ScopeSpan, ServiceAdjScreen, Softkey, StartupBanner,
    StartupMessageScreen, TextEditScreen, TxMeterScale, VersionInfoScreen,
};
pub use session::HeadSession;
pub use state::{DirtyFlags, MenuRowBuf, QuickRowBuf, RadioState, ScreenView};
pub use tap::{HeadFrame, HeadParseEvent, HeadParser, PassiveTap, TapStats, WireDirection};
pub use tx::{ControlReport, EncoderReport, ReadyFrame, Version};
pub use wire::{
    ACK, BAUD_RATE, DSP_WRITE_BLINK, DSP_WRITE_SYNC, MAX_HEAD_FRAME_WIRE_LEN,
    MAX_MAIN_FRAME_WIRE_LEN, NAK, UPDATE_BRIDGE_BAUD_RATE, checksum,
};
