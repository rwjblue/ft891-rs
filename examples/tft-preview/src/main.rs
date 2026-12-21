//! Desktop screenshot preview generator for the `#![no_std]` [`ft891_tft_ui::TftRenderer`].
//!
//! Renders 320×240 RGB BMP images of the ESP32 TFT control-head UI driven by either
//! `MockBase` or real stock `MAIN 01-10` (`FT891_MAIN_BIN`), with zero native SDL/GUI
//! library dependencies so it runs everywhere (macOS Preview, Linux, CI).

use std::convert::Infallible;
use std::env;
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use ft891_cat::{CatCommand, CatMode};
use ft891_head::{HeadSession, Key, MockBase, RadioState, Version};
use ft891_radiosim::{Meters, VirtualBase};
use ft891_tft_ui::{DISPLAY_HEIGHT, DISPLAY_WIDTH, TftRenderer};

struct BmpFramebuffer {
    pixels: Vec<Rgb565>,
}

impl BmpFramebuffer {
    fn new() -> Self {
        Self {
            pixels: vec![Rgb565::BLACK; (DISPLAY_WIDTH * DISPLAY_HEIGHT) as usize],
        }
    }

    fn save_bmp(&self, path: &Path) -> io::Result<()> {
        let width = DISPLAY_WIDTH;
        let height = DISPLAY_HEIGHT;
        let row_bytes = width * 3;
        let pixel_bytes = row_bytes * height;
        let file_size = 54 + pixel_bytes;

        let mut file = File::create(path)?;
        // 14-byte BITMAPFILEHEADER
        file.write_all(b"BM")?;
        file.write_all(&file_size.to_le_bytes())?;
        file.write_all(&[0u8; 4])?;
        file.write_all(&54u32.to_le_bytes())?;
        // 40-byte BITMAPINFOHEADER
        file.write_all(&40u32.to_le_bytes())?;
        file.write_all(&(width as i32).to_le_bytes())?;
        file.write_all(&(height as i32).to_le_bytes())?;
        file.write_all(&1u16.to_le_bytes())?;
        file.write_all(&24u16.to_le_bytes())?;
        file.write_all(&0u32.to_le_bytes())?;
        file.write_all(&pixel_bytes.to_le_bytes())?;
        file.write_all(&2835u32.to_le_bytes())?;
        file.write_all(&2835u32.to_le_bytes())?;
        file.write_all(&0u32.to_le_bytes())?;
        file.write_all(&0u32.to_le_bytes())?;

        // Bottom-up 24-bit BGR scanlines (320 * 3 = 960 is already 4-byte aligned)
        let mut row = vec![0u8; row_bytes as usize];
        for y in (0..height).rev() {
            for x in 0..width {
                let px = self.pixels[(y * width + x) as usize];
                let red = (px.r() << 3) | (px.r() >> 2);
                let green = (px.g() << 2) | (px.g() >> 4);
                let blue = (px.b() << 3) | (px.b() >> 2);
                let idx = (x * 3) as usize;
                row[idx] = blue;
                row[idx + 1] = green;
                row[idx + 2] = red;
            }
            file.write_all(&row)?;
        }
        Ok(())
    }
}

impl OriginDimensions for BmpFramebuffer {
    fn size(&self) -> Size {
        Size::new(DISPLAY_WIDTH, DISPLAY_HEIGHT)
    }
}

impl DrawTarget for BmpFramebuffer {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(pt, color) in pixels {
            if pt.x >= 0 && pt.x < DISPLAY_WIDTH as i32 && pt.y >= 0 && pt.y < DISPLAY_HEIGHT as i32
            {
                let idx = (pt.y as u32 * DISPLAY_WIDTH + pt.x as u32) as usize;
                self.pixels[idx] = color;
            }
        }
        Ok(())
    }
}

fn render_mock(out_dir: &Path) -> Result<(), String> {
    let mut base = MockBase::new();
    let mut head = HeadSession::new(Version::STOCK);
    let mut radio = RadioState::new();
    let mut renderer = TftRenderer::new();
    let mut fb = BmpFramebuffer::new();

    base.set_vfo_a_hz(14_250_000);
    base.set_meter_value(165);
    base.set_busy(true);
    base.step_with_head(200, &mut head, |f| {
        radio.apply(f);
    });
    let dirty = radio.take_dirty();
    renderer.render_dirty(&mut fb, &radio, dirty).unwrap();
    let out = out_dir.join("operating.bmp");
    fb.save_bmp(&out).map_err(|e| e.to_string())?;
    println!("Wrote {} (MockBase operating screen)", out.display());
    Ok(())
}

fn render_radiosim(mut base: VirtualBase, out_dir: &Path) -> Result<(), String> {
    let mut head = HeadSession::new(Version::STOCK);
    let mut radio = RadioState::new();
    let mut renderer = TftRenderer::new();
    let mut fb = BmpFramebuffer::new();

    base.step_with_head(5_000, &mut head, |f| {
        radio.apply(f);
    })
    .map_err(|e| e.to_string())?;

    // Tune to 14.250 MHz USB with S9+ signal
    for cmd in [
        CatCommand::SetVfoA(14_250_000),
        CatCommand::SetMode(CatMode::Usb),
    ] {
        base.cat_send(cmd).map_err(|e| e.to_string())?;
        base.step_with_head(80, &mut head, |f| {
            radio.apply(f);
        })
        .map_err(|e| e.to_string())?;
    }
    base.set_meters(Meters {
        smeter_raw: 185,
        ..Meters::default()
    });
    base.step_with_head(500, &mut head, |f| {
        radio.apply(f);
    })
    .map_err(|e| e.to_string())?;
    let d = radio.take_dirty();
    renderer.render_dirty(&mut fb, &radio, d).unwrap();
    let op_path = out_dir.join("operating.bmp");
    fb.save_bmp(&op_path).map_err(|e| e.to_string())?;
    println!(
        "Wrote {} (real MAIN 01-10 operating screen)",
        op_path.display()
    );

    // Open 0x21 spectrum scope via [B] (SCP) and step several sweeps to populate waterfall
    base.set_rf_scope(true);
    head.set_key(Key::B, true);
    base.step_with_head(60, &mut head, |f| {
        radio.apply(f);
    })
    .map_err(|e| e.to_string())?;
    head.set_key(Key::B, false);
    for _ in 0..8 {
        base.step_with_head(250, &mut head, |f| {
            radio.apply(f);
        })
        .map_err(|e| e.to_string())?;
        let d = radio.take_dirty();
        renderer.render_dirty(&mut fb, &radio, d).unwrap();
    }
    let scope_path = out_dir.join("scope_waterfall.bmp");
    fb.save_bmp(&scope_path).map_err(|e| e.to_string())?;
    println!(
        "Wrote {} (real MAIN 01-10 151-bin scope + waterfall)",
        scope_path.display()
    );

    // Open 0x43 Band Select popup
    head.set_key(Key::Band, true);
    base.step_with_head(60, &mut head, |f| {
        radio.apply(f);
    })
    .map_err(|e| e.to_string())?;
    head.set_key(Key::Band, false);
    base.step_with_head(250, &mut head, |f| {
        radio.apply(f);
    })
    .map_err(|e| e.to_string())?;
    let d = radio.take_dirty();
    renderer.render_dirty(&mut fb, &radio, d).unwrap();
    let band_path = out_dir.join("band_popup.bmp");
    fb.save_bmp(&band_path).map_err(|e| e.to_string())?;
    println!(
        "Wrote {} (real MAIN 01-10 Band Select popup)",
        band_path.display()
    );

    Ok(())
}

fn main() -> ExitCode {
    let mut out_dir = PathBuf::from("dist/tft-preview");
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--out" => {
                if let Some(p) = args.next() {
                    out_dir = PathBuf::from(p);
                }
            }
            "-h" | "--help" => {
                println!(
                    "Usage: ft891-tft-preview [--out <dir>] (set FT891_MAIN_BIN for live MAIN 01-10)"
                );
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::FAILURE;
            }
        }
    }

    if let Err(e) = fs::create_dir_all(&out_dir) {
        eprintln!("failed to create {}: {e}", out_dir.display());
        return ExitCode::FAILURE;
    }

    let res = match VirtualBase::from_default_env() {
        Ok(Some(base)) => render_radiosim(base, &out_dir),
        Ok(None) => render_mock(&out_dir),
        Err(e) => Err(e.to_string()),
    };
    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}
