//! `#![no_std]` zero-allocation 320×240 color TFT renderer for custom FT-891 control heads.
//!
//! Designed for common 320×240 `Rgb565` SPI TFT modules (`ILI9341`, `ST7789`, CYD ESP32-2432S028,
//! `LilyGO`, `M5Stack`) using [`embedded_graphics::draw_target::DrawTarget`].
//!
//! Uses [`ft891_head::DirtyFlags`] to redraw **only** the bands of the display that changed
//! (top status bar, main VFO banner, segmented S/TX meter, middle viewport / 151-bin spectrum +
//! rolling 32-row waterfall, and bottom softkeys), keeping SPI bus traffic low on MCUs.

#![no_std]

use core::fmt::Write;

use embedded_graphics::mono_font::MonoTextStyle;
use embedded_graphics::mono_font::ascii::{FONT_6X10, FONT_9X15_BOLD, FONT_10X20};
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{Line, PrimitiveStyle, Rectangle};
use embedded_graphics::text::Text;
use ft891_head::{DirtyFlags, OperatingMode, RadioState, ScreenView, TxMeterScale};

/// Native target display width in pixels.
pub const DISPLAY_WIDTH: u32 = 320;
/// Native target display height in pixels.
pub const DISPLAY_HEIGHT: u32 = 240;

const WATERFALL_ROWS: usize = 32;
const SCOPE_BINS: usize = 151;

const BG: Rgb565 = Rgb565::new(2, 5, 4);
const PANEL_BG: Rgb565 = Rgb565::new(4, 9, 7);
const BORDER: Rgb565 = Rgb565::new(9, 20, 14);
const TEXT_WHITE: Rgb565 = Rgb565::WHITE;
const TEXT_MUTED: Rgb565 = Rgb565::new(16, 36, 20);
const CYAN: Rgb565 = Rgb565::new(7, 46, 30);
const BLUE_BADGE: Rgb565 = Rgb565::new(4, 24, 28);
const GREEN: Rgb565 = Rgb565::new(7, 52, 10);
const AMBER: Rgb565 = Rgb565::new(28, 46, 4);
const RED: Rgb565 = Rgb565::new(30, 12, 8);

struct FixedStr<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> FixedStr<N> {
    const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    fn push_clean_ascii(&mut self, bytes: &[u8]) {
        let mut end = bytes.len();
        while end > 0 && (bytes[end - 1] == b' ' || bytes[end - 1] == 0) {
            end -= 1;
        }
        for &b in &bytes[..end] {
            if self.len >= N {
                break;
            }
            self.buf[self.len] = if (0x20..=0x7e).contains(&b) { b } else { b' ' };
            self.len += 1;
        }
    }
}

impl<const N: usize> Write for FixedStr<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &b in s.as_bytes() {
            if self.len >= N {
                break;
            }
            self.buf[self.len] = b;
            self.len += 1;
        }
        Ok(())
    }
}

/// Maps a `0..=255` spectrum bin amplitude to an SDR waterfall color ramp (navy → cyan → yellow → red).
pub const fn waterfall_color(level: u8) -> Rgb565 {
    if level < 32 {
        Rgb565::new(1, 3 + (level >> 3), 5 + (level >> 2))
    } else if level < 112 {
        let t = level - 32; // 0..80
        Rgb565::new(2 + (t >> 4), 10 + (t >> 1), 16 + (t >> 3))
    } else if level < 192 {
        let t = level - 112; // 0..80
        Rgb565::new(8 + (t >> 2), 50 + (t >> 3), 24 - (t >> 2))
    } else {
        let t = level - 192; // 0..63
        Rgb565::new(30, 56 - (t >> 1), 4)
    }
}

/// Stateful 320×240 `Rgb565` TFT renderer with an embedded 32-row spectrum waterfall ring buffer.
pub struct TftRenderer {
    waterfall: [[u8; SCOPE_BINS]; WATERFALL_ROWS],
    wf_head: usize,
    initialized: bool,
}

impl TftRenderer {
    /// Creates a new renderer with a blank waterfall buffer.
    pub const fn new() -> Self {
        Self {
            waterfall: [[0; SCOPE_BINS]; WATERFALL_ROWS],
            wf_head: 0,
            initialized: false,
        }
    }

    /// Forces the next [`Self::render_dirty`] call to perform a full-screen repaint.
    pub fn invalidate(&mut self) {
        self.initialized = false;
    }

    /// Renders only the dirty regions of `radio` onto `target`.
    ///
    /// On the first call (or after [`Self::invalidate`]), repaints the full 320×240 display.
    pub fn render_dirty<D>(
        &mut self,
        target: &mut D,
        radio: &RadioState,
        mut dirty: DirtyFlags,
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        if !self.initialized {
            Rectangle::new(Point::zero(), Size::new(DISPLAY_WIDTH, DISPLAY_HEIGHT))
                .into_styled(PrimitiveStyle::with_fill(BG))
                .draw(target)?;
            dirty = DirtyFlags::ALL;
            self.initialized = true;
        }
        if dirty.is_empty() {
            return Ok(());
        }

        if dirty.intersects(
            DirtyFlags::LEDS
                .union(DirtyFlags::BADGES)
                .union(DirtyFlags::STARTUP),
        ) {
            draw_status_bar(target, radio)?;
        }

        if dirty.intersects(DirtyFlags::FREQ.union(DirtyFlags::MODE)) {
            draw_vfo_banner(target, radio)?;
        }

        if dirty.contains(DirtyFlags::METER) {
            draw_meter_bar(target, radio)?;
        }

        if dirty.intersects(
            DirtyFlags::SCREEN
                .union(DirtyFlags::SCOPE)
                .union(DirtyFlags::BADGES)
                .union(DirtyFlags::OVERLAYS),
        ) {
            if let ScreenView::Scope { bins, .. } = &radio.screen
                && dirty.intersects(DirtyFlags::SCOPE.union(DirtyFlags::SCREEN))
            {
                self.wf_head = (self.wf_head + WATERFALL_ROWS - 1) % WATERFALL_ROWS;
                self.waterfall[self.wf_head] = *bins;
            }
            self.draw_viewport(target, radio)?;
        }

        if dirty.contains(DirtyFlags::SOFTKEYS) {
            draw_softkeys(target, radio)?;
        }

        Ok(())
    }

    fn draw_viewport<D>(&self, target: &mut D, radio: &RadioState) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        // Middle viewport: y = 118..208 (height 90)
        Rectangle::new(Point::new(4, 118), Size::new(312, 88))
            .into_styled(
                PrimitiveStyle::with_fill(PANEL_BG)
                    .into_stroke(BORDER, 1)
                    .build_compat(),
            )
            .draw(target)?;

        match &radio.screen {
            ScreenView::Operating => draw_operating_panel(target, radio),
            ScreenView::Scope { span, bins, .. } => {
                self.draw_scope_and_waterfall(target, span.khz(), bins)
            }
            ScreenView::MenuList {
                selected_row,
                editing,
                rows,
            } => draw_menu_list(target, *selected_row, *editing, rows),
            ScreenView::FunctionGrid {
                selected_index,
                header,
                slots,
                ..
            } => draw_function_grid(target, *selected_index, header, slots),
            ScreenView::TextEdit {
                selected_row,
                editing,
                header,
                rows,
                ..
            } => draw_text_edit(target, *selected_row, *editing, header, rows),
            other => draw_special_screen(target, other),
        }
    }

    fn draw_scope_and_waterfall<D>(
        &self,
        target: &mut D,
        span_khz: u16,
        bins: &[u8; SCOPE_BINS],
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        let mut hdr = FixedStr::<32>::new();
        let _ = write!(hdr, "SCOPE +/-{} kHz (151 bins)", span_khz / 2);
        Text::new(
            hdr.as_str(),
            Point::new(10, 129),
            MonoTextStyle::new(&FONT_6X10, CYAN),
        )
        .draw(target)?;

        // Spectrum trace: x = 9..311 (2 px per bin), y = 134..168 (height 34)
        let base_y = 167i32;
        Line::new(Point::new(9, base_y), Point::new(310, base_y))
            .into_styled(PrimitiveStyle::with_stroke(BORDER, 1))
            .draw(target)?;

        for (i, &amp) in bins.iter().enumerate() {
            let x = 9 + (i as i32) * 2;
            let h = (i32::from(amp) * 32) / 255;
            if h > 0 {
                Rectangle::new(Point::new(x, base_y - h), Size::new(2, h as u32))
                    .into_styled(PrimitiveStyle::with_fill(CYAN))
                    .draw(target)?;
            }
        }

        // Rolling 32-row waterfall: y = 170..202
        for row_idx in 0..WATERFALL_ROWS {
            let ring_idx = (self.wf_head + row_idx) % WATERFALL_ROWS;
            let y = 170 + row_idx as i32;
            let row = &self.waterfall[ring_idx];
            for (i, &amp) in row.iter().enumerate() {
                let x = 9 + (i as i32) * 2;
                let col = waterfall_color(amp);
                Rectangle::new(Point::new(x, y), Size::new(2, 1))
                    .into_styled(PrimitiveStyle::with_fill(col))
                    .draw(target)?;
            }
        }
        Ok(())
    }
}

impl Default for TftRenderer {
    fn default() -> Self {
        Self::new()
    }
}

trait StyleExt {
    fn into_stroke(self, stroke_color: Rgb565, width: u32) -> StrokeBuilder;
}

struct StrokeBuilder {
    fill: Option<Rgb565>,
    stroke: Rgb565,
    width: u32,
}

impl StrokeBuilder {
    const fn build_compat(self) -> PrimitiveStyle<Rgb565> {
        let mut s = PrimitiveStyle::with_stroke(self.stroke, self.width);
        s.fill_color = self.fill;
        s
    }
}

impl StyleExt for PrimitiveStyle<Rgb565> {
    fn into_stroke(self, stroke_color: Rgb565, width: u32) -> StrokeBuilder {
        StrokeBuilder {
            fill: self.fill_color,
            stroke: stroke_color,
            width,
        }
    }
}

fn draw_pill<D>(
    target: &mut D,
    rect: Rectangle,
    bg: Rgb565,
    fg: Rgb565,
    label: &str,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    rect.into_styled(PrimitiveStyle::with_fill(bg))
        .draw(target)?;
    Text::new(
        label,
        Point::new(
            rect.top_left.x + 4,
            rect.top_left.y + (rect.size.height as i32) - 4,
        ),
        MonoTextStyle::new(&FONT_6X10, fg),
    )
    .draw(target)?;
    Ok(())
}

fn draw_status_bar<D>(target: &mut D, radio: &RadioState) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    Rectangle::new(Point::new(0, 0), Size::new(DISPLAY_WIDTH, 24))
        .into_styled(PrimitiveStyle::with_fill(PANEL_BG))
        .draw(target)?;
    Line::new(Point::new(0, 23), Point::new(319, 23))
        .into_styled(PrimitiveStyle::with_stroke(BORDER, 1))
        .draw(target)?;

    Text::new(
        "FT-891",
        Point::new(8, 16),
        MonoTextStyle::new(&FONT_9X15_BOLD, CYAN),
    )
    .draw(target)?;

    draw_pill(
        target,
        Rectangle::new(Point::new(74, 4), Size::new(28, 16)),
        if radio.leds.tx() { RED } else { BG },
        if radio.leds.tx() {
            TEXT_WHITE
        } else {
            TEXT_MUTED
        },
        "TX",
    )?;
    draw_pill(
        target,
        Rectangle::new(Point::new(106, 4), Size::new(36, 16)),
        if radio.leds.busy() { GREEN } else { BG },
        if radio.leds.busy() { BG } else { TEXT_MUTED },
        "BUSY",
    )?;
    if radio.dial_locked {
        draw_pill(
            target,
            Rectangle::new(Point::new(146, 4), Size::new(36, 16)),
            AMBER,
            BG,
            "LOCK",
        )?;
    }

    let mut vdd = FixedStr::<16>::new();
    if let Some(dv) = radio.vdd_decivolts() {
        let _ = write!(vdd, "VDD {}.{}V", dv / 10, dv % 10);
    } else {
        let _ = write!(vdd, "VDD --.-V");
    }
    Text::new(
        vdd.as_str(),
        Point::new(244, 15),
        MonoTextStyle::new(&FONT_6X10, TEXT_WHITE),
    )
    .draw(target)?;
    Ok(())
}

fn format_freq(hz: Option<u32>, out: &mut FixedStr<20>) {
    match hz {
        Some(f) => {
            let _ = write!(
                out,
                "{:>2}.{:03}.{:03}",
                f / 1_000_000,
                (f / 1_000) % 1_000,
                f % 1_000
            );
        }
        None => {
            let _ = write!(out, "--.---.---");
        }
    }
}

fn draw_vfo_banner<D>(target: &mut D, radio: &RadioState) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    Rectangle::new(Point::new(0, 24), Size::new(DISPLAY_WIDTH, 60))
        .into_styled(PrimitiveStyle::with_fill(BG))
        .draw(target)?;

    let mut main_f = FixedStr::<20>::new();
    format_freq(radio.main_freq_hz, &mut main_f);
    Text::new(
        main_f.as_str(),
        Point::new(10, 56),
        MonoTextStyle::new(&FONT_10X20, TEXT_WHITE),
    )
    .draw(target)?;
    Text::new(
        "MHz",
        Point::new(116, 56),
        MonoTextStyle::new(&FONT_6X10, TEXT_MUTED),
    )
    .draw(target)?;

    let mode = radio.main_mode.map_or("---", OperatingMode::label);
    Rectangle::new(Point::new(258, 34), Size::new(52, 24))
        .into_styled(PrimitiveStyle::with_fill(BLUE_BADGE))
        .draw(target)?;
    Text::new(
        mode,
        Point::new(270, 51),
        MonoTextStyle::new(&FONT_9X15_BOLD, TEXT_WHITE),
    )
    .draw(target)?;

    let mut sub = FixedStr::<28>::new();
    let _ = write!(sub, "SUB ");
    let mut sub_f = FixedStr::<20>::new();
    format_freq(radio.sub_freq_hz, &mut sub_f);
    let _ = write!(sub, "{} MHz", sub_f.as_str());
    Text::new(
        sub.as_str(),
        Point::new(10, 76),
        MonoTextStyle::new(&FONT_6X10, TEXT_MUTED),
    )
    .draw(target)?;
    Ok(())
}

fn draw_meter_bar<D>(target: &mut D, radio: &RadioState) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    Rectangle::new(Point::new(0, 84), Size::new(DISPLAY_WIDTH, 32))
        .into_styled(PrimitiveStyle::with_fill(BG))
        .draw(target)?;

    let tag = if radio.meter_mode.is_tx {
        match radio.meter_mode.tx_scale {
            TxMeterScale::Po => "PO",
            TxMeterScale::Alc => "ALC",
            TxMeterScale::Swr => "SWR",
            TxMeterScale::Comp => "CMP",
            TxMeterScale::Id => "ID",
            TxMeterScale::Other(_) => "TX",
        }
    } else {
        "S"
    };
    Text::new(
        tag,
        Point::new(8, 102),
        MonoTextStyle::new(&FONT_6X10, if radio.meter_mode.is_tx { RED } else { GREEN }),
    )
    .draw(target)?;

    let segments = 36u32;
    let filled = (u32::from(radio.meter_value) * segments) / 255;
    for i in 0..segments {
        let x = 34 + (i as i32) * 7;
        let col = if i < filled {
            if radio.meter_mode.is_tx || i >= 24 {
                RED
            } else if i >= 18 {
                AMBER
            } else {
                GREEN
            }
        } else {
            PANEL_BG
        };
        Rectangle::new(Point::new(x, 90), Size::new(5, 14))
            .into_styled(PrimitiveStyle::with_fill(col))
            .draw(target)?;
    }

    Text::new(
        "1   3   5   7   9  +20  +40  +60",
        Point::new(34, 114),
        MonoTextStyle::new(&FONT_6X10, TEXT_MUTED),
    )
    .draw(target)?;
    Ok(())
}

fn draw_operating_panel<D>(target: &mut D, radio: &RadioState) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    for (i, badge) in radio.left_badges.iter().enumerate() {
        if badge.visible() {
            let mut s = FixedStr::<4>::new();
            s.push_clean_ascii(&badge.text);
            if !s.as_str().is_empty() {
                draw_pill(
                    target,
                    Rectangle::new(Point::new(10, 124 + (i as i32) * 16), Size::new(32, 14)),
                    if badge.inverted() { CYAN } else { BG },
                    if badge.inverted() { BG } else { TEXT_WHITE },
                    s.as_str(),
                )?;
            }
        }
    }
    for (i, badge) in radio.right_badges.iter().enumerate() {
        if badge.visible() {
            let mut s = FixedStr::<4>::new();
            s.push_clean_ascii(&badge.text);
            if !s.as_str().is_empty() {
                draw_pill(
                    target,
                    Rectangle::new(Point::new(276, 124 + (i as i32) * 16), Size::new(32, 14)),
                    if badge.inverted() { AMBER } else { BG },
                    if badge.inverted() { BG } else { TEXT_WHITE },
                    s.as_str(),
                )?;
            }
        }
    }

    if radio.overlays.center_toast() {
        Rectangle::new(Point::new(66, 138), Size::new(188, 44))
            .into_styled(
                PrimitiveStyle::with_fill(BG)
                    .into_stroke(AMBER, 1)
                    .build_compat(),
            )
            .draw(target)?;
        let mut l1 = FixedStr::<16>::new();
        l1.push_clean_ascii(&radio.toast_center[0]);
        let mut l2 = FixedStr::<16>::new();
        l2.push_clean_ascii(&radio.toast_center[1]);
        Text::new(
            l1.as_str(),
            Point::new(76, 156),
            MonoTextStyle::new(&FONT_9X15_BOLD, AMBER),
        )
        .draw(target)?;
        Text::new(
            l2.as_str(),
            Point::new(76, 174),
            MonoTextStyle::new(&FONT_9X15_BOLD, TEXT_WHITE),
        )
        .draw(target)?;
    } else if let Some(dsp) = radio.dsp_popup {
        let mut line = FixedStr::<32>::new();
        let _ = write!(line, "{dsp:?}");
        Text::new(
            line.as_str(),
            Point::new(68, 164),
            MonoTextStyle::new(&FONT_9X15_BOLD, CYAN),
        )
        .draw(target)?;
    } else {
        Text::new(
            "Press [B] SCP for live spectrum",
            Point::new(68, 164),
            MonoTextStyle::new(&FONT_6X10, TEXT_MUTED),
        )
        .draw(target)?;
    }
    Ok(())
}

fn draw_menu_list<D>(
    target: &mut D,
    selected_row: usize,
    editing: bool,
    rows: &[ft891_head::MenuRowBuf; 4],
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let hdr = if editing {
        "MENU (EDIT)"
    } else {
        "MENU (BROWSE)"
    };
    Text::new(
        hdr,
        Point::new(10, 130),
        MonoTextStyle::new(&FONT_6X10, AMBER),
    )
    .draw(target)?;
    for (i, row) in rows.iter().enumerate() {
        let y = 144 + (i as i32) * 16;
        if i == selected_row {
            Rectangle::new(Point::new(8, y - 10), Size::new(304, 14))
                .into_styled(PrimitiveStyle::with_fill(BLUE_BADGE))
                .draw(target)?;
        }
        let mut line = FixedStr::<48>::new();
        line.push_clean_ascii(&row.number);
        let _ = write!(line, " ");
        line.push_clean_ascii(&row.title);
        let _ = write!(line, " : ");
        line.push_clean_ascii(&row.value);
        Text::new(
            line.as_str(),
            Point::new(12, y),
            MonoTextStyle::new(
                &FONT_6X10,
                if i == selected_row {
                    TEXT_WHITE
                } else {
                    TEXT_MUTED
                },
            ),
        )
        .draw(target)?;
    }
    Ok(())
}

fn draw_function_grid<D>(
    target: &mut D,
    selected: u8,
    header: &[u8; 16],
    slots: &[ft891_head::GridSlot; 15],
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut hdr = FixedStr::<20>::new();
    hdr.push_clean_ascii(header);
    Text::new(
        hdr.as_str(),
        Point::new(10, 130),
        MonoTextStyle::new(&FONT_6X10, CYAN),
    )
    .draw(target)?;
    for (i, slot) in slots.iter().enumerate().take(12) {
        if slot.is_empty() {
            continue;
        }
        let col = (i % 4) as i32;
        let row = (i / 4) as i32;
        let x = 10 + col * 76;
        let y = 136 + row * 22;
        let active = i == usize::from(selected) || slot.inverted();
        draw_pill(
            target,
            Rectangle::new(Point::new(x, y), Size::new(70, 18)),
            if active { CYAN } else { BG },
            if active { BG } else { TEXT_WHITE },
            slot.as_str().unwrap_or("?"),
        )?;
    }
    Ok(())
}

fn draw_text_edit<D>(
    target: &mut D,
    selected_row: usize,
    editing: bool,
    header: &[u8; 26],
    rows: &[[u8; 50]; 3],
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut hdr = FixedStr::<32>::new();
    let _ = write!(hdr, "{}: ", if editing { "EDIT" } else { "LIST" });
    hdr.push_clean_ascii(header);
    Text::new(
        hdr.as_str(),
        Point::new(10, 130),
        MonoTextStyle::new(&FONT_6X10, AMBER),
    )
    .draw(target)?;
    for (i, row) in rows.iter().enumerate() {
        let y = 148 + (i as i32) * 18;
        if i == selected_row {
            Rectangle::new(Point::new(8, y - 10), Size::new(304, 15))
                .into_styled(PrimitiveStyle::with_fill(BLUE_BADGE))
                .draw(target)?;
        }
        let mut s = FixedStr::<44>::new();
        s.push_clean_ascii(&row[..44]);
        Text::new(
            s.as_str(),
            Point::new(12, y),
            MonoTextStyle::new(&FONT_6X10, TEXT_WHITE),
        )
        .draw(target)?;
    }
    Ok(())
}

fn draw_special_screen<D>(target: &mut D, screen: &ScreenView) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let label = match screen {
        ScreenView::VersionInfo { .. } => "VERSION INFO",
        ScreenView::ServiceAdj { .. } => "SERVICE ALIGNMENT ADJ",
        ScreenView::TestMode(true) => "LCD TEST: ALL WHITE",
        ScreenView::TestMode(false) => "LCD TEST: ALL BLACK",
        ScreenView::WriteMode => "FIRMWARE WRITE MODE",
        ScreenView::DspWriteMode { .. } => "DSP WRITE MODE",
        _ => "",
    };
    Text::new(
        label,
        Point::new(40, 166),
        MonoTextStyle::new(&FONT_9X15_BOLD, AMBER),
    )
    .draw(target)?;
    Ok(())
}

fn draw_softkeys<D>(target: &mut D, radio: &RadioState) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    Rectangle::new(Point::new(0, 210), Size::new(DISPLAY_WIDTH, 30))
        .into_styled(PrimitiveStyle::with_fill(BG))
        .draw(target)?;
    for (i, sk) in radio.softkeys.iter().enumerate() {
        let x = 6 + (i as i32) * 78;
        let bg = if sk.inverted() { CYAN } else { PANEL_BG };
        let fg = if sk.inverted() { BG } else { TEXT_WHITE };
        Rectangle::new(Point::new(x, 212), Size::new(72, 24))
            .into_styled(
                PrimitiveStyle::with_fill(bg)
                    .into_stroke(BORDER, 1)
                    .build_compat(),
            )
            .draw(target)?;
        let mut lbl = FixedStr::<10>::new();
        let key_ch = ["A", "B", "C", "D"][i];
        let text = if sk.is_empty() {
            "---"
        } else {
            sk.as_str().unwrap_or("?")
        };
        let _ = write!(lbl, "{key_ch}:{text}");
        Text::new(
            lbl.as_str(),
            Point::new(x + 8, 228),
            MonoTextStyle::new(&FONT_6X10, fg),
        )
        .draw(target)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use core::convert::Infallible;

    use super::*;
    use ft891_head::{HeadSession, MockBase, Version};

    struct CountingTarget {
        min_y: i32,
        max_y: i32,
        pixels: usize,
    }

    impl CountingTarget {
        fn new() -> Self {
            Self {
                min_y: i32::MAX,
                max_y: i32::MIN,
                pixels: 0,
            }
        }

        fn reset(&mut self) {
            self.min_y = i32::MAX;
            self.max_y = i32::MIN;
            self.pixels = 0;
        }
    }

    impl OriginDimensions for CountingTarget {
        fn size(&self) -> Size {
            Size::new(DISPLAY_WIDTH, DISPLAY_HEIGHT)
        }
    }

    impl DrawTarget for CountingTarget {
        type Color = Rgb565;
        type Error = Infallible;

        fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
        where
            I: IntoIterator<Item = Pixel<Self::Color>>,
        {
            for Pixel(pt, _) in pixels {
                if pt.x >= 0
                    && pt.x < DISPLAY_WIDTH as i32
                    && pt.y >= 0
                    && pt.y < DISPLAY_HEIGHT as i32
                {
                    self.min_y = self.min_y.min(pt.y);
                    self.max_y = self.max_y.max(pt.y);
                    self.pixels += 1;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn partial_meter_redraw_only_touches_meter_band() {
        let mut base = MockBase::new();
        let mut head = HeadSession::new(Version::STOCK);
        let mut radio = RadioState::new();
        let mut renderer = TftRenderer::new();
        let mut fb = CountingTarget::new();

        base.step_with_head(200, &mut head, |f| {
            radio.apply(f);
        });
        let initial = radio.take_dirty();
        renderer.render_dirty(&mut fb, &radio, initial).unwrap();
        assert!(fb.pixels > 50_000, "initial paint should cover full screen");

        // Meter-only change must NOT redraw top status bar (y < 84) or viewport (y >= 118)
        fb.reset();
        base.set_meter_value(180);
        base.step_with_head(100, &mut head, |f| {
            radio.apply(f);
        });
        let dirty = radio.take_dirty();
        assert_eq!(dirty, DirtyFlags::METER);
        renderer.render_dirty(&mut fb, &radio, dirty).unwrap();
        assert!(fb.pixels > 0);
        assert!(
            fb.min_y >= 84,
            "unexpected draw above meter band: {}",
            fb.min_y
        );
        assert!(
            fb.max_y < 118,
            "unexpected draw below meter band: {}",
            fb.max_y
        );
    }
}
