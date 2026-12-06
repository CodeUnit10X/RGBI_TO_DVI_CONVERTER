//! On screen display overlay
//!
//! A fixed box of 384 x 96 captured pixels (shown as 384 x 192 on screen),
//! stored in the capture's 4-bit nibble format. Core 0 draws into it; core 1
//! substitutes its words for the matching source words while converting each
//! line, so the overlay adds no conversion work. Characters are 8 x 8 font
//! pixels drawn 2 dots wide, i.e. 16 x 16 output pixels like 40-column text.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// Left edge of the box in capture words (8 dots each): dot 128.
pub const OV_X_WORD: usize = 16;
/// Box width in words: 384 dots.
pub const OV_WORDS: usize = 48;
/// Text grid: 24 columns x 10 rows (title, 8 rows of items or info, help
/// line). Each row is 8 captured lines; each column 16 dots.
pub const COLS: usize = 24;
pub const ROWS: usize = 10;
/// Box height in captured lines: the text rows plus a 4-line bottom margin
/// (232 output lines).
pub const OV_LINES: usize = ROWS * 8 + 4;
/// First captured line of the box (centred in 240).
pub const OV_Y: usize = (240 - OV_LINES) / 2;

static ON: AtomicBool = AtomicBool::new(false);
/// Captured lines of the box shown, from the top: all of it for the menu,
/// just the title row for a banner.
static SHOWN: AtomicUsize = AtomicUsize::new(OV_LINES);

struct Buf(UnsafeCell<[[u32; OV_WORDS]; OV_LINES]>);
// Safety: core 0 writes, core 1 reads. A frame drawn mid-update may briefly
// show a half-updated character, which is harmless.
unsafe impl Sync for Buf {}
static BUF: Buf = Buf(UnsafeCell::new([[0; OV_WORDS]; OV_LINES]));

#[inline(always)]
pub fn is_on() -> bool {
    ON.load(Ordering::Acquire)
}

pub fn show(on: bool) {
    SHOWN.store(OV_LINES, Ordering::Relaxed);
    ON.store(on, Ordering::Release);
}

/// Show only row 0 (a one-line notice drawn there).
pub fn show_banner() {
    SHOWN.store(8, Ordering::Relaxed);
    ON.store(true, Ordering::Release);
}

#[inline(always)]
pub fn shown_lines() -> usize {
    SHOWN.load(Ordering::Relaxed)
}

/// Pointer to overlay row `line` (0..OV_LINES), for core 1.
#[inline(always)]
pub fn row_ptr(line: usize) -> *const u32 {
    unsafe { (BUF.0.get() as *const [u32; OV_WORDS]).add(line) as *const u32 }
}

/// Capture nibble (bit0=R bit1=G bit2=B bit3=I) for a CGA colour index.
pub const fn raw(c: u8) -> u8 {
    ((c >> 2) & 1) | (((c >> 1) & 1) << 1) | ((c & 1) << 2) | (c & 8)
}

/// Draw one character. `fg` and `bg` are CGA colour indices.
pub fn put_char(col: usize, row: usize, ch: u8, fg: u8, bg: u8) {
    let glyph = font8x8::legacy::BASIC_LEGACY
        .get(ch as usize)
        .copied()
        .unwrap_or([0; 8]);
    put_glyph(col, row, glyph, fg, bg);
}

/// Draw an 8 x 8 glyph (font8x8 layout: one byte per line, bit 0 leftmost)
/// in a character cell. `fg` and `bg` are CGA colour indices.
pub fn put_glyph(col: usize, row: usize, glyph: [u8; 8], fg: u8, bg: u8) {
    if col >= COLS || row >= ROWS {
        return;
    }
    let (f, b) = (raw(fg) as u32, raw(bg) as u32);
    let buf = unsafe { &mut *BUF.0.get() };
    for (r, bits) in glyph.iter().enumerate() {
        let line = row * 8 + r;
        // 8 font pixels -> 16 dots -> 2 words of 8 dots.
        for half in 0..2 {
            let mut w = 0u32;
            for p in 0..4 {
                let px = half * 4 + p; // bit 0 is the leftmost font pixel
                let c = if bits & (1 << px) != 0 { f } else { b };
                w |= (c | (c << 4)) << (p * 8); // one font pixel = two dots
            }
            buf[line][col * 2 + half] = w;
        }
    }
}

/// Fill a rectangle in box coordinates: dots across (0..COLS*16), captured
/// lines down (0..ROWS*8). Clipped to the box. `c` is a CGA colour index.
pub fn fill(x: usize, y: usize, w: usize, h: usize, c: u8) {
    let n = raw(c) as u32;
    let buf = unsafe { &mut *BUF.0.get() };
    for line in y..(y + h).min(OV_LINES) {
        for d in x..(x + w).min(OV_WORDS * 8) {
            // 8 dots per word, leftmost dot in the low nibble.
            let (word, shift) = (d / 8, (d % 8) * 4);
            let w = &mut buf[line][word];
            *w = (*w & !(0xF << shift)) | (n << shift);
        }
    }
}

/// Draw a string; characters past the right edge are dropped.
pub fn text(col: usize, row: usize, s: &str, fg: u8, bg: u8) {
    for (i, ch) in s.bytes().enumerate() {
        put_char(col + i, row, ch, fg, bg);
    }
}

/// Fill a text row with the background colour.
pub fn clear_row(row: usize, bg: u8) {
    for c in 0..COLS {
        put_char(c, row, b' ', bg, bg);
    }
}