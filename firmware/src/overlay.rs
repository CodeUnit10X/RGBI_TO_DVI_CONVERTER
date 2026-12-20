//! On-screen display: a Turbo Vision style window (blue, white double frame,
//! black drop shadow), drawn by core 0 into a fixed box of 432 x 96 captured
//! dots (432 x 192 on screen) in the capture's 4-bit nibble format.
//!
//! Core 1 substitutes the box's words for the source's while converting each
//! line, so the overlay adds no conversion work. Each line of the box has an
//! opaque range of words (`opaque_words`); outside it the picture shows
//! through, which lets the shadow sit offset from the window as it did in
//! DOS programs.
//!
//! Text is the 8 x 8 font drawn 2 dots wide (16 x 16 output pixels, like
//! 40-column text) on a grid of COLS x ROWS cells inside the window: row 0 is
//! the title in the top frame, rows 1 to ROWS - 2 the body, ROWS - 1 the help
//! line above the bottom frame.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicUsize, Ordering};

use crate::capture::{LINES, WORDS_PER_LINE};

/// Box width in capture words (8 dots each): the window and its shadow.
pub const OV_WORDS: usize = (WIN_W + SHADOW_X) / 8;
/// Left edge of the box in capture words, centered.
pub const OV_X_WORD: usize = (WORDS_PER_LINE - OV_WORDS) / 2;
/// Box height in captured lines: the window and its shadow.
pub const OV_LINES: usize = WIN_H + SHADOW_Y;
/// First captured line of the box, centered.
pub const OV_Y: usize = (LINES - OV_LINES) / 2;

/// Text grid: 24 columns x 10 rows.
pub const COLS: usize = 24;
pub const ROWS: usize = 10;

/// The menu window, in dots and captured lines (each shown on 2 output rows).
const WIN_W: usize = 416;
const WIN_H: usize = 92;
/// The shadow's offset: right by 16 dots (2 words, so the corner beside it
/// can be left transparent) and down by 4 lines.
const SHADOW_X: usize = 16;
const SHADOW_Y: usize = 4;
/// A banner's window height: one line of text between the frames.
const BANNER_H: usize = 20;
/// Where the text grid starts inside a window.
const TEXT_X: usize = 16;

const _: () = assert!(WIN_W % 8 == 0 && SHADOW_X % 8 == 0);
const _: () = assert!(OV_X_WORD + OV_WORDS <= WORDS_PER_LINE);
// The grid stays inside the inner frame line (2 dots wide, 10 dots in).
const _: () = assert!(TEXT_X + COLS * 16 <= WIN_W - 12);

// Colors (CGA indices).
const WIN_BG: u8 = 1; // blue
const FRAME: u8 = 15; // white
const SHADOW: u8 = 0; // black
const TITLE: u8 = 15;
const CLOSE: u8 = 10; // the close box's light green square

static ON: AtomicBool = AtomicBool::new(false);
/// Captured lines of the box shown, from the top: all of it for the menu,
/// the banner window for a banner.
static SHOWN: AtomicUsize = AtomicUsize::new(OV_LINES);
/// What the box holds: 0 nothing yet, BANNER a banner, else a hash of the
/// menu window's title. The menu window is only redrawn in full when this
/// changes, so a refresh doesn't blank it for a frame.
static DRAWN: AtomicU32 = AtomicU32::new(0);
const BANNER: u32 = 1;

struct Buf(UnsafeCell<[[u32; OV_WORDS]; OV_LINES]>);
// Safety: core 0 writes, core 1 reads. A frame drawn mid-update may briefly
// show a half-updated character, which is harmless.
unsafe impl Sync for Buf {}
static BUF: Buf = Buf(UnsafeCell::new([[0; OV_WORDS]; OV_LINES]));

/// Each line's opaque words, relative to the box: `lo | hi << 8`.
static SPAN: [AtomicU16; OV_LINES] = [const { AtomicU16::new(0) }; OV_LINES];

#[inline(always)]
pub fn is_on() -> bool {
    ON.load(Ordering::Acquire)
}

/// Show the whole box (the menu window), or hide it.
pub fn show(on: bool) {
    SHOWN.store(OV_LINES, Ordering::Relaxed);
    ON.store(on, Ordering::Release);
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

/// The capture words of a line (absolute, `lo..hi`) where box line `line`
/// replaces the picture. Empty where the line is all transparent.
#[inline(always)]
pub fn opaque_words(line: usize) -> (usize, usize) {
    let s = SPAN[line].load(Ordering::Relaxed) as usize;
    (OV_X_WORD + (s & 0xFF), OV_X_WORD + (s >> 8))
}

/// Capture nibble (bit0=R bit1=G bit2=B bit3=I) for a CGA color index.
pub const fn raw(c: u8) -> u8 {
    ((c >> 2) & 1) | (((c >> 1) & 1) << 1) | ((c & 1) << 2) | (c & 8)
}

/// Fill a rectangle in box coordinates: dots across, captured lines down.
/// Clipped to the box. `c` is a CGA color index.
///
/// Drawing runs on core 0 between executor polls, and EGA 350's capture
/// must be re-armed within ~0.7 ms of each frame's end, so whole words are
/// stored at once and only the ragged edges go dot by dot.
pub fn fill(x: usize, y: usize, w: usize, h: usize, c: u8) {
    let n = raw(c) as u32;
    let all = n * 0x1111_1111;
    let buf = unsafe { &mut *BUF.0.get() };
    let end = (x + w).min(OV_WORDS * 8);
    for line in y..(y + h).min(OV_LINES) {
        let row = &mut buf[line];
        let mut d = x;
        while d < end {
            if d % 8 == 0 && d + 8 <= end {
                row[d / 8] = all;
                d += 8;
            } else {
                // 8 dots per word, leftmost dot in the low nibble.
                let shift = (d % 8) * 4;
                let w = &mut row[d / 8];
                *w = (*w & !(0xF << shift)) | (n << shift);
                d += 1;
            }
        }
    }
}

/// Draw an 8 x 8 glyph (font8x8 layout: one byte per line, bit 0 leftmost)
/// at dot `x`, line `y`, each font pixel 2 dots wide. With `bg` None only the
/// glyph's own pixels are drawn.
fn glyph_at(x: usize, y: usize, glyph: [u8; 8], fg: u8, bg: Option<u8>) {
    // Every glyph the menu draws starts on a word: write its 16 dots as two
    // whole words per line (see `fill` for why speed matters).
    if let Some(bg) = bg {
        if x % 8 == 0 && x / 8 + 2 <= OV_WORDS {
            let (f, b) = (raw(fg) as u32, raw(bg) as u32);
            let buf = unsafe { &mut *BUF.0.get() };
            for (r, bits) in glyph.iter().enumerate() {
                let Some(row) = buf.get_mut(y + r) else { break };
                for half in 0..2 {
                    let mut w = 0u32;
                    for p in 0..4 {
                        // One font pixel = two dots; bit 0 is leftmost.
                        let c = if bits & (1 << (half * 4 + p)) != 0 { f } else { b };
                        w |= (c | (c << 4)) << (p * 8);
                    }
                    row[x / 8 + half] = w;
                }
            }
            return;
        }
    }
    for (r, bits) in glyph.iter().enumerate() {
        for p in 0..8 {
            let c = if bits & (1 << p) != 0 { Some(fg) } else { bg };
            if let Some(c) = c {
                fill(x + 2 * p, y + r, 2, 1, c);
            }
        }
    }
}

fn glyph_of(ch: u8) -> [u8; 8] {
    font8x8::legacy::BASIC_LEGACY.get(ch as usize).copied().unwrap_or([0; 8])
}

fn text_at(x: usize, y: usize, s: &[u8], fg: u8, bg: Option<u8>) {
    for (i, &ch) in s.iter().enumerate() {
        glyph_at(x + 16 * i, y, glyph_of(ch), fg, bg);
    }
}

/// Left dot of grid column `col` in the menu window.
pub const fn cell_x(col: usize) -> usize {
    TEXT_X + col * 16
}

/// Top line of grid row `row` in the menu window: the title on the top frame,
/// the body rows below it, the help row just above the bottom frame.
pub const fn row_y(row: usize) -> usize {
    if row + 1 == ROWS { WIN_H - 13 } else { 2 + row * 8 }
}

/// Draw one character in a grid cell. `fg` and `bg` are CGA color indices.
pub fn put_char(col: usize, row: usize, ch: u8, fg: u8, bg: u8) {
    put_glyph(col, row, glyph_of(ch), fg, bg);
}

/// Draw an 8 x 8 glyph in a grid cell.
pub fn put_glyph(col: usize, row: usize, glyph: [u8; 8], fg: u8, bg: u8) {
    if col < COLS && row < ROWS {
        glyph_at(cell_x(col), row_y(row), glyph, fg, Some(bg));
    }
}

/// Draw a string in the grid; characters past the right edge are dropped.
pub fn text(col: usize, row: usize, s: &str, fg: u8, bg: u8) {
    for (i, ch) in s.bytes().enumerate() {
        put_char(col + i, row, ch, fg, bg);
    }
}

/// Fill a grid row with the background color.
pub fn clear_row(row: usize, bg: u8) {
    if row < ROWS {
        fill(cell_x(0), row_y(row), COLS * 16, 8, bg);
    }
}

/// Draw an empty window at dot `x` (a whole word), `w` dots wide (whole
/// words) and `h` lines high, with its shadow, and make exactly that opaque.
fn window(x: usize, w: usize, h: usize) {
    let (lo, hi, sh) = (x / 8, (x + w) / 8, SHADOW_X / 8);
    for (line, span) in SPAN.iter().enumerate() {
        let (a, b) = if line < SHADOW_Y {
            (lo, hi) // the corner right of the window shows the picture
        } else if line < h {
            (lo, hi + sh)
        } else if line < h + SHADOW_Y {
            (lo + sh, hi + sh) // and so does the corner below it
        } else {
            (0, 0)
        };
        span.store((a | b << 8) as u16, Ordering::Relaxed);
    }
    fill(x, 0, w, h, WIN_BG);
    fill(x + w, SHADOW_Y, SHADOW_X, h - SHADOW_Y, SHADOW);
    fill(x + SHADOW_X, h, w, SHADOW_Y, SHADOW);
    // Double frame: two lines, each 1 captured line tall across and 2 dots
    // wide down (both 2 output pixels).
    for o in [2, 5] {
        fill(x + 2 * o, o - 1, w - 4 * o, 1, FRAME);
        fill(x + 2 * o, h - o, w - 4 * o, 1, FRAME);
        fill(x + 2 * o, o - 1, 2, h - 2 * o + 2, FRAME);
        fill(x + w - 2 - 2 * o, o - 1, 2, h - 2 * o + 2, FRAME);
    }
}

/// FNV-1a, to tell one window title from another (see DRAWN).
fn hash(s: &[u8]) -> u32 {
    let h = s.iter().fold(0x811C_9DC5u32, |h, &b| (h ^ b as u32).wrapping_mul(0x0100_0193));
    h.max(BANNER + 1)
}

/// Make the box the menu window titled `title` (up to COLS - 2 characters,
/// centered in the top frame). Draws it in full only if the box holds
/// something else; the caller then redraws every row.
pub fn menu_window(title: &str) {
    let t = &title.as_bytes()[..title.len().min(COLS - 2)];
    let id = hash(t);
    if DRAWN.load(Ordering::Relaxed) == id {
        return;
    }
    window(0, WIN_W, WIN_H);
    let tw = (t.len() + 2) * 16;
    let tx = (WIN_W - tw) / 2;
    glyph_at(tx, 0, glyph_of(b' '), TITLE, Some(WIN_BG));
    text_at(tx + 16, 0, t, TITLE, Some(WIN_BG));
    glyph_at(tx + tw - 16, 0, glyph_of(b' '), TITLE, Some(WIN_BG));
    // The close box [■], where there is room left of the title.
    if tx >= 88 {
        text_at(24, 0, b"[ ]", FRAME, Some(WIN_BG));
        fill(42, 2, 12, 4, CLOSE);
    }
    DRAWN.store(id, Ordering::Relaxed);
}

/// A one-line notice in its own small window, shown on its own (menu
/// closed). Up to COLS - 2 characters.
pub fn banner(msg: &str) {
    let t = &msg.as_bytes()[..msg.len().min(COLS - 2)];
    // 32 dots each side of the text, centered on the menu window.
    let w = t.len() * 16 + 64;
    let x = (WIN_W - w) / 2;
    window(x, w, BANNER_H);
    text_at(x + 32, 6, t, TITLE, Some(WIN_BG));
    DRAWN.store(BANNER, Ordering::Relaxed);
    SHOWN.store(BANNER_H + SHADOW_Y, Ordering::Relaxed);
    ON.store(true, Ordering::Release);
}
