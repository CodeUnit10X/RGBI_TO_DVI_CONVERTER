//! DVI/HDMI output via the RP2350 HSTX block, genlocked to the capture.
//!
//! 640 x 480, 801 x 525 total, at the same 25.2 MHz / 59.925 Hz pixel
//! clock for every profile including EGA-350 - a lower, EGA-matched pixel
//! clock was tried and ruled out (see profile.rs's EGA entry): isolated on
//! a second RP2350 board, any clk_hstx target under roughly 100 MHz gave
//! "no signal" on three different monitors/rigs, regardless of PLL
//! divider recipe or correctly-recomputed vertical timing, pointing at the
//! resulting ~20 MHz-or-lower pixel clock being below what HDMI/DVI
//! receivers commonly accept at all (not a PLL defect or a fussy
//! monitor). Every RGBI4 profile's 240 captured lines are shown twice
//! (4-bit RGBI through a palette table); EGA-350's 350 real lines are shown
//! once each, letterboxed (6-bit through two palette tables), from the
//! newest *complete* frame rather than the live one - see EGA_TUNING.
//!
//! Genlock: once per output frame, just before the active picture, core 1
//! reads how far the capture DMA has written into the frame it's filling.
//! That is the phase of the Tandy relative to the HDMI output. The pixel
//! clock never changes; instead:
//!   * fine: the 33 back-porch lines vary by +/-4 pixels each (PI control,
//!     +/-132 px per frame), which absorbs the 59.925 vs 59.923 Hz difference
//!     and crystal tolerances;
//!   * coarse (error > 2 rows): the back porch grows or shrinks by up to 1
//!     whole line per frame to pull the phase in quickly.
//! Once locked, rows are read straight from the frame being captured, about
//! 2.5 rows (~160 us) behind the capture. Unlocked, the last complete frame
//! is shown, as before. (EGA-350 differs: see EGA_TUNING.)
//!
//! Runs on core 1 as a polling loop: DMA channels 10/11 ping-pong items into
//! the HSTX FIFO. Every item lasts at least one output line.
//!
//! Pinout (Pico DVI Sock / PiCowbell HSTX):
//!   GP12 D0+  GP13 D0-   (blue)
//!   GP14 CK+  GP15 CK-   (clock)
//!   GP16 D2+  GP17 D2-   (red)
//!   GP18 D1+  GP19 D1-   (green)

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering};

use embassy_rp::pac;
use embassy_rp::pac::DMA;
use embassy_rp::pac::dma::regs::{ChTransCount, ChanAbort, CtrlTrig};
use embassy_time::Instant;

use crate::capture::{
    to_cga, CAPTURE_DMA_CH, CONSUMER_HDMI, FRAMES, LINES, WIDTH, WORDS_PER_LINE,
};
use crate::overlay::{self, OV_WORDS, OV_X_WORD, OV_Y};
use crate::profile::{self, Palette};

/// 0 = not started, 1 = entered run(), 2 = clock and reset done,
/// 3 = HSTX configured, 4 = pins set, 5 = DMA started (running).
pub static STAGE: AtomicU32 = AtomicU32::new(0);
/// Output frames sent (~60 per second).
pub static OUT_FRAMES: AtomicU32 = AtomicU32::new(0);
/// Reloads that came too late. Should stay at 0.
pub static LATE: AtomicU32 = AtomicU32::new(0);
/// Times the output pipeline was rebuilt after it ran out of step (frames far
/// shorter than 16.7 ms). Should stay at 0.
pub static RECOVERIES: AtomicU32 = AtomicU32::new(0);
/// First late reload since the last read it: bit 31 set, then
/// source (bits 28-29: 0 black, 1 frame, 2 live), phase (bits 24-25: 0 front
/// porch, 1 sync, 2 back porch, 3 active) and line index (bits 0-15).
pub static FIRST_LATE: AtomicU32 = AtomicU32::new(0);
/// Last step reached inside restart_output (10..16), or 100 after the output
/// loop timed out waiting for a DMA channel. For debugging a stuck output.
pub static DBG: AtomicU32 = AtomicU32::new(0);
/// Times a DMA abort did not complete during a rebuild (should stay 0).
pub static ABORT_FAIL: AtomicU32 = AtomicU32::new(0);

/// 1 while showing black because no new frames are arriving.
pub static NO_SIGNAL: AtomicU32 = AtomicU32::new(0);
/// 1 while genlocked and reading rows straight from the frame being captured.
pub static LOCKED: AtomicU32 = AtomicU32::new(0);
/// Last phase error in capture words (80 words = 1 row = 63.7 us);
/// positive = capture ahead of target.
pub static PHASE_ERR: AtomicI32 = AtomicI32::new(0);
/// Correction applied to the next frame: pixels (fine) or, in coarse mode,
/// whole lines x 1000.
pub static ADJUST: AtomicI32 = AtomicI32::new(0);
/// Lines where a live row wasn't captured in time (filled from the previous
/// frame instead). Should stay at 0 while locked.
pub static UNDERRUN: AtomicU32 = AtomicU32::new(0);

/// Genlock on/off (the menu's "Low latency"). Off: the last complete frame is
/// shown and the output timing never changes, which suits sources whose frame
/// rate is not within about 0.2% of the 59.925 Hz output (C128).
pub static GENLOCK: AtomicBool = AtomicBool::new(true);
/// Flash writes (save slots) stall everything executing from flash, so core 0
/// raises FLASH_PAUSE and waits for FLASH_PAUSED; core 1 then spins in RAM
/// until FLASH_PAUSE drops and rebuilds the output.
pub static FLASH_PAUSE: AtomicBool = AtomicBool::new(false);
pub static FLASH_PAUSED: AtomicBool = AtomicBool::new(false);
/// Live profile family switch (actions.rs): core 0 raises HOLD and waits
/// for HELD. Core 1 then, from its next frame start, shows black on nominal
/// timing and leaves the frame store and the capture DMA alone, so core 0
/// can change clk_sys, the profile and the frame store's layout. When HOLD
/// drops, core 1 takes up the active profile's layout (LUTs and genlock
/// tuning) at its next frame start. Unlike FLASH_PAUSE it never stops
/// feeding the HSTX, so the monitor keeps sync.
static HOLD: AtomicBool = AtomicBool::new(false);
static HELD: AtomicBool = AtomicBool::new(false);

/// Raise HOLD and wait (up to 100 ms, about 6 output frames) for core 1 to
/// take it. False if it didn't: call `release` and don't touch the frame
/// store.
pub async fn hold() -> bool {
    HOLD.store(true, Ordering::SeqCst);
    let t0 = Instant::now();
    while !HELD.load(Ordering::SeqCst) {
        if Instant::now() - t0 > embassy_time::Duration::from_millis(100) {
            return false;
        }
        embassy_time::Timer::after_millis(1).await;
    }
    true
}

/// Let core 1 resume with the active profile's layout.
pub fn release() {
    HOLD.store(false, Ordering::SeqCst);
}
/// One source frame in capture words, for the active profile.
pub static PERIOD_WORDS: AtomicI32 = AtomicI32::new(262 * WORDS_PER_LINE as i32);

/// Apply the active profile's genlock defaults (call before core 1 starts, and
/// after a live profile switch).
pub fn apply_profile() {
    let p = profile::active();
    PERIOD_WORDS.store(p.lines as i32 * p.layout.words_per_line as i32, Ordering::Relaxed);
    GENLOCK.store(p.genlock, Ordering::Relaxed);
}

/// Output frames without a new captured frame before blanking (~170 ms).
const STALE_LIMIT: u32 = 10;
/// Output frames after a hold (live family switch) during which a missing
/// frame doesn't raise NO_SIGNAL: the capture restarts after the release,
/// and NO_SIGNAL going 1 then 0 would start ui.rs's auto-calibration.
const SWITCH_GRACE: u32 = 30;

// ---- Output watchdog ----------------------------------------------------------

/// A real output frame lasts about 16.7 ms. If the DMA chain falls out of step
/// after a missed reload the loop free-runs at about 6 ms per frame and the
/// monitor loses the signal, and nothing recovers it. Frames shorter than this
/// count as bad.
const MIN_FRAME_US: u64 = 12_000;
/// Consecutive bad frames before the output pipeline is rebuilt.
const BAD_FRAME_LIMIT: u32 = 3;
/// Frames to wait after a rebuild before another can happen.
const RECOVER_COOLDOWN: u32 = 120;
/// Output frames after a rebuild during which the live (low latency) source
/// is not used, so the output runs from complete frames only.
const LIVE_HOLD_FRAMES: u32 = 300;
/// Polls of a busy DMA channel (at least 40 ms) before the loop gives up.
const STALL_SPINS: u32 = 1_000_000;

// ---- Video timing ---------------------------------------------------------

const H_FRONT_PORCH: u32 = 17; // 16 + 1 -> 801-pixel line
const H_SYNC_WIDTH: u32 = 96;
const H_BACK_PORCH: u32 = 48;
const H_ACTIVE: u32 = 640;
const H_TOTAL: i32 = (H_FRONT_PORCH + H_SYNC_WIDTH + H_BACK_PORCH + H_ACTIVE) as i32;

const V_FRONT_PORCH: u32 = 10;
const V_SYNC_WIDTH: u32 = 2;
const V_BACK_PORCH: u32 = 33; // nominal; varies while acquiring lock
const V_ACTIVE: u32 = 480;

/// EGA6 letterbox: EGA_BORDER blank + EGA_LINES real + EGA_BORDER blank,
/// inside the same 25.2 MHz / V_ACTIVE timing every profile uses (a lower,
/// EGA-matched pixel clock was ruled out, see profile.rs's EGA entry).
const EGA_BORDER: u32 = 65;
const EGA_LINES: u32 = 350;
const _: () = assert!(EGA_BORDER * 2 + EGA_LINES == V_ACTIVE);

// ---- Genlock tuning ---------------------------------------------------------

/// Capture words written when row 0 is queued: 2.5 rows ahead of the output.
const TARGET_WORDS: i32 = 200;
/// One capture word (1/80 of a 63.7 us row) in output pixels (1605 / 80).
const PX_PER_WORD: i32 = 20;
/// Assumed error when the capture is between frames: output is early.
const GAP_ERR_WORDS: i32 = -1000;
/// Beyond this error (2 rows), slew by whole lines.
const COARSE_WORDS: i32 = 160;
/// Max whole lines added or removed per frame while acquiring. 10 (about 2%
/// frame period) and 2 (0.4%) both made the TV drop the picture after a mode
/// change; 1 (0.2%) did not. Worst case lock takes about 4 s, during which
/// the last complete frame is shown.
const MAX_LINE_SLEW: i32 = 1;
/// The error must stay beyond COARSE_WORDS for this many frames in a row
/// before any whole-line slew starts. A source whose frame length jumps by a
/// line or two now and then (a program that reprograms the 6845 every frame)
/// would otherwise make the picture hop up and down as the output chased it.
const COARSE_PERSIST: u32 = 8;
/// Whole-line slewing for more than this many frames without ever reaching
/// lock (the worst genuine acquisition is about 262 frames) means the source's
/// frame rate is outside what the output can follow; the output then stops
/// chasing it (which makes the picture hop up and down) and shows complete
/// frames on fixed timing, as with Low latency off, for GIVEUP_HOLD frames
/// before it tries again. `adjust` reads 9999 in this state.
const GIVEUP_SLEW_FRAMES: u32 = 330;
const GIVEUP_HOLD: u32 = 3600;
/// Max pixels added or removed per back-porch line.
const FINE_STEP: i32 = 4;
const FINE_MAX: i32 = FINE_STEP * V_BACK_PORCH as i32;
/// Within half a row for this many frames = locked.
const LOCK_WORDS: i32 = 40;
const LOCK_FRAMES: u32 = 30;

/// The genlock numbers that depend on the capture layout.
#[derive(Clone, Copy)]
struct Tuning {
    /// Back-porch lines with no correction applied.
    bp_nominal: u32,
    target_words: i32,
    px_per_word: i32,
    gap_err_words: i32,
    coarse_words: i32,
    lock_words: i32,
}

const RGBI4_TUNING: Tuning = Tuning {
    bp_nominal: V_BACK_PORCH,
    target_words: TARGET_WORDS,
    px_per_word: PX_PER_WORD,
    gap_err_words: GAP_ERR_WORDS,
    coarse_words: COARSE_WORDS,
    lock_words: LOCK_WORDS,
};

/// EGA 350-line: genlocked frame rate, double-buffered frames.
///
/// The source's lines (~45.66 us) are slower than the output's (31.78 us),
/// so RGBI4's trick of reading the live frame a couple of rows behind the
/// capture can't work - the output would overtake the capture partway down.
/// It doesn't need to: with the output *frame* locked to the source frame,
/// the display reads the newest complete buffer (`FrameStore::newest`) while
/// the capture fills the other. Only the frame rates have to match, and they
/// nearly do already.
///
/// Frame rate: 59.7 Hz source vs 59.925 Hz output is 0.38%, about 1585 output
/// pixels per frame - more than the fine control's +/-132. So the output gets
/// EGA_EXTRA_BP more back-porch lines (527 total, 59.70 Hz, pixel clock and
/// line rate unchanged; the Feather `ega_frame_rate` test showed the monitor
/// takes it), leaving a ~17 px residual for the fine control to absorb.
///
/// Phase: at the reference point (start of output active) the capture is at
/// row r of buffer b, and the display reads the other one. That buffer is
/// next overwritten (366 - r) source rows later; the display's last read of
/// it is ~414 output lines (13.2 ms = 288 source rows) after the reference.
/// So any r below ~77 is safe - and so is the source's 16-row vertical gap
/// (r -16..0, where "newest" is the buffer just finished and the capture
/// starts on the other). Target r = 30, roughly mid-window: +/-46 rows
/// (~2 ms) of slack, versus the 2.5 rows RGBI4 runs on.
const EGA_EXTRA_BP: u32 = 2;
const EGA_TUNING: Tuning = Tuning {
    bp_nominal: V_BACK_PORCH + EGA_EXTRA_BP,
    target_words: 30 * EGA_WORDS_PER_LINE as i32,
    // 45.66 us x 25.2 MHz = 1151 output px per 128-word row.
    px_per_word: 9,
    // In the gap the capture is ~8 rows before row 0 on average.
    gap_err_words: -(30 + 8) * EGA_WORDS_PER_LINE as i32,
    coarse_words: 8 * EGA_WORDS_PER_LINE as i32,
    lock_words: 2 * EGA_WORDS_PER_LINE as i32,
};

// ---- TMDS control symbols (both syncs active-low for 640x480) -------------

const TMDS_CTRL_00: u32 = 0x354;
const TMDS_CTRL_01: u32 = 0x0ab;
const TMDS_CTRL_10: u32 = 0x154;
const TMDS_CTRL_11: u32 = 0x2ab;

const SYNC_V0_H0: u32 = TMDS_CTRL_00 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20);
const SYNC_V0_H1: u32 = TMDS_CTRL_01 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20);
const SYNC_V1_H0: u32 = TMDS_CTRL_10 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20);
const SYNC_V1_H1: u32 = TMDS_CTRL_11 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20);

// ---- HSTX command expander opcodes -----------------------------------------

const CMD_RAW_REPEAT: u32 = 0x1 << 12;
const CMD_TMDS: u32 = 0x2 << 12;
const CMD_NOP: u32 = 0xf << 12;

/// A blank line (vsync inactive) with the given horizontal front porch.
const fn blank_line(fp: u32) -> [u32; 7] {
    [
        CMD_RAW_REPEAT | fp,
        SYNC_V1_H1,
        CMD_RAW_REPEAT | H_SYNC_WIDTH,
        SYNC_V1_H0,
        CMD_RAW_REPEAT | (H_BACK_PORCH + H_ACTIVE),
        SYNC_V1_H1,
        CMD_NOP,
    ]
}

const fn front_porch_list() -> [u32; 7 * V_FRONT_PORCH as usize] {
    let line = blank_line(H_FRONT_PORCH);
    let mut out = [0u32; 7 * V_FRONT_PORCH as usize];
    let mut i = 0;
    while i < out.len() {
        out[i] = line[i % 7];
        i += 1;
    }
    out
}

/// Back-porch line variants: index k gives a line of 801 + (k - 4) pixels.
const fn back_porch_lists() -> [[u32; 7]; 9] {
    let mut out = [[0u32; 7]; 9];
    let mut k = 0;
    while k < 9 {
        out[k] = blank_line(H_FRONT_PORCH + k as u32 - FINE_STEP as u32);
        k += 1;
    }
    out
}

// Command lists live in RAM (.data) so DMA never waits on flash.

/// All 10 front-porch lines as one DMA item, sent right after the last active
/// line, so the loop always has plenty of time to reload the other channel.
#[link_section = ".data"]
static VFRONT_PORCH: [u32; 7 * V_FRONT_PORCH as usize] = front_porch_list();

#[link_section = ".data"]
static VBLANK_VSYNC_ON: [u32; 7] = [
    CMD_RAW_REPEAT | H_FRONT_PORCH,
    SYNC_V0_H1,
    CMD_RAW_REPEAT | H_SYNC_WIDTH,
    SYNC_V0_H0,
    CMD_RAW_REPEAT | (H_BACK_PORCH + H_ACTIVE),
    SYNC_V0_H1,
    CMD_NOP,
];

#[link_section = ".data"]
static BACK_PORCH: [[u32; 7]; 9] = back_porch_lists();

/// Command prefix copied into the start of each active line buffer.
const VACTIVE_CMDS: [u32; CMD_WORDS] = [
    CMD_RAW_REPEAT | H_FRONT_PORCH,
    SYNC_V1_H1,
    CMD_NOP,
    CMD_RAW_REPEAT | H_SYNC_WIDTH,
    SYNC_V1_H0,
    CMD_NOP,
    CMD_RAW_REPEAT | H_BACK_PORCH,
    SYNC_V1_H1,
    CMD_TMDS | H_ACTIVE,
];

// ---- Registers (raw addresses from the RP2350 datasheet) ------------------

const HSTX_CTRL_BASE: usize = 0x400C_0000;
const HSTX_CSR: usize = 0x00;
const HSTX_BIT0: usize = 0x04; // BIT0..BIT7 at 0x04..0x20
const HSTX_EXPAND_SHIFT: usize = 0x24;
const HSTX_EXPAND_TMDS: usize = 0x28;
const HSTX_FIFO_ADDR: u32 = 0x5060_0004;
const DREQ_HSTX: u32 = 52;

/// DMA channels used by the output (claimed from embassy in main.rs).
const CH_PING: usize = 10;
const CH_PONG: usize = 11;

// TMDS lane -> HSTX output bit (bit n = GP12 + n) and pair polarity: both
// depend on how the board wires the HSTX pins, see board.rs. Clock on bits 2/3.
use crate::board::{LANE_TO_BIT, SWAP_POLARITY};
const CLOCK_BIT: usize = 2;

#[inline(always)]
unsafe fn hstx_w(off: usize, v: u32) {
    write_volatile((HSTX_CTRL_BASE + off) as *mut u32, v);
}

// ---- Palette ----------------------------------------------------------------

/// Standard CGA/Tandy colours by IRGB index (colour 6 is brown).
const PALETTE: [u32; 16] = [
    0x000000, 0x0000AA, 0x00AA00, 0x00AAAA, 0xAA0000, 0xAA00AA, 0xAA5500, 0xAAAAAA,
    0x555555, 0x5555FF, 0x55FF55, 0x55FFFF, 0xFF5555, 0xFF55FF, 0xFFFF55, 0xFFFFFF,
];

fn rgb565(c: u32) -> u32 {
    let (r, g, b) = ((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
    ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
}

/// Color of one captured nibble under `palette`.
fn nibble_colour(palette: Palette, n: u8) -> u32 {
    let c = to_cga(n);
    match palette {
        Palette::Cga => PALETTE[c as usize],
    }
}

/// One captured byte (two RGBI nibbles) -> two RGB565 pixels in one word.
/// The low nibble is the left pixel and goes in the low half-word, which
/// HSTX outputs first.
fn build_lut(palette: Palette) -> [u32; 256] {
    let mut t = [0u32; 256];
    for (i, e) in t.iter_mut().enumerate() {
        let lo = rgb565(nibble_colour(palette, (i & 0xF) as u8));
        let hi = rgb565(nibble_colour(palette, (i >> 4) as u8));
        *e = lo | (hi << 16);
    }
    t
}

// ---- EGA 64-colour palette ---------------------------------------------------

/// Standard EGA decode: a channel's value is 0, 0x55, 0xAA or 0xFF from
/// its primary and secondary (half-intensity) bit.
fn ega_channel(primary: u32, secondary: u32) -> u32 {
    primary * 0xAA + secondary * 0x55
}

/// Raw 6-bit EGA sample -> 24-bit colour. Pin order per the board (rev2;
/// see capture.rs's EGA6 sampler and board.rs): bit0=R bit1=G bit2=B
/// bit3=g' bit4=B' bit5=R' - the secondary bits are not adjacent to their
/// primary; that's the physical pin wiring, not a software choice.
fn ega_colour(v: u32) -> u32 {
    let r = ega_channel((v >> 0) & 1, (v >> 5) & 1);
    let g = ega_channel((v >> 1) & 1, (v >> 3) & 1);
    let b = ega_channel((v >> 2) & 1, (v >> 4) & 1);
    (r << 16) | (g << 8) | b
}

/// The EGA LUTs (lut2 alone is 16 KB) live in static storage, not on the
/// stack: core 1's stack (CORE1_STACK in main.rs) is only 8 KB, far less
/// than lut2 by itself. `init_ega_luts` fills them once at startup, mapping
/// closely to `build_lut`'s shape but writing in place instead of
/// returning by value.
struct EgaLuts {
    /// Single EGA pixel -> RGB565. Used for the one pixel per captured
    /// word that doesn't pair with an adjacent one in the same word (see
    /// `convert_chunk_ega6`).
    lut1: UnsafeCell<[u32; 64]>,
    /// Two adjacent EGA pixels (bits[5:0] = left, bits[11:6] = right,
    /// matching how the sampler's 30-bit autopush lays five of them out
    /// per word - see capture.rs) -> 2 RGB565 pixels packed in one u32,
    /// low half first.
    lut2: UnsafeCell<[u32; 4096]>,
}
// Safety: built once by init_ega_luts() before output_loop starts reading
// it (from core 1 only); never written again after that.
unsafe impl Sync for EgaLuts {}
static EGA_LUTS: EgaLuts = EgaLuts { lut1: UnsafeCell::new([0; 64]), lut2: UnsafeCell::new([0; 4096]) };

fn init_ega_luts() {
    let lut1 = unsafe { &mut *EGA_LUTS.lut1.get() };
    for (i, e) in lut1.iter_mut().enumerate() {
        *e = rgb565(ega_colour(i as u32));
    }
    let lut2 = unsafe { &mut *EGA_LUTS.lut2.get() };
    for (i, e) in lut2.iter_mut().enumerate() {
        let lo = rgb565(ega_colour((i & 0x3F) as u32));
        let hi = rgb565(ega_colour(((i >> 6) & 0x3F) as u32));
        *e = lo | (hi << 16);
    }
}

/// Which pixel format `output_loop` is converting, and its ready-made
/// LUTs. `run()` builds every format's LUTs once (the palette can't change
/// without a reboot); `output_loop` picks the active layout's at start-up
/// and after each hold (live family switch).
enum PixelLut<'a> {
    Rgbi4(&'a [u32; 256]),
    /// (single-pixel LUT, two-pixel LUT) - see `build_ega_lut1/2` - plus
    /// the RGBI4 LUT, for the OSD box (stored in RGBI4 nibbles, see
    /// `overlay_ega6`).
    Ega6(&'a [u32; 64], &'a [u32; 4096], &'a [u32; 256]),
}

fn pixel_lut(format: crate::capture::SampleFormat, rgbi4: &[u32; 256]) -> PixelLut<'_> {
    match format {
        crate::capture::SampleFormat::Rgbi4 => PixelLut::Rgbi4(rgbi4),
        // Built by `run()` on every board that has an EGA profile.
        crate::capture::SampleFormat::Ega6 => unsafe {
            PixelLut::Ega6(&*EGA_LUTS.lut1.get(), &*EGA_LUTS.lut2.get(), rgbi4)
        },
    }
}

fn tuning(lut: &PixelLut) -> Tuning {
    match lut {
        PixelLut::Ega6(..) => EGA_TUNING,
        PixelLut::Rgbi4(_) => RGBI4_TUNING,
    }
}

// ---- Line buffers -----------------------------------------------------------

const CMD_WORDS: usize = 9;
const PIXEL_WORDS: usize = WIDTH / 2; // 2 RGB565 pixels per word
const LINE_WORDS: usize = CMD_WORDS + PIXEL_WORDS;

/// Line buffers, used round-robin by source line number. 3, not 2: when
/// output row s is loaded, row s-1 is still being sent from its buffer and
/// row s sits queued in another, so row s+1 needs a third to convert into.
/// RGBI4 shows each line twice and got away with 2; EGA6 shows each once,
/// and with 2 its conversion overwrote the line still on its way out.
const LINEBUFS: usize = 3;

struct LineBufs(UnsafeCell<[[u32; LINE_WORDS]; LINEBUFS]>);
// Safety: only core 1 writes these, and never one DMA is reading.
unsafe impl Sync for LineBufs {}
static LINEBUF: LineBufs = LineBufs(UnsafeCell::new([[0; LINE_WORDS]; LINEBUFS]));

fn linebuf(i: usize) -> *mut [u32; LINE_WORDS] {
    unsafe { (LINEBUF.0.get() as *mut [u32; LINE_WORDS]).add(i % LINEBUFS) }
}

/// A fixed all-black active-phase line (EGA6's letterbox border), separate
/// from the ping-pong `LINEBUF` slots since those get overwritten by real
/// picture content between the top and bottom border.
struct BlankLine(UnsafeCell<[u32; LINE_WORDS]>);
unsafe impl Sync for BlankLine {}
static BLANK_ACTIVE_LINE: BlankLine = BlankLine(UnsafeCell::new([0; LINE_WORDS]));

fn init_blank_active_line() {
    let b = unsafe { &mut *BLANK_ACTIVE_LINE.0.get() };
    b[..CMD_WORDS].copy_from_slice(&VACTIVE_CMDS);
    // Pixel words stay zero (RGB565 black).
}

fn blank_active_line() -> *const u32 {
    BLANK_ACTIVE_LINE.0.get() as *const u32
}

fn init_linebufs() {
    for i in 0..LINEBUFS {
        let b = unsafe { &mut *linebuf(i) };
        b[..CMD_WORDS].copy_from_slice(&VACTIVE_CMDS);
    }
}

/// EGA6's words-per-line (128).
const EGA_WORDS_PER_LINE: usize = crate::capture::EGA6.words_per_line;

/// All-black source line (colour 0), used when there's no input signal.
/// Sized to the larger of the two formats (bump if a future layout needs
/// more); the shorter format just reads a prefix of it.
#[link_section = ".data"]
static ZERO_LINE: [u32; EGA_WORDS_PER_LINE] = [0; EGA_WORDS_PER_LINE];

/// Convert source words `from..to` of the line at `src` into the pixel part
/// of line buffer `buf`. Inside the overlay box (when `ov` is not null) the
/// overlay's words are used instead of the source's, at no extra cost.
/// Reads are volatile because a live source is being written by the capture
/// DMA at the same time.
#[inline(always)]
fn convert_chunk(
    lut: &[u32; 256],
    src: *const u32,
    ov: *const u32,
    buf: usize,
    from: usize,
    to: usize,
) {
    let dst = unsafe { &mut *linebuf(buf) };
    for i in from..to {
        let w = if !ov.is_null() && i >= OV_X_WORD && i < OV_X_WORD + OV_WORDS {
            unsafe { read_volatile(ov.add(i - OV_X_WORD)) }
        } else {
            unsafe { read_volatile(src.add(i)) }
        };
        let o = CMD_WORDS + i * 4;
        dst[o] = lut[(w & 0xFF) as usize];
        dst[o + 1] = lut[((w >> 8) & 0xFF) as usize];
        dst[o + 2] = lut[((w >> 16) & 0xFF) as usize];
        dst[o + 3] = lut[(w >> 24) as usize];
    }
}

/// Source words converted per chunk (32 pixels, well under a microsecond).
const CHUNK: usize = 8;

/// Convert EGA6 source words `from..to` into the pixel part of line buffer
/// `buf`. Works in pairs of source words (`from`/`to` must be even - see
/// `Pending::step`): 5 pixels/word x 2 words = 10 pixels = exactly 5 output
/// words, no fractional remainder. Bit layout per captured word (see
/// capture.rs's EGA6 sampler, autopush every 30 bits): pixel0 at bits
/// [7:2], pixel1 [13:8], pixel2 [19:14], pixel3 [25:20], pixel4 [31:26];
/// bits [1:0] are leftover garbage from the previous group, not pixel
/// data. The overlay box is drawn afterwards instead, by `overlay_ega6`:
/// its 8-dot words don't line up with these 10-pixel groups.
#[inline(always)]
fn convert_chunk_ega6(
    lut1: &[u32; 64],
    lut2: &[u32; 4096],
    src: *const u32,
    _ov: *const u32,
    buf: usize,
    from: usize,
    to: usize,
) {
    let dst = unsafe { &mut *linebuf(buf) };
    let mut i = from;
    while i < to {
        let w0 = unsafe { read_volatile(src.add(i)) };
        let w1 = unsafe { read_volatile(src.add(i + 1)) };
        // 10 pixels (5 from w0, 5 from w1) -> 5 output words.
        let o = CMD_WORDS + (i / 2) * 5;
        let p4 = (w0 >> 26) & 0x3F;
        let p5 = (w1 >> 2) & 0x3F;
        dst[o] = lut2[((w0 >> 2) & 0xFFF) as usize]; // pixels 0,1
        dst[o + 1] = lut2[((w0 >> 14) & 0xFFF) as usize]; // pixels 2,3
        dst[o + 2] = lut1[p4 as usize] | (lut1[p5 as usize] << 16); // pixels 4,5
        dst[o + 3] = lut2[((w1 >> 8) & 0xFFF) as usize]; // pixels 6,7
        dst[o + 4] = lut2[((w1 >> 20) & 0xFFF) as usize]; // pixels 8,9
        i += 2;
    }
}

/// Draw OSD row `ov` over a converted EGA6 line in buffer `buf`, at the same
/// screen position as in RGBI4 modes (output pixel = overlay dot), through
/// the RGBI4 LUT. ~200 stores, done once per line when its conversion ends.
#[inline(always)]
fn overlay_ega6(lut: &[u32; 256], ov: *const u32, buf: usize) {
    let dst = unsafe { &mut *linebuf(buf) };
    for k in 0..OV_WORDS {
        let w = unsafe { read_volatile(ov.add(k)) };
        let o = CMD_WORDS + (OV_X_WORD + k) * 4;
        dst[o] = lut[(w & 0xFF) as usize];
        dst[o + 1] = lut[((w >> 8) & 0xFF) as usize];
        dst[o + 2] = lut[((w >> 16) & 0xFF) as usize];
        dst[o + 3] = lut[(w >> 24) as usize];
    }
}

/// EGA6 source words converted per chunk; must be even (see
/// `convert_chunk_ega6`).
const CHUNK_EGA: usize = 8;

// ---- Capture progress (read from the capture DMA channel) --------------------

/// While the capture DMA is running: (buffer index, words written so far).
#[inline(always)]
fn capture_write_pos() -> Option<(usize, i32)> {
    if !dma_busy(CAPTURE_DMA_CH) {
        return None;
    }

    let wa = DMA.ch(CAPTURE_DMA_CH).write_addr().read();
    let base = FRAMES.base_addr();
    if wa < base {
        return None;
    }
    let layout = profile::active().layout;
    let buf_bytes = layout.buf_words() * 4;
    let off = (wa - base) as usize;
    let b = off / buf_bytes;
    if b >= layout.bufs {
        return None;
    }
    Some((b, ((off % buf_bytes) / 4) as i32))
}

/// Words of buffer `buf` already written by the capture DMA.
#[inline(always)]
fn words_ready(buf: usize) -> usize {
    match capture_write_pos() {
        Some((b, w)) if b == buf => w as usize,
        // DMA has moved on or stopped: buffer complete.
        _ => profile::active().layout.buf_words(),
    }
}

// ---- Frame sources and pending conversions --------------------------------

#[derive(Clone, Copy)]
enum Source {
    /// No signal: black.
    Black,
    /// A complete captured frame (base pointer).
    Frame(*const u32),
    /// The buffer being captured right now (index).
    Live(usize),
}

#[inline(always)]
fn line_ptr(src: Source, s: usize, words_per_line: usize) -> *const u32 {
    let off = s * words_per_line;
    match src {
        Source::Black => ZERO_LINE.as_ptr(),
        Source::Frame(base) => unsafe { base.add(off) },
        Source::Live(b) => unsafe { FRAMES.buffer_ptr(b).add(off) },
    }
}

/// A source line waiting to be converted into line buffer `linebuf(line)`.
struct Pending {
    src: *const u32,
    live: Option<usize>,
    fallback: *const u32,
    /// Overlay row for this line, or null. RGBI4 swaps it in while
    /// converting; EGA6 draws it once the line is done (`overlay_ega6`),
    /// then clears this.
    ov: *const u32,
    line: usize,
    pos: usize,
    words_per_line: usize,
}

impl Pending {
    #[inline(always)]
    fn new(src: Source, fallback: Option<*const u32>, line: usize, lut: &PixelLut) -> Self {
        let words_per_line = match lut {
            PixelLut::Rgbi4(_) => WORDS_PER_LINE,
            PixelLut::Ega6(..) => EGA_WORDS_PER_LINE,
        };
        let live = match src {
            Source::Live(b) => Some(b),
            _ => None,
        };
        let fallback = match fallback {
            Some(f) => line_ptr(Source::Frame(f), line, words_per_line),
            None => ZERO_LINE.as_ptr(),
        };
        // The overlay is laid out in RGBI4 captured lines (each shown on 2
        // output rows). An EGA6 line is 1 output row, EGA_BORDER rows down.
        let ov_line = match lut {
            PixelLut::Rgbi4(_) => line,
            PixelLut::Ega6(..) => (line + EGA_BORDER as usize) / 2,
        };
        let ov = if overlay::is_on() && ov_line >= OV_Y && ov_line < OV_Y + overlay::shown_lines() {
            overlay::row_ptr(ov_line - OV_Y)
        } else {
            core::ptr::null()
        };
        Self { src: line_ptr(src, line, words_per_line), live, fallback, ov, line, pos: 0, words_per_line }
    }

    /// Convert one chunk of whatever has been captured; true when complete.
    #[inline(always)]
    fn step(&mut self, lut: &PixelLut) -> bool {
        let limit = match self.live {
            Some(b) => words_ready(b)
                .saturating_sub(self.line * self.words_per_line)
                .min(self.words_per_line),
            None => self.words_per_line,
        };
        if self.pos < limit {
            match lut {
                PixelLut::Rgbi4(t) => {
                    let to = (self.pos + CHUNK).min(limit);
                    convert_chunk(t, self.src, self.ov, self.line, self.pos, to);
                    self.pos = to;
                }
                PixelLut::Ega6(t1, t2, t4) => {
                    // Even-aligned: pixels pack 5/word, so conversion works
                    // in pairs of source words (see convert_chunk_ega6). A
                    // `limit` that lands on an odd word just waits one
                    // source word longer; `finish`'s stuck-progress check
                    // below still catches and resolves that at line end.
                    let to = ((self.pos + CHUNK_EGA).min(limit)) & !1;
                    convert_chunk_ega6(t1, t2, self.src, self.ov, self.line, self.pos, to);
                    self.pos = to;
                    if self.pos >= self.words_per_line && !self.ov.is_null() {
                        overlay_ega6(t4, self.ov, self.line);
                        self.ov = core::ptr::null();
                    }
                }
            }
        }
        self.pos >= self.words_per_line
    }

    /// Complete the line now. If a live row isn't captured yet, don't wait:
    /// fill the rest from the previous complete frame.
    #[inline(always)]
    fn finish(&mut self, lut: &PixelLut) {
        loop {
            let before = self.pos;
            if self.step(lut) {
                return;
            }
            if self.pos == before {
                UNDERRUN.fetch_add(1, Ordering::Relaxed);
                match lut {
                    PixelLut::Rgbi4(t) => {
                        convert_chunk(t, self.fallback, self.ov, self.line, self.pos, self.words_per_line);
                    }
                    PixelLut::Ega6(t1, t2, t4) => {
                        // words_per_line (128) is even, and pos is always
                        // even (see step), so this range is always paired.
                        convert_chunk_ega6(t1, t2, self.fallback, self.ov, self.line, self.pos, self.words_per_line);
                        if !self.ov.is_null() {
                            overlay_ega6(t4, self.ov, self.line);
                            self.ov = core::ptr::null();
                        }
                    }
                }
                self.pos = self.words_per_line;
                return;
            }
        }
    }
}

// ---- Hardware setup -----------------------------------------------------------

fn init_clock_and_reset() {
    use pac::clocks::vals::ClkHstxCtrlAuxsrc;
    // clk_hstx = PLL_USB (set to 126 MHz in main.rs), divider 1.
    pac::CLOCKS.clk_hstx_ctrl().modify(|w| w.set_enable(false));
    cortex_m::asm::delay(1000);
    pac::CLOCKS.clk_hstx_div().write(|w| w.set_int(1));
    pac::CLOCKS.clk_hstx_ctrl().write(|w| {
        w.set_auxsrc(ClkHstxCtrlAuxsrc::CLKSRC_PLL_USB);
        w.set_enable(true);
    });

    pac::RESETS.reset().modify(|w| w.set_hstx(false));
    while !pac::RESETS.reset_done().read().hstx() {}
}

unsafe fn init_hstx() {
    // TMDS encoder input is RGB565: R[15:11] G[10:5] B[4:0].
    // Each lane takes (NBITS+1) bits from bit 7 down after rotating right.
    hstx_w(
        HSTX_EXPAND_TMDS,
        (4 << 21) | (8 << 16)      // lane 2 (red):   5 bits, rot 8
            | (5 << 13) | (3 << 8)       // lane 1 (green): 6 bits, rot 3
            | (4 << 5) | 29,             // lane 0 (blue):  5 bits, rot 29
    );
    // Pixels: two 16-bit shifts per word. Control words: one 32-bit shift.
    hstx_w(HSTX_EXPAND_SHIFT, (2 << 24) | (16 << 16) | (1 << 8));

    // 5 HSTX clocks per pixel, 2 bits per clock (DDR) = 10-bit TMDS symbols.
    hstx_w(HSTX_CSR, 0);
    hstx_w(
        HSTX_CSR,
        (5 << 28)      // CLKDIV: clock output period = 5 cycles
            | (5 << 16)      // N_SHIFTS
            | (2 << 8)       // SHIFT: 2 bits per cycle
            | (1 << 1)       // EXPAND_EN
            | 1,             // EN
    );

    // Which pin of each pair carries the inverted copy (INV bit, 1 << 16); see
    // SWAP_POLARITY in board.rs.
    let inv_even: u32 = if SWAP_POLARITY { 1 << 16 } else { 0 };
    let inv_odd: u32 = if SWAP_POLARITY { 0 } else { 1 << 16 };

    // Clock pair.
    hstx_w(HSTX_BIT0 + 4 * CLOCK_BIT, (1 << 17) | inv_even);
    hstx_w(HSTX_BIT0 + 4 * (CLOCK_BIT + 1), (1 << 17) | inv_odd);
    // Data pairs: even bit on the first half-cycle, odd bit on the second;
    // one pin of each pair is the inverted copy (see SWAP_POLARITY).
    for (lane, &bit) in LANE_TO_BIT.iter().enumerate() {
        let sel = ((lane as u32) * 10) | (((lane as u32) * 10 + 1) << 8);
        hstx_w(HSTX_BIT0 + 4 * bit, sel | inv_even);
        hstx_w(HSTX_BIT0 + 4 * (bit + 1), sel | inv_odd);
    }
}

fn init_pins() {
    for n in 12..=19 {
        pac::PADS_BANK0.gpio(n).modify(|w| {
            w.set_iso(false);
            w.set_od(false);
        });
        pac::IO_BANK0.gpio(n).ctrl().write(|w| w.set_funcsel(0)); // HSTX
    }
}

fn dma_setup(ch: usize, chain_to: usize, list: &[u32]) {
    let ctrl = 1                    // EN
        | (1 << 1)                  // HIGH_PRIORITY
        | (2 << 2)                  // DATA_SIZE = word
        | (1 << 4)                  // INCR_READ
        | ((chain_to as u32) << 13) // CHAIN_TO
        | (DREQ_HSTX << 17);        // TREQ_SEL

    DMA.ch(ch).read_addr().write_value(list.as_ptr() as u32);
    DMA.ch(ch).write_addr().write_value(HSTX_FIFO_ADDR);
    DMA.ch(ch).trans_count().write_value(ChTransCount(list.len() as u32));
    DMA.ch(ch).al1_ctrl().write_value(ctrl);
}

#[inline(always)]
fn dma_busy(ch: usize) -> bool {
    DMA.ch(ch).ctrl_trig().read().busy()
}

#[inline(always)]
fn dma_load(ch: usize, addr: *const u32, count: usize) {
    DMA.ch(ch).read_addr().write_value(addr as u32);
    DMA.ch(ch).trans_count().write_value(ChTransCount(count as u32));
}



/// Rebuild the output pipeline from a known state: abort both DMA channels,
/// reset and reconfigure the HSTX, and restart the ping-pong chain on a blank
/// line. Called by the output loop at a frame boundary.
unsafe fn restart_output() -> bool {
    const BOTH: u32 = (1 << CH_PING) | (1 << CH_PONG);
    DBG.store(10, Ordering::Relaxed);
    // Stop both channels the way the SDK's dma_channel_cleanup() does: disable
    // them and point each one's chain at itself so that nothing can retrigger
    // the other while they are being aborted, then abort.
    DMA.ch(CH_PING).al1_ctrl().write_value((CH_PING as u32) << 13);
    DMA.ch(CH_PONG).al1_ctrl().write_value((CH_PONG as u32) << 13);

    DBG.store(11, Ordering::Relaxed);

    pac::DMA.chan_abort().write_value(ChanAbort(BOTH));
    // Bounded: never hang the output loop waiting for the abort to finish.
    let mut n = 100_000u32;
    while pac::DMA.chan_abort().read().0 & BOTH != 0 && n > 0 {
        n -= 1;
    }

    let mut ok = n > 0;
    if !ok {
        ABORT_FAIL.fetch_add(1, Ordering::Relaxed);
    }
    DBG.store(12, Ordering::Relaxed);
    // Reset the whole HSTX block, which clears the FIFO and the command
    // expander (a word dropped from a full FIFO leaves the expander part-way
    // through a command; clearing CSR is not enough).
    pac::RESETS.reset().modify(|w| w.set_hstx(true));
    cortex_m::asm::delay(2_000);
    pac::RESETS.reset().modify(|w| w.set_hstx(false));
    let mut n = 100_000u32;
    while !pac::RESETS.reset_done().read().hstx() && n > 0 {
        n -= 1;
    }
    init_hstx();
    DBG.store(13, Ordering::Relaxed);
    // Both channels must be idle before they are set up again.
    if dma_busy(CH_PING) || dma_busy(CH_PONG) {
        ok = false;
        ABORT_FAIL.fetch_add(1, Ordering::Relaxed);
    }
    let first = &BACK_PORCH[FINE_STEP as usize];
    dma_setup(CH_PING, CH_PONG, first);
    dma_setup(CH_PONG, CH_PING, first);
    DBG.store(14, Ordering::Relaxed);
    let ctrl = DMA.ch(CH_PING).al1_ctrl().read();
    DMA.ch(CH_PING).ctrl_trig().write_value(CtrlTrig(ctrl));

    DBG.store(15, Ordering::Relaxed);
    ok
}

// ---- Main loop (core 1) -------------------------------------------------------

pub fn run() -> ! {
    STAGE.store(1, Ordering::Relaxed);
    init_clock_and_reset();
    STAGE.store(2, Ordering::Relaxed);
    unsafe { init_hstx() };
    STAGE.store(3, Ordering::Relaxed);
    init_pins();
    STAGE.store(4, Ordering::Relaxed);
    let rgbi4_lut = build_lut(profile::active().palette);
    // Every format's LUTs up front, so a live switch to EGA 350 only has
    // to pick them (building lut2 takes far longer than an output line).
    if crate::board::HAS_EGA {
        init_ega_luts();
    }
    init_linebufs();
    init_blank_active_line();

    pac::BUSCTRL.bus_priority().write(|w| {
        w.set_dma_r(true);
        w.set_dma_w(true);
    });

    // Ping and pong start with two blank lines.
    let first = &BACK_PORCH[FINE_STEP as usize];

    dma_setup(CH_PING, CH_PONG, first);
    dma_setup(CH_PONG, CH_PING, first);
    // Start ping by writing its control word to the triggering alias.
    let ctrl = DMA.ch(CH_PING).al1_ctrl().read();
    DMA.ch(CH_PING).ctrl_trig().write_value(CtrlTrig(ctrl));

    STAGE.store(5, Ordering::Relaxed);

    output_loop(&rgbi4_lut)
}

#[derive(Clone, Copy)]
enum Phase {
    FrontPorch,
    Sync(u32),
    BackPorch(u32),
    Active(u32),
}

/// Pixels to add to back-porch line `i` of `n` so that the frame gains
/// `total` pixels, spread evenly.
#[inline(always)]
fn fine_step(total: i32, n: u32, i: u32) -> i32 {
    let n = n as i32;
    let base = total / n;
    let rem = total - base * n;
    let extra = if (i as i32) < rem.abs() { rem.signum() } else { 0 };
    (base + extra).clamp(-FINE_STEP, FINE_STEP)
}

/// The real-time part. Placed in RAM so it never waits on the flash cache.
#[inline(never)]
#[link_section = ".data.hdmi_loop"]
fn output_loop(rgbi4: &[u32; 256]) -> ! {
    let mut lut = pixel_lut(profile::active().layout.format, rgbi4);
    let mut phase = Phase::Sync(0);
    let mut ch = CH_PING;
    let mut pending: Option<Pending> = None;

    // Frame source.
    let mut source = Source::Black;
    let mut fallback: Option<*const u32> = None; // newest complete frame
    let mut last_no: u32 = 0;
    let mut stale: u32 = STALE_LIMIT;

    // Genlock numbers for this layout (changed with `lut` after a hold).
    let mut t = tuning(&lut);
    // In a hold (see HOLD), and frames left of the grace after one.
    let mut held = false;
    let mut grace: u32 = 0;

    // Genlock state.
    let mut bp_lines: u32 = t.bp_nominal;
    let mut fine: i32 = 0; // pixels added across this frame's back porch
    let mut integ: i32 = 0;
    let mut lock_count: u32 = 0;
    let mut coarse_count: u32 = 0;
    let mut slew_run: u32 = 0;
    let mut giveup: u32 = 0;

    // Output watchdog.
    let mut last_ref_us: u64 = Instant::now().as_micros();
    let mut bad_frames: u32 = 0;
    let mut cooldown: u32 = RECOVER_COOLDOWN;
    let mut live_hold: u32 = 0;
    let mut stall_streak: u32 = 0;

    loop {
        if FLASH_PAUSE.load(Ordering::SeqCst) {
            FLASH_PAUSED.store(true, Ordering::SeqCst);
            while FLASH_PAUSE.load(Ordering::SeqCst) {}
            FLASH_PAUSED.store(false, Ordering::SeqCst);
            // The DMA chain ran dry while parked: rebuild it like after a stall.
            unsafe { restart_output() };
            bad_frames = 0;
            cooldown = RECOVER_COOLDOWN;
            live_hold = LIVE_HOLD_FRAMES;
            lock_count = 0;
            phase = Phase::Sync(0);
            ch = CH_PING;
            pending = None;
            last_ref_us = Instant::now().as_micros();
            continue;
        }
        // Wait for this channel to finish, converting pending pixels in
        // small chunks meanwhile. The other channel is running (they chain).
        // Bounded: a channel that never finishes means the HSTX has stopped
        // taking data, so rebuild the output instead of hanging for good.
        let mut spins: u32 = 0;
        let mut stalled = false;
        while dma_busy(ch) {
            if let Some(p) = pending.as_mut() {
                if p.step(&lut) {
                    pending = None;
                }
            }
            spins += 1;
            if spins > STALL_SPINS {
                stalled = true;
                break;
            }
        }
        if stalled {

            stall_streak += 1;
            if stall_streak >= 2 {
                // Rebuilding the pipeline again and again didn't help: also
                // restart the HSTX clock and re-apply the pin setup.
                init_clock_and_reset();
                init_pins();
            }
            let clean = unsafe { restart_output() };
            // Low byte: 100 = rebuilt after a stall, 101 = a DMA channel would not
            // stop. Above it: how many stalls in a row (this streak).
            DBG.store(((stall_streak.min(200)) << 8) | if clean { 100 } else { 101 }, Ordering::Relaxed);
            RECOVERIES.fetch_add(1, Ordering::Relaxed);
            bad_frames = 0;
            cooldown = RECOVER_COOLDOWN;
            live_hold = LIVE_HOLD_FRAMES;
            lock_count = 0;
            phase = Phase::Sync(0);
            ch = CH_PING;
            last_ref_us = Instant::now().as_micros();
            continue;
        }

        let (addr, count): (*const u32, usize);
        let mut queue_line: Option<usize> = None;
        let mut reference = false;
        let kind: u32;

        match phase {
            Phase::FrontPorch => {
                kind = 0;
                (addr, count) = (VFRONT_PORCH.as_ptr(), VFRONT_PORCH.len());
                phase = Phase::Sync(0);
            }
            Phase::Sync(i) => {
                kind = (1 << 24) | i;
                (addr, count) = (VBLANK_VSYNC_ON.as_ptr(), VBLANK_VSYNC_ON.len());
                phase = if i + 1 < V_SYNC_WIDTH { Phase::Sync(i + 1) } else { Phase::BackPorch(0) };
            }
            Phase::BackPorch(i) => {
                kind = (2 << 24) | i;
                let k = fine_step(fine, bp_lines, i);
                let list = &BACK_PORCH[(k + FINE_STEP) as usize];
                (addr, count) = (list.as_ptr(), list.len());
                if i + 1 < bp_lines {
                    phase = Phase::BackPorch(i + 1);
                } else {
                    phase = Phase::Active(0);
                    reference = true;
                }
            }
            Phase::Active(a) => {
                kind = (3 << 24) | a;
                match &lut {
                    PixelLut::Ega6(..) => {
                        // Letterbox: EGA_BORDER blank + EGA_LINES real rows
                        // (1:1) + EGA_BORDER blank. Row 0 is queued at the
                        // reference point; each row then converts while the
                        // one before it is on screen.
                        if a < EGA_BORDER || a >= EGA_BORDER + EGA_LINES {
                            (addr, count) = (blank_active_line(), LINE_WORDS);
                        } else {
                            let s = (a - EGA_BORDER) as usize; // captured line 0..349
                            if let Some(p) = pending.as_mut() {
                                if p.line == s {
                                    p.finish(&lut);
                                    pending = None;
                                }
                            }
                            (addr, count) = (linebuf(s) as *const u32, LINE_WORDS);
                            if s + 1 < EGA_LINES as usize {
                                queue_line = Some(s + 1);
                            }
                        }
                    }
                    PixelLut::Rgbi4(_) => {
                        let s = (a / 2) as usize; // captured line 0..239
                        // This buffer must be fully converted before DMA reads it.
                        if let Some(p) = pending.as_mut() {
                            if p.line == s {
                                p.finish(&lut);
                                pending = None;
                            }
                        }
                        (addr, count) = (linebuf(s) as *const u32, LINE_WORDS);
                        // Second copy of line s: the other buffer is free for s+1.
                        if a % 2 == 1 && s + 1 < LINES {
                            queue_line = Some(s + 1);
                        }
                    }
                }
                phase = if a + 1 < V_ACTIVE { Phase::Active(a + 1) } else { Phase::FrontPorch };
            }
        }

        dma_load(ch, addr, count);
        let other = if ch == CH_PING { CH_PONG } else { CH_PING };
        if !dma_busy(other) {
            LATE.fetch_add(1, Ordering::Relaxed);
            let src = match source {
                Source::Black => 0u32,
                Source::Frame(_) => 1,
                Source::Live(_) => 2,
            };
            let _ = FIRST_LATE.compare_exchange(
                0,
                (1 << 31) | (src << 28) | kind,
                Ordering::Relaxed,
                Ordering::Relaxed,
            );
        }

        if reference {
            // End of vertical blanking: plan this frame and the next one.
            OUT_FRAMES.fetch_add(1, Ordering::Relaxed);
            if cooldown == 0 {
                stall_streak = 0;
            }

            // Watchdog: how long did the last output frame take?
            let now_us = Instant::now().as_micros();
            let frame_us = now_us.wrapping_sub(last_ref_us);
            last_ref_us = now_us;
            let mut recover = false;
            if cooldown > 0 {
                cooldown -= 1;
                bad_frames = 0;
            } else if frame_us < MIN_FRAME_US {
                bad_frames += 1;
                recover = bad_frames >= BAD_FRAME_LIMIT;
            } else {
                bad_frames = 0;
            }

            if HOLD.load(Ordering::SeqCst) {
                // Live family switch: black on nominal timing, hands off
                // the frame store and the capture DMA until released.
                held = true;
                source = Source::Black;
                fallback = None;
                stale = STALE_LIMIT;
                bp_lines = t.bp_nominal;
                fine = 0;
                integ = 0;
                lock_count = 0;
                coarse_count = 0;
                slew_run = 0;
                giveup = 0;
                LOCKED.store(0, Ordering::Relaxed);
                ADJUST.store(0, Ordering::Relaxed);
                if let Some(p) = pending.as_mut() {
                    p.finish(&lut);
                }
                pending = Some(Pending::new(Source::Black, None, 0, &lut));
                HELD.store(true, Ordering::SeqCst);
            } else {
                if held {
                    // Released: take up the (possibly new) active layout.
                    held = false;
                    if let Some(p) = pending.as_mut() {
                        p.finish(&lut);
                    }
                    pending = None;
                    lut = pixel_lut(profile::active().layout.format, rgbi4);
                    t = tuning(&lut);
                    live_hold = LIVE_HOLD_FRAMES;
                    grace = SWITCH_GRACE;
                    HELD.store(false, Ordering::SeqCst);
                }
                let hold_ok = profile::active().layout.hold_ok;
                // A layout that can't hold a frame (EGA 350-line) is only safe
                // genlocked (see EGA_TUNING), so it ignores the Low latency
                // setting - a saved slot may well have it off.
                let genlock = GENLOCK.load(Ordering::Relaxed) || !hold_ok;
                let period_words = PERIOD_WORDS.load(Ordering::Relaxed);
                // Newest complete EGA frame (buffer index), see below.
                let mut newest_buf: Option<usize> = None;

                // Newest complete frame (fallback, and the source when unlocked
                // and the layout can afford to hold one - see Source::Frame
                // below). A layout that can't (EGA 350-line, 2 buffers) must
                // never call `acquire`: holding a buffer for a whole output
                // period is exactly what starves the capture side at 2 buffers
                // (see Layout::hold_ok). It uses the held-free `newest` instead.
                let signal = if hold_ok {
                    match FRAMES.acquire(CONSUMER_HDMI) {
                        Some((f, n)) if n != last_no => {
                            last_no = n;
                            stale = 0;
                            fallback = Some(f.as_ptr());
                        }
                        _ => {
                            stale = stale.saturating_add(1);
                            if stale >= STALE_LIMIT {
                                fallback = None;
                            }
                        }
                    }
                    fallback.is_some()
                } else {
                    match FRAMES.newest() {
                        Some((b, n)) => {
                            if n != last_no {
                                last_no = n;
                                stale = 0;
                            } else {
                                stale = stale.saturating_add(1);
                            }
                            newest_buf = Some(b);
                        }
                        None => stale = stale.saturating_add(1),
                    }
                    fallback = None; // Pending's underrun fill: never needed here
                    newest_buf.is_some() && stale < STALE_LIMIT
                };

                // Phase error: where is the capture relative to the target?
                let pos = capture_write_pos();
                let e_words = match pos {
                    Some((_, w)) => {
                        let mut e = w - t.target_words;
                        if e > period_words / 2 {
                            e -= period_words; // capture near its end: output is early
                        }
                        e
                    }
                    None => t.gap_err_words,
                };

                // Corrections for the next frame's back porch.
                if !signal {
                    bp_lines = t.bp_nominal;
                    fine = (-integ).clamp(-FINE_MAX, FINE_MAX); // hold learned rate
                    lock_count = 0;
                    coarse_count = 0;
                    slew_run = 0;
                    giveup = 0;
                    ADJUST.store(fine, Ordering::Relaxed);
                } else if !genlock {
                    // Free-running output: fixed timing, show the newest frame.
                    bp_lines = t.bp_nominal;
                    fine = 0;
                    integ = 0;
                    lock_count = 0;
                    coarse_count = 0;
                    slew_run = 0;
                    giveup = 0;
                    ADJUST.store(0, Ordering::Relaxed);
                } else if giveup > 0 {
                    // Source out of reach: fixed timing, complete frames.
                    giveup -= 1;
                    bp_lines = t.bp_nominal;
                    fine = 0;
                    integ = 0;
                    lock_count = 0;
                    coarse_count = 0;
                    slew_run = 0;
                    ADJUST.store(9999, Ordering::Relaxed);
                } else if e_words.abs() > t.coarse_words {
                    coarse_count = coarse_count.saturating_add(1);
                    lock_count = 0;
                    fine = 0;
                    if coarse_count >= COARSE_PERSIST {
                        slew_run += 1;
                        if slew_run > GIVEUP_SLEW_FRAMES {
                            giveup = GIVEUP_HOLD;
                            slew_run = 0;
                        }
                        let lines =
                            (-(e_words * t.px_per_word) / H_TOTAL).clamp(-MAX_LINE_SLEW, MAX_LINE_SLEW);
                        bp_lines = (t.bp_nominal as i32 + lines) as u32;
                        ADJUST.store(lines * 1000, Ordering::Relaxed);
                    } else {
                        // Probably a one-off jump in the source: hold the timing.
                        bp_lines = t.bp_nominal;
                        ADJUST.store(0, Ordering::Relaxed);
                    }
                } else {
                    coarse_count = 0;
                    let e_px = e_words * t.px_per_word;
                    integ = (integ + e_px / 32).clamp(-FINE_MAX, FINE_MAX);
                    fine = (-(e_px / 4) - integ).clamp(-FINE_MAX, FINE_MAX);
                    bp_lines = t.bp_nominal;
                    lock_count = if e_words.abs() <= t.lock_words {
                        (lock_count + 1).min(LOCK_FRAMES)
                    } else {
                        0
                    };
                    if lock_count >= LOCK_FRAMES {
                        slew_run = 0;
                    }
                    ADJUST.store(fine, Ordering::Relaxed);
                }

                // Source for this frame: live when locked, else last complete -
                // except a layout without hold_ok, which never reads Live: it
                // reads the newest complete frame, unheld, which the genlock
                // phase keeps clear of the capture (see EGA_TUNING). Until lock
                // is reached that can tear for a few seconds; nothing worse.
                live_hold = live_hold.saturating_sub(1);
                let locked = genlock && signal && lock_count >= LOCK_FRAMES && live_hold == 0;
                source = if !hold_ok {
                    match (signal, newest_buf) {
                        (true, Some(b)) => Source::Frame(FRAMES.buffer_ptr(b)),
                        _ => Source::Black,
                    }
                } else {
                    match (fallback, locked, pos) {
                        (None, _, _) => Source::Black,
                        (Some(_), true, Some((b, _))) => Source::Live(b),
                        (Some(f), _, _) => Source::Frame(f),
                    }
                };

                PHASE_ERR.store(e_words, Ordering::Relaxed);
                let shown_locked = matches!(source, Source::Live(_)) || (!hold_ok && locked);
                LOCKED.store(shown_locked as u32, Ordering::Relaxed);
                // Just after a hold, only a frame arriving counts.
                if signal || grace == 0 {
                    NO_SIGNAL.store(!signal as u32, Ordering::Relaxed);
                }
                grace = grace.saturating_sub(1);

                if let Some(p) = pending.as_mut() {
                    p.finish(&lut);
                }
                pending = Some(Pending::new(source, fallback, 0, &lut));
            }

            if recover {
                // The DMA chain is out of step: rebuild it and start a fresh
                // frame. The line just loaded into `ch` is discarded.
                let _ = unsafe { restart_output() };
                RECOVERIES.fetch_add(1, Ordering::Relaxed);
                bad_frames = 0;
                cooldown = RECOVER_COOLDOWN;
                live_hold = LIVE_HOLD_FRAMES;
                lock_count = 0;
                phase = Phase::Sync(0);
                ch = CH_PING;
                last_ref_us = Instant::now().as_micros();
                continue;
            }
        } else if let Some(s) = queue_line {
            if let Some(p) = pending.as_mut() {
                p.finish(&lut);
            }
            pending = Some(Pending::new(source, fallback, s, &lut));
        }

        ch = other;
    }
}