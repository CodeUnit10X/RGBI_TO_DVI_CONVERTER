//! DVI output via the RP2350 HSTX block, genlocked to the capture.
//!
//! 640 x 480, 801 x 525 total, with a 25.2 MHz pixel clock and 59.925 Hz frame
//! rate. DVI receivers reject pixel clocks of about 20 MHz and below (see
//! profile.rs's EGA 350 entry), so every profile uses this one except MDA,
//! which needs 720 dots: 720 x 480, 858 x 525 total, 27 MHz, 59.94 Hz. EGA
//! 40-column text has a third frame, 802 x 532 (`VideoMode`).
//!
//! RGBI4 profiles show each of their 240 captured lines twice. EGA 350 shows
//! its 350 lines once each, letterboxed.  MDA is letterboxed the same way but
//! never genlocked: its 50 Hz is out of reach, so it always shows complete frames.
//! What follows describes RGBI4.
//!
//! Genlock: once per output frame, just before the active picture, core 1
//! reads how far the capture DMA has written into the frame it's filling.
//! 
//! The output is on GP12..GP19; board.rs gives each board's lane order and
//! polarity.

use core::cell::UnsafeCell;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU8, Ordering};

use embassy_rp::pac;
use embassy_rp::pac::DMA;
use embassy_rp::pac::dma::regs::{ChTransCount, ChanAbort, CtrlTrig};
use embassy_time::Instant;

use crate::capture::{
    to_cga, CAPTURE_DMA_CH, CONSUMER_DVI, FRAMES, LINES, WIDTH, WORDS_PER_LINE,
};
use crate::overlay::{self, OV_X_WORD, OV_Y};
use crate::profile::{self, OutputFrame, Palette};

/// How far core 1's start-up (`run`) got; for debugging a board with no
/// picture.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    NotStarted = 0,
    /// Entered `run`.
    Entered,
    /// clk_hstx running, HSTX out of reset.
    ClockReset,
    /// HSTX configured.
    HstxReady,
    /// Output pins set.
    PinsSet,
    /// DMA started: the output is running.
    Running,
}

static STAGE: AtomicU8 = AtomicU8::new(Stage::NotStarted as u8);

fn set_stage(s: Stage) {
    STAGE.store(s as u8, Ordering::SeqCst);
}

/// Whether core 1 has started (the flash store only pauses it once it has).
#[cfg_attr(feature = "rev1_1", allow(dead_code))] // rev1.1 saves to the EEPROM
pub fn started() -> bool {
    STAGE.load(Ordering::SeqCst) != Stage::NotStarted as u8
}

/// Output frames sent (~60 per second).
pub static OUT_FRAMES: AtomicU32 = AtomicU32::new(0);
/// Reloads that came too late. Should stay at 0.
pub static LATE: AtomicU32 = AtomicU32::new(0);
/// Times the output pipeline was rebuilt after it ran out of step (frames far
/// shorter than 16.7 ms). Should stay at 0.
pub static RECOVERIES: AtomicU32 = AtomicU32::new(0);
/// First late reload since boot: bit 31 set, then source (bits 28-29: 0 black,
/// 1 frame, 2 live), phase (bits 24-25: 0 front porch, 1 sync, 2 back porch,
/// 3 active) and line index (bits 0-15).
pub static FIRST_LATE: AtomicU32 = AtomicU32::new(0);
/// For debugging a stuck output: the last step reached inside restart_output
/// (10..15). After a stall, the low byte is 100 (rebuilt) or 101 (a DMA channel
/// would not stop) and the bits above it count the stalls in a row.
pub static DBG: AtomicU32 = AtomicU32::new(0);
/// Times a DMA abort did not complete during a rebuild (should stay 0).
pub static ABORT_FAIL: AtomicU32 = AtomicU32::new(0);

/// 1 while showing black because no new frames are arriving.
pub static NO_SIGNAL: AtomicU32 = AtomicU32::new(0);
/// 1 while genlocked (and, for RGBI4, reading rows straight from the frame being
/// captured).
pub static LOCKED: AtomicU32 = AtomicU32::new(0);
/// Last phase error in capture words (RGBI4: 80 words = 1 row = 63.7 us);
/// positive = capture ahead of target.
pub static PHASE_ERR: AtomicI32 = AtomicI32::new(0);
/// Correction applied to the next frame: pixels (fine), whole lines x 1000
/// (coarse), or 9999 after giving up on a source (see GIVEUP_SLEW_FRAMES).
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
/// tuning) at its next frame start. Unlike FLASH_PAUSE and STOP it never
/// stops feeding the HSTX, so the monitor keeps sync.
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

/// Live pixel clock change (to or from MDA): core 0 raises STOP, during a
/// hold, and waits for STOPPED. Core 1 then stops the DMA and the HSTX and
/// spins, so core 0 can relock PLL_USB. When STOP drops it starts the output
/// again in the active profile's mode.
static STOP: AtomicBool = AtomicBool::new(false);
static STOPPED: AtomicBool = AtomicBool::new(false);

/// Stop the DVI output (up to 100 ms). Call during a hold. False if core 1
/// didn't respond: the caller must reset the chip.
pub async fn stop() -> bool {
    STOP.store(true, Ordering::SeqCst);
    let t0 = Instant::now();
    while !STOPPED.load(Ordering::SeqCst) {
        if Instant::now() - t0 > embassy_time::Duration::from_millis(100) {
            return false;
        }
        embassy_time::Timer::after_millis(1).await;
    }
    true
}

/// Start the output again after `stop` (else nothing). Call `release` first:
/// the first frame then takes up the new mode's line buffers before any active
/// line is sent.
pub fn restart() {
    STOP.store(false, Ordering::SeqCst);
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

const V_BACK_PORCH: u32 = 33; // 640x480, nominal; varies while acquiring lock
const V_ACTIVE: u32 = 480; // both modes
/// Most front-porch lines either mode has.
const MAX_FRONT_PORCH: usize = 10;

/// One output mode: its timing and the HSTX command lists for it.
struct VideoMode {
    /// Pixels per line.
    h_total: i32,
    v_sync: u32,
    /// Back-porch lines with no correction applied.
    v_back: u32,
    /// Words in an active line's buffer: commands, then 2 pixels per word.
    line_words: usize,
    /// All front-porch lines as one DMA item, sent right after the last active
    /// line, so the loop always has plenty of time to reload the other channel.
    front_porch: [u32; 7 * MAX_FRONT_PORCH],
    front_len: usize,
    vsync_line: [u32; 7],
    /// Index k gives a line of h_total + (k - FINE_STEP) pixels.
    back_porch: [[u32; 7]; 9],
    /// Command prefix copied into the start of each active line buffer.
    active_cmds: [u32; CMD_WORDS],
}

// In RAM (.data) so DMA never waits on flash.

/// 640x480 at 59.925 Hz, 25.2 MHz. The front porch is 16 + 1 pixels, for an
/// 801-pixel line.
#[link_section = ".data"]
static MODE_640: VideoMode = video_mode([17, 96, 48, 640], [10, 2, V_BACK_PORCH]);
/// 640x480 at 59.063 Hz for EGA 40-column text: 802 x 532, also at 25.2 MHz. The
/// source's frame lasts 426,638 output pixels, 26 fewer than this one, so the fine
/// control can hold it. No whole number of 801-pixel lines comes that close.
#[link_section = ".data"]
static MODE_640_EGA40: VideoMode = video_mode([18, 96, 48, 640], [10, 2, 40]);
/// 720x480 at 59.94 Hz, 27 MHz (CEA-861's 480p). Both syncs are negative, as in
/// 640x480.
#[link_section = ".data"]
static MODE_720: VideoMode = video_mode([16, 62, 60, 720], [9, 6, 30]);

/// The mode for a profile's output frame. Ega350 is MODE_640 with a longer back
/// porch (see `tuning`).
#[inline(always)]
fn video_mode_for(o: OutputFrame) -> &'static VideoMode {
    match o {
        OutputFrame::Standard | OutputFrame::Ega350 => &MODE_640,
        OutputFrame::Ega40 => &MODE_640_EGA40,
        OutputFrame::Mono => &MODE_720,
    }
}

/// The active profile's mode. Core 1 only calls this where the profile can't be
/// changing: at start-up and when a hold is released.
#[inline(always)]
fn mode() -> &'static VideoMode {
    video_mode_for(profile::active().output)
}

/// EGA6 and MDA letterbox: EGA_BORDER blank + EGA_LINES real + EGA_BORDER blank.
const EGA_BORDER: u32 = 65;
const EGA_LINES: u32 = 350;
const _: () = assert!(EGA_BORDER * 2 + EGA_LINES == V_ACTIVE);
const _: () = assert!(crate::capture::MONO2.lines == EGA_LINES as usize);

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
/// before it tries again. ADJUST reads 9999 in this state.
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
/// The source's lines (~45.66 us) are slower than the output's (31.78 us), so
/// reading the live frame, as RGBI4 does, would overtake the capture partway
/// down. Instead the output *frame* is locked to the source frame, and the
/// display reads the newest complete buffer (`FrameStore::newest`) while the
/// capture fills the other.
///
/// Frame rate: 59.7 Hz source vs 59.925 Hz output is 0.38%, about 1585 output
/// pixels per frame - more than the fine control's +/-132. So the output gets
/// EGA_EXTRA_BP more back-porch lines (527 total, 59.70 Hz, pixel clock and
/// line rate unchanged), leaving ~17 px for the fine control to absorb.
///
/// Phase: at the reference point (start of output active) the capture is at
/// row r of one buffer, and the display reads the other. That buffer is next
/// overwritten (366 - r) source rows later; the display's last read of it is
/// ~414 output lines (13.2 ms = 288 source rows) after the reference. So any r
/// below ~77 is safe, and so is the source's 16-row vertical gap (r -16..0,
/// where "newest" is the buffer just finished and the capture starts on the
/// other). Target r = 30, roughly mid-window: +/-46 rows (~2 ms) of slack.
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

/// EGA 40-column text: as EGA 350, in its own output frame. Its lines are 1%
/// longer, which changes the numbers above too little to matter.
const EGA40_TUNING: Tuning = Tuning { bp_nominal: MODE_640_EGA40.v_back, ..EGA_TUNING };

/// MDA is never genlocked, so only bp_nominal matters. The rest keeps the phase
/// shown on the Info page in range.
const MONO_TUNING: Tuning = Tuning {
    bp_nominal: MODE_720.v_back,
    target_words: 0,
    px_per_word: 1,
    gap_err_words: 0,
    coarse_words: i32::MAX,
    lock_words: 0,
};

// ---- TMDS control symbols (both syncs active-low in both modes) ------------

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

/// A blank line with vsync inactive.
const fn blank_line(fp: u32, sync: u32, rest: u32) -> [u32; 7] {
    [
        CMD_RAW_REPEAT | fp,
        SYNC_V1_H1,
        CMD_RAW_REPEAT | sync,
        SYNC_V1_H0,
        CMD_RAW_REPEAT | rest,
        SYNC_V1_H1,
        CMD_NOP,
    ]
}

/// Build a mode from its horizontal (front porch, sync, back porch, active)
/// and vertical (front porch, sync, back porch) timing.
const fn video_mode(h: [u32; 4], v: [u32; 3]) -> VideoMode {
    let [fp, sync, bp, active] = h;
    let line = blank_line(fp, sync, bp + active);
    let mut front_porch = [0u32; 7 * MAX_FRONT_PORCH];
    let front_len = 7 * v[0] as usize;
    let mut i = 0;
    while i < front_len {
        front_porch[i] = line[i % 7];
        i += 1;
    }
    let mut back_porch = [[0u32; 7]; 9];
    let mut k = 0;
    while k < 9 {
        back_porch[k] = blank_line(fp + k as u32 - FINE_STEP as u32, sync, bp + active);
        k += 1;
    }
    VideoMode {
        h_total: (fp + sync + bp + active) as i32,
        v_sync: v[1],
        v_back: v[2],
        line_words: CMD_WORDS + active as usize / 2,
        front_porch,
        front_len,
        vsync_line: [
            CMD_RAW_REPEAT | fp,
            SYNC_V0_H1,
            CMD_RAW_REPEAT | sync,
            SYNC_V0_H0,
            CMD_RAW_REPEAT | (bp + active),
            SYNC_V0_H1,
            CMD_NOP,
        ],
        back_porch,
        active_cmds: [
            CMD_RAW_REPEAT | fp,
            SYNC_V1_H1,
            CMD_NOP,
            CMD_RAW_REPEAT | sync,
            SYNC_V1_H0,
            CMD_NOP,
            CMD_RAW_REPEAT | bp,
            SYNC_V1_H1,
            CMD_TMDS | active,
        ],
    }
}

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

/// Standard CGA/Tandy colors by IRGB index (color 6 is brown).
const PALETTE: [u32; 16] = [
    0x000000, 0x0000AA, 0x00AA00, 0x00AAAA, 0xAA0000, 0xAA00AA, 0xAA5500, 0xAAAAAA,
    0x555555, 0x5555FF, 0x55FF55, 0x55FFFF, 0xFF5555, 0xFF55FF, 0xFFFF55, 0xFFFFFF,
];

fn rgb565(c: u32) -> u32 {
    let (r, g, b) = ((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF);
    ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
}

/// Color of one captured nibble under `palette`.
fn nibble_color(palette: Palette, n: u8) -> u32 {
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
        let lo = rgb565(nibble_color(palette, (i & 0xF) as u8));
        let hi = rgb565(nibble_color(palette, (i >> 4) as u8));
        *e = lo | (hi << 16);
    }
    t
}

// ---- EGA 64-color palette ---------------------------------------------------

/// Standard EGA decode: a channel's value is 0, 0x55, 0xAA or 0xFF from
/// its primary and secondary (half-intensity) bit.
fn ega_channel(primary: u32, secondary: u32) -> u32 {
    primary * 0xAA + secondary * 0x55
}

/// Raw 6-bit EGA sample -> 24-bit color. Bits follow the pin order in board.rs:
/// bit0=R bit1=G bit2=B bit3=G' bit4=B' bit5=R'.
fn ega_color(v: u32) -> u32 {
    let r = ega_channel((v >> 0) & 1, (v >> 5) & 1);
    let g = ega_channel((v >> 1) & 1, (v >> 3) & 1);
    let b = ega_channel((v >> 2) & 1, (v >> 4) & 1);
    (r << 16) | (g << 8) | b
}

/// The EGA LUTs, filled once at startup by `init_ega_luts`. Static because lut2
/// alone is 16 KB and core 1's stack (CORE1_STACK in main.rs) is only 8 KB.
struct EgaLuts {
    /// Single EGA pixel -> RGB565. Used for the one pixel per captured
    /// word that doesn't pair with an adjacent one in the same word (see
    /// `convert_chunk_ega6`).
    lut1: UnsafeCell<[u32; 64]>,
    /// Two adjacent EGA pixels (bits[5:0] = left, bits[11:6] = right, the order
    /// the sampler packs them in) -> 2 RGB565 pixels packed in one u32, low
    /// half first.
    lut2: UnsafeCell<[u32; 4096]>,
}
// Safety: built once by init_ega_luts() before output_loop starts reading
// it (from core 1 only); never written again after that.
unsafe impl Sync for EgaLuts {}
static EGA_LUTS: EgaLuts = EgaLuts { lut1: UnsafeCell::new([0; 64]), lut2: UnsafeCell::new([0; 4096]) };

fn init_ega_luts() {
    let lut1 = unsafe { &mut *EGA_LUTS.lut1.get() };
    for (i, e) in lut1.iter_mut().enumerate() {
        *e = rgb565(ega_color(i as u32));
    }
    let lut2 = unsafe { &mut *EGA_LUTS.lut2.get() };
    for (i, e) in lut2.iter_mut().enumerate() {
        let lo = rgb565(ega_color((i & 0x3F) as u32));
        let hi = rgb565(ega_color(((i >> 6) & 0x3F) as u32));
        *e = lo | (hi << 16);
    }
}

// ---- MDA --------------------------------------------------------------------

/// Two MDA pixels (bits [1:0] = left, [3:2] = right; bit 0 = intensity, bit 1 =
/// video) -> 2 RGB565 pixels, low half first. Intensity without video is
/// black, as on IBM's monochrome display.
fn build_mono_lut() -> [u32; 16] {
    const SHADES: [u32; 4] = [0x000000, 0x000000, 0xAAAAAA, 0xFFFFFF];
    core::array::from_fn(|i| rgb565(SHADES[i & 3]) | rgb565(SHADES[i >> 2]) << 16)
}

/// The LUTs that don't need a static (core 1's stack holds them).
struct Luts {
    rgbi4: [u32; 256],
    mono: [u32; 16],
}

/// The LUTs for the pixel format `output_loop` is converting. `run()` builds
/// every format's once; `output_loop` picks the active layout's at start-up and
/// after each hold (live family switch).
enum PixelLut<'a> {
    Rgbi4(&'a [u32; 256]),
    /// (single-pixel LUT, two-pixel LUT), see `EgaLuts`, plus the RGBI4 LUT for
    /// the OSD box, which is stored in RGBI4 nibbles (see `overlay_line`).
    Ega6(&'a [u32; 64], &'a [u32; 4096], &'a [u32; 256]),
    /// (two-pixel LUT, RGBI4 LUT for the OSD box).
    Mono2(&'a [u32; 16], &'a [u32; 256]),
}

fn pixel_lut(format: crate::capture::SampleFormat, luts: &Luts) -> PixelLut<'_> {
    match format {
        crate::capture::SampleFormat::Rgbi4 => PixelLut::Rgbi4(&luts.rgbi4),
        crate::capture::SampleFormat::Mono2 => PixelLut::Mono2(&luts.mono, &luts.rgbi4),
        // Built by `run()` on every board that has an EGA profile.
        crate::capture::SampleFormat::Ega6 => unsafe {
            PixelLut::Ega6(&*EGA_LUTS.lut1.get(), &*EGA_LUTS.lut2.get(), &luts.rgbi4)
        },
    }
}

fn tuning(o: OutputFrame) -> Tuning {
    match o {
        OutputFrame::Standard => RGBI4_TUNING,
        OutputFrame::Ega350 => EGA_TUNING,
        OutputFrame::Ega40 => EGA40_TUNING,
        OutputFrame::Mono => MONO_TUNING,
    }
}

// ---- Line buffers -----------------------------------------------------------

const CMD_WORDS: usize = 9;
/// Room for the wider mode's line, at 2 RGB565 pixels per word. How much of it
/// is used: `VideoMode::line_words`.
const LINE_WORDS: usize = CMD_WORDS + 720 / 2;

/// Line buffers, used round-robin by source line number. EGA6 needs 3: when
/// output row s is loaded, row s-1 is still being sent from its buffer and row
/// s sits queued in another, so row s+1 needs a third to convert into.
const LINEBUFS: usize = 3;

struct LineBufs(UnsafeCell<[[u32; LINE_WORDS]; LINEBUFS]>);
// Safety: only core 1 writes these, and never one DMA is reading.
unsafe impl Sync for LineBufs {}
static LINEBUF: LineBufs = LineBufs(UnsafeCell::new([[0; LINE_WORDS]; LINEBUFS]));

fn linebuf(i: usize) -> *mut [u32; LINE_WORDS] {
    unsafe { (LINEBUF.0.get() as *mut [u32; LINE_WORDS]).add(i % LINEBUFS) }
}

/// A fixed all-black active line for the letterbox border.
struct BlankLine(UnsafeCell<[u32; LINE_WORDS]>);
unsafe impl Sync for BlankLine {}
static BLANK_ACTIVE_LINE: BlankLine = BlankLine(UnsafeCell::new([0; LINE_WORDS]));

#[inline(always)]
fn init_blank_active_line() {
    let b = unsafe { &mut *BLANK_ACTIVE_LINE.0.get() };
    b[..CMD_WORDS].copy_from_slice(&mode().active_cmds);
    // Pixel words stay zero (RGB565 black).
}

fn blank_active_line() -> *const u32 {
    BLANK_ACTIVE_LINE.0.get() as *const u32
}

#[inline(always)]
fn init_linebufs() {
    for i in 0..LINEBUFS {
        let b = unsafe { &mut *linebuf(i) };
        b[..CMD_WORDS].copy_from_slice(&mode().active_cmds);
    }
}

/// EGA6's words-per-line (128).
const EGA_WORDS_PER_LINE: usize = crate::capture::EGA6.words_per_line;

/// All-black source line (color 0), used when there's no input signal.
/// Sized for the longest format (EGA6); the others read a prefix of it.
#[link_section = ".data"]
static ZERO_LINE: [u32; EGA_WORDS_PER_LINE] = [0; EGA_WORDS_PER_LINE];

/// Convert source words `from..to` of the line at `src` into the pixel part
/// of line buffer `buf`. In the overlay's opaque words `ov_lo..ov_hi` (when
/// `ov` is not null) its words are used instead of the source's, at no extra
/// cost.
/// Reads are volatile because a live source is being written by the capture
/// DMA at the same time.
#[inline(always)]
fn convert_chunk(
    lut: &[u32; 256],
    src: *const u32,
    ov: *const u32,
    ov_lo: usize,
    ov_hi: usize,
    buf: usize,
    from: usize,
    to: usize,
) {
    let dst = unsafe { &mut *linebuf(buf) };
    for i in from..to {
        let w = if !ov.is_null() && i >= ov_lo && i < ov_hi {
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
/// `buf`. Works in pairs of source words (`from`/`to` must be even, see
/// `Pending::step`): 2 words x 5 pixels = 10 pixels = exactly 5 output words.
/// Each captured word holds pixel0 at bits [7:2], pixel1 [13:8], pixel2
/// [19:14], pixel3 [25:20] and pixel4 [31:26]; bits [1:0] are not pixel data.
/// The overlay box is drawn afterwards by `overlay_line`: its 8-dot words
/// don't line up with these 10-pixel groups.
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

/// Convert MDA source words `from..to` into the pixel part of line buffer
/// `buf`: 16 pixels per word, so 8 output words each. The overlay box is drawn
/// afterwards by `overlay_line`.
#[inline(always)]
fn convert_chunk_mono(lut: &[u32; 16], src: *const u32, buf: usize, from: usize, to: usize) {
    let dst = unsafe { &mut *linebuf(buf) };
    for i in from..to {
        let mut w = unsafe { read_volatile(src.add(i)) };
        let o = CMD_WORDS + i * 8;
        for d in &mut dst[o..o + 8] {
            *d = lut[(w & 0xF) as usize];
            w >>= 4;
        }
    }
}

/// Centers the OSD box in a 720-pixel line (see `overlay_line`).
const MONO_OV_SHIFT: usize = (720 - WIDTH) / 4;

/// MDA source words converted per chunk (64 pixels).
const CHUNK_MONO: usize = 4;

/// Draw OSD row `ov` over a converted EGA6 or MDA line in buffer `buf`,
/// centered as in RGBI4 modes (output pixel = overlay dot), through the RGBI4
/// LUT, in its opaque words `lo..hi`. `shift` is half of what the line has
/// beyond 640 pixels, in 2-pixel words. Up to ~220 stores, done once per line
/// when its conversion ends.
///
/// This runs inside an EGA 350 line's budget (one output line, ~31.8 us), so
/// the span is bounds checked once and the loop itself has no checks: a check
/// on every store made the menu overrun the line and kill the output.
#[inline(always)]
fn overlay_line(lut: &[u32; 256], ov: *const u32, lo: usize, hi: usize, buf: usize, shift: usize) {
    let dst = unsafe { &mut *linebuf(buf) };
    let start = CMD_WORDS + shift + lo * 4;
    let Some(out) = dst.get_mut(start..start + hi.saturating_sub(lo) * 4) else {
        return;
    };
    let ov = unsafe { ov.add(lo - OV_X_WORD) };
    for (k, d) in out.chunks_exact_mut(4).enumerate() {
        let w = unsafe { read_volatile(ov.add(k)) };
        d[0] = lut[(w & 0xFF) as usize];
        d[1] = lut[((w >> 8) & 0xFF) as usize];
        d[2] = lut[((w >> 16) & 0xFF) as usize];
        d[3] = lut[(w >> 24) as usize];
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
    /// converting; EGA6 and MDA draw it once the line is done (`overlay_line`),
    /// then clears this.
    ov: *const u32,
    /// The capture words the overlay row replaces (`overlay::opaque_words`).
    ov_lo: usize,
    ov_hi: usize,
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
            PixelLut::Mono2(..) => crate::capture::MONO2.words_per_line,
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
        // output rows). An EGA6 or MDA line is 1 output row, EGA_BORDER rows down.
        let ov_line = match lut {
            PixelLut::Rgbi4(_) => line,
            PixelLut::Ega6(..) | PixelLut::Mono2(..) => (line + EGA_BORDER as usize) / 2,
        };
        let (ov, ov_lo, ov_hi) = if overlay::is_on() && ov_line >= OV_Y && ov_line < OV_Y + overlay::shown_lines() {
            let (lo, hi) = overlay::opaque_words(ov_line - OV_Y);
            let ov = if lo < hi { overlay::row_ptr(ov_line - OV_Y) } else { core::ptr::null() };
            (ov, lo, hi)
        } else {
            (core::ptr::null(), 0, 0)
        };
        Self { src: line_ptr(src, line, words_per_line), live, fallback, ov, ov_lo, ov_hi, line, pos: 0, words_per_line }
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
                    convert_chunk(t, self.src, self.ov, self.ov_lo, self.ov_hi, self.line, self.pos, to);
                    self.pos = to;
                }
                PixelLut::Ega6(t1, t2, t4) => {
                    // Convert whole pairs of source words (see
                    // convert_chunk_ega6). If `limit` is odd, the last word
                    // waits for its partner; `finish` resolves it at line end.
                    let to = ((self.pos + CHUNK_EGA).min(limit)) & !1;
                    convert_chunk_ega6(t1, t2, self.src, self.ov, self.line, self.pos, to);
                    self.pos = to;
                    if self.pos >= self.words_per_line && !self.ov.is_null() {
                        overlay_line(t4, self.ov, self.ov_lo, self.ov_hi, self.line, 0);
                        self.ov = core::ptr::null();
                    }
                }
                PixelLut::Mono2(t, t4) => {
                    let to = (self.pos + CHUNK_MONO).min(limit);
                    convert_chunk_mono(t, self.src, self.line, self.pos, to);
                    self.pos = to;
                    if self.pos >= self.words_per_line && !self.ov.is_null() {
                        overlay_line(t4, self.ov, self.ov_lo, self.ov_hi, self.line, MONO_OV_SHIFT);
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
                        convert_chunk(t, self.fallback, self.ov, self.ov_lo, self.ov_hi, self.line, self.pos, self.words_per_line);
                    }
                    PixelLut::Ega6(t1, t2, t4) => {
                        // words_per_line (128) is even, and pos is always
                        // even (see step), so this range is always paired.
                        convert_chunk_ega6(t1, t2, self.fallback, self.ov, self.line, self.pos, self.words_per_line);
                        if !self.ov.is_null() {
                            overlay_line(t4, self.ov, self.ov_lo, self.ov_hi, self.line, 0);
                            self.ov = core::ptr::null();
                        }
                    }
                    // Never read live (see output_loop's `genlock`), so
                    // `step` always completes the line.
                    PixelLut::Mono2(..) => {}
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
    // clk_hstx = PLL_USB (5 x the pixel clock, see clock.rs), divider 1.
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



/// Abort both output DMA channels. False if they didn't stop in time.
unsafe fn abort_dma() -> bool {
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

    let ok = n > 0;
    if !ok {
        ABORT_FAIL.fetch_add(1, Ordering::Relaxed);
    }
    ok
}

/// Stop the DMA, hold the HSTX in reset and gate its clock, so that PLL_USB
/// can be relocked.
unsafe fn stop_output() {
    abort_dma();
    pac::RESETS.reset().modify(|w| w.set_hstx(true));
    pac::CLOCKS.clk_hstx_ctrl().modify(|w| w.set_enable(false));
    cortex_m::asm::delay(1000);
}

/// Rebuild the output pipeline from a known state: abort both DMA channels,
/// reset and reconfigure the HSTX, and restart the ping-pong chain on a blank
/// line. Called by the output loop at a frame boundary.
unsafe fn restart_output() -> bool {
    let mut ok = abort_dma();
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
    let first = &mode().back_porch[FINE_STEP as usize];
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
    set_stage(Stage::Entered);
    init_clock_and_reset();
    set_stage(Stage::ClockReset);
    unsafe { init_hstx() };
    set_stage(Stage::HstxReady);
    init_pins();
    set_stage(Stage::PinsSet);
    let luts = Luts { rgbi4: build_lut(profile::active().palette), mono: build_mono_lut() };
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
    let first = &mode().back_porch[FINE_STEP as usize];

    dma_setup(CH_PING, CH_PONG, first);
    dma_setup(CH_PONG, CH_PING, first);
    // Start ping by writing its control word to the triggering alias.
    let ctrl = DMA.ch(CH_PING).al1_ctrl().read();
    DMA.ch(CH_PING).ctrl_trig().write_value(CtrlTrig(ctrl));

    set_stage(Stage::Running);

    output_loop(&luts)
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
#[link_section = ".data.dvi_loop"]
fn output_loop(luts: &Luts) -> ! {
    let mut m = mode();
    let mut lut = pixel_lut(profile::active().layout.format, luts);
    let mut phase = Phase::Sync(0);
    let mut ch = CH_PING;
    let mut pending: Option<Pending> = None;

    // Frame source.
    let mut source = Source::Black;
    let mut fallback: Option<*const u32> = None; // newest complete frame
    let mut last_no: u32 = 0;
    let mut stale: u32 = STALE_LIMIT;

    // Genlock numbers for this layout (changed with `lut` after a hold).
    let mut t = tuning(profile::active().output);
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
        // Live pixel clock change (see STOP): stop the output, wait for core 0
        // to move PLL_USB, then start it in the new mode.
        if STOP.load(Ordering::SeqCst) {
            unsafe { stop_output() };
            STOPPED.store(true, Ordering::SeqCst);
            while STOP.load(Ordering::SeqCst) {}
            STOPPED.store(false, Ordering::SeqCst);
            init_clock_and_reset();
            m = mode();
            unsafe { restart_output() };
            bad_frames = 0;
            cooldown = RECOVER_COOLDOWN;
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
                (addr, count) = (m.front_porch.as_ptr(), m.front_len);
                phase = Phase::Sync(0);
            }
            Phase::Sync(i) => {
                kind = (1 << 24) | i;
                (addr, count) = (m.vsync_line.as_ptr(), m.vsync_line.len());
                phase = if i + 1 < m.v_sync { Phase::Sync(i + 1) } else { Phase::BackPorch(0) };
            }
            Phase::BackPorch(i) => {
                kind = (2 << 24) | i;
                let k = fine_step(fine, bp_lines, i);
                let list = &m.back_porch[(k + FINE_STEP) as usize];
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
                    PixelLut::Ega6(..) | PixelLut::Mono2(..) => {
                        // Letterbox: EGA_BORDER blank + EGA_LINES real rows
                        // (1:1) + EGA_BORDER blank. Row 0 is queued at the
                        // reference point; each row then converts while the
                        // one before it is on screen.
                        if a < EGA_BORDER || a >= EGA_BORDER + EGA_LINES {
                            (addr, count) = (blank_active_line(), m.line_words);
                        } else {
                            let s = (a - EGA_BORDER) as usize; // captured line 0..349
                            if let Some(p) = pending.as_mut() {
                                if p.line == s {
                                    p.finish(&lut);
                                    pending = None;
                                }
                            }
                            (addr, count) = (linebuf(s) as *const u32, m.line_words);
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
                        (addr, count) = (linebuf(s) as *const u32, m.line_words);
                        // Second copy of line s: queue the conversion of s+1.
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
                    lut = pixel_lut(profile::active().layout.format, luts);
                    t = tuning(profile::active().output);
                    // The output frame may differ too. Only blank lines are
                    // queued at this point, so the active lines' command
                    // prefixes are free to change.
                    m = mode();
                    init_linebufs();
                    init_blank_active_line();
                    live_hold = LIVE_HOLD_FRAMES;
                    grace = SWITCH_GRACE;
                    HELD.store(false, Ordering::SeqCst);
                }
                let hold_ok = profile::active().layout.hold_ok;
                // A layout that can't hold a frame (EGA 350-line) is only safe
                // genlocked (see EGA_TUNING), so it ignores the Low latency
                // setting - a saved slot may well have it off.
                // MDA's 50 Hz can't be followed at all, so it ignores it too.
                let genlock = (GENLOCK.load(Ordering::Relaxed) || !hold_ok)
                    && !matches!(lut, PixelLut::Mono2(..));
                let period_words = PERIOD_WORDS.load(Ordering::Relaxed);
                // Newest complete EGA frame (buffer index), see below.
                let mut newest_buf: Option<usize> = None;

                // Newest complete frame: the fallback, and the source when
                // unlocked. A layout that can't hold a frame must never call
                // `acquire`, which would starve the capture of buffers (see
                // Layout::hold_ok); it uses `newest` instead.
                let signal = if hold_ok {
                    match FRAMES.acquire(CONSUMER_DVI) {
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
                            (-(e_words * t.px_per_word) / m.h_total).clamp(-MAX_LINE_SLEW, MAX_LINE_SLEW);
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

                // Source for this frame: live when locked, else the last
                // complete one. A layout without hold_ok always reads the
                // newest complete frame, unheld; the genlock phase keeps it
                // clear of the capture (see EGA_TUNING), though it can tear for
                // a few seconds until lock is reached.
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