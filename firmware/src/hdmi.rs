//! DVI/HDMI output via the RP2350 HSTX block, genlocked to the capture.
//!
//! 640 x 480, 25.2 MHz pixel clock (clk_hstx = PLL_USB = 126 MHz, / 5),
//! nominal 801 x 525 = 59.925 Hz. Each of the 240 captured lines is shown
//! twice, converted from 4-bit RGBI to RGB565 through a palette table.
//!
//! Genlock: once per output frame, just before the active picture, core 1
//! reads how far the capture DMA has written into the frame it's filling.
//! That is the phase of the Tandy relative to the HDMI output. The pixel
//! clock never changes; instead:
//!   * fine: the 33 back-porch lines vary by +/-4 pixels each (PI control,
//!     +/-132 px per frame), which absorbs the 59.925 vs 59.923 Hz difference
//!     and crystal tolerances;
//!   * coarse (error > 2 rows): the back porch grows or shrinks by up to 10
//!     whole lines per frame to pull the phase in quickly.
//! Once locked, rows are read straight from the frame being captured, about
//! 2.5 rows (~160 us) behind the capture. Unlocked, the last complete frame
//! is shown, as before.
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
use core::sync::atomic::{AtomicI32, AtomicU32, Ordering};

use embassy_rp::pac;

use crate::capture::{
    to_cga, CAPTURE_DMA_CH, CONSUMER_HDMI, FRAMES, FRAME_BYTES, LINES, NBUF, WIDTH,
    WORDS_PER_FRAME, WORDS_PER_LINE,
};
use crate::overlay::{self, OV_LINES, OV_WORDS, OV_X_WORD, OV_Y};

// ---- Diagnostics (read by the console) --------------------------------------

/// 0 = not started, 1 = entered run(), 2 = clock and reset done,
/// 3 = HSTX configured, 4 = pins set, 5 = DMA started (running).
pub static STAGE: AtomicU32 = AtomicU32::new(0);
/// Output frames sent (~60 per second).
pub static OUT_FRAMES: AtomicU32 = AtomicU32::new(0);
/// Reloads that came too late. Should stay at 0.
pub static LATE: AtomicU32 = AtomicU32::new(0);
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

/// Output frames without a new captured frame before blanking (~170 ms).
const STALE_LIMIT: u32 = 10;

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

// ---- Genlock tuning ---------------------------------------------------------

/// Capture words written when row 0 is queued: 2.5 rows ahead of the output.
const TARGET_WORDS: i32 = 200;
/// One Tandy frame (262 lines) in capture words.
const PERIOD_WORDS: i32 = 262 * WORDS_PER_LINE as i32;
/// One capture word (1/80 of a 63.7 us row) in output pixels (1605 / 80).
const PX_PER_WORD: i32 = 20;
/// Assumed error when the capture is between frames: output is early.
const GAP_ERR_WORDS: i32 = -1000;
/// Beyond this error (2 rows), slew by whole lines.
const COARSE_WORDS: i32 = 160;
/// Max whole lines added or removed per frame while acquiring.
const MAX_LINE_SLEW: i32 = 10;
/// Max pixels added or removed per back-porch line.
const FINE_STEP: i32 = 4;
const FINE_MAX: i32 = FINE_STEP * V_BACK_PORCH as i32;
/// Within half a row for this many frames = locked.
const LOCK_WORDS: i32 = 40;
const LOCK_FRAMES: u32 = 30;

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

const DMA_BASE: usize = 0x5000_0000;
const DMA_READ_ADDR: usize = 0x00;
const DMA_WRITE_ADDR: usize = 0x04;
const DMA_TRANS_COUNT: usize = 0x08;
const DMA_CTRL_TRIG: usize = 0x0C;
const DMA_AL1_CTRL: usize = 0x10; // same as CTRL, but writing doesn't trigger
const DMA_CTRL_BUSY: u32 = 1 << 26;
const DREQ_HSTX: u32 = 52;

/// DMA channels used by the output (claimed from embassy in main.rs).
const CH_PING: usize = 10;
const CH_PONG: usize = 11;

/// TMDS lane -> HSTX output bit (bit n = GP12 + n). Clock on bits 2/3.
const LANE_TO_BIT: [usize; 3] = [0, 6, 4];
const CLOCK_BIT: usize = 2;

#[inline(always)]
unsafe fn hstx_w(off: usize, v: u32) {
    write_volatile((HSTX_CTRL_BASE + off) as *mut u32, v);
}

#[inline(always)]
fn dma_reg(ch: usize, off: usize) -> *mut u32 {
    (DMA_BASE + ch * 0x40 + off) as *mut u32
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

/// One captured byte (two RGBI nibbles) -> two RGB565 pixels in one word.
/// The low nibble is the left pixel and goes in the low half-word, which
/// HSTX outputs first.
fn build_lut() -> [u32; 256] {
    let mut t = [0u32; 256];
    for (i, e) in t.iter_mut().enumerate() {
        let lo = rgb565(PALETTE[to_cga((i & 0xF) as u8) as usize]);
        let hi = rgb565(PALETTE[to_cga((i >> 4) as u8) as usize]);
        *e = lo | (hi << 16);
    }
    t
}

// ---- Line buffers -----------------------------------------------------------

const CMD_WORDS: usize = 9;
const PIXEL_WORDS: usize = WIDTH / 2; // 2 RGB565 pixels per word
const LINE_WORDS: usize = CMD_WORDS + PIXEL_WORDS;

struct LineBufs(UnsafeCell<[[u32; LINE_WORDS]; 2]>);
// Safety: only core 1 writes these, and never the one DMA is reading.
unsafe impl Sync for LineBufs {}
static LINEBUF: LineBufs = LineBufs(UnsafeCell::new([[0; LINE_WORDS]; 2]));

fn linebuf(i: usize) -> *mut [u32; LINE_WORDS] {
    unsafe { (LINEBUF.0.get() as *mut [u32; LINE_WORDS]).add(i & 1) }
}

fn init_linebufs() {
    for i in 0..2 {
        let b = unsafe { &mut *linebuf(i) };
        b[..CMD_WORDS].copy_from_slice(&VACTIVE_CMDS);
    }
}

/// All-black source line (colour 0), used when there's no input signal.
#[link_section = ".data"]
static ZERO_LINE: [u32; WORDS_PER_LINE] = [0; WORDS_PER_LINE];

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

// ---- Capture progress (read from the capture DMA channel) --------------------

/// While the capture DMA is running: (buffer index, words written so far).
#[inline(always)]
fn capture_write_pos() -> Option<(usize, i32)> {
    if !dma_busy(CAPTURE_DMA_CH) {
        return None;
    }
    let wa = unsafe { read_volatile(dma_reg(CAPTURE_DMA_CH, DMA_WRITE_ADDR)) };
    let base = FRAMES.base_addr();
    if wa < base {
        return None;
    }
    let off = (wa - base) as usize;
    let b = off / FRAME_BYTES;
    if b >= NBUF {
        return None;
    }
    Some((b, ((off % FRAME_BYTES) / 4) as i32))
}

/// Words of buffer `buf` already written by the capture DMA.
#[inline(always)]
fn words_ready(buf: usize) -> usize {
    match capture_write_pos() {
        Some((b, w)) if b == buf => w as usize,
        _ => WORDS_PER_FRAME, // DMA has moved on or stopped: buffer complete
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
fn line_ptr(src: Source, s: usize) -> *const u32 {
    let off = s * WORDS_PER_LINE;
    match src {
        Source::Black => ZERO_LINE.as_ptr(),
        Source::Frame(base) => unsafe { base.add(off) },
        Source::Live(b) => unsafe { FRAMES.buffer_ptr(b).add(off) },
    }
}

/// A source line waiting to be converted into line buffer `line & 1`.
struct Pending {
    src: *const u32,
    live: Option<usize>,
    fallback: *const u32,
    /// Overlay row for this line, or null.
    ov: *const u32,
    line: usize,
    pos: usize,
}

impl Pending {
    #[inline(always)]
    fn new(src: Source, fallback: Option<*const u32>, line: usize) -> Self {
        let live = match src {
            Source::Live(b) => Some(b),
            _ => None,
        };
        let fallback = match fallback {
            Some(f) => line_ptr(Source::Frame(f), line),
            None => ZERO_LINE.as_ptr(),
        };
        let ov = if overlay::is_on() && line >= OV_Y && line < OV_Y + OV_LINES {
            overlay::row_ptr(line - OV_Y)
        } else {
            core::ptr::null()
        };
        Self { src: line_ptr(src, line), live, fallback, ov, line, pos: 0 }
    }

    /// Convert one chunk of whatever has been captured; true when complete.
    #[inline(always)]
    fn step(&mut self, lut: &[u32; 256]) -> bool {
        let limit = match self.live {
            Some(b) => words_ready(b)
                .saturating_sub(self.line * WORDS_PER_LINE)
                .min(WORDS_PER_LINE),
            None => WORDS_PER_LINE,
        };
        if self.pos < limit {
            let to = (self.pos + CHUNK).min(limit);
            convert_chunk(lut, self.src, self.ov, self.line, self.pos, to);
            self.pos = to;
        }
        self.pos >= WORDS_PER_LINE
    }

    /// Complete the line now. If a live row isn't captured yet, don't wait:
    /// fill the rest from the previous complete frame.
    #[inline(always)]
    fn finish(&mut self, lut: &[u32; 256]) {
        loop {
            let before = self.pos;
            if self.step(lut) {
                return;
            }
            if self.pos == before {
                UNDERRUN.fetch_add(1, Ordering::Relaxed);
                convert_chunk(lut, self.fallback, self.ov, self.line, self.pos, WORDS_PER_LINE);
                self.pos = WORDS_PER_LINE;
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

    // Clock pair.
    hstx_w(HSTX_BIT0 + 4 * CLOCK_BIT, 1 << 17);
    hstx_w(HSTX_BIT0 + 4 * (CLOCK_BIT + 1), (1 << 17) | (1 << 16));
    // Data pairs: even bit on the first half-cycle, odd bit on the second;
    // the negative pin of each pair is the inverted copy.
    for (lane, &bit) in LANE_TO_BIT.iter().enumerate() {
        let sel = ((lane as u32) * 10) | (((lane as u32) * 10 + 1) << 8);
        hstx_w(HSTX_BIT0 + 4 * bit, sel);
        hstx_w(HSTX_BIT0 + 4 * (bit + 1), sel | (1 << 16));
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

unsafe fn dma_setup(ch: usize, chain_to: usize, list: &[u32]) {
    let ctrl = 1                    // EN
        | (1 << 1)                  // HIGH_PRIORITY
        | (2 << 2)                  // DATA_SIZE = word
        | (1 << 4)                  // INCR_READ
        | ((chain_to as u32) << 13) // CHAIN_TO
        | (DREQ_HSTX << 17);        // TREQ_SEL
    write_volatile(dma_reg(ch, DMA_READ_ADDR), list.as_ptr() as u32);
    write_volatile(dma_reg(ch, DMA_WRITE_ADDR), HSTX_FIFO_ADDR);
    write_volatile(dma_reg(ch, DMA_TRANS_COUNT), list.len() as u32);
    write_volatile(dma_reg(ch, DMA_AL1_CTRL), ctrl);
}

#[inline(always)]
fn dma_busy(ch: usize) -> bool {
    unsafe { read_volatile(dma_reg(ch, DMA_CTRL_TRIG)) & DMA_CTRL_BUSY != 0 }
}

#[inline(always)]
unsafe fn dma_load(ch: usize, addr: *const u32, count: usize) {
    write_volatile(dma_reg(ch, DMA_READ_ADDR), addr as u32);
    write_volatile(dma_reg(ch, DMA_TRANS_COUNT), count as u32);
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
    let lut = build_lut();
    init_linebufs();

    pac::BUSCTRL.bus_priority().write(|w| {
        w.set_dma_r(true);
        w.set_dma_w(true);
    });

    // Ping and pong start with two blank lines.
    let first = &BACK_PORCH[FINE_STEP as usize];
    unsafe {
        dma_setup(CH_PING, CH_PONG, first);
        dma_setup(CH_PONG, CH_PING, first);
        // Start ping by writing its control word to the triggering alias.
        let ctrl = read_volatile(dma_reg(CH_PING, DMA_AL1_CTRL));
        write_volatile(dma_reg(CH_PING, DMA_CTRL_TRIG), ctrl);
    }
    STAGE.store(5, Ordering::Relaxed);

    output_loop(&lut)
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
fn output_loop(lut: &[u32; 256]) -> ! {
    let mut phase = Phase::Sync(0);
    let mut ch = CH_PING;
    let mut pending: Option<Pending> = None;

    // Frame source.
    let mut source = Source::Black;
    let mut fallback: Option<*const u32> = None; // newest complete frame
    let mut last_no: u32 = 0;
    let mut stale: u32 = STALE_LIMIT;

    // Genlock state.
    let mut bp_lines: u32 = V_BACK_PORCH;
    let mut fine: i32 = 0; // pixels added across this frame's back porch
    let mut integ: i32 = 0;
    let mut lock_count: u32 = 0;

    loop {
        // Wait for this channel to finish, converting pending pixels in
        // small chunks meanwhile. The other channel is running (they chain).
        while dma_busy(ch) {
            if let Some(p) = pending.as_mut() {
                if p.step(lut) {
                    pending = None;
                }
            }
        }

        let (addr, count): (*const u32, usize);
        let mut queue_line: Option<usize> = None;
        let mut reference = false;

        match phase {
            Phase::FrontPorch => {
                (addr, count) = (VFRONT_PORCH.as_ptr(), VFRONT_PORCH.len());
                phase = Phase::Sync(0);
            }
            Phase::Sync(i) => {
                (addr, count) = (VBLANK_VSYNC_ON.as_ptr(), VBLANK_VSYNC_ON.len());
                phase = if i + 1 < V_SYNC_WIDTH { Phase::Sync(i + 1) } else { Phase::BackPorch(0) };
            }
            Phase::BackPorch(i) => {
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
                let s = (a / 2) as usize; // captured line 0..239
                // This buffer must be fully converted before DMA reads it.
                if let Some(p) = pending.as_mut() {
                    if p.line == s {
                        p.finish(lut);
                        pending = None;
                    }
                }
                (addr, count) = (linebuf(s) as *const u32, LINE_WORDS);
                // Second copy of line s: the other buffer is free for s+1.
                if a % 2 == 1 && s + 1 < LINES {
                    queue_line = Some(s + 1);
                }
                phase = if a + 1 < V_ACTIVE { Phase::Active(a + 1) } else { Phase::FrontPorch };
            }
        }

        unsafe { dma_load(ch, addr, count) };
        let other = if ch == CH_PING { CH_PONG } else { CH_PING };
        if !dma_busy(other) {
            LATE.fetch_add(1, Ordering::Relaxed);
        }

        if reference {
            // End of vertical blanking: plan this frame and the next one.
            OUT_FRAMES.fetch_add(1, Ordering::Relaxed);

            // Newest complete frame (fallback, and the source when unlocked).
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
            let signal = fallback.is_some();

            // Phase error: where is the capture relative to the target?
            let pos = capture_write_pos();
            let e_words = match pos {
                Some((_, w)) => {
                    let mut e = w - TARGET_WORDS;
                    if e > PERIOD_WORDS / 2 {
                        e -= PERIOD_WORDS; // capture near its end: output is early
                    }
                    e
                }
                None => GAP_ERR_WORDS,
            };

            // Corrections for the next frame's back porch.
            if !signal {
                bp_lines = V_BACK_PORCH;
                fine = (-integ).clamp(-FINE_MAX, FINE_MAX); // hold learned rate
                lock_count = 0;
                ADJUST.store(fine, Ordering::Relaxed);
            } else if e_words.abs() > COARSE_WORDS {
                let lines = (-(e_words * PX_PER_WORD) / H_TOTAL).clamp(-MAX_LINE_SLEW, MAX_LINE_SLEW);
                bp_lines = (V_BACK_PORCH as i32 + lines) as u32;
                fine = 0;
                lock_count = 0;
                ADJUST.store(lines * 1000, Ordering::Relaxed);
            } else {
                let e_px = e_words * PX_PER_WORD;
                integ = (integ + e_px / 32).clamp(-FINE_MAX, FINE_MAX);
                fine = (-(e_px / 4) - integ).clamp(-FINE_MAX, FINE_MAX);
                bp_lines = V_BACK_PORCH;
                lock_count = if e_words.abs() <= LOCK_WORDS {
                    (lock_count + 1).min(LOCK_FRAMES)
                } else {
                    0
                };
                ADJUST.store(fine, Ordering::Relaxed);
            }

            // Source for this frame: live when locked, else last complete.
            let locked = signal && lock_count >= LOCK_FRAMES;
            source = match (fallback, locked, pos) {
                (None, _, _) => Source::Black,
                (Some(_), true, Some((b, _))) => Source::Live(b),
                (Some(f), _, _) => Source::Frame(f),
            };

            PHASE_ERR.store(e_words, Ordering::Relaxed);
            LOCKED.store(matches!(source, Source::Live(_)) as u32, Ordering::Relaxed);
            NO_SIGNAL.store(!signal as u32, Ordering::Relaxed);

            if let Some(p) = pending.as_mut() {
                p.finish(lut);
            }
            pending = Some(Pending::new(source, fallback, 0));
        } else if let Some(s) = queue_line {
            if let Some(p) = pending.as_mut() {
                p.finish(lut);
            }
            pending = Some(Pending::new(source, fallback, s));
        }

        ch = other;
    }
}