//! Capture of the digital (TTL) RGBI video output of vintage computers: Tandy
//! Graphics I and II, CGA, PCjr, C128 80-column and, on boards with the extra
//! color inputs, EGA.
//!
//! # CGA / Tandy Graphics video timing
//!
//! The reference timing, set by the 6845 CRT controller. Other sources are
//! described in profile.rs.
//!
//! Source key:
//!   [D] derived from the 14.31818 MHz master clock (standard)
//!   [P] programmed into the 6845 CRTC (BIOS defaults; software may change)
//!
//! ## Clocks
//!
//! | Item                 | 640-wide modes | 320-wide modes | Src |
//! |----------------------|----------------|----------------|-----|
//! | Pixel clock          | 14.31818 MHz   | 7.15909 MHz    | D   |
//! | Pixel period         | 69.84 ns       | 139.68 ns      | D   |
//!
//! ## Horizontal (per line)
//!
//! | Item                 | 640-wide       | 320-wide       | Src |
//! |----------------------|----------------|----------------|-----|
//! | Total pixels         | 912            | 456            | D   |
//! | Line period          | 63.695 us      | 63.695 us      | D   |
//! | Hsync frequency      | 15.6998 kHz    | 15.6998 kHz    | D   |
//! | Active pixels        | 640            | 320            | P   |
//! | Active time          | 44.69 us       | 44.69 us       | D   |
//! | Blanking (total)     | 272 px         | 136 px         | D   |
//! | Blanking time        | 19.0 us        | 19.0 us        | D   |
//! | Hsync start (px)     | 720 (R2=90)    | varies by mode | P   |
//! | Hsync width          | 80 px (R3=10)  | varies by mode | P   |
//!
//! 80-column text registers: R0=113 (114 chars), R1=80, R2=90, R3=10,
//! 8 dots per character clock (558.7 ns).
//!
//! 640-wide breakdown (80-col text): active 640 + front porch 80 +
//! hsync 80 + back porch 112 = 912 pixels.
//!
//! ## Vertical (per frame)
//!
//! | Item                 | Value          | Src |
//! |----------------------|----------------|-----|
//! | Total lines          | 262            | P   |
//! | Active lines         | 200            | P   |
//! | Blanking lines       | 62             | D   |
//! | Frame period         | 16.688 ms      | D   |
//! | Vsync frequency      | 59.92 Hz       | D   |
//! | Active time          | 12.74 ms       | D   |
//! | Vblank time          | 3.95 ms        | D   |
//!
//! 262 lines = 32 character rows x 8 scanlines + 6 adjust lines.
//!
//! ## Notes
//!
//! - 912 = 228 x 4 subcarrier cycles: the dot clock is 4x the NTSC
//!   color subcarrier (3.579545 MHz), so line timing is NTSC-like.
//! - Porch and sync positions are software-programmable, so the capture locks
//!   to the HSYNC edge with an adjustable offset to the first active pixel
//!   (`Params::hdelay`).
//!
//! # Sampling
//!
//! clk_sys is exactly 11 x the source's dot clock (157.5 MHz for CGA, see
//! profile.rs) and both PIO state machines run at clkdiv 1, so each sample
//! lands on an exact multiple of the dot period and the phase is adjustable in
//! 1/11 pixel steps. Everything is sampled at the full dot rate; 320- and
//! 160-wide modes simply repeat pixels.
//!
//! RGBI frames are 640 x 240 at 4 bits per pixel: 200 active lines plus 20
//! border lines above and below, so line doubling gives exactly 640 x 480. EGA
//! 350-line frames are 640 x 350 at 6 bits per pixel, MDA frames 720 x 350 at 2.
//! The frame buffers are shared by the capture task, the HDMI output (core 1) and calibration.
//!
//! The pins are listed in board.rs. The inputs need 5 V to 3.3 V conversion (a
//! 74LVC245 or similar).

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_futures::select::{select3, Either3};
use embassy_rp::dma::Channel as DmaChannel;
use embassy_rp::pac;
use embassy_rp::peripherals::PIO0;
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{Common, Config, IrqFlags, Pin, ShiftConfig, ShiftDirection, StateMachine};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Instant, Timer};

/// First capture pin; the color inputs start here, followed by the syncs.
pub const PIN_BASE: usize = crate::board::PIN_BASE;
pub const PIN_HSYNC: usize = PIN_BASE + crate::board::SYNC_OFF;
pub const PIN_VSYNC: usize = PIN_BASE + crate::board::SYNC_OFF + 1;
pub const CLKS_PER_DOT: u32 = 11;

pub const WIDTH: usize = 640;
pub const LINES: usize = 240;
pub const WORDS_PER_LINE: usize = WIDTH / 8;

const TIMING_IRQ: usize = 4; // must match the PIO programs

/// Which PIO sampler program a layout's buffers were filled by (selects a
/// `Capture::start` config/origin, not anything FrameStore cares about).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SampleFormat {
    /// 4 bits/pixel (RGBI), 8 pixels packed per 32-bit word.
    Rgbi4,
    /// EGA 350-line: 6 bits/pixel, 5 pixels packed per 32-bit word (the low 2
    /// bits unused; see the sampler program in `Capture::new`).
    Ega6,
    /// MDA/Hercules: 2 bits/pixel (bit 0 = intensity, bit 1 = video), 16
    /// pixels packed per 32-bit word.
    Mono2,
}

/// The shape of a captured frame and how many buffers `FrameStore` keeps for
/// it. All layouts share one arena, sized to the largest and sliced for the
/// active profile.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Dots captured per line.
    pub width: usize,
    pub words_per_line: usize,
    pub lines: usize,
    /// With `hold_ok`: 1 capturing + 1 newest complete + 1 per consumer.
    pub bufs: usize,
    /// Whether consumers may hold a complete frame while reading it. EGA
    /// 350-line only has room for 2 buffers, so it can't: the HDMI side
    /// genlocks its output to the capture and reads the newest complete buffer
    /// (`FrameStore::newest`) while the capture fills the other. See hdmi.rs's
    /// EGA_TUNING.
    pub hold_ok: bool,
    pub format: SampleFormat,
}

impl Layout {
    pub const fn buf_words(&self) -> usize {
        self.words_per_line * self.lines
    }
    const fn total_words(&self) -> usize {
        self.buf_words() * self.bufs
    }
}

/// 4-bit RGBI, 640 dots wide, in a 240-line window (200 active + 20 border
/// lines each side). 4 buffers: 1 capturing + 1 ready + 1 for each of the two
/// consumers.
pub const RGBI4: Layout =
    Layout { width: WIDTH, words_per_line: WORDS_PER_LINE, lines: LINES, bufs: 4, hold_ok: true, format: SampleFormat::Rgbi4 };

/// EGA 350-line: 6 bits/pixel, 5 pixels per word (640 / 5 = 128 words/line).
/// Only 2 buffers fit (3 would take 537,600 bytes, more than the RP2350's whole
/// RAM), so `hold_ok` is false.
pub const EGA6: Layout =
    Layout { width: WIDTH, words_per_line: WIDTH / 5, lines: 350, bufs: 2, hold_ok: false, format: SampleFormat::Ega6 };

/// MDA/Hercules: 720 dots, 2 bits/pixel, 16 pixels per word (45 words/line).
/// Small enough for the full 4 buffers.
pub const MONO2: Layout =
    Layout { width: 720, words_per_line: 720 / 16, lines: 350, bufs: 4, hold_ok: true, format: SampleFormat::Mono2 };

/// Largest layout across every profile; sizes the shared arena.
const MAX_ARENA_WORDS: usize = max_usize(MONO2.total_words(), max_usize(RGBI4.total_words(), EGA6.total_words()));

const fn max_usize(a: usize, b: usize) -> usize {
    if a > b { a } else { b }
}

#[derive(Clone, Copy, Debug)]
pub struct Params {
    /// sys clocks from HSYNC leading edge to the first sample
    pub hdelay: u32,
    /// HSYNC edges skipped after the VSYNC leading edge (>= 1)
    pub vskip: u32,
}

pub enum Command {
    Start(Params),
    Redetect(Params),
    /// Stop capturing and go idle until the next Start (a live profile
    /// family switch: see `halt`).
    Halt,
}

/// Control channel into the capture task.
pub static CMD: Signal<CriticalSectionRawMutex, Command> = Signal::new();

/// The capture task is idle: no PIO or DMA writing to the frame store.
static IDLE: AtomicBool = AtomicBool::new(true);

/// Stop the capture and wait until it is idle (at most `timeout_ms`). False
/// if it didn't stop in time.
pub async fn halt(timeout_ms: u64) -> bool {
    CMD.signal(Command::Halt);
    let t0 = Instant::now();
    while !IDLE.load(Ordering::Acquire) {
        if Instant::now() - t0 > embassy_time::Duration::from_millis(timeout_ms) {
            return false;
        }
        Timer::after_millis(1).await;
    }
    true
}

/// The shared frame store.
pub static FRAMES: FrameStore = FrameStore::new();

/// Raw nibble: bit0=R bit1=G bit2=B bit3=I
#[inline]
pub fn pixel(fb: &[u32], x: usize, y: usize) -> u8 {
    ((fb[y * WORDS_PER_LINE + (x >> 3)] >> ((x & 7) * 4)) & 0xF) as u8
}

/// Raw nibble -> standard CGA/Tandy color index (IRGB, 0-15)
#[inline]
pub fn to_cga(n: u8) -> u8 {
    (n & 8) | ((n & 1) << 2) | (n & 2) | ((n >> 2) & 1)
}

// ---------------------------------------------------------------------------
// Frame store: 1 producer (capture), 2 consumers (HDMI output, calibration)
// ---------------------------------------------------------------------------

/// Consumer slots for `FrameStore::acquire`.
pub const CONSUMER_HDMI: usize = 0;
pub const CONSUMER_CALIBRATE: usize = 1;
const CONSUMERS: usize = 2;

/// DMA channel used by the capture (DMA_CH0 in main.rs). The HDMI side reads
/// its write address to measure the capture's progress for genlock.
pub const CAPTURE_DMA_CH: usize = 0;
const NONE: u8 = 0xFF;

#[derive(Clone, Copy)]
struct State {
    cap: u8,                   // buffer DMA is filling
    ready: u8,                 // newest complete buffer
    held: [u8; CONSUMERS],     // buffer each consumer is holding
    frames: u32,
}

/// Hardware spinlock dedicated to the frame store. Deliberately not the
/// global critical section (spinlock 31): core 1 must never wait behind
/// core 0 code that takes the critical section in a tight loop.
const FRAME_LOCK: usize = 24;

/// The frame buffers: one arena sized to the largest `Layout`, sliced into the
/// active profile's buffer count and size.
pub struct FrameStore {
    arena: UnsafeCell<[u32; MAX_ARENA_WORDS]>,
    state: UnsafeCell<State>,
}

// Safety: buffer ownership is arbitrated by `state`, which is only accessed
// while holding FRAME_LOCK (with interrupts off on the calling core). The
// capture task only writes `cap`, and `cap` is never equal to `ready` or to
// any buffer a consumer holds.
unsafe impl Sync for FrameStore {}

impl FrameStore {
    const fn new() -> Self {
        Self {
            arena: UnsafeCell::new([0; MAX_ARENA_WORDS]),
            state: UnsafeCell::new(State {
                cap: 0,
                ready: NONE,
                held: [NONE; CONSUMERS],
                frames: 0,
            }),
        }
    }

    /// Run `f` with exclusive access to the state. Held for a few
    /// instructions only.
    fn locked<R>(&self, f: impl FnOnce(&mut State) -> R) -> R {
        cortex_m::interrupt::free(|_| {
            while pac::SIO.spinlock(FRAME_LOCK).read() == 0 {}
            let r = f(unsafe { &mut *self.state.get() });
            pac::SIO.spinlock(FRAME_LOCK).write_value(1);
            r
        })
    }

    /// Forget every buffer, for a layout change (the buffer count and size
    /// change with it). Only while the capture is halted and no consumer
    /// reads: core 1 held (hdmi::hold), calibration not running.
    pub fn reset(&self) {
        self.locked(|s| {
            s.cap = 0;
            s.ready = NONE;
            s.held = [NONE; CONSUMERS];
        });
    }

    /// Release the lock in case a previous run left it taken (debugger reset).
    fn init_lock(&self) {
        pac::SIO.spinlock(FRAME_LOCK).write_value(1);
    }

    /// Words per buffer in the active profile's layout.
    #[inline(always)]
    fn buf_words(&self) -> usize {
        crate::profile::active().layout.buf_words()
    }

    fn buf_ptr(&self, i: u8) -> *mut u32 {
        unsafe { (self.arena.get() as *mut u32).add(i as usize * self.buf_words()) }
    }

    /// Address of buffer 0; buffers are contiguous, `buf_words() * 4` bytes
    /// apart in the active profile's layout.
    #[inline(always)]
    pub fn base_addr(&self) -> u32 {
        self.arena.get() as u32
    }

    /// Raw pointer to buffer `i`, for reading a frame while it is being
    /// captured (genlocked output). Reads must be volatile.
    #[inline(always)]
    pub fn buffer_ptr(&self, i: usize) -> *const u32 {
        self.buf_ptr(i as u8) as *const u32
    }

    /// Safety: only the capture task may call this, and it must drop the
    /// reference before calling `finish_capture`.
    unsafe fn capture_buffer(&self) -> &mut [u32] {
        let i = self.locked(|s| s.cap);
        core::slice::from_raw_parts_mut(self.buf_ptr(i), self.buf_words())
    }

    fn finish_capture(&self) {
        self.locked(|s| {
            s.ready = s.cap;
            s.frames = s.frames.wrapping_add(1);
            let bufs = crate::profile::active().layout.bufs as u8;
            let mut next = 0u8;
            while next < bufs && (next == s.ready || s.held.contains(&next)) {
                next += 1;
            }
            // Every buffer taken (shouldn't happen, see `Layout::bufs`): stay
            // put rather than walk off the arena.
            if next < bufs {
                s.cap = next;
            }
        });
    }

    /// Newest complete frame and its number, for consumer `who`. The frame
    /// stays protected until that consumer calls `acquire` again.
    pub fn acquire(&self, who: usize) -> Option<(&[u32], u32)> {
        let (r, n) = self.locked(|s| {
            if s.ready != NONE {
                s.held[who] = s.ready;
            }
            (s.ready, s.frames)
        });
        if r == NONE {
            None
        } else {
            Some((unsafe { core::slice::from_raw_parts(self.buf_ptr(r), self.buf_words()) }, n))
        }
    }

    /// Newest complete frame's buffer index and number, *without* holding it,
    /// for a consumer that keeps its reads safe by staying in phase with the
    /// capture (HDMI on EGA6, see hdmi.rs's EGA_TUNING). With only 2 buffers,
    /// holding one would force the capture onto the frame being shown.
    pub fn newest(&self) -> Option<(usize, u32)> {
        let (r, n) = self.locked(|s| (s.ready, s.frames));
        if r == NONE { None } else { Some((r as usize, n)) }
    }

    pub fn frame_count(&self) -> u32 {
        self.locked(|s| s.frames)
    }
}

// ---------------------------------------------------------------------------
// PIO capture
// ---------------------------------------------------------------------------

pub struct Capture<const N: usize> {
    _common: Common<'static, PIO0>,
    irq_flags: IrqFlags<'static, PIO0>,
    sm_timing: StateMachine<'static, PIO0, 0>,
    sm_sample: StateMachine<'static, PIO0, 1>,
    dma: DmaChannel<'static>,
    _pins: [Pin<'static, PIO0>; N],
    origin_timing: u8,
    origin_sample_rgbi4: u8,
    origin_sample_ega6: u8,
    origin_sample_mono2: u8,
    cfg_sample_rgbi4: Config<'static, PIO0>,
    cfg_sample_ega6: Config<'static, PIO0>,
    cfg_sample_mono2: Config<'static, PIO0>,
    frame_cfg: u32,
}

impl<const N: usize> Capture<N> {
    /// `pins` are defined in board.rs
    pub fn new(
        mut common: Common<'static, PIO0>,
        irq_flags: IrqFlags<'static, PIO0>,
        mut sm_timing: StateMachine<'static, PIO0, 0>,
        mut sm_sample: StateMachine<'static, PIO0, 1>,
        dma: DmaChannel<'static>,
        pins: [Pin<'static, PIO0>; N],
    ) -> Self {
        assert_eq!(
            crate::clock::sys_hz(),
            crate::profile::active().sys_hz,
            "clk_sys must be 11 x the dot clock of the active profile"
        );
        FRAMES.init_lock();
        for n in PIN_BASE..PIN_BASE + N {
            configure_pad(n);
        }

        // Startup: hdelay is pulled once and parked in ISR (used only as storage).
        // Each frame: pull a config word ([15:0] = skip - 1, [31:16] = lines - 1),
        // wait for a VSYNC rising edge, skip `vskip` HSYNC edges, then for each of
        // the frame's lines: wait for an HSYNC rising edge, delay hdelay clocks, and
        // raise IRQ 4 to start the sampler. There is no handshake with the sampler:
        // it finishes a line (640 x 11 clocks) well before the next HSYNC, so the
        // HSYNC wait alone paces it. After the last line, wrap and pull the next
        // frame's config (the capture task keeps one spare word queued).
        //
        // The 31-clock delay (0.2 us) after the VSYNC edge is for sources that
        // start HSYNC with it (EGA, Tandy 1000 RL): a few ns either way would
        // otherwise decide whether that HSYNC edge is counted, moving the
        // picture by a line. After the delay HSYNC is already high, so it never
        // is. Sources with VSYNC clearly first (Tandy SX, TX) aren't affected.
        let timing_prg = pio_asm!(
            "    pull block",           // one-time: OSR = hdelay
            "    mov isr, osr",         // park it in ISR (never shifted)
            ".wrap_target",
            "    pull block",           // frame config
            "    out x, 16",            // X = skip - 1
            "    wait 0 pin 5",
            "    wait 1 pin 5 [31]",    // VSYNC leading edge; see above
            "skip:",
            "    wait 0 pin 4",
            "    wait 1 pin 4",
            "    jmp x-- skip",
            "    out x, 16",            // X = lines - 1
            "line:",
            "    wait 0 pin 4",
            "    wait 1 pin 4",         // HSYNC leading edge
            "    mov y, isr",
            "hdly:",
            "    jmp y-- hdly",         // 1 clock per count (1/11 px)
            "    irq set 4",            // start the sampler
            "    jmp x-- line",
            ".wrap",
        );

        // Sampler: one line per IRQ 4, 11 clocks per pixel, autopush every
        // 8 pixels (shift right: pixel 0 in bits [3:0], nibble = I,B,G,R).
        // Startup (runs once): pixel count - 1 parked in OSR.
        let sample_prg = pio_asm!(
            "    pull block",           // one-time: OSR = pixels - 1
            ".wrap_target",
            "    wait 1 irq 4",         // also clears the flag
            "    mov x, osr",
            "pixel:",
            "    in pins, 4 [9]",       // 10 clocks
            "    jmp x-- pixel",        // +1 = 11 clocks per pixel
            ".wrap",
        );

        // EGA 6-bit sampler: same timing, but 6 bits/pixel and autopush every
        // 30 bits (5 pixels). Pixels fill bits [31:2] of each word; bits [1:0]
        // are left over from the previous word. Needs 6 contiguous color pins
        // before the sync pins (rev1.1 and kit; see board::SYNC_OFF).
        let sample_ega6_prg = pio_asm!(
            "    pull block",           // one-time: OSR = pixels - 1
            ".wrap_target",
            "    wait 1 irq 4",         // also clears the flag
            "    mov x, osr",
            "pixel:",
            "    in pins, 6 [9]",       // 10 clocks
            "    jmp x-- pixel",        // +1 = 11 clocks per pixel
            ".wrap",
        );

        // MDA 2-bit sampler: reads I and B' (the MDA's intensity and video pins,
        // next to each other on rev1.1 and the kit), autopush every 16 pixels.
        let sample_mono2_prg = pio_asm!(
            "    pull block",           // one-time: OSR = pixels - 1
            ".wrap_target",
            "    wait 1 irq 4",         // also clears the flag
            "    mov x, osr",
            "pixel:",
            "    in pins, 2 [9]",       // 10 clocks
            "    jmp x-- pixel",        // +1 = 11 clocks per pixel
            ".wrap",
        );

        let timing = common.load_program(&timing_prg.program);
        let sample_rgbi4 = common.load_program(&sample_prg.program);
        let sample_ega6 = common.load_program(&sample_ega6_prg.program);
        let sample_mono2 = common.load_program(&sample_mono2_prg.program);

        let in_pins: [&Pin<'static, PIO0>; N] = core::array::from_fn(|i| &pins[i]);
        let sync_skip = crate::board::SYNC_OFF - 4;   // 2 on rev1.1/kit, 0 on rev1

        // clock_divider defaults to 1: one PIO cycle per sys clock.
        let mut cfg = Config::default();
        cfg.use_program(&timing, &[]);
        cfg.set_in_pins(&in_pins[sync_skip..]);
        cfg.shift_out = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: false,
        };
        sm_timing.set_config(&cfg);

        let mut cfg_sample_rgbi4 = Config::default();
        cfg_sample_rgbi4.use_program(&sample_rgbi4, &[]);
        cfg_sample_rgbi4.set_in_pins(&in_pins);
        cfg_sample_rgbi4.shift_in = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: true,
        };
        cfg_sample_rgbi4.shift_out = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: false,
        };

        let mut cfg_sample_ega6 = Config::default();
        cfg_sample_ega6.use_program(&sample_ega6, &[]);
        cfg_sample_ega6.set_in_pins(&in_pins);
        cfg_sample_ega6.shift_in = ShiftConfig {
            threshold: 30,
            direction: ShiftDirection::Right,
            auto_fill: true,
        };
        cfg_sample_ega6.shift_out = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: false,
        };

        let mut cfg_sample_mono2 = Config::default();
        cfg_sample_mono2.use_program(&sample_mono2, &[]);
        cfg_sample_mono2.set_in_pins(&in_pins[3..]); // from I
        cfg_sample_mono2.shift_in = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: true,
        };
        cfg_sample_mono2.shift_out = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: false,
        };

        // `start()` picks the right one per the active profile's layout.
        sm_sample.set_config(&cfg_sample_rgbi4);

        let origin_timing = timing.origin;
        let origin_sample_rgbi4 = sample_rgbi4.origin;
        let origin_sample_ega6 = sample_ega6.origin;
        let origin_sample_mono2 = sample_mono2.origin;

        Self {
            _common: common,
            irq_flags,
            sm_timing,
            sm_sample,
            dma,
            _pins: pins,
            origin_timing,
            origin_sample_rgbi4,
            origin_sample_ega6,
            origin_sample_mono2,
            cfg_sample_rgbi4,
            cfg_sample_ega6,
            cfg_sample_mono2,
            frame_cfg: 0,
        }
    }

    fn stop(&mut self) {
        self.sm_timing.set_enable(false);
        self.sm_sample.set_enable(false);
        self.sm_timing.clear_fifos();
        self.sm_sample.clear_fifos();
        self.sm_timing.restart();
        self.sm_sample.restart();
    }

    fn start(&mut self, p: &Params) {
        self.stop();
        let layout = crate::profile::active().layout;
        let (cfg, origin_sample) = match layout.format {
            SampleFormat::Rgbi4 => (self.cfg_sample_rgbi4, self.origin_sample_rgbi4),
            SampleFormat::Ega6 => (self.cfg_sample_ega6, self.origin_sample_ega6),
            SampleFormat::Mono2 => (self.cfg_sample_mono2, self.origin_sample_mono2),
        };
        self.sm_sample.set_config(&cfg);

        let vskip = p.vskip.max(1);
        self.frame_cfg = ((layout.lines as u32 - 1) << 16) | ((vskip - 1) & 0xFFFF);

        // Re-run each program's one-time startup instructions.
        unsafe {
            self.sm_timing.exec_jmp(self.origin_timing);
            self.sm_sample.exec_jmp(origin_sample);
        }
        self.irq_flags.clear(TIMING_IRQ);
        let _ = self.sm_sample.rx().stalled(); // clear sticky RXSTALL

        // hdelay for startup, then two frame configs: one in use, one spare.
        let _ = self.sm_timing.tx().try_push(p.hdelay);
        let _ = self.sm_timing.tx().try_push(self.frame_cfg);
        let _ = self.sm_timing.tx().try_push(self.frame_cfg);
        let _ = self.sm_sample.tx().try_push(layout.width as u32 - 1);

        self.sm_sample.set_enable(true);
        self.sm_timing.set_enable(true);
    }

    /// At a frame boundary the sampler's RX FIFO must be empty. If the task
    /// re-armed DMA too late, stale words would misalign every later frame.
    fn overrun(&mut self) -> bool {
        let rx = self.sm_sample.rx();
        let stalled = rx.stalled();
        !rx.empty() || stalled
    }
}

#[embassy_executor::task]
pub async fn capture_task(mut cap: Capture<{ crate::board::CAPTURE_PINS }>) -> ! {
    // Initial sync polarity check.
    detect_sync_polarity();
    let mut running: Option<Params> = None;
    loop {
        // Idle until a Start (at start-up, and after a Halt).
        let Some(params) = running else {
            IDLE.store(true, Ordering::Release);
            let (p, detect) = match CMD.wait().await {
                Command::Start(p) => (p, false),
                Command::Redetect(p) => (p, true),
                Command::Halt => continue,
            };
            IDLE.store(false, Ordering::Release);
            if detect {
                detect_sync_polarity();
            }
            cap.start(&p);
            running = Some(p);
            continue;
        };

        // Safety: this task is the only writer; `buf` is dropped before
        // finish_capture() below.
        let buf = unsafe { FRAMES.capture_buffer() };
        let dma = cap.sm_sample.rx().dma_pull(&mut cap.dma, &mut buf[..], false);
        // A frame takes 16.7 ms plus up to one more to reach VSYNC, so 100 ms
        // without one means the source is gone. Dropping the DMA future
        // aborts it.
        let res = select3(dma, CMD.wait(), Timer::after_millis(100)).await;

        match res {
            Either3::First(()) => {
                FRAMES.finish_capture();
                if cap.overrun() {
                    cap.start(&params); // resync cleanly at the next VSYNC
                } else {
                    let _ = cap.sm_timing.tx().try_push(cap.frame_cfg);
                }
            }
            Either3::Second(Command::Start(p)) => {
                cap.start(&p);
                running = Some(p);
            }
            Either3::Second(Command::Redetect(p)) => {
                cap.stop();
                detect_sync_polarity();
                cap.start(&p);
                running = Some(p);
            }
            Either3::Second(Command::Halt) => {
                // The DMA transfer was dropped (aborted) by select3.
                cap.stop();
                running = None;
            }
            Either3::Third(()) => {
                // No signal: restart so the PIO locks cleanly onto the next
                // VSYNC when the source comes back, rather than finishing a
                // frame it started before the dropout.
                cap.start(&params);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Pads, inversion, sync probe
// ---------------------------------------------------------------------------

fn configure_pad(n: usize) {
    pac::PADS_BANK0.gpio(n).modify(|w| {
        w.set_ie(true);
        w.set_pue(false); // the 74LVC245 drives these actively
        w.set_pde(false);
        w.set_schmitt(true);
        w.set_iso(false);
    });
}

fn set_invert(n: usize, invert: bool) {
    use pac::io::vals::Inover;
    pac::IO_BANK0
        .gpio(n)
        .ctrl()
        .modify(|w| w.set_inover(if invert { Inover::INVERT } else { Inover::NORMAL }));
}

fn read_pin(n: usize) -> bool {
    pac::SIO.gpio_in(0).read() & (1 << n) != 0
}

fn now_us() -> u64 {
    Instant::now().as_micros()
}

/// Whether HSYNC and VSYNC are inverted at the pads, i.e. the source uses
/// negative sync (as found by the last `detect_sync_polarity`).
pub fn sync_inverted() -> (bool, bool) {
    use pac::io::vals::Inover;
    let inv = |n: usize| pac::IO_BANK0.gpio(n).ctrl().read().inover() == Inover::INVERT;
    (inv(PIN_HSYNC), inv(PIN_VSYNC))
}

/// Detect sync polarity and set the pad inversion to match, so the PIO
/// programs never change. Busy-polls ~100 ms; call while capture is idle.
pub fn detect_sync_polarity() -> (bool, bool) {
    (detect_inverted(PIN_HSYNC), detect_inverted(PIN_VSYNC))
}

/// Syncs are short pulses: if the pin is mostly high, the source uses
/// negative sync, so invert the input and the PIO code never changes.
fn detect_inverted(n: usize) -> bool {
    crate::sync::disturb(); // flipping the inversion can fake a sync edge
    set_invert(n, false);
    let (mut hi, mut total) = (0u32, 0u32);
    let t0 = now_us();
    while now_us() - t0 < 50_000 {
        hi += read_pin(n) as u32;
        total += 1;
    }
    let inv = hi * 2 > total;
    set_invert(n, inv);
    inv
}
