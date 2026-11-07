//! This is the front end capture of TTL output from 80's era computers,
//! it supports TGA I and II, CGA modes, PCjr., and C128 80-column.  Future
//! may include EGA support but this tasks the limits of the RP2350.
//!
//! Everything is based off timing of the somewhat ubiquitous 6845 CRT
//! controller.
//!
//! # CGA / Tandy Graphics video timing
//!
//! Source key:
//!   [D] derived from the 14.31818 MHz master clock (standard)
//!   [P] programmed into the 6845 CRTC (BIOS defaults; software may change)
//!   [M] must be measured on real hardware (Saleae captures)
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
//! | Hsync start (px)     | 720 (R2=90)    | MEASURE        | P/M |
//! | Hsync width          | 80 px (R3=10)  | MEASURE        | P/M |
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
//! | Vsync start line     | MEASURE        | M   |
//! | Vsync width          | MEASURE        | M   |
//!
//! 262 lines = 32 character rows x 8 scanlines + 6 adjust lines.
//!
//! ## Notes
//!
//! - 912 = 228 x 4 subcarrier cycles: the dot clock is 4x the NTSC
//!   color subcarrier (3.579545 MHz), so line timing is NTSC-like.
//! - Porch and sync positions are software-programmable; the capture
//!   logic should lock to the hsync edge with a configurable offset
//!   to the first active pixel rather than hardcoding porch widths.
//! - Tandy gate array timing may differ from IBM CGA; verify all
//!   [M] entries against captures from the actual machine.
//!
//! To achieve a precise pixel clock the rp2350 must be overclocked,
//! for CGA clk_sys must be exactly 11, for 157.5 Mhz.  For C128's
//! 16 Mhz pc we need 176 Mhz.  Both PIO state machines run at clkdiv 1,
//! so each sample lands on an exact multiple of the dot period and the
//! phase is adjustable in 1/11 pixel steps. One mode covers every video
//! mode: everything is sampled at the full dot rate (320/160-wide modes
//! simply repeat pixels).
//!
//! Pins: GP0=R GP1=G GP2=B GP3=I GP4=HSYNC GP5=VSYNC
//! TTL levels converted via 74LVC245 or comperable level converter.
//! Frames are 640 x 240 at 4 bpp: 200 active lines + 20 border lines above
//! and below, so line doubling gives exactly 640 x 480.
//! Four frame buffers are shared by the capture task, the HDMI output
//! (core 1) and the console.

use core::cell::UnsafeCell;

use embassy_futures::select::{select3, Either3};
use embassy_rp::dma::Channel as DmaChannel;
use embassy_rp::pac;
use embassy_rp::peripherals::PIO0;
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{Common, Config, IrqFlags, Pin, ShiftConfig, ShiftDirection, StateMachine};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Instant, Timer};

/// For everything excluding EGA mode, we capture 4 bits per pixel, the horizontal and vertical
/// syncs.
pub const PIN_BASE: usize = crate::board::PIN_BASE;
pub const PIN_HSYNC: usize = PIN_BASE + crate::board::SYNC_OFF;
pub const PIN_VSYNC: usize = PIN_BASE + crate::board::SYNC_OFF + 1;
pub const CLKS_PER_DOT: u32 = 11;

pub const WIDTH: usize = 640;
pub const LINES: usize = 240;
pub const WORDS_PER_LINE: usize = WIDTH / 8;
pub const WORDS_PER_FRAME: usize = WORDS_PER_LINE * LINES;

const TIMING_IRQ: usize = 4; // must match the PIO programs

pub type Frame = [u32; WORDS_PER_FRAME];

#[derive(Clone, Copy, Debug)]
pub struct Params {
    /// sys clocks from HSYNC leading edge to the first sample
    pub hdelay: u32,
    /// HSYNC edges skipped after the VSYNC leading edge (>= 1)
    pub vskip: u32,
}

pub enum Command {
    Start(Params),
    #[cfg_attr(not(feature = "console"), allow(dead_code))]
    Stop,
}

/// Control channel into the capture task.
pub static CMD: Signal<CriticalSectionRawMutex, Command> = Signal::new();

/// Shared triple-buffered frame store.
pub static FRAMES: FrameStore = FrameStore::new();

/// Raw nibble: bit0=R bit1=G bit2=B bit3=I
#[inline]
pub fn pixel(fb: &Frame, x: usize, y: usize) -> u8 {
    ((fb[y * WORDS_PER_LINE + (x >> 3)] >> ((x & 7) * 4)) & 0xF) as u8
}

/// Raw nibble -> standard CGA/Tandy colour index (IRGB, 0-15)
#[inline]
pub fn to_cga(n: u8) -> u8 {
    (n & 8) | ((n & 1) << 2) | (n & 2) | ((n >> 2) & 1)
}

// ---------------------------------------------------------------------------
// Frame store: 1 producer (capture), 2 consumers (HDMI, console)
// ---------------------------------------------------------------------------

/// Consumer slots for `FrameStore::acquire`.
pub const CONSUMER_HDMI: usize = 0;
pub const CONSUMER_CONSOLE: usize = 1;
const CONSUMERS: usize = 2;

/// 1 capturing + 1 newest-ready + 1 per consumer = 4 buffers (300 KB).
pub const NBUF: usize = 4;
pub const FRAME_BYTES: usize = WORDS_PER_FRAME * 4;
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

pub struct FrameStore {
    bufs: UnsafeCell<[Frame; NBUF]>,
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
            bufs: UnsafeCell::new([[0; WORDS_PER_FRAME]; NBUF]),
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

    /// Release the lock in case a previous run left it taken (debugger reset).
    fn init_lock(&self) {
        pac::SIO.spinlock(FRAME_LOCK).write_value(1);
    }

    fn buf_ptr(&self, i: u8) -> *mut Frame {
        unsafe { (self.bufs.get() as *mut Frame).add(i as usize) }
    }

    /// Address of buffer 0; buffers are contiguous, FRAME_BYTES apart.
    #[inline(always)]
    pub fn base_addr(&self) -> u32 {
        self.bufs.get() as u32
    }

    /// Raw pointer to buffer `i`, for reading a frame while it is being
    /// captured (genlocked output). Reads must be volatile.
    #[inline(always)]
    pub fn buffer_ptr(&self, i: usize) -> *const u32 {
        self.buf_ptr(i as u8) as *const u32
    }

    /// Safety: only the capture task may call this, and it must drop the
    /// reference before calling `finish_capture`.
    unsafe fn capture_buffer(&self) -> &mut Frame {
        let i = self.locked(|s| s.cap);
        &mut *self.buf_ptr(i)
    }

    fn finish_capture(&self) {
        self.locked(|s| {
            s.ready = s.cap;
            s.frames = s.frames.wrapping_add(1);
            let mut next = 0u8;
            while next == s.ready || s.held.contains(&next) {
                next += 1;
            }
            s.cap = next;
        });
    }

    /// Newest complete frame and its number, for consumer `who`. The frame
    /// stays protected until that consumer calls `acquire` again.
    pub fn acquire(&self, who: usize) -> Option<(&Frame, u32)> {
        let (r, n) = self.locked(|s| {
            if s.ready != NONE {
                s.held[who] = s.ready;
            }
            (s.ready, s.frames)
        });
        if r == NONE {
            None
        } else {
            Some((unsafe { &*self.buf_ptr(r) }, n))
        }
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
    origin_sample: u8,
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
            embassy_rp::clocks::clk_sys_freq(),
            crate::profile::active().sys_hz,
            "clk_sys must be 11 x the dot clock of the active profile"
        );
        FRAMES.init_lock();
        for n in PIN_BASE..PIN_BASE + N {
            configure_pad(n);
        }

        // Timing: waits for VSYNC, skips lines, then per captured line waits
        // for the HSYNC leading edge, delays hdelay clocks and fires IRQ 4.
        // Startup (runs once): hdelay is pulled and parked in the ISR.
        // Per frame, TX word: [15:0] = skip - 1, [31:16] = lines - 1.
        let timing_prg = pio_asm!(
            "    pull block",           // one-time: OSR = hdelay
            "    mov isr, osr",         // park it in ISR (never shifted)
            ".wrap_target",
            "    pull block",           // frame config
            "    out x, 16",            // X = skip - 1
            "    wait 0 pin 5",
            "    wait 1 pin 5",         // VSYNC leading edge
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

        let timing = common.load_program(&timing_prg.program);
        let sample = common.load_program(&sample_prg.program);

        let in_pins: [&Pin<'static, PIO0>; N] = core::array::from_fn(|i| &pins[i]);
        let sync_skip = crate::board::SYNC_OFF - 4;   // 2 on rev2, 0 elsewhere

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

        let mut cfg = Config::default();
        cfg.use_program(&sample, &[]);
        cfg.set_in_pins(&in_pins);
        cfg.shift_in = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: true,
        };  
        cfg.shift_out = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Right,
            auto_fill: false,
        };
        sm_sample.set_config(&cfg);

        let origin_timing = timing.origin;
        let origin_sample = sample.origin;

        Self {
            _common: common,
            irq_flags,
            sm_timing,
            sm_sample,
            dma,
            _pins: pins,
            origin_timing,
            origin_sample,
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
        let vskip = p.vskip.max(1);
        self.frame_cfg = ((LINES as u32 - 1) << 16) | ((vskip - 1) & 0xFFFF);

        // Re-run each program's one-time startup instructions.
        unsafe {
            self.sm_timing.exec_jmp(self.origin_timing);
            self.sm_sample.exec_jmp(self.origin_sample);
        }
        self.irq_flags.clear(TIMING_IRQ);
        let _ = self.sm_sample.rx().stalled(); // clear sticky RXSTALL

        // hdelay for startup, then two frame configs: one in use, one spare.
        let _ = self.sm_timing.tx().try_push(p.hdelay);
        let _ = self.sm_timing.tx().try_push(self.frame_cfg);
        let _ = self.sm_timing.tx().try_push(self.frame_cfg);
        let _ = self.sm_sample.tx().try_push(WIDTH as u32 - 1);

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
    let mut running: Option<Params> = None;
    loop {
        let Some(params) = running else {
            if let Command::Start(p) = CMD.wait().await {
                cap.start(&p);
                running = Some(p);
            }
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
            Either3::Second(Command::Stop) => {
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

#[cfg(feature = "console")]
pub struct Probe {
    pub hsync_inverted: bool,
    pub vsync_inverted: bool,
    pub hsync_hz: f32, // 0.0 if no signal
    pub vsync_hz: f32,
}

#[cfg(feature = "console")]
/// Busy-polls for ~0.7 s. Stop capture first (the console does this).
pub fn probe() -> Probe {
    let (hsync_inverted, vsync_inverted) = detect_sync_polarity();
    Probe {
        hsync_inverted,
        vsync_inverted,
        hsync_hz: measure_rate(PIN_HSYNC, 100_000),
        vsync_hz: measure_rate(PIN_VSYNC, 500_000),
    }
}

/// Detect sync polarity and set the pad inversion to match, so the PIO
/// programs never change. Busy-polls ~100 ms; call while capture is idle.
pub fn detect_sync_polarity() -> (bool, bool) {
    (detect_inverted(PIN_HSYNC), detect_inverted(PIN_VSYNC))
}

/// Syncs are short pulses: if the pin is mostly high, the source uses
/// negative sync, so invert the input and the PIO code never changes.
fn detect_inverted(n: usize) -> bool {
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
#[cfg(feature = "console")]
fn measure_rate(n: usize, window_us: u64) -> f32 {
    let t0 = now_us();
    let (mut first, mut last, mut edges) = (0u64, 0u64, 0u32);
    let mut prev = read_pin(n);
    while now_us() - t0 < window_us {
        let v = read_pin(n);
        if v && !prev {
            let t = now_us();
            if edges == 0 {
                first = t;
            }
            last = t;
            edges += 1;
        }
        prev = v;
    }
    if edges < 2 || last == first {
        0.0
    } else {
        (edges - 1) as f32 * 1e6 / (last - first) as f32
    }
}