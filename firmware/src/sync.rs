//! Background sync measurement: lines per frame and the line/frame rates,
//! measured continuously on PIO1 while capture runs on PIO0, so nothing has
//! to pause the picture to look at the signal.
//!
//! PIO1 SM0 counts HSYNC leading edges and pushes the count once per frame,
//! at the first HSYNC edge that sees VSYNC asserted. It only reads the pins
//! (any PIO can read any GPIO), so they stay assigned to PIO0. The pads'
//! input inversion, set by capture's polarity detection, applies here too,
//! and the count is right either way: a wrongly inverted sync still has one
//! leading edge per period.
//!
//! What it gives (all atomics, read by the Info page and, later, auto-detect):
//! - `LINES`: the stable lines per frame (the same count 8 frames running),
//!   0 with no signal.
//! - `ERRORS`: frames whose count broke from the stable value and then went
//!   back to it - sync glitches, e.g. a noise edge on HSYNC (+1 line) or on
//!   VSYNC (the frame split in two). A real mode change (a new stable count)
//!   is not counted.
//! - `LINE_HZ`, `FRAME_MHZ`: rates averaged over about a second.

use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
use embassy_rp::pac;
use embassy_rp::peripherals::PIO1;
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{Common, Config, FifoJoin, StateMachine};
use embassy_time::{Duration, Instant, WithTimeout};
use crate::capture::{PIN_HSYNC, PIN_VSYNC};

pub static LINES: AtomicU32 = AtomicU32::new(0);
pub static ERRORS: AtomicU32 = AtomicU32::new(0);
pub static LINE_HZ: AtomicU32 = AtomicU32::new(0);
pub static FRAME_MHZ: AtomicU32 = AtomicU32::new(0);

/// Bumped whenever something disturbs the sync inputs on purpose (polarity
/// detection flips the pad inversion, which can fake an edge). The next few
/// counts are then ignored rather than logged as glitches.
static EPOCH: AtomicU32 = AtomicU32::new(0);

pub fn disturb() {
    EPOCH.fetch_add(1, Relaxed);
}

/// Frames with the same count before it is taken as the line count.
const STABLE_RUN: u32 = 8;
/// Counts to ignore after a disturbance or signal loss: more than the joined
/// RX FIFO holds (8), so every count from before it is flushed.
const SETTLE: u32 = 10;
/// Anything above this is a partial or start-up count.
const MAX_LINES: u32 = 1024;
/// Rate averaging window.
const WINDOW_US: u64 = 1_000_000;

pub struct SyncCounter {
    _common: Common<'static, PIO1>,
    sm: StateMachine<'static, PIO1, 0>,
}

impl SyncCounter {
    pub fn new(mut common: Common<'static, PIO1>, mut sm: StateMachine<'static, PIO1, 0>) -> Self {
        // X counts down from all-ones, one per HSYNC edge; ~X is the count.
        // "pin 0" is HSYNC (IN base) and the JMP pin is VSYNC. A frame ends
        // at the first edge seen with VSYNC asserted after it was deasserted;
        // that edge counts toward the frame it ends, so each count is exactly
        // the lines from one VSYNC to the next. The first push after start-up
        // (~0) and the first partial frame are dropped by the task.
        let prg = pio_asm!(
            "done:",
            "    mov isr, ~x",
            "    push noblock",         // never stall: a full FIFO drops counts
            "    mov x, ~null",
            "hi:",                      // VSYNC asserted
            "    wait 0 pin 0",
            "    wait 1 pin 0",         // HSYNC leading edge
            "    jmp x-- h1",
            "h1:",
            "    jmp pin hi",
            "lo:",                      // VSYNC deasserted
            "    wait 0 pin 0",
            "    wait 1 pin 0",
            "    jmp x-- l1",
            "l1:",
            "    jmp pin done",         // VSYNC leading edge: frame complete
            "    jmp lo",
        );
        let loaded = common.load_program(&prg.program);
        let mut cfg = Config::default();
        cfg.use_program(&loaded, &[]);
        cfg.fifo_join = FifoJoin::RxOnly;
        sm.set_config(&cfg);
        // embassy only takes these as PIO1-owned pins, which would take them
        // from PIO0, so they go straight into the SM's registers instead.
        let regs = pac::PIO1.sm(0);
        regs.pinctrl().modify(|w| w.set_in_base(PIN_HSYNC as u8));
        regs.execctrl().modify(|w| w.set_jmp_pin(PIN_VSYNC as u8));
        sm.set_enable(true);
        Self { _common: common, sm }
    }
}

#[embassy_executor::task]
pub async fn sync_task(mut c: SyncCounter) -> ! {
    let mut epoch = EPOCH.load(Relaxed);
    let mut settle = SETTLE;
    // Stable count, the run of identical counts behind it, and counts that
    // broke from the stable value but haven't been judged yet.
    let (mut stable, mut cand, mut run, mut pending) = (0u32, 0u32, 0u32, 0u32);
    // Rate window: start time, lines and frames since.
    let mut win: Option<Instant> = None;
    let (mut win_lines, mut win_frames) = (0u32, 0u32);

    loop {
        // A count that waited in the FIFO has a late timestamp, and a full
        // FIFO may have dropped counts: neither can bound a rate window.
        let fresh = c.sm.rx().empty();
        let lost = c.sm.rx().full();
        let got = c.sm.rx().wait_pull().with_timeout(Duration::from_millis(100)).await;
        let now = Instant::now();

        let Ok(n) = got else {
            // No frame in 100 ms: no signal (or no HSYNC).
            stable = 0;
            run = 0;
            pending = 0;
            settle = SETTLE;
            win = None;
            LINES.store(0, Relaxed);
            LINE_HZ.store(0, Relaxed);
            FRAME_MHZ.store(0, Relaxed);
            continue;
        };

        let e = EPOCH.load(Relaxed);
        if e != epoch {
            epoch = e;
            settle = SETTLE;
        }
        if lost {
            win = None;
        }
        if settle > 0 || n == 0 || n > MAX_LINES {
            settle = settle.saturating_sub(1);
            win = None;
            continue;
        }

        // Line count and glitches.
        if n == stable {
            ERRORS.fetch_add(pending, Relaxed);
            pending = 0;
        } else {
            pending += 1;
        }
        if n == cand {
            run += 1;
        } else {
            cand = n;
            run = 1;
        }
        if run >= STABLE_RUN && stable != n {
            // A new mode, not a glitch.
            stable = n;
            pending = 0;
            LINES.store(n, Relaxed);
        }

        // Rates, between two fresh timestamps about a second apart.
        match win {
            None if fresh => {
                win = Some(now);
                win_lines = 0;
                win_frames = 0;
            }
            None => {}
            Some(t0) => {
                win_lines += n;
                win_frames += 1;
                let us = (now - t0).as_micros();
                if fresh && us >= WINDOW_US {
                    LINE_HZ.store((win_lines as u64 * 1_000_000 / us) as u32, Relaxed);
                    FRAME_MHZ.store((win_frames as u64 * 1_000_000_000 / us) as u32, Relaxed);
                    win = Some(now);
                    win_lines = 0;
                    win_frames = 0;
                }
            }
        }
    }
}
