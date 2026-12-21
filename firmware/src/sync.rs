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
//! What it gives (all atomics, read by the Info page and auto-detect):
//! - `LINES`: the stable lines per frame (the same count 8 frames running),
//!   0 with no signal.
//! - `ERRORS`: frames whose count broke from the stable value and then went
//!   back to it - sync glitches, e.g. a noise edge on HSYNC (+1 line) or on
//!   VSYNC (the frame split in two). A real mode change (a new stable count)
//!   is not counted.
//! - `LINE_HZ`, `FRAME_MHZ`: rates averaged over about a second.
//! - `LINE_HZ_FAST`: the line rate over about 0.2 s, for auto-detect.
//! - `phase()`, `LEAD_NS`: how long VSYNC's leading edge comes before HSYNC's,
//!   from PIO1 SM1. It tells some video hardware apart: see `Phase`.
//! - `secondary()`: whether EGA's secondary blue (B') carries its own video, from
//!   PIO1 SM2. Only on boards that wire it (`board::HAS_EGA`).

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use embassy_rp::pac;
use embassy_rp::peripherals::PIO1;
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{Common, Config, FifoJoin, ShiftConfig, ShiftDirection, StateMachine};
use embassy_time::{Duration, Instant, WithTimeout};
use crate::board::{HAS_EGA, PIN_BASE};
use crate::capture::{PIN_HSYNC, PIN_VSYNC};

pub static LINES: AtomicU32 = AtomicU32::new(0);
pub static ERRORS: AtomicU32 = AtomicU32::new(0);
pub static LINE_HZ: AtomicU32 = AtomicU32::new(0);
/// 0 from a new line count until its first reading, so it never describes the
/// mode before.
pub static LINE_HZ_FAST: AtomicU32 = AtomicU32::new(0);
pub static FRAME_MHZ: AtomicU32 = AtomicU32::new(0);
/// Time from VSYNC's leading edge to HSYNC being asserted, in ns (0 if HSYNC
/// already is). Only meaningful while `phase()` is known or `LINES` is not 0.
pub static LEAD_NS: AtomicU32 = AtomicU32::new(0);
static PHASE: AtomicU32 = AtomicU32::new(0);

/// Where VSYNC starts relative to HSYNC. Logic analyzer traces: 1.2-2.2 us
/// before it on a Tandy 1000 SX and TX (Video I), within 8 ns of it on a 1000
/// RL (Video II) and on an EGA card in modes 4, 6, 0Dh and 0Eh. One machine of
/// each was measured.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Phase {
    /// VSYNC starts clearly before HSYNC.
    Early = 1,
    /// VSYNC starts with HSYNC (or during it).
    Together = 2,
}

impl Phase {
    /// The gap between the ranges, and anything longer, is neither.
    fn from_lead(ns: u32) -> Option<Self> {
        match ns {
            0..=200 => Some(Self::Together),
            800..=4000 => Some(Self::Early),
            _ => None,
        }
    }
}

/// The stable sync phase, or `None` if unknown.
pub fn phase() -> Option<Phase> {
    match PHASE.load(Relaxed) {
        1 => Some(Phase::Early),
        2 => Some(Phase::Together),
        _ => None,
    }
}

/// Bumped whenever something disturbs the sync inputs on purpose (polarity
/// detection flips the pad inversion, which can fake an edge). The next few
/// counts are then ignored rather than logged as glitches.
static EPOCH: AtomicU32 = AtomicU32::new(0);

pub fn disturb() {
    EPOCH.fetch_add(1, Relaxed);
}

/// Frames with the same count before it is taken as the line count.
const STABLE_RUN: u32 = 8;
static SECONDARY: AtomicBool = AtomicBool::new(false);

/// B' has been on without green since the signal appeared (or since the last
/// polarity check). True says EGA; false says nothing, as an EGA card only
/// drives it for some colors. B' together with green doesn't count: a Tandy
/// 1000 SX puts green on that pin.
pub fn secondary() -> bool {
    SECONDARY.load(Relaxed)
}

/// Lines per frame with B' on without green for the frame to count, and how many such
/// frames in a row it takes. The FIFO holds at most 8 lines per frame.
const SECONDARY_LINES: u32 = 4;
const SECONDARY_RUN: u32 = 30;
/// Frames with the same sync phase before it is believed (half a second).
const PHASE_RUN: u32 = 30;
/// Counts to ignore after a disturbance or signal loss: more than the joined
/// RX FIFO holds (8), so every count from before it is flushed.
const SETTLE: u32 = 10;
/// After the signal comes back, sync breaks aren't counted as errors for this
/// long: a machine starting up reprograms its video (a Tandy's BIOS does at
/// power-on), which breaks the line count and then returns to it.
const GRACE: Duration = Duration::from_secs(5);
/// Anything above this is a partial or start-up count.
const MAX_LINES: u32 = 1024;
/// Rate averaging windows, for the Info page and for auto-detect.
const WINDOW_US: u64 = 1_000_000;
const FAST_WINDOW_US: u64 = 200_000;

/// Measures rates between two fresh timestamps at least `LEN` us apart.
struct RateWindow<const LEN: u64> {
    start: Option<u64>,
    lines: u32,
    frames: u32,
}

impl<const LEN: u64> RateWindow<LEN> {
    const fn new() -> Self {
        Self { start: None, lines: 0, frames: 0 }
    }

    fn reset(&mut self) {
        self.start = None;
    }

    /// Add a frame of `n` lines that ended at `now` (us). Returns the line rate
    /// in Hz and the frame rate in mHz when a window ends.
    fn add(&mut self, n: u32, now: u64, fresh: bool) -> Option<(u32, u32)> {
        let Some(t0) = self.start else {
            if fresh {
                *self = Self { start: Some(now), lines: 0, frames: 0 };
            }
            return None;
        };
        self.lines += n;
        self.frames += 1;
        let us = now - t0;
        if !fresh || us < LEN {
            return None;
        }
        let hz = (self.lines as u64 * 1_000_000 / us) as u32;
        let mhz = (self.frames as u64 * 1_000_000_000 / us) as u32;
        *self = Self { start: Some(now), lines: 0, frames: 0 };
        Some((hz, mhz))
    }
}

pub struct SyncCounter {
    _common: Common<'static, PIO1>,
    sm: StateMachine<'static, PIO1, 0>,
    lead: StateMachine<'static, PIO1, 1>,
    second: StateMachine<'static, PIO1, 2>,
}

impl SyncCounter {
    pub fn new(
        mut common: Common<'static, PIO1>,
        mut sm: StateMachine<'static, PIO1, 0>,
        mut lead: StateMachine<'static, PIO1, 1>,
        mut second: StateMachine<'static, PIO1, 2>,
    ) -> Self {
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

        // SM1 times VSYNC's leading edge to HSYNC asserted, 2 clocks per
        // count. "pin 0" is VSYNC and the JMP pin is HSYNC. The low bit of
        // each word is VSYNC a little later, which is 0 if the edge was only
        // a spike (HSYNC edges can couple short ones onto VSYNC).
        let prg = pio_asm!(
            "    wait 0 pin 0",
            "    wait 1 pin 0",         // VSYNC leading edge
            "    mov x, ~null",
            "count:",
            "    jmp pin done",         // HSYNC asserted
            "    jmp x-- count",
            "done:",
            "    mov isr, ~x",
            "    nop [31]",
            "    in pins, 1",
            "    push noblock",
        );
        let loaded = common.load_program(&prg.program);
        let mut cfg = Config::default();
        cfg.use_program(&loaded, &[]);
        cfg.fifo_join = FifoJoin::RxOnly;
        cfg.shift_in = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Left,
            auto_fill: false,
        };
        lead.set_config(&cfg);
        let regs = pac::PIO1.sm(1);
        regs.pinctrl().modify(|w| w.set_in_base(PIN_VSYNC as u8));
        regs.execctrl().modify(|w| w.set_jmp_pin(PIN_HSYNC as u8));

        // SM2 looks for B' high while green is low, because a Tandy 1000 SX puts
        // green on the same pin. Once per line at most, it pushes the pins 16
        // clocks (1.5 dots, so between dot edges) after it first sees that;
        // `take_second` checks they still show it. B' must have been low since
        // HSYNC, so an input stuck high doesn't count. From "pin 0": green,
        // blue, I, B', R', HSYNC. The JMP pin is green.
        let prg = pio_asm!(
            "    wait 0 pin 5",
            "    wait 1 pin 5 [31]",    // into HSYNC, where video is black
            "    wait 0 pin 3",
            "hunt:",
            "    wait 1 pin 3",
            "    jmp pin hunt",         // green too: keep looking
            "    nop [13]",
            "    jmp pin hunt",
            "    in pins, 4",
            "    push noblock",
        );
        let loaded = common.load_program(&prg.program);
        let mut cfg = Config::default();
        cfg.use_program(&loaded, &[]);
        cfg.fifo_join = FifoJoin::RxOnly;
        cfg.shift_in = ShiftConfig {
            threshold: 32,
            direction: ShiftDirection::Left,
            auto_fill: false,
        };
        second.set_config(&cfg);
        let green = (PIN_BASE + 1) as u8; // board::capture_pins
        let regs = pac::PIO1.sm(2);
        regs.pinctrl().modify(|w| w.set_in_base(green));
        regs.execctrl().modify(|w| w.set_jmp_pin(green));

        sm.set_enable(true);
        lead.set_enable(true);
        second.set_enable(HAS_EGA); // without EGA inputs that pin is a sync
        Self { _common: common, sm, lead, second }
    }

    /// Empty SM2's FIFO; how many lines had B' without green (8 at most).
    fn take_second(&mut self) -> u32 {
        let mut n = 0;
        while let Some(w) = self.second.rx().try_pull() {
            n += (w & 0b1001 == 0b1000) as u32; // B' high, green low
        }
        n
    }

    /// Empty SM1's FIFO; the newest real measurement in it, in ns.
    fn take_lead(&mut self) -> Option<u32> {
        let mut ns = None;
        while let Some(w) = self.lead.rx().try_pull() {
            if w & 1 != 0 {
                let t = (w >> 1) as u64 * 2_000_000_000 / crate::clock::sys_hz() as u64;
                ns = Some(t.min(u32::MAX as u64) as u32);
            }
        }
        ns
    }
}

#[embassy_executor::task]
pub async fn sync_task(mut c: SyncCounter) -> ! {
    let mut epoch = EPOCH.load(Relaxed);
    let mut settle = SETTLE;
    // Stable count, the run of identical counts behind it, and counts that
    // broke from the stable value but haven't been judged yet.
    let (mut stable, mut cand, mut run, mut pending) = (0u32, 0u32, 0u32, 0u32);
    // Sync phase being judged, and the run of frames that agree on it.
    let (mut ph_cand, mut ph_run) = (None, 0u32);
    // Frames in a row with B' active.
    let mut sec_run = 0u32;
    // Whether the last wait timed out (no signal), and until when the signal
    // that came back is still starting up (see GRACE).
    let mut no_signal = true;
    let mut grace_until = Instant::now() + GRACE;
    let mut win = RateWindow::<WINDOW_US>::new();
    let mut fast = RateWindow::<FAST_WINDOW_US>::new();

    loop {
        // A count that waited in the FIFO has a late timestamp, and a full
        // FIFO may have dropped counts: neither can bound a rate window.
        let fresh = c.sm.rx().empty();
        let lost = c.sm.rx().full();
        let got = c.sm.rx().wait_pull().with_timeout(Duration::from_millis(100)).await;
        let now = Instant::now();

        let Ok(n) = got else {
            // No frame in 100 ms: no signal (or no HSYNC).
            no_signal = true;
            stable = 0;
            run = 0;
            pending = 0;
            settle = SETTLE;
            win.reset();
            fast.reset();
            ph_run = 0;
            sec_run = 0;
            PHASE.store(0, Relaxed);
            SECONDARY.store(false, Relaxed);
            LINES.store(0, Relaxed);
            LINE_HZ.store(0, Relaxed);
            LINE_HZ_FAST.store(0, Relaxed);
            FRAME_MHZ.store(0, Relaxed);
            continue;
        };

        if no_signal {
            no_signal = false;
            grace_until = now + GRACE;
        }

        let e = EPOCH.load(Relaxed);
        if e != epoch {
            epoch = e;
            settle = SETTLE;
            // The polarity may have changed, so measure these afresh.
            PHASE.store(0, Relaxed);
            SECONDARY.store(false, Relaxed);
        }
        let lead = c.take_lead();
        let second = c.take_second();
        if lost {
            win.reset();
            fast.reset();
        }
        if settle > 0 || n == 0 || n > MAX_LINES {
            settle = settle.saturating_sub(1);
            win.reset();
            fast.reset();
            ph_run = 0;
            sec_run = 0;
            continue;
        }

        // Secondary color.
        sec_run = if second >= SECONDARY_LINES { sec_run + 1 } else { 0 };
        if sec_run >= SECONDARY_RUN {
            SECONDARY.store(true, Relaxed);
        }

        // Sync phase.
        if let Some(ns) = lead {
            LEAD_NS.store(ns, Relaxed);
            let p = Phase::from_lead(ns);
            if ph_run > 0 && p == ph_cand {
                ph_run += 1;
            } else {
                // Any disagreement makes it unknown again, which also
                // restarts auto-detect's hold: noise can't add up to a switch.
                ph_cand = p;
                ph_run = 1;
                PHASE.store(0, Relaxed);
            }
            if ph_run >= PHASE_RUN {
                PHASE.store(p.map_or(0, |p| p as u32), Relaxed);
            }
        }

        // Line count and glitches.
        if n == stable {
            if now >= grace_until {
                ERRORS.fetch_add(pending, Relaxed);
            }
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
            // Rates so far may mix in the old mode.
            LINE_HZ_FAST.store(0, Relaxed);
            win.reset();
            fast.reset();
        }

        // Rates.
        let us = now.as_micros();
        if let Some((hz, mhz)) = win.add(n, us, fresh) {
            LINE_HZ.store(hz, Relaxed);
            FRAME_MHZ.store(mhz, Relaxed);
        }
        if let Some((hz, _)) = fast.add(n, us, fresh) {
            LINE_HZ_FAST.store(hz, Relaxed);
        }
    }
}
