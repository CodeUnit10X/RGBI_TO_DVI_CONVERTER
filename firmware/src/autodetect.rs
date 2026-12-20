//! Autodetect is on by default and is useful when first connecting to
//! a system, or as often was the case in these old games; a switch in
//! modes mid game.  For example Space Quest 1 would switch to 40 col
//! text mode whenever you looked at the inventory.
//! Autodetect was designed with minimizing DVI resyncs so it was seemless
//! as possible.  That say on some mode changes the monitor will lose sync
//! briefly as a new clock is set.
//! It will switch the profile if the source's timing not longer matches the
//! active profile.  For example on my EGA card it defaults to EGA Hi-Res
//! then when i run a game like Space Quest it shifts to EGA (200 lines).
//! The sync module is always performing a live measure of the sources timing
//! and uses this information to determine the profile.
//! It is limited though as it uses stable lines per frame and line rate, and
//! cannot distinguish between some profiles, i.e. Tandy video 1/2, IBM CGA
//! and EGA (200), as these modes all share line count and h sync rate.
//! We can detect Tandy video 1 versus Tandy video 2 as I've observed that
//! Tandy video 1 starts vsync before hsync and the latter (as well as EGA)
//! start them both together.
//! We can determine EGA by watching for secondary colors being driven.
//! This is not totally fool proof as it depends on the content being displayed,
//! but we make our best attempt.
//!
//! Some built in graphics cards do weird things like the Tandys drive
//! G` and older Tandy's drop 12 V on pin 7.  Which can damage the converter
//! boards input chip.

use core::sync::atomic::{AtomicBool, Ordering::Relaxed};
use embassy_time::{Duration, Instant};
use crate::profile::{Card, Profile, PROFILES};
use crate::sync::{self, Phase};

/// The menu's "Auto detect" setting. At power-up it comes from the last-used
/// slot, or is on if there is none (main.rs).
pub static ENABLED: AtomicBool = AtomicBool::new(false);

/// The time the source timing must mismatch the current profile before we do
/// a switch.
/// Must exceed 2 * `LINE_HZ_FAST` windows take to disagree with the active profile by chance.
const HOLD: Duration = Duration::from_millis(400);
const HOLD_SLOW: Duration = Duration::from_millis(1000);
/// How long the signal must be gone before the user's choice of profile no
/// longer counts. Longer than a mode change takes.
const LOST: Duration = Duration::from_millis(2000);

/// Whether the Profile fits a source's timing.  The line rate must match within 0.5%, this
/// differentiates between EGA's 21.85 kHz and EGA 40 col text at 21.62 kHz.
/// If two profiles fit the sources timing information, it prefers the exact match in
/// line rate.
pub fn fits(p: &Profile, lines: u32, line_hz: u32) -> bool {
    let rate_ok = line_hz == 0 || {
        let want = p.hsync_hz as u32;
        line_hz.abs_diff(want) * 200 <= want
    };
    lines.abs_diff(p.lines) <= 1 && rate_ok
}

/// What the sync counter can tell about the hardware beyond its rates.
#[derive(Clone, Copy)]
struct Signs {
    phase: Option<Phase>,
    /// An EGA card: secondary color, with the syncs starting together. With
    /// VSYNC early it would be a Video I Tandy, whatever its pin 7 does.
    ega: bool,
}

impl Signs {
    fn read() -> Self {
        let phase = sync::phase();
        Self { phase, ega: phase == Some(Phase::Together) && sync::secondary() }
    }

    /// Whether these say the source isn't the Profile's hardware. Never true when
    /// either side is unknown, or for a profile with no `sync_phase`.
    fn rule_out(&self, p: &Profile) -> bool {
        match (p.sync_phase, self.phase) {
            (Some(want), Some(got)) => want != got || self.ega,
            _ => false,
        }
    }
}

pub struct Detector {
    since: Option<Instant>,
    /// The user picked the active profile (System, or a slot), so `Signs`
    /// mustn't overrule it.
    chosen: bool,
    /// There has been a signal, and since when it has been gone.
    seen: bool,
    lost: Option<Instant>,
}

impl Detector {
    pub const fn new(chosen: bool) -> Self {
        Self { since: None, chosen, seen: false, lost: None }
    }

    /// Forget a pending mismatch (after a manual change, or while paused).
    pub fn reset(&mut self) {
        self.since = None;
        self.lost = None;
    }

    /// The user picked the active profile.
    pub fn chosen(&mut self) {
        self.chosen = true;
    }

    /// The user turned auto-detect on: look at the `Signs` again.
    pub fn recheck(&mut self) {
        self.chosen = false;
    }

    /// Call regularly (the UI tick). Returns the profile to switch to once
    /// the source has not fit the active one for `HOLD`.
    pub fn poll(&mut self, active: usize) -> Option<usize> {
        if !ENABLED.load(Relaxed) {
            self.reset();
            return None;
        }
        let now = Instant::now();
        let lines = sync::LINES.load(Relaxed);
        if lines == 0 {
            self.since = None;
            if self.seen && now - *self.lost.get_or_insert(now) >= LOST {
                // Possibly another machine next: the choice was for this one.
                self.chosen = false;
                self.seen = false;
            }
            return None;
        }
        self.seen = true;
        self.lost = None;

        let hz = sync::LINE_HZ_FAST.load(Relaxed);
        let signs = Signs::read();
        let p = &PROFILES[active];
        let timing_ok = fits(p, lines, hz);
        if timing_ok && (self.chosen || !signs.rule_out(p)) {
            self.since = None;
            return None;
        }
        let hold = if timing_ok || hz == 0 { HOLD_SLOW } else { HOLD };
        if now - *self.since.get_or_insert(now) < hold {
            return None;
        }
        // If nothing fits, keep looking: the next reading may.
        let to = pick(active, lines, hz, signs).filter(|&i| i != active)?;
        self.since = None;
        self.chosen = false;
        Some(to)
    }
}

/// The best fitting profile, ranked by: not ruled out by `signs`, an EGA one
/// if they say EGA, the active profile's own card, an exact line count, then
/// table order.
fn pick(active: usize, lines: u32, hz: u32, signs: Signs) -> Option<usize> {
    let card = PROFILES[active].card;
    // max_by_key keeps the last of equals; rev() so earlier entries win ties.
    (0..PROFILES.len())
        .rev()
        .filter(|&i| fits(&PROFILES[i], lines, hz))
        .max_by_key(|&i| {
            let p = &PROFILES[i];
            (!signs.rule_out(p), signs.ega && p.card == Card::Ega, p.card == card, p.lines == lines)
        })
}
