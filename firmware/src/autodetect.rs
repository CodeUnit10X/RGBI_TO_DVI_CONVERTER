//! Auto-detect: switch profile when the source's timing stops fitting the
//! active one, e.g. an EGA card going from a 200-line mode to 350-line when
//! a game starts.
//!
//! It uses sync.rs's live measurement (stable lines per frame and line rate),
//! so it never interrupts capture. Timing can't separate profiles that share
//! it (Tandy Video I and II, IBM CGA and an EGA card in 200-line modes all run
//! 262 lines at 15.70 kHz), so while the active profile fits, nothing changes,
//! with one exception.
//!
//! The exception is a Tandy profile that other signs contradict. Video I
//! starts VSYNC before HSYNC; Video II and an EGA card start them together
//! (sync.rs's `Phase`). Of those two, only EGA drives its secondary colors
//! (`sync::secondary`), but not in every picture, so it may look like Video II
//! until a bright color shows. An EGA profile is never left because of this.
//!
//! These signs only correct a profile nobody picked: one the
//! user chose in System, or loaded or saved as a slot, stays until the timing
//! stops fitting, the signal goes away for `LOST` (maybe another machine), or
//! auto-detect is turned on again.
//!
//! When the source hasn't fit for `HOLD` (`HOLD_SLOW` if the line rate isn't
//! known or only the signs object), `pick` chooses a profile that does, with
//! its default settings. The hold is on top of the 8 frames sync.rs needs to
//! call a line count stable, so brief mode-set glitches don't trigger a switch.
//! A source that nothing fits is left alone. The target always fits what was
//! measured, so the switch can't loop.
//!
//! Save slots are never loaded or changed here: that is the user's choice,
//! from the menu.

use core::sync::atomic::{AtomicBool, Ordering::Relaxed};
use embassy_time::{Duration, Instant};
use crate::profile::{Card, Profile, PROFILES};
use crate::sync::{self, Phase};

/// The menu's "Auto detect" setting.
pub static ENABLED: AtomicBool = AtomicBool::new(false);
/// Set at boot when auto-detect rebooted into this profile, so the UI can
/// say so.
pub static ANNOUNCE: AtomicBool = AtomicBool::new(false);

/// How long the source must keep not fitting before switching. Longer than two
/// `LINE_HZ_FAST` windows take to disagree with the active profile by chance.
const HOLD: Duration = Duration::from_millis(400);
const HOLD_SLOW: Duration = Duration::from_millis(1000);
/// How long the signal must be gone before the user's choice of profile no
/// longer counts. Longer than a mode change takes.
const LOST: Duration = Duration::from_millis(2000);

/// Whether `p` fits a source with `lines` per frame at `line_hz`. Lines match
/// within 1, since some profile counts are nominal (EGA 350's 366 could really
/// be 367). The line rate matches within 0.5%, which separates EGA's 21.85 kHz
/// from its 40-column text at 21.62 kHz (1.1% lower); a rate of 0 (not yet measured) matches on lines alone.
/// Where two profiles fit (263 lines is within 1 of Tandy's 262 and the C128's
/// 264), `pick` prefers the exact count.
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

    /// Whether these say the source isn't `p`'s hardware. Never true when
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
    pub fn choose(&mut self) {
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
