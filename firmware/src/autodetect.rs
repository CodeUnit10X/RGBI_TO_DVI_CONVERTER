//! Auto-detect: switch profile when the source's timing stops fitting the
//! active one, e.g. an EGA card going from a 200-line mode to 350-line when
//! a game starts.
//!
//! It works from sync.rs's live measurement (stable lines per frame and the
//! line rate), so it never interrupts capture to look. Profiles are told
//! apart only by timing, so it can't choose between profiles that share it
//! (Tandy Video I / Video II, IBM CGA and an EGA card in 200-line modes all
//! run 262 lines at 15.70 kHz):
//! while the active profile fits, it does nothing, and the user's choice
//! among look-alikes stands.
//!
//! When the source doesn't fit for `HOLD` (on top of the 8 frames sync.rs
//! needs to call a line count stable, so a game's brief mode-set glitches
//! don't trigger it), it picks a profile that does fit (see `pick`): a
//! saved slot first, which brings that slot's position offsets, and the
//! active card's own profiles over other cards'. A source nothing fits is
//! left alone. The target always fits what was
//! measured, so the switch can't loop.

use core::sync::atomic::{AtomicBool, Ordering::Relaxed};
use embassy_time::{Duration, Instant};
use crate::profile::{Profile, PROFILES};
use crate::save::Record;
use crate::sync;

/// The menu's "Auto detect" setting.
pub static ENABLED: AtomicBool = AtomicBool::new(false);
/// Set at boot when auto-detect rebooted into this profile, so the UI can
/// say so.
pub static ANNOUNCE: AtomicBool = AtomicBool::new(false);

/// How long the source must keep not fitting before switching.
const HOLD: Duration = Duration::from_millis(1000);

pub struct Target {
    pub profile: usize,
    pub slot: Option<usize>,
}

/// Whether `p` fits a source with `lines` per frame at `line_hz`. Lines
/// within 1, since some profile counts are nominal (EGA 350's 366 could
/// really be 367); line rate within 1%, which separates 15.70 kHz from
/// EGA's 21.85 kHz. A rate of 0 (not yet measured) matches on lines alone.
/// Where two profiles both fit (a 263-line source would fit Tandy's 262 and
/// the C128's 264), `pick` prefers the exact count.
pub fn fits(p: &Profile, lines: u32, line_hz: u32) -> bool {
    let rate_ok = line_hz == 0 || {
        let want = p.hsync_hz as u32;
        line_hz.abs_diff(want) * 100 <= want
    };
    lines.abs_diff(p.lines) <= 1 && rate_ok
}

pub struct Detector {
    since: Option<Instant>,
}

impl Detector {
    pub const fn new() -> Self {
        Self { since: None }
    }

    /// Forget a pending mismatch (after a manual change, or while paused).
    pub fn reset(&mut self) {
        self.since = None;
    }

    /// Call regularly (the UI tick). Returns where to switch once the source
    /// has not fit the active profile for `HOLD`.
    pub fn poll(
        &mut self,
        active: usize,
        records: &[Option<Record>],
        last_slot: Option<usize>,
    ) -> Option<Target> {
        let lines = sync::LINES.load(Relaxed);
        let hz = sync::LINE_HZ.load(Relaxed);
        if !ENABLED.load(Relaxed) || lines == 0 || fits(&PROFILES[active], lines, hz) {
            self.since = None;
            return None;
        }
        let now = Instant::now();
        let since = *self.since.get_or_insert(now);
        if now - since < HOLD {
            return None;
        }
        self.since = None;
        pick(active, lines, hz, records, last_slot)
    }
}

/// The best fitting target, ranked by: a saved slot over bare defaults (it
/// carries the user's offsets), the most recently used slot, the active
/// profile's own card, an exact line count, then table / slot order.
fn pick(
    active: usize,
    lines: u32,
    hz: u32,
    records: &[Option<Record>],
    last_slot: Option<usize>,
) -> Option<Target> {
    let card = PROFILES[active].card;
    let rank = |profile: usize, slot: Option<usize>| {
        let p = &PROFILES[profile];
        (
            slot.is_some(),
            slot.is_some() && slot == last_slot,
            p.card == card,
            p.lines == lines,
        )
    };
    let slots = records.iter().enumerate().filter_map(|(i, r)| {
        let r = (*r)?;
        Some(Target { profile: r.profile_id as usize, slot: Some(i) })
    });
    let bare = (0..PROFILES.len()).map(|profile| Target { profile, slot: None });
    // max_by_key keeps the last of equals; rev() so earlier entries win ties.
    let all: heapless::Vec<Target, 32> = slots.chain(bare).collect();
    all.into_iter()
        .rev()
        .filter(|t| fits(&PROFILES[t.profile], lines, hz))
        .max_by_key(|t| rank(t.profile, t.slot))
}
