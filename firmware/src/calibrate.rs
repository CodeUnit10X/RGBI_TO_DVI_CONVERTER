//! Automatic calibration of the horizontal sampling position.
//!
//! 1. Sampling phase (sub-pixel): sweep hdelay over the 11 clocks of one
//!    pixel, count frame-to-frame differences at each, and pick the center of
//!    the stable window. Needs a static picture with some detail.
//! 2. Whole-dot alignment: in 320-wide content every pixel covers two dots
//!    starting on an even dot, so color changes fall on even boundaries.
//!    If nearly all changes fall on odd boundaries, the window is one dot
//!    off; try one dot each way and keep whichever shows more content at the
//!    picture edges. 640-wide content gives no parity information.
//!

use embassy_time::{Duration, Instant, Timer};

use crate::capture::{
    pixel, Command, Params, SampleFormat, CLKS_PER_DOT, CMD, CONSUMER_CALIBRATE, FRAMES, LINES,
    MONO2, WIDTH, WORDS_PER_LINE,
};

/// `stability` compares snapshots of every `SNAP_STRIDE`-th word of each line,
/// not full frames: a second full EGA frame wouldn't fit in RAM. Whole words are
/// kept, so the diff is an exact nibble count over 1/SNAP_STRIDE of the words.
pub const SNAP_STRIDE: usize = 4;
pub const SNAP_WORDS_PER_LINE: usize = WORDS_PER_LINE / SNAP_STRIDE;
pub const SNAP_WORDS: usize = SNAP_WORDS_PER_LINE * LINES;
pub type Snapshot = [u32; SNAP_WORDS];
const _: () = assert!(MONO2.words_per_line / SNAP_STRIDE * MONO2.lines <= SNAP_WORDS);

fn is_mono() -> bool {
    crate::profile::active().layout.format == SampleFormat::Mono2
}

/// (words per line, lines) the passes below walk. MDA frames have their own
/// shape; every other layout is read as an RGBI4 frame, EGA 350's included
/// (its first 19,200 words, which is enough to compare phases).
fn grid() -> (usize, usize) {
    if is_mono() { (MONO2.words_per_line, MONO2.lines) } else { (WORDS_PER_LINE, LINES) }
}

/// Fewer color changes per frame than this: not enough detail to calibrate.
const MIN_TRANSITIONS: u32 = 400;
/// Largest frame-to-frame difference (over 3 frame pairs) still counted as a
/// static picture; a blinking cursor stays well below this. 2000 is the
/// full-frame value, scaled to the words a snapshot samples. The scaled limit
/// has not been verified on hardware.
const MOVING_LIMIT: u32 = 2000 / SNAP_STRIDE as u32;
/// Fraction (in tenths) of changes on one parity that counts as decisive.
const PARITY_TENTHS: u32 = 9;

/// A sweep position counts as stable if its frame-to-frame difference is
/// within 1/STABLE_REL_DIV (12.5 %) of the best position, plus a small
/// absolute allowance so a blinking cursor or a few noisy pixels on an
/// otherwise clean picture don't break the window.
const STABLE_REL_DIV: u32 = 8;
/// Full-frame value scaled like MOVING_LIMIT.
const STABLE_ABS: u32 = 16 / SNAP_STRIDE as u32;
/// The picture-edge test only decides the direction if one candidate shows
/// clearly more non-black edge dots than the other; otherwise (usually both
/// zero, black borders) the profile default breaks the tie.
const EDGE_MARGIN: u32 = 16;

/// Clocks swept on each side of the current hdelay. 2 x SPREAD + 1 positions
/// = exactly one dot, which the circular window search relies on.
const SPREAD: u32 = CLKS_PER_DOT / 2;
const _: () = assert!(2 * SPREAD + 1 == CLKS_PER_DOT);


pub struct Report {
    pub after: u32,
    /// Stable window width in clocks (0 if the sweep didn't run).
    pub window: usize,
    /// Color changes counted in one frame.
    pub transitions: u32,
    pub parity: &'static str,
    pub result: &'static str,
}

pub async fn wait_frame(after: u32, timeout_ms: u64) -> Option<(&'static [u32], u32)> {
    let deadline = Instant::now() + Duration::from_millis(timeout_ms);
    loop {
        if let Some((f, n)) = FRAMES.acquire(CONSUMER_CALIBRATE) {
            if n > after {
                return Some((f, n));
            }
        }
        if Instant::now() >= deadline {
            return None;
        }
        Timer::after_millis(1).await;
    }
}

/// Restart capture with `p`; returns a frame number after which every frame
/// uses the new settings.
async fn restart(p: &Params) -> Option<u32> {
    CMD.signal(Command::Start(*p));
    Timer::after_millis(2).await;
    let n = FRAMES.frame_count();
    wait_frame(n, 500).await.map(|(_, n)| n) // discard one to be safe
}

/// Next complete frame captured with `p`.
async fn frame_with(p: &Params) -> Option<&'static [u32]> {
    let n = restart(p).await?;
    wait_frame(n, 500).await.map(|(f, _)| f)
}

/// Copy every `SNAP_STRIDE`-th word of every line of `f` into `dst`.
fn snapshot_into(dst: &mut Snapshot, f: &[u32]) {
    let (wpl, lines) = grid();
    let snap_wpl = wpl / SNAP_STRIDE;
    for y in 0..lines {
        for i in 0..snap_wpl {
            dst[y * snap_wpl + i] = f[y * wpl + i * SNAP_STRIDE];
        }
    }
}

/// Exact nibble diff (pairs of dots on MDA) between a previous snapshot and a live frame, read
/// from the live frame at the same word stride the snapshot was taken at.
fn diffs_sampled(snap: &Snapshot, f: &[u32]) -> u32 {
    let mut d = 0;
    let (wpl, lines) = grid();
    let snap_wpl = wpl / SNAP_STRIDE;
    for y in 0..lines {
        for i in 0..snap_wpl {
            let mut v = snap[y * snap_wpl + i] ^ f[y * wpl + i * SNAP_STRIDE];
            while v != 0 {
                d += (v & 0xF != 0) as u32;
                v >>= 4;
            }
        }
    }
    d
}

/// Color changes between horizontally adjacent dots: (at even x, at odd x),
/// where a change "at x" is between dots x-1 and x.
fn transitions(f: &[u32]) -> (u32, u32) {
    let (mut even, mut odd) = (0, 0);
    if is_mono() {
        let wpl = MONO2.words_per_line;
        for y in 0..MONO2.lines {
            let px = |x: usize| (f[y * wpl + x / 16] >> (2 * (x % 16))) & 3;
            for x in 1..MONO2.width {
                if px(x) != px(x - 1) {
                    if x % 2 == 0 {
                        even += 1;
                    } else {
                        odd += 1;
                    }
                }
            }
        }
        return (even, odd);
    }
    for y in 0..LINES {
        let mut prev = pixel(f, 0, y);
        for x in 1..WIDTH {
            let c = pixel(f, x, y);
            if c != prev {
                if x % 2 == 0 {
                    even += 1;
                } else {
                    odd += 1;
                }
            }
            prev = c;
        }
    }
    (even, odd)
}

/// Non-black dots in the two outermost columns on each side.
fn edge_content(f: &[u32]) -> u32 {
    let mut n = 0;
    for y in 0..LINES {
        for x in [0, 1, WIDTH - 2, WIDTH - 1] {
            n += (pixel(f, x, y) != 0) as u32;
        }
    }
    n
}

/// Frame-to-frame differences over 3 frame pairs at the current settings.
async fn stability(p: &Params, snap: &mut Snapshot) -> Option<u32> {
    let n0 = restart(p).await?;
    let (f, mut n) = wait_frame(n0, 500).await?;
    snapshot_into(snap, f);
    let mut total = 0;
    for _ in 0..3 {
        let (f, m) = wait_frame(n, 500).await?;
        total += diffs_sampled(snap, f);
        snapshot_into(snap, f);
        n = m;
    }
    Some(total)
}

/// Longest run of stable positions (diffs <= thr), treating `diffs` as a
/// circle: the 11 positions span exactly one dot, so the position after the
/// last one is the same phase as the first. Returns (middle index, run
/// length), or None if every position is stable (no edge to find it from).
fn stable_window(diffs: &[u32], thr: u32) -> Option<(usize, usize)> {
    let n = diffs.len();
    // Start just after an unstable position, so no run is split by the wrap.
    let u = diffs.iter().position(|&d| d > thr)?;
    let (mut best_s, mut best_len) = (0, 0);
    let (mut run_s, mut run_len) = (0, 0);
    for k in 1..=n {
        let i = u + k; // unwrapped index; the array slot is i % n
        if diffs[i % n] <= thr {
            if run_len == 0 {
                run_s = i;
            }
            run_len += 1;
            if run_len > best_len {
                best_len = run_len;
                best_s = run_s;
            }
        } else {
            run_len = 0;
        }
    }
    // Middle of the run, wrapped back into 0..n. The in-sweep position is
    // always the one closest to the current setting, so the picture doesn't
    // jump by a dot.
    Some(((best_s + best_len / 2) % n, best_len))
}



/// Calibrate `p.hdelay` from the current picture. `default_hdelay` is the
/// active profile's default, used to choose the direction of a one-dot
/// correction when the picture can't. On failure the original value is
/// restored and `result` says why.
pub async fn calibrate(p: &mut Params, default_hdelay: u32, snap: &mut Snapshot) -> Report {
    let before = p.hdelay;
    let mut r = Report {
        after: before,
        window: 0,
        transitions: 0,
        parity: "not checked",
        result: "ok",
    };

    // 1. Is there enough detail to work with?
    let Some(f) = frame_with(p).await else {
        r.result = "no signal";
        return r;
    };
    let (e, o) = transitions(f);
    r.transitions = e + o;
    if e + o < MIN_TRANSITIONS {
        r.result = "not enough picture detail; kept current settings";
        return r;
    }

    // 2. Sampling phase: sweep +/-5 clocks (one full pixel).
    let center = p.hdelay;
    let mut diffs = [0u32; CLKS_PER_DOT as usize];
    for (i, d) in diffs.iter_mut().enumerate() {
        p.hdelay = center - SPREAD + i as u32;
        match stability(p, snap).await {
            Some(t) => *d = t,
            None => {
                p.hdelay = center;
                let _ = restart(p).await;
                r.result = "signal lost during calibration; kept current settings";
                return r;
            }
        }
    }

    let mn = *diffs.iter().min().unwrap();
    let thr = mn + mn / STABLE_REL_DIV + STABLE_ABS;
    match stable_window(&diffs, thr) {
        Some((mid, len)) if mn <= MOVING_LIMIT && len >= 4 => {
            p.hdelay = center - SPREAD + mid as u32;
            r.window = len;
        }
        _ => {
            // Changing picture, no clear window, or no edges to find one.
            p.hdelay = center;
            let _ = restart(p).await;
            r.result = "picture changing or no clear sampling window; kept current settings";
            return r;
        }
    }

    // 3. Whole-dot alignment from 2-dot pixel pairing. MDA has no 2-dot modes.
    if is_mono() {
        r.parity = "not checked (no 320-wide modes)";
    } else if let Some(f) = frame_with(p).await {
        let (e, o) = transitions(f);
        let total = e + o;
        if total >= MIN_TRANSITIONS && o * 10 >= total * PARITY_TENTHS {
            // Pairs straddle odd dots: one dot off, direction unknown. Both
            // directions fix the pairing; only one centers the picture.
            let chosen = p.hdelay;
            let mut early = *p;
            early.hdelay = chosen - CLKS_PER_DOT;
            let mut late = *p;
            late.hdelay = chosen + CLKS_PER_DOT;
            let ce = frame_with(&early).await.map(edge_content);
            let cl = frame_with(&late).await.map(edge_content);
            match (ce, cl) {
                // The picture reaches the edges: keep the one showing more.
                (Some(ce), Some(cl)) if ce.abs_diff(cl) > EDGE_MARGIN => {
                    p.hdelay = if cl > ce { late.hdelay } else { early.hdelay };
                    r.parity = "was one dot off; corrected (picture edges)";
                }
                // Edges don't decide it: take the one nearer the profile default.
                (Some(_), Some(_)) => {
                    let d_early = early.hdelay.abs_diff(default_hdelay);
                    let d_late = late.hdelay.abs_diff(default_hdelay);
                    p.hdelay = if d_late < d_early { late.hdelay } else { early.hdelay };
                    r.parity = "was one dot off; corrected (profile default)";
                }
                // A test frame didn't arrive: keep the phase result, no dot change.
                _ => {
                    r.parity = "dot check failed; dot alignment not corrected";
                }
            }
        } else if total >= MIN_TRANSITIONS && e * 10 >= total * PARITY_TENTHS {
            r.parity = "aligned (2-dot pixels pair correctly)";
        } else {
            r.parity = "no 320-wide content; dot alignment not checked";
        }
    }

    let _ = restart(p).await;
    r.after = p.hdelay;
    r
}