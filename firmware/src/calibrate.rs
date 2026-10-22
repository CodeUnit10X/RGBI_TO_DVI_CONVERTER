//! Automatic calibration of the horizontal sampling position.
//!
//! 1. Sampling phase (sub-pixel): sweep hdelay over the 11 clocks of one
//!    pixel, count frame-to-frame differences at each, and pick the centre of
//!    the stable window. Needs a static picture with some detail.
//! 2. Whole-dot alignment: in 320-wide content every pixel covers two dots
//!    starting on an even dot, so colour changes fall on even boundaries.
//!    If nearly all changes fall on odd boundaries, the window is one dot
//!    off; try one dot each way and keep whichever shows more content at the
//!    picture edges. 640-wide content gives no parity information.
//!
//! Runs on the console task (it uses the console's frame-store slot).

use embassy_time::{Duration, Instant, Timer};

use crate::capture::{
    pixel, Command, Frame, Params, CLKS_PER_DOT, CMD, CONSUMER_CONSOLE, FRAMES, LINES, WIDTH,
};

/// Fewer colour changes per frame than this: not enough detail to calibrate.
const MIN_TRANSITIONS: u32 = 400;
/// Smallest frame-to-frame difference (3 frame pairs) still counted as a
/// static picture; a blinking cursor stays well below this.
const MOVING_LIMIT: u32 = 2000;
/// Fraction (in tenths) of changes on one parity that counts as decisive.
const PARITY_TENTHS: u32 = 9;

pub struct Report {
    #[cfg_attr(not(feature = "console"), allow(dead_code))]
    pub before: u32,
    pub after: u32,
    /// Stable window width in clocks (0 if the sweep didn't run).
    pub window: usize,
    /// Colour changes counted in one frame.
    pub transitions: u32,
    pub parity: &'static str,
    pub result: &'static str,
}

pub async fn wait_frame(after: u32, timeout_ms: u64) -> Option<(&'static Frame, u32)> {
    let deadline = Instant::now() + Duration::from_millis(timeout_ms);
    loop {
        if let Some((f, n)) = FRAMES.acquire(CONSUMER_CONSOLE) {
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
async fn frame_with(p: &Params) -> Option<&'static Frame> {
    let n = restart(p).await?;
    wait_frame(n, 500).await.map(|(f, _)| f)
}

pub fn nibble_diffs(a: &Frame, b: &Frame) -> u32 {
    let mut d = 0;
    for (x, y) in a.iter().zip(b.iter()) {
        let mut v = x ^ y;
        while v != 0 {
            d += (v & 0xF != 0) as u32;
            v >>= 4;
        }
    }
    d
}

/// Colour changes between horizontally adjacent dots: (at even x, at odd x),
/// where a change "at x" is between dots x-1 and x.
fn transitions(f: &Frame) -> (u32, u32) {
    let (mut even, mut odd) = (0, 0);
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
fn edge_content(f: &Frame) -> u32 {
    let mut n = 0;
    for y in 0..LINES {
        for x in [0, 1, WIDTH - 2, WIDTH - 1] {
            n += (pixel(f, x, y) != 0) as u32;
        }
    }
    n
}

/// Frame-to-frame differences over 3 frame pairs at the current settings.
async fn stability(p: &Params, snap: &mut Frame) -> Option<u32> {
    let n0 = restart(p).await?;
    let (f, mut n) = wait_frame(n0, 500).await?;
    snap.copy_from_slice(&f[..]);
    let mut total = 0;
    for _ in 0..3 {
        let (f, m) = wait_frame(n, 500).await?;
        total += nibble_diffs(snap, f);
        snap.copy_from_slice(&f[..]);
        n = m;
    }
    Some(total)
}

/// Calibrate `p.hdelay` from the current picture. On failure the original
/// value is restored and `result` says why.
pub async fn calibrate(p: &mut Params, snap: &mut Frame) -> Report {
    let before = p.hdelay;
    let mut r = Report {
        before,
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
    let centre = p.hdelay;
    let mut diffs = [0u32; CLKS_PER_DOT as usize];
    for (i, d) in diffs.iter_mut().enumerate() {
        p.hdelay = centre - 5 + i as u32;
        match stability(p, snap).await {
            Some(t) => *d = t,
            None => {
                p.hdelay = centre;
                let _ = restart(p).await;
                r.result = "signal lost during calibration; kept current settings";
                return r;
            }
        }
    }
    let mn = *diffs.iter().min().unwrap();
    let thr = mn + mn / 8 + 16;
    let (mut best_s, mut best_len, mut i) = (0usize, 0usize, 0usize);
    while i < diffs.len() {
        if diffs[i] > thr {
            i += 1;
            continue;
        }
        let s = i;
        while i < diffs.len() && diffs[i] <= thr {
            i += 1;
        }
        if i - s > best_len {
            best_len = i - s;
            best_s = s;
        }
    }
    if mn > MOVING_LIMIT || best_len < 4 || best_len == diffs.len() {
        // Changing picture, no clear window, or no edges to find one.
        p.hdelay = centre;
        let _ = restart(p).await;
        r.result = "picture changing or no clear sampling window; kept current settings";
        return r;
    }
    p.hdelay = centre - 5 + (best_s + best_len / 2) as u32;
    r.window = best_len;

    // 3. Whole-dot alignment from 2-dot pixel pairing.
    if let Some(f) = frame_with(p).await {
        let (e, o) = transitions(f);
        let total = e + o;
        if total >= MIN_TRANSITIONS && o * 10 >= total * PARITY_TENTHS {
            // Pairs straddle odd dots: one dot off. Try both directions and
            // keep the one showing more content at the picture edges.
            let chosen = p.hdelay;
            let mut early = *p;
            early.hdelay = chosen - CLKS_PER_DOT;
            let mut late = *p;
            late.hdelay = chosen + CLKS_PER_DOT;
            let ce = frame_with(&early).await.map(edge_content).unwrap_or(0);
            let cl = frame_with(&late).await.map(edge_content).unwrap_or(0);
            p.hdelay = if cl > ce { late.hdelay } else { early.hdelay };
            r.parity = "was one dot off; corrected";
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