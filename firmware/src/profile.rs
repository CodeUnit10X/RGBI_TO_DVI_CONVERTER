//! Source-machine profiles (phase 2: multi-system support).
//!
//! A profile is everything that differs between the machines the converter
//! can capture: dot clock (which sets clk_sys), frame geometry, where the
//! picture starts after the sync edges, palette, and whether the source frame
//! rate is close enough to the HDMI output's 59.925 Hz for genlock.
//!
//! The PIO capture programs always run 11 clk_sys cycles per source dot, so a
//! profile's clk_sys is simply `11 x dot clock`:
//!
//!   * 14.31818 MHz (Tandy, CGA, PCjr, Plantronics)  -> 157.5 MHz
//!   * 16.000 MHz   (C128 VDC)                       -> 176.0 MHz
//!
//! clk_sys cannot change while embassy's clock tree (UART baud, timers) is
//! running, so switching between the two clock families reboots the chip: the
//! chosen profile is stored in watchdog scratch register 0, which survives a
//! watchdog reset, and `main` reads it before configuring the clocks. Switching
//! between profiles that share a clock and palette is done live.
//!
//! Numbers marked "nominal" come from the machine's CRTC register values, not
//! from a measurement: check them with the console `s` command and the
//! `hdelay`/`vskip` keys on the real machine, then update the table.

use core::sync::atomic::{AtomicUsize, Ordering};

use embassy_rp::pac;
use embassy_rp::watchdog::Watchdog;
use crate::board;
use crate::capture::{Params, CLKS_PER_DOT};

/// How the 4-bit capture nibble (bit0=R bit1=G bit2=B bit3=I) becomes colour.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Palette {
    /// 16-colour RGBI as on CGA: intensity adds 0x55, colour 6 is brown.
    Cga,
}

pub struct Profile {
    /// Menu label, at most 12 characters.
    pub name: &'static str,
    /// One-line description shown in the menu, at most 24 characters.
    pub note: &'static str,
    /// clk_sys = 11 x dot clock.
    pub sys_hz: u32,
    /// PLL_SYS settings for `sys_hz` from a 12 MHz crystal:
    /// 12 MHz x fbdiv / (post_div1 x post_div2).
    pub fbdiv: u32,
    pub post_div1: u32,
    pub post_div2: u32,
    /// Expected sync rates, for the console `s` report.
    #[cfg_attr(not(feature = "console"), allow(dead_code))]
    pub hsync_hz: f32,
    #[cfg_attr(not(feature = "console"), allow(dead_code))]
    pub vsync_hz: f32,
    /// Total lines per source frame (sets the genlock period).
    pub lines: u32,
    /// Active picture lines, and the row of the 240-line capture window where
    /// active line 0 falls (20 = 20 border rows above it).
    #[cfg_attr(not(feature = "console"), allow(dead_code))]
    pub active_lines: i32,
    #[cfg_attr(not(feature = "console"), allow(dead_code))]
    pub border: i32,
    /// Whole dots from the HSYNC leading edge to the first active dot, and
    /// HSYNC edges to skip after the VSYNC leading edge. See `params`.
    pub hdelay_dots: u32,
    pub vskip: u32,
    pub palette: Palette,
    /// Default for the "Low latency" (genlock) menu item. Only sources within
    /// about 0.2% of 59.925 Hz can be locked.
    pub genlock: bool,
}

impl Profile {
    /// Default capture parameters. Same rule for every machine: the sample
    /// lands 2 clocks after the theoretical dot boundary (mid-dot), and
    /// vskip = (lines from VSYNC edge to active line 0) - border - 1.
    pub fn params(&self) -> Params {
        Params {
            hdelay: self.hdelay_dots * CLKS_PER_DOT + 2,
            vskip: self.vskip,
        }
    }
    #[cfg_attr(not(feature = "console"), allow(dead_code))]
    /// First and last capture-window rows that hold picture (inclusive).
    pub fn active_rows(&self) -> (i32, i32) {
        let top = self.border.max(0);
        let bot = (self.border + self.active_lines - 1).min(crate::capture::LINES as i32 - 1);
        (top, bot)
    }
}

pub static PROFILES: [Profile; 4] = [
    // Default tuned for BIOS video modes on a Tandy 1000 TX with TGAMODES.COM
    // (modes 4, 6, 8, 9 and 0Ah). Run 1 at 168 dots: the picture sat right of
    // centre by 11, 9, 16, 8 and 13 dots. Run 2 at 187 dots: left of centre by
    // about 7, 9, 3, 11 and 6 dots. Both runs centre the modes at about 179.5
    // dots, so 180 leaves every mode within +/-4 dots; the rest is a real
    // per-mode difference in the TX's horizontal timing that the H position
    // menu item trims. The asm box pattern (TANBOX) programs the 6845 itself and
    // centres at 176 (hdelay 1935), so it needs H position +4 from this default.
    // The RL needs about 5 dots less; see TANDY GFX 2 below.
    // Vertical: active line 0 lands on capture row 20 with vskip 17 (measured).
    Profile {
        name: "TANDY 1000",
        note: "640x200 15.7K 60HZ RGBI",
        sys_hz: 157_500_000,
        fbdiv: 105,
        post_div1: 4,
        post_div2: 2,
        hsync_hz: 15699.76,
        vsync_hz: 59.923,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 180,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
    },
    // Tandy Graphics 2: same timing as TANDY 1000 but centred for the Tandy
    // 1000 RL (Video II), and probably the other machines that run later
    // Tandy video. TGAMODES.COM on an RL with the 180-dot default: picture left
    // of centre by about 8, 1, 3, 7, 2 and 8 dots in modes 4, 6, 8, 9, 0Ah and
    // E (mean 4.8), so 175 dots. The menu name is short because the System row
    // is only 24 columns wide; the note carries the full name. Vertical: the
    // RL's BIOS modes 4, 6, 8, 9 and 0Ah all put picture lines 19..218 at vskip
    // 17 (ideal 20..219), so 16; mode E sits 2 lines higher still (17..216).
    Profile {
        name: "TANDY GFX 2",
        note: "TANDY GRAPHICS 2 RGBI",
        sys_hz: 157_500_000,
        fbdiv: 105,
        post_div1: 4,
        post_div2: 2,
        hsync_hz: 15699.76,
        vsync_hz: 59.923,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 175,
        vskip: 16,
        palette: Palette::Cga,
        genlock: true,
    },
    // IBM CGA and Plantronics ColorPlus (6845, 14.318 MHz). Nominal 80-column
    // timing: HSYNC is 10 characters wide and the picture starts 192 dots
    // after its rising edge, VSYNC 38 lines before active line 0. The test
    // generator's IBM CGA system produces exactly that signal and lines up at
    // 191 dots. Not yet checked on a real CGA: the Tandy needed about 8 dots
    // more than its measured picture start, and a CGA may as well. The PCjr's
    // gate array is probably closer to the Tandy, so try that profile for it.
    Profile {
        name: "IBM CGA",
        note: "CGA/PLANTRONICS 15.7K",
        sys_hz: 157_500_000,
        fbdiv: 105,
        post_div1: 4,
        post_div2: 2,
        hsync_hz: 15699.76,
        vsync_hz: 59.923,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 191,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
    },
    // Commodore 128 80-column VDC (8563), default registers: 16 MHz dot clock,
    // 127 characters x 8 = 1016 dots per line, 33 character rows x 8 = 264
    // lines, HSYNC at character 102 (25 characters = 200 dots before the
    // picture), VSYNC at row 29 (line 232, so 32 lines before line 0).
    // Nominal, and 59.65 Hz is 0.5% off HDMI, so no genlock by default.
    Profile {
        name: "C128 80COL",
        note: "VDC 640x200 16MHZ RGBI",
        sys_hz: 176_000_000,
        fbdiv: 88,
        post_div1: 3,
        post_div2: 2,
        hsync_hz: 15748.03,
        vsync_hz: 59.65,
        lines: 264,
        active_lines: 200,
        border: 20,
        hdelay_dots: 199,
        vskip: 11,
        palette: Palette::Cga,
        genlock: false,
    },
];

static ACTIVE: AtomicUsize = AtomicUsize::new(0);

pub fn active_index() -> usize {
    ACTIVE.load(Ordering::Relaxed)
}

pub fn active() -> &'static Profile {
    &PROFILES[active_index()]
}

pub fn set_active(i: usize) {
    ACTIVE.store(i.min(PROFILES.len() - 1), Ordering::Relaxed);
}

/// Switching needs a reboot if clk_sys or the palette (fixed when core 1
/// starts) would change.
pub fn needs_reboot(from: usize, to: usize) -> bool {
    let (a, b) = (&PROFILES[from], &PROFILES[to]);
    a.sys_hz != b.sys_hz || a.palette != b.palette
}

// ---- Persistence across the reboot ------------------------------------------

const MAGIC: u32 = 0x7A2D_0000;

/// What the last reboot asked for: scratch 0 holds the profile, scratch 1 an
/// optional save slot (`MAGIC | slot`). `None` on a power-up.
/// Call before `embassy_rp::init`: the watchdog registers are always
/// accessible and scratch 0-3 are free for software.
pub fn reboot_request() -> Option<(usize, Option<usize>)> {
    let v = pac::WATCHDOG.scratch0().read();
    let i = (v & 0xFFFF) as usize;
    if v & 0xFFFF_0000 != MAGIC || i >= PROFILES.len() {
        return None;
    }
    let s = pac::WATCHDOG.scratch1().read();
    let slot = (s & 0xFFFF) as usize;
    let slot = if s & 0xFFFF_0000 == MAGIC && slot < board::RECORD_COUNT { Some(slot) } else { None };
    Some((i, slot))
}

/// Remember `idx` (and optionally a save slot) and reset the chip; `main`
/// picks it up on the way back up.
pub fn reboot_into(wd: &mut Watchdog, idx: usize, slot: Option<usize>) -> ! {
    wd.set_scratch(0, MAGIC | idx as u32);
    wd.set_scratch(1, slot.map_or(0, |s| MAGIC | s as u32));
    wd.trigger_reset();
    loop {
        cortex_m::asm::wfi();
    }
}
