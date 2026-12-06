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
//! clk_sys cannot change while embassy's clock tree (timers) is
//! running, so switching between the two clock families reboots the chip: the
//! chosen profile is stored in watchdog scratch register 0, which survives a
//! watchdog reset, and `main` reads it before configuring the clocks. Switching
//! between profiles that share a clock and palette is done live.
//!
//! Numbers marked "nominal" come from the machine's CRTC register values, not
//! from a measurement.

use core::sync::atomic::{AtomicUsize, Ordering};

use embassy_rp::pac;
use embassy_rp::watchdog::Watchdog;
use crate::board;
use crate::capture::{Layout, Params, CLKS_PER_DOT, RGBI4};
#[cfg(feature = "rev2")]
use crate::capture::EGA6;

/// How the 4-bit capture nibble (bit0=R bit1=G bit2=B bit3=I) becomes color.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Palette {
    /// 16-color RGBI as on CGA: intensity adds 0x55, color 6 is brown.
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
    /// 12 MHz / refdiv x fbdiv / (post_div1 x post_div2). refdiv is 1 for
    /// every profile except EGA-350, which needs refdiv 2 to keep the VCO
    /// inside its 750-1600 MHz range (refdiv 1 would need a 1788 MHz VCO).
    pub refdiv: u32,
    pub fbdiv: u32,
    pub post_div1: u32,
    pub post_div2: u32,
    /// PLL_USB settings (clk_hstx, which drives the HSTX pixel clock at
    /// clk_hstx / 5) from the same 12 MHz crystal. Every profile but
    /// EGA-350 targets the shared 126 MHz (25.2 MHz pixel clock, the usual
    /// 640x480 VGA-ish timing). EGA-350 instead targets clk_hstx =~87.75
    /// MHz (pixel clock =~17.55 MHz), so the output's ~45.67 us/line
    /// matches its own measured ~45.66 us/line source rate - EGA's source
    /// is slower than 25.2 MHz's ~31.79 us/line would give it, which made a
    /// strict 1:1 row mapping always run the output ahead of capture
    /// partway through every frame.
    pub usb_refdiv: u32,
    pub usb_fbdiv: u32,
    pub usb_post_div1: u32,
    pub usb_post_div2: u32,
    /// Expected sync rates, for the console `s` report.
    #[allow(dead_code)]
    pub hsync_hz: f32,
    #[allow(dead_code)]
    pub vsync_hz: f32,
    /// Total lines per source frame (sets the genlock period).
    pub lines: u32,
    /// Active picture lines, and the row of the 240-line capture window where
    /// active line 0 falls (20 = 20 border rows above it).
    #[allow(dead_code)]
    pub active_lines: i32,
    #[allow(dead_code)]
    pub border: i32,
    /// Whole dots from the HSYNC leading edge to the first active dot, and
    /// HSYNC edges to skip after the VSYNC leading edge. See `params`.
    pub hdelay_dots: u32,
    pub vskip: u32,
    pub palette: Palette,
    /// Default for the "Low latency" (genlock) menu item. Only sources within
    /// about 0.2% of 59.925 Hz can be locked - except EGA 350-line, whose
    /// layout has its own longer output frame and always genlocks (hdmi.rs's
    /// EGA_TUNING).
    pub genlock: bool,
    /// Capture frame shape/buffer count (see `capture::Layout`). Every
    /// profile uses `RGBI4` for now, including EGA-350, which still runs
    /// the 4-bit/240-line capture; its own layout arrives with the real
    /// 6-bit/350-line sampler.
    pub layout: Layout,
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

    /// First and last capture-window rows that hold picture (inclusive).
    #[allow(dead_code)]
    pub fn active_rows(&self) -> (i32, i32) {
        let top = self.border.max(0);
        let bot = (self.border + self.active_lines - 1).min(crate::capture::LINES as i32 - 1);
        (top, bot)
    }
}

/// Every profile the board can capture. EGA 350 is last and only on boards
/// that wire EGA's secondary colour inputs (`board::HAS_EGA`): without them
/// its 6-bit sampler would read HSYNC/VSYNC as colour bits. Keeping it last
/// means leaving it out shifts no other profile's index, and a saved record
/// naming it is rejected (`Record::from_bytes` / the flash decoder check
/// against `PROFILES.len()`).
pub static PROFILES: [Profile; 4 + board::HAS_EGA as usize] = [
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
        refdiv: 1,
        fbdiv: 105,
        post_div1: 4,
        post_div2: 2,
        usb_refdiv: 1,
        usb_fbdiv: 126,
        usb_post_div1: 6,
        usb_post_div2: 2,
        hsync_hz: 15699.76,
        vsync_hz: 59.923,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 180,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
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
        refdiv: 1,
        fbdiv: 105,
        post_div1: 4,
        post_div2: 2,
        usb_refdiv: 1,
        usb_fbdiv: 126,
        usb_post_div1: 6,
        usb_post_div2: 2,
        hsync_hz: 15699.76,
        vsync_hz: 59.923,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 175,
        vskip: 16,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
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
        refdiv: 1,
        fbdiv: 105,
        post_div1: 4,
        post_div2: 2,
        usb_refdiv: 1,
        usb_fbdiv: 126,
        usb_post_div1: 6,
        usb_post_div2: 2,
        hsync_hz: 15699.76,
        vsync_hz: 59.923,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 191,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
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
        refdiv: 1,
        fbdiv: 88,
        post_div1: 3,
        post_div2: 2,
        usb_refdiv: 1,
        usb_fbdiv: 126,
        usb_post_div1: 6,
        usb_post_div2: 2,
        hsync_hz: 15748.03,
        vsync_hz: 59.65,
        lines: 264,
        active_lines: 200,
        border: 20,
        hdelay_dots: 199,
        vskip: 11,
        palette: Palette::Cga,
        genlock: false,
        layout: RGBI4,
    },
    #[cfg(feature = "rev2")]
    // EGA 350-line (mode 10h / 8x14 text), 21.85 kHz line rate. clk_sys needs
    // 11 x 16.257 MHz = 178.8 MHz, which refdiv 1 cannot reach without
    // exceeding the 1600 MHz VCO limit (12 MHz x fbdiv would need fbdiv 149
    // at a 1788 MHz VCO); refdiv 2 gives a 894 MHz VCO instead, about 0.015%
    // low (see docs/ega350-plan.md "Clock"). hsync_hz/vsync_hz/lines are
    // confirmed: a real EGA card running TESTPAT.EXE's mode 10h colour bars
    // measured 21.9 kHz / 59.7 Hz with negative VSYNC, via the menu's
    // Detect item, matching the predicted ~21.85 kHz / ~59.7 Hz and the
    // negative-VSYNC = 350-line rule. lines stays at the nominal 366 (21.9
    // kHz / 59.7 Hz = 366.8, within the Detect readout's 1-decimal
    // rounding). hdelay_dots and vskip are also confirmed, from the H/V
    // position menu items against that same source: on the old
    // 4-bit/240-line capture (step 2), H +45 from the 156-dot guess landed
    // on 111 and V +0 meant the 15-line vskip guess was already right. On
    // the full EGA6 capture/display (640x350, genlocked), H needed one more
    // dot, so 112; vskip 15 still right.
    //
    // Genlock is required (hdmi.rs forces it on for this layout whatever
    // the Low latency setting says): EGA6 has only 2 buffers, and the
    // display reads the newest complete one while the capture fills the
    // other, which is only safe with the output frame locked to the
    // source's. 59.7 Hz is 0.38% slower than the 59.925 Hz output, so the
    // output runs 2 extra back-porch lines for this layout (527 total,
    // 59.70 Hz) - see hdmi.rs's EGA_TUNING.
    //
    // Ruled out on real hardware along the way: a lower, EGA-matched HSTX
    // pixel clock (usb_* below). Isolated on a second RP2350 board with a
    // minimal DVI-only firmware (dvi_pll_test, beside this repo): another
    // divider recipe for the same 126 MHz clk_hstx locked fine, but 100 MHz
    // and 87.75 MHz (20 and 17.55 MHz pixel clocks) gave "no signal" on
    // every monitor tried - most likely below the ~25 MHz minimum HDMI/DVI
    // receivers commonly accept. So EGA keeps the shared 126 MHz/25.2 MHz
    // clock. Also ruled out: a much longer output frame (580 or 670 lines)
    // to slow the output's progress down the picture - test displays lost
    // sync. Neither is needed once the display reads complete frames.
    Profile {
        name: "EGA 350",
        note: "EGA 10H 640x350 21.9K",
        sys_hz: 178_800_000,
        refdiv: 2,
        fbdiv: 149,
        post_div1: 5,
        post_div2: 1,
        usb_refdiv: 1,
        usb_fbdiv: 126,
        usb_post_div1: 6,
        usb_post_div2: 2,
        hsync_hz: 21_900.0,
        vsync_hz: 59.7,
        lines: 366,
        active_lines: 350,
        border: 0,
        hdelay_dots: 112,
        vskip: 15,
        palette: Palette::Cga,
        genlock: true,
        layout: EGA6,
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

/// Switching needs a reboot if clk_sys, clk_hstx or the palette (all fixed
/// when core 1 starts) would change.
pub fn needs_reboot(from: usize, to: usize) -> bool {
    let (a, b) = (&PROFILES[from], &PROFILES[to]);
    a.sys_hz != b.sys_hz
        || a.palette != b.palette
        || a.usb_refdiv != b.usb_refdiv
        || a.usb_fbdiv != b.usb_fbdiv
        || a.usb_post_div1 != b.usb_post_div1
        || a.usb_post_div2 != b.usb_post_div2
}

// ---- Persistence across the reboot ------------------------------------------

const MAGIC: u32 = 0x7A2D_0000;

/// What the last reboot asked for, clearing the request so a later reset
/// that isn't ours (the watchdog, a debugger) starts as a power-up: scratch
/// 0 holds the profile, scratch 1 an optional save slot (`MAGIC | slot`).
/// `None` on a power-up. Call once, before `embassy_rp::init`: the watchdog
/// registers are always accessible and scratch 0-3 are free for software.
pub fn take_reboot_request() -> Option<(usize, Option<usize>)> {
    let req = read_reboot_request();
    pac::WATCHDOG.scratch0().write_value(0);
    pac::WATCHDOG.scratch1().write_value(0);
    req
}

fn read_reboot_request() -> Option<(usize, Option<usize>)> {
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
