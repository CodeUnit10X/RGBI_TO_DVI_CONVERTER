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

/// The video hardware a profile is for. Auto-detect can only tell profiles
/// apart by timing, so when several fit it stays with the active card's own
/// (an EGA card dropping from 350 to 200 lines lands on EGA 200, not on a
/// Tandy profile that happens to share the timing).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Card {
    Tandy,
    Cga,
    C128,
    Ega,
}

pub struct Profile {
    /// Menu label, at most 12 characters: the card or machine, plus the
    /// mode family when one card needs several profiles.
    pub name: &'static str,
    pub card: Card,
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

/// Every profile the board can capture. Saved records name a profile by its
/// index here, so new profiles go at the end. EGA 350 is only on boards
/// that wire EGA's secondary color inputs (`board::HAS_EGA`): without them
/// its 6-bit sampler would read HSYNC/VSYNC as color bits. On those boards
/// EGA 200 takes its index (4); rev1 never had a profile 4 before EGA 200,
/// so no saved record changes meaning, and rev1 and rev2 records are kept
/// in different stores anyway.
pub static PROFILES: [Profile; 5 + board::HAS_EGA as usize] = [
    // Default tuned for BIOS video modes on a Tandy 1000 TX with TGAMODES.COM
    // (modes 4, 6, 8, 9 and 0Ah). Run 1 at 168 dots: the picture sat right of
    // centre by 11, 9, 16, 8 and 13 dots. Run 2 at 187 dots: left of center by
    // about 7, 9, 3, 11 and 6 dots. Both runs center the modes at about 179.5
    // dots, so 180 leaves every mode within +/-4 dots; the rest is a real
    // per-mode difference in the TX's horizontal timing that the H position
    // menu item trims. The asm box pattern (TANBOX) programs the 6845 itself and
    // centres at 176 (hdelay 1935).
    // Those TX runs were visual estimates of the built-in video (the TX now
    // has an EGA card). A 1000 SX's built-in video, measured exactly with a
    // 1-dot border screen and the Info Edges line, is lossless at 180, 178,
    // 181, 176 and 174 dots in modes 4, 6, 8, 9 and 0Ah. 178 is the middle of
    // that range, so every mode is within 4 dots; a slot with the mode's own
    // H trim makes it exact.
    // The RL needs about 5 dots less; see TANDY VID II below.
    // Vertical: active line 0 lands on capture row 20 with vskip 17 (measured).
    Profile {
        name: "TANDY VID I",
        card: Card::Tandy,
        note: "1000/A/EX/HX/SX/TX",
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
        hdelay_dots: 178,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
    },
    // Tandy Graphics 2: same timing as TANDY 1000 but centred for the Tandy
    // 1000 RL (Video II), and probably the other machines that run later
    // Tandy video. TGAMODES.COM on an RL with the 180-dot default: picture left
    // of center by about 8, 1, 3, 7, 2 and 8 dots in modes 4, 6, 8, 9, 0Ah and
    // E (mean 4.8), so 175 dots. The menu name is short because the System row
    // is only 24 columns wide; the note carries the full name. Vertical: the
    // RL's BIOS modes 4, 6, 8, 9 and 0Ah all put picture lines 19..218 at vskip
    // 17 (ideal 20..219), so 16; mode E sits 2 lines higher still (17..216).
    Profile {
        name: "TANDY VID II",
        card: Card::Tandy,
        note: "SL/TL/RL 640x200 16 COL",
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
        card: Card::Cga,
        note: "CGA/PLANTRONICS 200-LINE",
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
        card: Card::C128,
        note: "VDC 640x200 RGBI",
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
    // dot, so 112; vskip 15 still right. The Info Edges check against a
    // screen with a 1-dot border then settled it at 110: L350 R350 there,
    // L2 R0 one dot later (left border line lost), L0 R2 one dot earlier.
    // (An earlier colour-bar check gave 111, misled by the menu's H readout,
    // which truncated the calibrated phase offset instead of rounding.)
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
        card: Card::Ega,
        note: "EGA 640x350 64 COLOR",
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
        hdelay_dots: 110,
        vskip: 15,
        palette: Palette::Cga,
        genlock: true,
        layout: EGA6,
    },
    // EGA card in its 200-line modes (0-7, 0Dh 320x200x16, 0Eh 640x200x16).
    // The card then sends the same signal as CGA - 15.70 kHz, 262 lines,
    // positive VSYNC, plain RGBI with pin 6 as intensity - and an EGA
    // monitor shows it the way a CGA one would, so this is IBM CGA's capture
    // under the card's own name. Its own entry also gives it its own slot
    // offsets (an EGA card's picture need not start where a CGA's does) and
    // keeps auto-detect on EGA profiles when the card changes mode. Timing
    // copied from IBM CGA except hdelay_dots: on a real EGA card in mode 0Dh
    // (320x200, 1-dot border screen) the Info Edges check read L200 R200
    // only at H +9 from CGA's 191, so 182 - the card starts its picture 9
    // dots sooner after HSYNC than a CGA card. vskip 17 holds: L200 means
    // the left border line fills every counted row. Mode 0Eh (640x200x16)
    // is also exact at 182. The card's CGA-compatible modes 4 and 5 start
    // 7 dots later (exact at 189): a slot with H -7 for those.
    // Last, after EGA 350, so adding it moved no saved profile index.
    Profile {
        name: "EGA 200",
        card: Card::Ega,
        note: "EGA 320/640x200 16 COL",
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
        hdelay_dots: 182,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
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

/// Switching needs a reboot if clk_hstx or the palette (both fixed when
/// core 1 starts) would change. A clk_sys change doesn't: see
/// `family_change` and clock.rs. No two profiles differ in these
/// today; this stays as the fallback.
pub fn needs_reboot(from: usize, to: usize) -> bool {
    let (a, b) = (&PROFILES[from], &PROFILES[to]);
    a.palette != b.palette
        || a.usb_refdiv != b.usb_refdiv
        || a.usb_fbdiv != b.usb_fbdiv
        || a.usb_post_div1 != b.usb_post_div1
        || a.usb_post_div2 != b.usb_post_div2
}

/// Switching moves clk_sys (a live family switch: actions.rs) if the two
/// profiles are in different clock families, or the layout changes.
pub fn family_change(from: usize, to: usize) -> bool {
    let (a, b) = (&PROFILES[from], &PROFILES[to]);
    a.sys_hz != b.sys_hz || a.layout != b.layout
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

/// The auto-detect state a reboot carried: (enabled, switched by
/// auto-detect). `None` on a power-up. Clears it, like `take_reboot_request`.
pub fn take_auto_state() -> Option<(bool, bool)> {
    let v = pac::WATCHDOG.scratch2().read();
    pac::WATCHDOG.scratch2().write_value(0);
    (v & 0xFFFF_0000 == MAGIC).then_some((v & 1 != 0, v & 2 != 0))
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
    reboot_with(wd, idx, slot, false)
}

/// `reboot_into`, also carrying the auto-detect setting (which a profile
/// with no slot has nowhere else to keep) and whether the switch was
/// auto-detect's, so the next boot can say so.
pub fn reboot_with(wd: &mut Watchdog, idx: usize, slot: Option<usize>, announce: bool) -> ! {
    let auto = crate::autodetect::ENABLED.load(Ordering::Relaxed);
    wd.set_scratch(0, MAGIC | idx as u32);
    wd.set_scratch(1, slot.map_or(0, |s| MAGIC | s as u32));
    wd.set_scratch(2, MAGIC | auto as u32 | (announce as u32) << 1);
    wd.trigger_reset();
    loop {
        cortex_m::asm::wfi();
    }
}
