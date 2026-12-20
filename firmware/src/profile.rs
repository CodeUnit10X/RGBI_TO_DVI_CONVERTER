//! Source-machine profiles.
//!
//! A profile is everything that differs between the machines the converter
//! can capture: dot clock (which sets clk_sys), frame geometry, where the
//! picture starts after the sync edges, palette, and whether the source frame
//! rate is close enough to the HDMI output's 59.925 Hz for genlock.
//!
//! The PIO capture programs always run 11 clk_sys cycles per source dot, so a
//! profile's clk_sys is simply `11 x dot clock`:
//!
//!   * 14.31818 MHz (Tandy, CGA, PCjr, Plantronics, EGA 200) -> 157.5 MHz
//!   * 16.000 MHz   (C128 VDC)                               -> 176.0 MHz
//!   * 16.257 MHz   (EGA 350, MDA/Hercules)                  -> 178.8 MHz
//!
//! Switching profiles is done live, moving clk_sys if needed (clock.rs). If
//! that fails, or the HDMI pixel clock changes (to or from MDA), the chip reboots into the new profile: the choice is stored in
//! the watchdog scratch registers, which survive a watchdog reset, and `main`
//! reads it before configuring the clocks.
//!
//! Numbers marked "nominal" come from the machine's CRTC register values, not
//! from a measurement.

use core::sync::atomic::{AtomicUsize, Ordering};

use embassy_rp::pac;
use embassy_rp::watchdog::Watchdog;
use crate::sync::Phase;
use crate::board;
use crate::capture::{Layout, Params, CLKS_PER_DOT, RGBI4};
#[cfg(any(feature = "rev1_1", feature = "kit"))]
use crate::capture::{EGA6, MONO2};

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
    #[cfg_attr(feature = "rev1", allow(dead_code))]
    Mono,
}

/// HDMI frame timing (hdmi.rs's `VideoMode` and `Tuning`). All but `Mono` share
/// the 25.2 MHz pixel clock, so the output changes between them live.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OutputFrame {
    /// 640x480, 801 x 525 total: 59.925 Hz.
    Standard,
    /// 640x480, 801 x 527 total: 59.70 Hz.
    #[cfg_attr(feature = "rev1", allow(dead_code))]
    Ega350,
    /// 640x480, 802 x 532 total: 59.063 Hz.
    #[cfg_attr(feature = "rev1", allow(dead_code))]
    Ega40,
    /// 720x480, 858 x 525 total: 59.94 Hz.
    #[cfg_attr(feature = "rev1", allow(dead_code))]
    Mono,
}

pub struct Profile {
    /// The HDMI frame it is shown in.
    pub output: OutputFrame,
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
    /// every profile except EGA 350, which needs refdiv 2 to keep the VCO
    /// inside its 750-1600 MHz range (refdiv 1 would need a 1788 MHz VCO).
    pub refdiv: u32,
    pub fbdiv: u32,
    pub post_div1: u32,
    pub post_div2: u32,
    /// PLL_USB settings (clk_hstx, which drives the HSTX pixel clock at
    /// clk_hstx / 5) from the same 12 MHz crystal. Every profile uses 126 MHz
    /// (25.2 MHz pixel clock, 640x480 timing; see the EGA 350 entry for why),
    /// except MDA: 135 MHz (27 MHz, 720x480).
    pub usb_refdiv: u32,
    pub usb_fbdiv: u32,
    pub usb_post_div1: u32,
    pub usb_post_div2: u32,
    /// Expected sync rates. Auto-detect compares hsync_hz with the measured
    /// line rate.
    #[allow(dead_code)]
    pub hsync_hz: f32,
    #[allow(dead_code)]
    pub vsync_hz: f32,
    /// Where VSYNC starts relative to HSYNC, on the profiles auto-detect may
    /// leave because of it. `None`: not known, or not to be used. The EGA
    /// card's varies by mode (0.94 us early in 350-line text, with HSYNC in the
    /// graphics modes), so it has none.
    pub sync_phase: Option<Phase>,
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
    /// Capture frame shape and buffer count.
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
/// index here, so new profiles go at the end. EGA 350 is only on boards that
/// wire EGA's secondary color inputs (`board::HAS_EGA`): without them its
/// 6-bit sampler would read HSYNC/VSYNC as color bits. EGA 200 is therefore
/// index 4 on rev1 and 5 on the others, which is safe because boards don't
/// share saved records. MDA needs pin 7 (B'), so it is left out of rev1 too, and so is
/// EGA 40-column text.
pub static PROFILES: [Profile; 5 + 3 * board::HAS_EGA as usize] = [
    // Tandy Video I. hdelay_dots is tuned for the BIOS video modes: measured
    // on a 1000 SX's built-in video (1-dot border screen, Info Edges line), the
    // exact values are 180, 178, 181, 176 and 174 dots in modes 4, 6, 8, 9 and
    // 0Ah. 178 is in the middle, so every mode is within 4 dots; a slot with
    // the mode's own H trim makes it exact.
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
        sync_phase: Some(Phase::Early),
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 178,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
        output: OutputFrame::Standard,
    },
    // Tandy Video II: same timing as Video I but centered for the Tandy 1000
    // RL, and probably the other machines with later Tandy video. On an RL,
    // 180 dots left the picture left of center by about 8, 1, 3, 7, 2 and 8
    // dots in modes 4, 6, 8, 9, 0Ah and E (mean 4.8), so 175 dots. Vertical:
    // modes 4, 6, 8, 9 and 0Ah put picture lines 19..218 at vskip 17 (ideal
    // 20..219), so 16; mode E sits 2 lines higher still (17..216).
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
        sync_phase: Some(Phase::Together),
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 175,
        vskip: 16,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
        output: OutputFrame::Standard,
    },
    // IBM CGA and Plantronics ColorPlus (6845, 14.318 MHz). Nominal 80-column
    // timing: HSYNC is 10 characters wide and the picture starts 192 dots
    // after its rising edge, VSYNC 38 lines before active line 0. A test
    // generator producing that signal lines up at 191 dots. Not yet checked on
    // a real CGA, which may need a few dots more, as the Tandy did. The PCjr's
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
        sync_phase: None,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 191,
        vskip: 17,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
        output: OutputFrame::Standard,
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
        sync_phase: None,
        lines: 264,
        active_lines: 200,
        border: 20,
        hdelay_dots: 199,
        vskip: 11,
        palette: Palette::Cga,
        genlock: false,
        layout: RGBI4,
        output: OutputFrame::Standard,
    },
    #[cfg(any(feature = "rev1_1", feature = "kit"))]
    // EGA 350-line (mode 10h / 8x14 text), 21.85 kHz line rate. clk_sys needs
    // 11 x 16.257 MHz = 178.8 MHz. refdiv 1 would need a 1788 MHz VCO, over the
    // 1600 MHz limit; refdiv 2 gives an 894 MHz VCO, about 0.015% low.
    //
    // Measured on a real EGA card in mode 10h: 21.9 kHz / 59.7 Hz, negative
    // VSYNC. lines is the nominal 366 (the rounded rates give 366.8).
    // hdelay_dots and vskip are exact: with a 1-dot border screen the Info
    // Edges line reads L350 R350 at 110 dots, and loses a border line one dot
    // either way.
    //
    // Genlock is required, so hdmi.rs forces it on for this layout whatever
    // the Low latency setting says: see EGA_TUNING there.
    //
    // Don't lower the HSTX pixel clock (usb_* below) to match EGA's slower
    // lines: 20 and 17.55 MHz gave "no signal" on every monitor tried, most
    // likely because receivers commonly require about 25 MHz. Much longer
    // output frames (580 or 670 lines) also lost sync.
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
        hsync_hz: 21_851.0,
        vsync_hz: 59.7,
        sync_phase: None,
        lines: 366,
        active_lines: 350,
        border: 0,
        hdelay_dots: 110,
        vskip: 15,
        palette: Palette::Cga,
        genlock: true,
        layout: EGA6,
        output: OutputFrame::Ega350,
    },
    // EGA card in its 200-line modes (0-7, 0Dh 320x200x16, 0Eh 640x200x16).
    // The card then sends the same signal as CGA (15.70 kHz, 262 lines,
    // positive VSYNC, plain RGBI with pin 6 as intensity), so this is IBM CGA's
    // timing with the EGA card's own picture position. A separate entry also
    // keeps auto-detect on EGA profiles when the card changes mode.
    // hdelay_dots and vskip are exact on a real EGA card in mode 0Dh, which most
    // 200-line EGA games use. Modes 4 and 5 start at the same dot. The 640-wide
    // ones (6 and 0Eh) start 7 dots earlier and a line lower: use a slot with
    // H +7, V -1 for those. See docs/sync-captures.md.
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
        sync_phase: None,
        lines: 262,
        active_lines: 200,
        border: 20,
        hdelay_dots: 189,
        vskip: 15,
        palette: Palette::Cga,
        genlock: true,
        layout: RGBI4,
        output: OutputFrame::Standard,
    },
    #[cfg(any(feature = "rev1_1", feature = "kit"))]
    // MDA and Hercules, and an EGA card set up for a monochrome monitor: 16.257
    // MHz, 882 dots (98 characters x 9) and 370 lines, so 18.43 kHz and 49.8 Hz.
    // Video is on DE-9 pin 7 (EGA's B') and intensity on pin 6.
    //
    // 720 dots need a wider output than 640x480, so this one uses 720x480 (27
    // MHz pixel clock). 50 Hz can't genlock to its 59.94 Hz: complete frames
    // are shown, every fifth one twice.
    //
    // hdelay_dots and vskip are exact on a real EGA card in mode 7 (text): with
    // the screen full of solid blocks the Info page reads R350, and L350 less
    // the row with the prompt. Hercules graphics and a real MDA are untested.
    Profile {
        name: "MDA/HERC",
        card: Card::Mono,
        note: "MONO 720x350 50Hz",
        sys_hz: 178_800_000,
        refdiv: 2,
        fbdiv: 149,
        post_div1: 5,
        post_div2: 1,
        usb_refdiv: 1,
        usb_fbdiv: 90,
        usb_post_div1: 4,
        usb_post_div2: 2,
        hsync_hz: 18_432.0,
        vsync_hz: 49.8,
        sync_phase: None,
        lines: 370,
        active_lines: 350,
        border: 0,
        hdelay_dots: 159,
        vskip: 19,
        palette: Palette::Cga,
        genlock: false,
        layout: MONO2,
        output: OutputFrame::Mono,
    },
    #[cfg(any(feature = "rev1_1", feature = "kit"))]
    // EGA 40-column text (modes 0 and 1) on an enhanced color monitor setting.
    // Sierra's AGI games use it for text screens. Same clock and 366 lines as
    // EGA 350, but 752 dots per line instead of 744, so 21.62 kHz and 59.07 Hz.
    // EGA 350's output frame can't follow that, so it has its own
    // (`OutputFrame::Ega40`).
    //
    // Measured on a real EGA card: Info reads 366 lines, 21.62k, 59.07 Hz.
    // hdelay_dots and vskip are exact with the screen full of solid blocks.
    Profile {
        name: "EGA 350 40C",
        card: Card::Ega,
        note: "EGA 40-COLUMN TEXT",
        sys_hz: 178_800_000,
        refdiv: 2,
        fbdiv: 149,
        post_div1: 5,
        post_div2: 1,
        usb_refdiv: 1,
        usb_fbdiv: 126,
        usb_post_div1: 6,
        usb_post_div2: 2,
        hsync_hz: 21_618.0,
        vsync_hz: 59.07,
        sync_phase: None,
        lines: 366,
        active_lines: 350,
        border: 0,
        hdelay_dots: 109,
        vskip: 15,
        palette: Palette::Cga,
        genlock: true,
        layout: EGA6,
        output: OutputFrame::Ega40,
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

/// Switching needs a reboot if clk_hstx or the palette (both fixed when core 1
/// starts) would change. Only MDA differs from the others in these. A clk_sys
/// change doesn't need one: see `family_change`.
pub fn needs_reboot(from: usize, to: usize) -> bool {
    let (a, b) = (&PROFILES[from], &PROFILES[to]);
    a.palette != b.palette
        || a.usb_refdiv != b.usb_refdiv
        || a.usb_fbdiv != b.usb_fbdiv
        || a.usb_post_div1 != b.usb_post_div1
        || a.usb_post_div2 != b.usb_post_div2
}

/// Whether switching needs a live family switch (`Actions::change_family`):
/// clk_sys, the layout or the output frame changes.
pub fn family_change(from: usize, to: usize) -> bool {
    let (a, b) = (&PROFILES[from], &PROFILES[to]);
    a.sys_hz != b.sys_hz || a.layout != b.layout || a.output != b.output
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
