//! Live clk_sys changes, for switching between profile families (157.5,
//! 176 and 178.8 MHz) without a reboot.
//!
//! The HDMI pixel clock (clk_hstx) comes from PLL_USB, which every profile but
//! MDA shares (switching to or from MDA reboots), so only PLL_SYS changes. While it relocks, clk_sys runs from
//! PLL_USB (126 MHz), passing through clk_ref (12 MHz) only for the
//! register writes of each glitchless switch, so core 1 and the HDMI DMA
//! keep feeding the output and the monitor keeps sync.
//!
//! clk_peri runs from PLL_USB (main.rs's clock_config), so the EEPROM's I2C
//! rate doesn't move with clk_sys. embassy-rp's own record of clk_sys
//! (`clocks::clk_sys_freq`) keeps the boot value: use `sys_hz` instead.

use core::sync::atomic::{AtomicU32, Ordering};
use embassy_rp::clocks::{ClockConfig, PeriClkSrc, PllConfig};
use embassy_rp::pac;
use embassy_rp::pac::clocks::vals::{ClkSysCtrlAuxsrc, ClkSysCtrlSrc};
use embassy_time::{Duration, Instant};
use crate::profile;
use crate::profile::Profile;

/// clk_sys right now, in Hz.
static SYS_HZ: AtomicU32 = AtomicU32::new(0);

/// How long PLL_SYS gets to lock (it typically takes well under 1 ms).
const LOCK_TIMEOUT: Duration = Duration::from_millis(10);

/// Record the clk_sys embassy-rp set up at boot.
pub fn init() {
    SYS_HZ.store(embassy_rp::clocks::clk_sys_freq(), Ordering::Relaxed);
}

pub fn sys_hz() -> u32 {
    SYS_HZ.load(Ordering::Relaxed)
}


/// Move clk_sys to `p`'s PLL_SYS setting, if it isn't there already. False
/// if PLL_SYS didn't lock: clk_sys is then left on PLL_USB (126 MHz), which
/// no profile can capture at, and the caller should reboot into `p`.
///
/// Capture must be stopped (its PIO timing counts clk_sys cycles). Core 1
/// may keep running: it only slows down for the hop.
pub fn set_sys(p: &Profile) -> bool {
    if sys_hz() == p.sys_hz {
        return true;
    }
    clk_sys_to(ClkSysCtrlAuxsrc::CLKSRC_PLL_USB);
    SYS_HZ.store(126_000_000, Ordering::Relaxed);
    pll_sys_start(p);
    let t0 = Instant::now();
    while !pac::PLL_SYS.cs().read().lock() {
        if Instant::now() - t0 > LOCK_TIMEOUT {
            return false;
        }
    }
    pll_sys_finish(p);
    clk_sys_to(ClkSysCtrlAuxsrc::CLKSRC_PLL_SYS);
    SYS_HZ.store(p.sys_hz, Ordering::Relaxed);
    true
}

/// Glitchless move of clk_sys to `aux`: through clk_ref, as the aux mux
/// itself isn't glitchless. Interrupts are off so that clk_sys is at 12 MHz
/// only for these few register writes (core 1 runs from clk_sys too).
fn clk_sys_to(aux: ClkSysCtrlAuxsrc) {
    let c = pac::CLOCKS;
    cortex_m::interrupt::free(|_| {
        c.clk_sys_ctrl().modify(|w| w.set_src(ClkSysCtrlSrc::CLK_REF));
        while c.clk_sys_selected().read().0 != 1 << ClkSysCtrlSrc::CLK_REF as u32 {}
        c.clk_sys_ctrl().modify(|w| w.set_auxsrc(aux));
        c.clk_sys_ctrl().modify(|w| w.set_src(ClkSysCtrlSrc::CLKSRC_CLK_SYS_AUX));
        while c.clk_sys_selected().read().0 != 1 << ClkSysCtrlSrc::CLKSRC_CLK_SYS_AUX as u32 {}
    });
}

/// Power PLL_SYS down and start it relocking (post dividers off until lock,
/// as embassy-rp's configure_pll does). clk_sys must not be on PLL_SYS.
fn pll_sys_start(p: &Profile) {
    let pll = pac::PLL_SYS;
    pll.pwr().write(|w| {
        w.set_pd(true);
        w.set_vcopd(true);
        w.set_postdivpd(true);
        w.set_dsmpd(true);
    });
    cortex_m::asm::delay(10);
    pll.cs().write(|w| w.set_refdiv(p.refdiv as _));
    pll.fbdiv_int().write(|w| w.set_fbdiv_int(p.fbdiv as _));
    pll.pwr().write(|w| {
        w.set_pd(false);
        w.set_vcopd(false);
        w.set_postdivpd(true);
        w.set_dsmpd(true);
    });
}

fn pll_sys_finish(p: &Profile) {
    let pll = pac::PLL_SYS;
    pll.prim().write(|w| {
        w.set_postdiv1(p.post_div1 as _);
        w.set_postdiv2(p.post_div2 as _);
    });
    pll.pwr().modify(|w| w.set_postdivpd(false));
    cortex_m::asm::delay(100);
}


/// clk_sys = 11 x the active profile's dot clock, from the 12 MHz crystal:
/// 157.5 MHz (Tandy/CGA/PCjr/EGA 200), 176 MHz (C128) or 178.8 MHz (EGA 350-line,
/// which needs refdiv 2; see profile.rs). The profile is chosen before this
/// runs, from the value the last reboot left in watchdog scratch; clock.rs
/// changes clk_sys live after that.
pub fn clock_config() -> ClockConfig {
    let pr = profile::active();
    let mut c = ClockConfig::crystal(12_000_000);
    if let Some(xosc) = c.xosc.as_mut() {
        xosc.sys_pll = Some(PllConfig {
            refdiv: pr.refdiv as _,
            fbdiv: pr.fbdiv as _,
            post_div1: pr.post_div1 as _,
            post_div2: pr.post_div2 as _,
        });
        xosc.usb_pll = Some(PllConfig {
            refdiv: pr.usb_refdiv as _,
            fbdiv: pr.usb_fbdiv as _,
            post_div1: pr.usb_post_div1 as _,
            post_div2: pr.usb_post_div2 as _,
        }); // drives clk_hstx (pixel clock = clk_hstx / 5); see profile.rs
    }
    c.usb_clk = None; // USB and ADC are unused; PLL_USB drives HSTX
    c.adc_clk = None;
    // clk_peri (the EEPROM's I2C) from PLL_USB, which never changes without a
    // reboot, so it doesn't change when clock.rs moves clk_sys.
    c.peri_clk_src = Some(PeriClkSrc::PllUsb);
    c
}
