//! All things associated with configuring the boards clocks are here...
//!
//! PLL_SYS drives clk_sys (157.5, 176 or 178.8 MHz, 11 x the dot clock).
//! PLL_USB drives clk_hstx, 5 x the DVI pixel clock: 126 MHz for every
//! profile but MDA, which needs 135 MHz.
//!
//! PLL_USB can only move while the DVI output is stopped: at power-up, or in
//! a live switch to or from MDA (`dvi::stop`). In the other live switches
//! only PLL_SYS changes. While it relocks, clk_sys runs from PLL_USB, passing
//! through clk_ref (12 MHz) only for the register writes of each glitchless
//! switch, so core 1 and the DVI DMA keep feeding the output and the monitor
//! keeps sync.
//!
//! embassy-rp's own record of clk_sys (`clocks::clk_sys_freq`) keeps the boot
//! value: use `sys_hz` instead.

use core::sync::atomic::{AtomicU32, Ordering};
use embassy_rp::clocks::{ClockConfig, PeriClkSrc, PllConfig};
use embassy_rp::pac;
use embassy_rp::pac::clocks::vals::{ClkSysCtrlAuxsrc, ClkSysCtrlSrc};
use embassy_rp::watchdog::Watchdog;
use embassy_time::{Duration, Instant};
use crate::board;
use crate::profile::Profile;

/// clk_sys right now, in Hz.
static SYS_HZ: AtomicU32 = AtomicU32::new(0);

/// How long a PLL gets to lock (it typically takes well under 1 ms).
const LOCK_TIMEOUT: Duration = Duration::from_millis(10);

/// Current PLL_USB (clk_hstx) in Hz.
static USB_HZ: AtomicU32 = AtomicU32::new(0);

/// Record the clocks embassy-rp set up at boot from Profile (see `clock_config`).
pub fn init(p: &Profile) {
    USB_HZ.store(usb_hz(p), Ordering::Relaxed);
    SYS_HZ.store(embassy_rp::clocks::clk_sys_freq(), Ordering::Relaxed);
}

/// The PLL_USB frequency `p` asks for, in Hz.
fn usb_hz(p: &Profile) -> u32 {
    board::XOSC / p.usb_refdiv * p.usb_fbdiv / (p.usb_post_div1 * p.usb_post_div2)
}

/// Current clk_sys in Hz.
pub fn sys_hz() -> u32 {
    SYS_HZ.load(Ordering::Relaxed)
}

/// Set both PLLs for Profile. PLL_USB goes first, as set_sys runs clk_sys from
/// it while PLL_SYS relocks. On false the caller must reset the chip.
///
/// Capture must be stopped, and so must the DVI output if `p` changes PLL_USB.
pub fn set_clocks(p: &Profile) -> bool {
    set_usb(p) && set_sys(p)
}

/// Reset the chip, for when a clock or profile change fails. It starts again
/// as at power-up, with the last-used save slot.
pub fn reset_chip(wd: &mut Watchdog) -> ! {
    wd.trigger_reset();
    loop {
        cortex_m::asm::wfi();
    }
}

/// Whether `set_clocks(p)` would move PLL_USB, so the DVI output must stop.
pub fn moves_usb(p: &Profile) -> bool {
    USB_HZ.load(Ordering::Relaxed) != usb_hz(p)
}

/// Move PLL_USB to Profiles's setting, if it isn't there already. False if it
/// didn't lock. The DVI output must be stopped and clk_sys on PLL_SYS.
fn set_usb(p: &Profile) -> bool {
    let hz = usb_hz(p);
    if USB_HZ.load(Ordering::Relaxed) == hz {
        return true;
    }
    if !pll_relock(pac::PLL_USB, p.usb_refdiv, p.usb_fbdiv, p.usb_post_div1, p.usb_post_div2) {
        return false;
    }
    USB_HZ.store(hz, Ordering::Relaxed);
    true
}

/// Move clk_sys to Profile's PLL_SYS setting, if it isn't there already. False
/// if PLL_SYS didn't lock: clk_sys is then left on PLL_USB, which no profile
/// can capture at, and the caller must reset the chip.
///
/// Capture must be stopped (its PIO timing counts clk_sys cycles). Core 1
/// may keep running: it only slows down for the hop.
fn set_sys(p: &Profile) -> bool {
    if sys_hz() == p.sys_hz {
        return true;
    }
    clk_sys_to(ClkSysCtrlAuxsrc::CLKSRC_PLL_USB);
    SYS_HZ.store(USB_HZ.load(Ordering::Relaxed), Ordering::Relaxed);
    if !pll_relock(pac::PLL_SYS, p.refdiv, p.fbdiv, p.post_div1, p.post_div2) {
        return false;
    }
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

/// Relock `pll` with new dividers (post dividers off until it locks, as
/// embassy-rp's configure_pll does). False if it didn't lock. Nothing may be
/// running from it.
fn pll_relock(pll: pac::pll::Pll, refdiv: u32, fbdiv: u32, div1: u32, div2: u32) -> bool {
    pll.pwr().write(|w| {
        w.set_pd(true);
        w.set_vcopd(true);
        w.set_postdivpd(true);
        w.set_dsmpd(true);
    });
    cortex_m::asm::delay(10);
    pll.cs().write(|w| w.set_refdiv(refdiv as _));
    pll.fbdiv_int().write(|w| w.set_fbdiv_int(fbdiv as _));
    pll.pwr().write(|w| {
        w.set_pd(false);
        w.set_vcopd(false);
        w.set_postdivpd(true);
        w.set_dsmpd(true);
    });

    let t0 = Instant::now();
    while !pll.cs().read().lock()  {
        if Instant::now() - t0 > LOCK_TIMEOUT {
            return false;
        }
    }

    pll.prim().write(|w| {
        w.set_postdiv1(div1 as _);
        w.set_postdiv2(div2 as _);
    });

    pll.pwr().modify(|w| w.set_postdivpd(false));
    cortex_m::asm::delay(100);

    true
}

/// The boot clocks for Profile, from the external oscillator. The saved slot can't be read
/// until these run, so `main` starts with profile 0's and `set_clocks` moves
/// them after that.
pub fn clock_config(pr: &Profile) -> ClockConfig {
    let mut c = ClockConfig::crystal(board::XOSC);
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
    // The I2C block runs from clk_sys, but embassy computes its divider from
    // clk_peri's frequency, so the two must match.
    c.peri_clk_src = Some(PeriClkSrc::Sys);
    c
}
