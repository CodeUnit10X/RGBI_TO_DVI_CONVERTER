//! Vintage RGBI -> HDMI (Tandy 1000, CGA/PCjr, C128 80-column):
//! capture, HDMI output, on-screen menu and calibration console.
//!


#![no_std]
#![no_main]


mod board;
mod capture;
mod hdmi;
mod calibrate;
mod overlay;
mod menu;
mod profile;
mod actions;
mod ui;
mod save;

cfg_if::cfg_if! {
    if #[cfg(all(feature = "console", not(feature = "rev2")))] {
        mod console;
    } else {
        #[path = "console_off.rs"]
        mod console;
    }
}

use core::sync::atomic::Ordering;
use capture::*;
use console::*;
use embassy_executor::Spawner;
use embassy_rp::{bind_interrupts, i2c};
use embassy_rp::block::ImageDef;
use embassy_rp::clocks::{ClockConfig, PllConfig};
use embassy_rp::dma::{self, Channel as DmaChannel};
use embassy_rp::peripherals::{DMA_CH0, I2C0, PIO0, UART1};
use embassy_rp::pio::{InterruptHandler as PioIrq, Pio};
use embassy_rp::uart::{BufferedInterruptHandler};
use embassy_rp::multicore::{spawn_core1, Stack};
use embassy_rp::watchdog::Watchdog;
use panic_halt as _;
use static_cell::ConstStaticCell;
use crate::actions::Actions;
use crate::save::Record;
use crate::ui::ui_task;

#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::secure_exe();

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => PioIrq<PIO0>;
    UART1_IRQ => BufferedInterruptHandler<UART1>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>;
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
});

static CORE1_STACK: ConstStaticCell<Stack<8192>> = ConstStaticCell::new(Stack::new());

/// clk_sys = 11 x the active profile's dot clock, from the 12 MHz crystal:
/// 157.5 MHz (TGA1,2/CGA/PCjr) or 176 MHz (C128). The profile is chosen
/// before this runs, from the value the last reboot left in watchdog scratch.
fn clock_config() -> ClockConfig {
    let pr = profile::active();
    let mut c = ClockConfig::crystal(12_000_000);
    if let Some(xosc) = c.xosc.as_mut() {
        xosc.sys_pll = Some(PllConfig {
            refdiv: 1,
            fbdiv: pr.fbdiv as _,
            post_div1: pr.post_div1 as _,
            post_div2: pr.post_div2 as _,
        });
        xosc.usb_pll = Some(PllConfig { refdiv: 1, fbdiv: 126, post_div1: 6, post_div2: 2 }); // 126 MHz for HSTX
    }
    c.usb_clk = None; // USB and ADC are unused; PLL_USB now drives HSTX
    c.adc_clk = None;
    c
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    //See if we were rebooted and configure clock based on profile
    let boot_req = profile::reboot_request();
    profile::set_active(boot_req.map_or(0, |(i, _)| i));

    let p = embassy_rp::init(embassy_rp::config::Config::new(clock_config()));

    //The storage backing for our Records
    let mut store = board::open_store!(p, Irqs);

    let mut wd: Watchdog = Watchdog::new(p.WATCHDOG);

    //clear the scratch registers,perhaps move this to profile... todo
    wd.set_scratch(0, 0);
    wd.set_scratch(1, 0);

    let (idx, slot, rec) = save::boot_choice(&mut store, boot_req).await;

    // Power-up only: the clock came up as profile 0's. If the saved profile
    // needs the other family, reboot with a request so the next boot is correct.
    if boot_req.is_none() && profile::needs_reboot(0, idx) {
        profile::reboot_into(&mut wd, idx, slot);
    }

    profile::set_active(idx);

    hdmi::apply_profile();

    if let Some(s) = &rec {
        hdmi::GENLOCK.store(s.low_latency_en, Ordering::Relaxed);
    }

    spawner.spawn(menu::buttons_task(board::buttons!(p)).unwrap());

    let Pio { mut common, irq_flags, sm0, sm1, .. } = Pio::new(p.PIO0, Irqs);

    let cap_dma = DmaChannel::new(p.DMA_CH0, Irqs);
    let pins = board::capture_pins!(common, p);
    let cap = Capture::new(common, irq_flags, sm0, sm1, cap_dma, pins);

    let (dma10, dma11) = (p.DMA_CH10, p.DMA_CH11);
    spawn_core1(p.CORE1, CORE1_STACK.take(), move || {
        let _reserved = (dma10, dma11);
        hdmi::run()
    });

    cfg_if::cfg_if! {
        if #[cfg(all(feature = "console", not(feature = "rev2")))] {
            let console = Console::new(p.UART1, (p.PIN_20, p.PIN_21), Irqs);
        } else {
            let console = Console;
        }
    }

    let params = rec.as_ref().map_or(profile::active().params(), Record::params);
    let actions = Actions::new(params, wd, store, slot).await;

    //start async tasks
    spawner.spawn(capture_task(cap).unwrap());
    spawner.spawn(ui_task(console, actions).unwrap());
}

