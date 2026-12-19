//! Vintage RGBI -> HDMI (Tandy 1000, CGA/PCjr, C128 80-column, EGA): capture,
//! HDMI output, on-screen menu.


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
mod sync;
mod autodetect;
mod clock;

use core::sync::atomic::Ordering;
use capture::*;
use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
#[cfg(feature = "rev2")]
use embassy_rp::i2c;
use embassy_rp::block::ImageDef;
use embassy_rp::clocks::{ClockConfig, PeriClkSrc, PllConfig};
use embassy_rp::dma::{self, Channel as DmaChannel};
use embassy_rp::peripherals::{DMA_CH0, PIO0, PIO1};
use embassy_rp::pio::{InterruptHandler as PioIrq, Pio};
use embassy_rp::multicore::{spawn_core1, Stack};
use embassy_rp::watchdog::Watchdog;
use panic_halt as _;
use static_cell::ConstStaticCell;
use crate::actions::Actions;
use crate::save::Record;
use crate::ui::ui_task;

/// Firmware version, from `git describe` at build time (see build.rs).
pub const FW_VERSION: &str = env!("FW_VERSION");
/// The full `git describe` (tag, commits since, hash, dirty), kept in the
/// image so a binary can be traced to its commit.
#[used]
static FW_DESCRIBE: [u8; env!("FW_DESCRIBE").len()] = {
    let s = env!("FW_DESCRIBE").as_bytes();
    let mut a = [0u8; env!("FW_DESCRIBE").len()];
    let mut i = 0;
    while i < s.len() {
        a[i] = s[i];
        i += 1;
    }
    a
};

#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::secure_exe();

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => PioIrq<PIO0>;
    PIO1_IRQ_0 => PioIrq<PIO1>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>;
    // The EEPROM (rev2 only); board::EepromI2c is I2C0.
    #[cfg(feature = "rev2")]
    I2C0_IRQ => i2c::InterruptHandler<board::EepromI2c>;
});

static CORE1_STACK: ConstStaticCell<Stack<8192>> = ConstStaticCell::new(Stack::new());

/// clk_sys = 11 x the active profile's dot clock, from the 12 MHz crystal:
/// 157.5 MHz (Tandy/CGA/PCjr/EGA 200), 176 MHz (C128) or 178.8 MHz (EGA 350-line,
/// which needs refdiv 2; see profile.rs). The profile is chosen before this
/// runs, from the value the last reboot left in watchdog scratch; clock.rs
/// changes clk_sys live after that.
fn clock_config() -> ClockConfig {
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

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // After a reboot we requested, use its profile to set the clocks.
    let boot_req = profile::take_reboot_request();
    let boot_auto = profile::take_auto_state();
    profile::set_active(boot_req.map_or(0, |(i, _)| i));

    let p = embassy_rp::init(embassy_rp::config::Config::new(clock_config()));
    clock::init();

    // Where the save slots are stored.
    let mut store = board::open_store!(p, Irqs);

    let mut wd: Watchdog = Watchdog::new(p.WATCHDOG);

    // Buttons first: holding the center one at power-up is a factory reset
    // (save::factory_reset), which must happen before the slot is restored.
    let buttons = board::buttons!(p);
    if boot_req.is_none() {
        save::factory_reset(&mut store, &buttons[4]).await;
    }

    let (idx, slot, rec) = save::boot_choice(&mut store, boot_req).await;

    // Auto-detect: a reboot carries the running setting (and whether
    // auto-detect caused it); a power-up takes the record's.
    let (auto, announce) =
        boot_auto.unwrap_or((rec.as_ref().is_some_and(|r| r.auto_detect), false));
    autodetect::ENABLED.store(auto, Ordering::Relaxed);
    autodetect::ANNOUNCE.store(announce, Ordering::Relaxed);

    // Power-up only: the clock came up as profile 0's. If the saved profile
    // is in another family, move clk_sys now (nothing runs from it yet);
    // reboot with a request only if that fails or the profile needs more
    // than clk_sys changed.
    if boot_req.is_none()
        && (profile::needs_reboot(0, idx) || !clock::set_sys(&profile::PROFILES[idx]))
    {
        profile::reboot_into(&mut wd, idx, slot);
    }

    profile::set_active(idx);

    hdmi::apply_profile();

    if let Some(s) = &rec {
        hdmi::GENLOCK.store(s.low_latency_en, Ordering::Relaxed);
    }

    spawner.spawn(menu::buttons_task(buttons).unwrap());

    let Pio { mut common, irq_flags, sm0, sm1, .. } = Pio::new(p.PIO0, Irqs);

    let cap_dma = DmaChannel::new(p.DMA_CH0, Irqs);
    let pins = board::capture_pins!(common, p);
    let cap = Capture::new(common, irq_flags, sm0, sm1, cap_dma, pins);

    // Background line counter (sync.rs): reads the same sync pins on PIO1.
    let Pio { common: common1, sm0: sync_sm, sm1: lead_sm, sm2: second_sm, .. } = Pio::new(p.PIO1, Irqs);
    let sync_counter = sync::SyncCounter::new(common1, sync_sm, lead_sm, second_sm);

    let (dma10, dma11) = (p.DMA_CH10, p.DMA_CH11);
    spawn_core1(p.CORE1, CORE1_STACK.take(), move || {
        let _reserved = (dma10, dma11);
        hdmi::run()
    });

    let params = rec.as_ref().map_or(profile::active().params(), Record::params);
    let actions = Actions::new(params, wd, store, slot).await;

    spawner.spawn(capture_task(cap).unwrap());
    spawner.spawn(sync::sync_task(sync_counter).unwrap());
    spawner.spawn(ui_task(actions).unwrap());
}

