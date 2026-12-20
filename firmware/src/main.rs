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
#[cfg(feature = "rev1_1")]
use embassy_rp::i2c;
use embassy_rp::block::ImageDef;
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
use crate::clock::clock_config;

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
    // The EEPROM (rev1.1 only); board::EepromI2c is I2C0.
    #[cfg(feature = "rev1_1")]
    I2C0_IRQ => i2c::InterruptHandler<board::EepromI2c>;
});

static CORE1_STACK: ConstStaticCell<Stack<8192>> = ConstStaticCell::new(Stack::new());

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    //currently only MDA request a reboot, as it needs a 27Mhz clock
    //we could rework it to go live at some point.  We do used reboot
    //as a fallback.  Use the profile in this case for clock configuration
    let boot_req = profile::take_reboot_request();
    let boot_auto = profile::take_auto_state();
    profile::set_active(boot_req.map_or(0, |(i, _)| i));

    let p = embassy_rp::init(embassy_rp::config::Config::new(clock_config()));
    clock::init();

    // Where the save slots are stored, EEPROM or Flash
    let mut store = board::open_store!(p, Irqs);

    let mut wd: Watchdog = Watchdog::new(p.WATCHDOG);

    // If this was not a reboot request, check for factory reset
    // when user holds the middle button down for RESET_HOLD
    let buttons = board::buttons!(p);
    if boot_req.is_none() {
        save::factory_reset(&mut store, &buttons[4]).await;
    }

    //if this was a reboot request use the same profile, otherwise use
    //the last saved profile, fallback to defaults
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

