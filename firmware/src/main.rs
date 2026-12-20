#![no_std]
#![no_main]

mod board;
mod capture;
mod dvi;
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
    // The saved slot can't be read until the clocks run, so start with profile
    // 0's and move them below.
    let pr = &profile::PROFILES[0];
    let p = embassy_rp::init(embassy_rp::config::Config::new(clock_config(pr)));
    clock::init(pr);

    // Where the save slots are stored, EEPROM or Flash
    let mut store = board::open_store!(p, Irqs);

    let mut wd: Watchdog = Watchdog::new(p.WATCHDOG);

    // Holding the center button for RESET_HOLD clears every slot, so this
    // must come before the last one is read.
    let buttons = board::buttons!(p);
    save::factory_reset(&mut store, &buttons[board::BTN_PRESS]).await;

    let (idx, slot, rec) = save::boot_choice(&mut store).await;
    profile::set_active(idx);
    // With no saved slot, let auto-detect find the machine.
    autodetect::ENABLED.store(rec.as_ref().map_or(true, |r| r.auto_detect), Ordering::Relaxed);

    if !clock::set_clocks(profile::active()) {
        clock::reset_chip(&mut wd);
    }

    dvi::apply_profile();

    if let Some(s) = &rec {
        dvi::GENLOCK.store(s.low_latency_en, Ordering::Relaxed);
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
        dvi::run()
    });

    let params = rec.as_ref().map_or(profile::active().params(), Record::params);
    let actions = Actions::new(params, wd, store, slot).await;

    spawner.spawn(capture_task(cap).unwrap());
    spawner.spawn(sync::sync_task(sync_counter).unwrap());
    spawner.spawn(ui_task(actions).unwrap());
}

