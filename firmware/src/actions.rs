use core::sync::atomic::Ordering;
use embassy_rp::peripherals::{FLASH, WATCHDOG};
use embassy_rp::watchdog::Watchdog;
use embassy_rp::{rom_data, Peri};
use embassy_time::Timer;
use static_cell::ConstStaticCell;

use crate::calibrate::{self, wait_frame};
use crate::capture::{Command, Frame, Params, CMD, FRAMES, WORDS_PER_FRAME};
use crate::{hdmi, profile, slots};

pub struct Actions {
    pub params: Params,
    pub(crate) snap: &'static mut Frame,
    watchdog: Watchdog,
    flash: slots::Store,
}

impl Actions {
    pub fn new(params: Params, wd: Peri<'static, WATCHDOG>, f: Peri<'static, FLASH>) -> Self {
        static SNAP: ConstStaticCell<Frame> = ConstStaticCell::new([0; WORDS_PER_FRAME]);
        Self { params, snap: SNAP.take(), watchdog: Watchdog::new(wd), flash: slots::new_store(f) }
    }

    /// Restart capture with the current params; returns a frame number after
    /// which all frames use them.
    pub async fn restart(&mut self) -> Option<u32> {
        CMD.signal(Command::Start(self.params));
        Timer::after_millis(2).await;
        let n = FRAMES.frame_count();
        wait_frame(n, 500).await.map(|(_, n)| n)
    }

    pub async fn calibrate(&mut self) -> calibrate::Report {
        calibrate::calibrate(&mut self.params, &mut *self.snap).await
    }

    /// Live profile switch (clock and palette unchanged).
    pub fn switch_live(&mut self, idx: usize) {
        profile::set_active(idx);
        hdmi::apply_profile();
        self.params = profile::PROFILES[idx].params();
    }

    /// Apply a saved slot live.
    pub fn load_live(&mut self, s: &slots::Slot) {
        profile::set_active(s.profile as usize);
        hdmi::apply_profile();
        hdmi::GENLOCK.store(s.lowlat, Ordering::Relaxed);
        self.params = slots::params(s);
    }

    pub fn remember_slot(&mut self, i: usize) -> bool {
        slots::set_last(&mut self.flash, i)
    }

    pub fn save_slot(&mut self, i: usize) -> bool {
        slots::save(&mut self.flash, i, Some(slots::snapshot(&self.params)))
    }

    pub fn reboot_into(&mut self, idx: usize, slot: Option<usize>) -> ! {
        profile::reboot_into(&mut self.watchdog, idx, slot)
    }

    pub fn bootsel(&self) {
        rom_data::reset_to_usb_boot(0, 0);
    }
}