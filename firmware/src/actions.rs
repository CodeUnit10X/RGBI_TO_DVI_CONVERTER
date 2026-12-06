use core::sync::atomic::Ordering;
use embassy_rp::watchdog::Watchdog;
use embassy_rp::rom_data;
use embassy_time::Timer;
use static_cell::ConstStaticCell;
use crate::board::RECORD_COUNT;
use crate::calibrate::{self, wait_frame, Snapshot, SNAP_WORDS};
use crate::capture::{self, Command, Params, CMD, FRAMES};
use crate::{hdmi, profile, save};
use crate::save::{Record, RecordStore};

pub struct Actions {
    pub params: Params,
    pub(crate) snap: &'static mut Snapshot,
    watchdog: Watchdog,
    store: save::Store,
    /// Every record, loaded once at boot and kept current by `save_slot`.
    pub records: [Option<Record>; RECORD_COUNT],
    /// Last used record at boot, for the menu's starting selection.
    last: Option<usize>,
}

impl Actions {
    pub async fn new(params: Params, wd: Watchdog, mut store: save::Store, last: Option<usize>,) -> Self {
        static SNAP: ConstStaticCell<Snapshot> = ConstStaticCell::new([0; SNAP_WORDS]);
        let mut records = [None; RECORD_COUNT];
        for (i, r) in records.iter_mut().enumerate() {
            *r = store.load(i).await.ok().flatten();
        }
        Self { params, snap: SNAP.take(), watchdog: wd, store, records, last }
    }

    pub fn record(&self, i: usize) -> Option<Record> {
        self.records.get(i).copied().flatten()
    }

    pub fn last_record(&self) -> usize {
        self.last.unwrap_or(0)
    }

    /// Apply a saved record live.
    pub fn load_live(&mut self, r: &Record) {
        profile::set_active(r.profile_id as usize);
        hdmi::apply_profile();
        hdmi::GENLOCK.store(r.low_latency_en, Ordering::Relaxed);
        self.params = Record::params(r);
    }

    pub async fn save_slot(&mut self, i: usize) -> bool {
        let rec = Record::from_current(&self.params);
        let ok = self.store.store(i, &rec).await.is_ok()
            && self.store.store_last(i as u16).await.is_ok();
        if ok {
            if let Some(slot) = self.records.get_mut(i) {
                *slot = Some(rec);
            }
            self.last = Some(i);
        }
        ok
    }

    pub async fn remember_slot(&mut self, i: usize) -> bool {
        let ok = self.store.store_last(i as u16).await.is_ok();
        if ok {
            self.last = Some(i);
        }
        ok
    }

    /// Restart capture with the current params; returns a frame number after
    /// which all frames use them.
    pub async fn restart(&mut self) -> Option<u32> {
        CMD.signal(Command::Start(self.params));
        Timer::after_millis(2).await;
        let n = FRAMES.frame_count();
        wait_frame(n, 500).await.map(|(_, n)| n)
    }

    /// Re-detect sync polarity, then restart capture with the current params.
    pub async fn redetect(&mut self) -> Option<u32> {
        CMD.signal(Command::Redetect(self.params));
        Timer::after_millis(150).await; // detection busy-polls ~100 ms
        let n = FRAMES.frame_count();
        wait_frame(n, 500).await.map(|(_, n)| n)
    }


    pub async fn calibrate(&mut self) -> calibrate::Report {
        let default_hdelay = profile::active().params().hdelay;
        calibrate::calibrate(&mut self.params, default_hdelay, &mut *self.snap).await
    }

    /// Measure sync polarity and frequencies (menu's "Detect"). Stops capture
    /// for about 0.7 s, then resumes it with the current params.
    pub async fn detect(&mut self) -> capture::Probe {
        CMD.signal(Command::Stop);
        Timer::after_millis(5).await;
        let probe = capture::probe();
        CMD.signal(Command::Start(self.params));
        Timer::after_millis(2).await;
        probe
    }

    /// Live profile switch (clock and palette unchanged).
    pub fn switch_live(&mut self, idx: usize) {
        profile::set_active(idx);
        hdmi::apply_profile();
        self.params = profile::PROFILES[idx].params();
    }

    pub fn reboot_into(&mut self, idx: usize, slot: Option<usize>) -> ! {
        profile::reboot_into(&mut self.watchdog, idx, slot)
    }

    pub fn bootsel(&self) {
        rom_data::reset_to_usb_boot(0, 0);
    }
}