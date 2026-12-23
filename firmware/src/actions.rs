use core::sync::atomic::Ordering;
use embassy_rp::watchdog::Watchdog;
use embassy_rp::rom_data;
use embassy_time::Timer;
use static_cell::ConstStaticCell;
use crate::board::RECORD_COUNT;
use crate::calibrate::{self, wait_frame, Snapshot, SNAP_WORDS};
use crate::capture::{self, Command, Params, CMD, CONSUMER_CALIBRATE, FRAMES};
use crate::{clock, dvi, profile, save, sync};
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

    /// Whether the board started from a save slot.
    pub fn has_slot(&self) -> bool {
        self.last.is_some_and(|i| self.record(i).is_some())
    }

    pub fn last_record(&self) -> usize {
        self.last.unwrap_or(0)
    }

    /// Apply a saved record live.
    pub fn load_live(&mut self, r: &Record) {
        profile::set_active(r.profile_id as usize);
        dvi::apply_profile();
        dvi::GENLOCK.store(r.low_latency_en, Ordering::Relaxed);
        crate::autodetect::ENABLED.store(r.auto_detect, Ordering::Relaxed);
        self.params = Record::params(r);
    }

    pub async fn save_slot(&mut self, i: usize) -> bool {
        let rec = Record::from_current(&self.params);
        let ok = self.store.store(i, &rec).await.is_ok()
            && self.store.store_last(i).await.is_ok();
        if ok {
            if let Some(slot) = self.records.get_mut(i) {
                *slot = Some(rec);
            }
            self.last = Some(i);
        }
        ok
    }

    pub async fn remember_slot(&mut self, i: usize) -> bool {
        let ok = self.store.store_last(i).await.is_ok();
        if ok {
            self.last = Some(i);
        }
        ok
    }

    /// Wait for a frame newer than now and return its number, holding nothing.
    async fn next_frame(&mut self) -> Option<u32> {
        let n = wait_frame(FRAMES.frame_count(), 500).await.map(|(_, n)| n);
        FRAMES.release(CONSUMER_CALIBRATE);
        n
    }

    /// Restart capture with the current params; returns a frame number after
    /// which all frames use them.
    pub async fn restart(&mut self) -> Option<u32> {
        CMD.signal(Command::Start(self.params));
        Timer::after_millis(2).await;
        self.next_frame().await
    }

    /// Re-detect sync polarity, then restart capture with the current params.
    pub async fn redetect(&mut self) -> Option<u32> {
        CMD.signal(Command::Redetect(self.params));
        Timer::after_millis(150).await; // detection busy-polls ~100 ms
        self.next_frame().await
    }


    pub async fn calibrate(&mut self) -> calibrate::Report {
        let default_hdelay = profile::active().params().hdelay;
        let r = calibrate::calibrate(&mut self.params, default_hdelay, &mut *self.snap).await;
        FRAMES.release(CONSUMER_CALIBRATE); // however it ended
        r
    }

    /// Switch live to a profile in another clock family or layout: hold core 1
    /// on black, halt the capture, move the clocks, reset the frame store and
    /// release core 1. If the DVI pixel clock changes (to or from MDA) the
    /// output stops meanwhile, and the monitor has to sync again.
    ///
    /// The capture stays halted until the caller applies its params and
    /// restarts it. On false a step failed and the caller must reset the chip.
    pub async fn change_family(&mut self, idx: usize) -> bool {
        if !dvi::hold().await {
            dvi::release();
            return false;
        }
        let halted = capture::halt(200).await;
        let p = &profile::PROFILES[idx];
        let ready = halted && (!clock::moves_usb(p) || dvi::stop().await);
        let ok = ready && {
            profile::set_active(idx);
            clock::set_clocks(p)
        };
        if halted {
            // Even if clk_sys failed: core 1 must never index the old
            // layout's buffers with the new one's sizes.
            FRAMES.reset();
            dvi::apply_profile();
            sync::disturb();
        }
        dvi::release();
        if ok {
            dvi::restart();
        }
        ok
    }

    /// Make `idx` active with its default params. clk_sys and the layout must
    /// already match it (see `change_family`).
    pub fn switch_live(&mut self, idx: usize) {
        profile::set_active(idx);
        dvi::apply_profile();
        self.params = profile::PROFILES[idx].params();
    }

    /// Give up on a failed switch: see `clock::reset_chip`.
    pub fn reset_chip(&mut self) -> ! {
        clock::reset_chip(&mut self.watchdog)
    }

    pub fn bootsel(&self) {
        rom_data::reset_to_usb_boot(0, 0);
    }
}