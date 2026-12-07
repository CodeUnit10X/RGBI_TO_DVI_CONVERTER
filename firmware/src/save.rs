use core::sync::atomic::{AtomicBool, Ordering};
use embassy_rp::gpio::Input;
use embassy_time::{Duration, Instant, Timer};
use crate::capture::Params;
use crate::{hdmi, profile};

// save.rs

#[cfg(feature = "rev2")]
pub use eeprom::EepromStore;
#[cfg(feature = "rev2")]
pub type Store = EepromStore<crate::board::EepromI2c>;

#[cfg(not(feature = "rev2"))]
pub use flash::FlashStore;
#[cfg(not(feature = "rev2"))]
pub type Store = FlashStore;

// The 16-byte record codec below is the EEPROM format only; the flash
// backend (older boards) keeps its own SLT2 page layout.
#[cfg(feature = "rev2")]
const MAGIC: u8 = 0xA5;

// ---- Factory reset -------------------------------------------------------------

/// How long the centre button must be held at power-up to clear every
/// saved slot.
const RESET_HOLD: Duration = Duration::from_secs(3);

/// Set when this boot cleared the slots, so the UI can say so.
pub static FACTORY_RESET: AtomicBool = AtomicBool::new(false);

/// Factory reset at power-up: if `press` (the centre button) is held for
/// RESET_HOLD from boot, clear every slot and the last-used record, then
/// wait for the button to be let go (so the held press doesn't also open the
/// menu). Returns whether it cleared. There is no picture yet at this
/// point; the UI shows "Settings reset" once there is.
pub async fn factory_reset<S: RecordStore>(store: &mut S, press: &Input<'_>) -> bool {
    Timer::after_millis(5).await; // let the pull-up settle
    let t0 = Instant::now();
    while t0.elapsed() < RESET_HOLD {
        if press.is_high() {
            return false;
        }
        Timer::after_millis(10).await;
    }
    let ok = store.clear().await.is_ok();
    // Bounded, in case the button is stuck.
    let t1 = Instant::now();
    while press.is_low() && t1.elapsed() < Duration::from_secs(10) {
        Timer::after_millis(10).await;
    }
    Timer::after_millis(50).await; // past the release bounce
    FACTORY_RESET.store(ok, Ordering::Relaxed);
    ok
}

pub async fn boot_choice<S: RecordStore>(
    store: &mut S,
    req: Option<(usize, Option<usize>)>,
) -> (usize, Option<usize>, Option<Record>) {
    match req {
        // A reboot request wins. Always keep its profile, even if the slot is
        // missing or unreadable, because the clock was already set for it.
        Some((idx, slot)) => {
            let rec = match slot {
                Some(s) => store.load(s).await.ok().flatten(),
                None => None,
            };
            (idx, slot.filter(|_| rec.is_some()), rec)
        }
        // Power-up: last used record, else profile 0 with defaults.
        None => {
            let (slot, rec) = store.restore_last().await.unwrap_or((None, None));
            let idx = rec
                .as_ref()
                .map(|r| r.profile_id as usize)
                .filter(|&i| i < profile::PROFILES.len())
                .unwrap_or(0);
            (idx, slot, rec)
        }
    }
}


#[derive(Default, Clone, Copy)]
pub struct Record {
    pub profile_id: u8,
    pub low_latency_en: bool,
    pub h_offset: i16,
    pub v_offset: i16,
    /// Auto-detect on (stored in a byte older firmware wrote as 0, so old
    /// records load with it off).
    pub auto_detect: bool,
}
impl Record {

    pub fn params(r: &Record) -> Params {
        let mut p = profile::PROFILES[r.profile_id as usize].params();
        p.hdelay = (p.hdelay as i32 + r.h_offset as i32).max(16) as u32;
        p.vskip = (p.vskip as i32 + r.v_offset as i32).max(1) as u32;
        p
    }

    pub fn from_current(params: &Params) -> Self {
        let d = profile::active().params();
        Self {
            profile_id: profile::active_index() as u8,
            low_latency_en: hdmi::GENLOCK.load(Ordering::Relaxed),
            h_offset: (params.hdelay as i32 - d.hdelay as i32) as i16,
            v_offset: (params.vskip as i32 - d.vskip as i32) as i16,
            auto_detect: crate::autodetect::ENABLED.load(Ordering::Relaxed),
        }
    }
    #[cfg(feature = "rev2")]
    pub fn write_to(&self, out: &mut [u8; 16]) {
        out[0] = MAGIC;
        out[1] = self.profile_id;
        out[2] = if self.low_latency_en { 0x01 } else { 0x00 };
        out[3..5].copy_from_slice(&self.h_offset.to_le_bytes());
        out[5..7].copy_from_slice(&self.v_offset.to_le_bytes());
        out[7] = self.auto_detect as u8;
        let crc = crc16(&out[..14]);
        out[14..].copy_from_slice(&crc.to_le_bytes());
    }

    #[cfg(feature = "rev2")]
    pub fn from_bytes(b: [u8; 16]) -> Option<Self> {
        if b[0] != MAGIC || crc16(&b[..14]) != u16::from_le_bytes([b[14], b[15]]) ||
            b[1] as usize >= profile::PROFILES.len() {
            return None;
        }

        Some(Self {
            profile_id: b[1],
            low_latency_en: b[2] == 0x01,
            h_offset: i16::from_le_bytes([b[3], b[4]]),
            v_offset: i16::from_le_bytes([b[5], b[6]]),
            auto_detect: b[7] == 1,
        })
    }
}

#[cfg(feature = "rev2")]
fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}
pub trait RecordStore {
    type Error;
    async fn store(&mut self, slot: usize, profile: &Record) -> Result<(), Self::Error>;
    async fn load(&mut self, slot: usize) -> Result<Option<Record>, Self::Error>;
    async fn restore_last(&mut self) -> Result<(Option<usize>, Option<Record>), Self::Error>;
    async fn store_last(&mut self, record_id: usize) -> Result<(), Self::Error>;
    /// Forget every record and the last-used one (factory reset).
    async fn clear(&mut self) -> Result<(), Self::Error>;
}

#[cfg(feature = "rev2")]
mod eeprom {
    use embassy_rp::{i2c, Peri};
    use embassy_rp::i2c::{I2c, SclPin, SdaPin, Instance};
    use embassy_rp::interrupt::typelevel::Binding;
    use embassy_time::{Duration, Instant, Timer};

    use super::{Record, RecordStore};
    use crate::board::RECORD_COUNT;
    use crate::board::storage::{EEPROM_BYTES, I2C_HZ, PAGE_SIZE, WRITE_MS};

    const _: () = assert!(RECORD_COUNT * PAGE_SIZE as usize <= (EEPROM_BYTES - PAGE_SIZE) as usize);

    pub struct EepromStore<T: Instance + 'static> {
        dev_address: u8,
        bus: I2c<'static, T, i2c::Async>,
    }

    impl<T: Instance + 'static> EepromStore<T> {
        pub fn new(
            i2c: Peri<'static, T>,
            dev_address: u8,
            (scl, sda): (Peri<'static, impl SclPin<T>>, Peri<'static, impl SdaPin<T>>),
            irq: impl Binding<T::Interrupt, i2c::InterruptHandler<T>>,
        ) -> Self {
            let mut cfg = i2c::Config::default();
            cfg.frequency = I2C_HZ;
            Self {
                bus: I2c::new_async(i2c, scl, sda, irq, cfg),
                dev_address,
            }
        }

        async fn wait_ready(&mut self, dev: u8, word: u8) -> Result<(), ()> {
            let start = Instant::now();
            loop {
                if self.bus.write_async(dev as u16, [word]).await.is_ok() {
                    return Ok(());
                }
                if start.elapsed() > Duration::from_millis(2 * WRITE_MS) {
                    return Err(());
                }
                Timer::after_micros(200).await;
            }
        }
    }

    impl<T: Instance + 'static> RecordStore for EepromStore<T> {
        type Error = ();
        async fn store_last(&mut self, record_id: usize) -> Result<(), ()> {
            if record_id >= RECORD_COUNT { return Err(()); }
            let byte_addr: u16 = EEPROM_BYTES - PAGE_SIZE; //last page
            let dev = self.dev_address | (byte_addr >> 8) as u8;
            let word = byte_addr as u8;
            //write the latest/last page to our control record
            let mut out: [u8; 3] = [0; 3];
            out[0] = word;
            out[1..].copy_from_slice(&(record_id as u16).to_le_bytes());
            self.bus.write_async(dev as u16, out).await.map_err(|_| ())?;
            self.wait_ready(dev, word).await
        }

        ///read the control page and fetch the last save record.  Right now
        /// we only use the last record saved, but the control block may
        /// expand in the future
        async fn restore_last(&mut self) -> Result<(Option<usize>, Option<Record>), ()> {
            let byte_addr: u16 = EEPROM_BYTES - PAGE_SIZE;
            let dev = self.dev_address | (byte_addr >> 8) as u8;
            let mut payload = [0u8; PAGE_SIZE as usize];
            self.bus
                .write_read_async(dev as u16, [byte_addr as u8], &mut payload)
                .await
                .map_err(|_| ())?;

            let idx = u16::from_le_bytes([payload[0], payload[1]]) as usize;
            if idx >= RECORD_COUNT {
                return Ok((None, None))
            }
            let rec = self.load(idx).await.unwrap_or(None);
            let slot = rec.as_ref().map(|_| idx);
            Ok((slot, rec))
        }

        async fn load(&mut self, slot: usize) -> Result<Option<Record>, ()> {
            if slot >= RECORD_COUNT { return Err(()); }
            let byte_addr = (slot * PAGE_SIZE as usize) as u16;
            let dev = self.dev_address | (byte_addr >> 8) as u8;

            let mut payload = [0u8; PAGE_SIZE as usize];
            self.bus
                .write_read_async(dev as u16, [byte_addr as u8], &mut payload)
                .await
                .map_err(|_| ())?;
            Ok(Record::from_bytes(payload))
        }

        async fn store(&mut self, slot: usize, profile: &Record) -> Result<(), ()> {
            if slot >= RECORD_COUNT { return Err(()); }
            let mut page = [0u8; PAGE_SIZE as usize];
            profile.write_to(&mut page);
            self.write_page((slot * PAGE_SIZE as usize) as u16, &page).await
        }

        /// Blank (0xFF) pages fail `from_bytes`'s magic check, and a blank
        /// control record reads as index 0xFFFF, which `restore_last`
        /// rejects: the same as a new EEPROM.
        async fn clear(&mut self) -> Result<(), ()> {
            let blank = [0xFFu8; PAGE_SIZE as usize];
            for slot in 0..RECORD_COUNT {
                self.write_page((slot * PAGE_SIZE as usize) as u16, &blank).await?;
            }
            self.write_page(EEPROM_BYTES - PAGE_SIZE, &blank).await
        }
    }

    impl<T: Instance + 'static> EepromStore<T> {
        /// Write one whole page at `byte_addr` and wait for the write cycle.
        async fn write_page(&mut self, byte_addr: u16, data: &[u8; PAGE_SIZE as usize]) -> Result<(), ()> {
            let dev = self.dev_address | (byte_addr >> 8) as u8;
            let word = byte_addr as u8;
            let mut frame = [0u8; PAGE_SIZE as usize + 1];
            frame[0] = word;
            frame[1..].copy_from_slice(data);
            self.bus.write_async(dev as u16, frame).await.map_err(|_| ())?;
            self.wait_ready(dev, word).await
        }
    }
}

#[cfg(not(feature = "rev2"))]
mod flash {
    //! Records in the last 4 KB sector of flash, kept as an append-only log.
    //!
    //! The sector is 16 pages of 256 bytes. Every change programs ONE fresh page
    //! holding the complete state (all records plus the last-used record); the
    //! newest page that passes its CRC wins. The sector is only erased when all
    //! 16 pages are used. A write cut short by a power loss leaves a page that
    //! fails its CRC, so the previous page still wins.
    //!
    //! Page layout (256 bytes):
    //!   0..4    magic "SLT2"
    //!   4       last used record (0xFF = none)
    //!   5..8    unused (0xFF)
    //!   8 + 8*i record i = [valid(1)=1, profile, lowlat, 0, h_off i16 LE, v_off i16 LE]
    //!   48..52  sequence number (u32 LE, higher = newer)
    //!   52..252 unused (0xFF)
    //!   252..256 CRC-32 of bytes 0..252 (u32 LE)
    //!
    //! Writing flash stalls execution from flash, so core 1 (HDMI output) is
    //! parked in RAM during the write. Reads go through XIP and need no parking.

    use core::sync::atomic::Ordering;

    use embassy_rp::flash::{Blocking, Flash};
    use embassy_rp::peripherals::FLASH;
    use embassy_rp::Peri;
    use embassy_time::Instant;

    use super::{Record, RecordStore};
    use crate::board::{storage as hw, RECORD_COUNT};
    use crate::{hdmi, profile};

    const FLASH_SIZE: usize = hw::FLASH_SIZE;
    const SECTOR: u32 = hw::SECTOR;
    const OFFSET: u32 = FLASH_SIZE as u32 - SECTOR;
    const XIP_BASE: u32 = 0x1000_0000;

    const PAGE: usize = 256;
    const PAGES: usize = SECTOR as usize / PAGE; // 16
    const MAGIC: [u8; 4] = *b"SLT2";

    const O_LAST: usize = 4;
    const O_SLOTS: usize = 8;
    const SLOT_LEN: usize = 8;
    const O_SEQ: usize = 48;
    const O_CRC: usize = PAGE - 4;

    const _: () = assert!(O_SLOTS + RECORD_COUNT * SLOT_LEN <= O_SEQ);

    type Page = [u8; PAGE];

    pub struct FlashStore {
        flash: Flash<'static, FLASH, Blocking, FLASH_SIZE>,
    }

    // ---- Page log (free functions: reads only, no flash handle needed) ------

    /// Standard CRC-32 (IEEE, reflected), bit by bit.
    fn crc32(data: &[u8]) -> u32 {
        let mut crc = 0xFFFF_FFFFu32;
        for &b in data {
            crc ^= b as u32;
            for _ in 0..8 {
                let mask = (crc & 1).wrapping_neg();
                crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
            }
        }
        !crc
    }

    fn read_page(n: usize) -> Page {
        let mut b = [0xFFu8; PAGE];
        let base = XIP_BASE + OFFSET + (n * PAGE) as u32;
        for (i, v) in b.iter_mut().enumerate() {
            *v = unsafe { core::ptr::read_volatile((base + i as u32) as *const u8) };
        }
        b
    }

    /// Sequence number of page `n` if it starts with the magic (CRC not yet
    /// checked). Reads only 8 bytes, so scanning all pages stays cheap.
    fn peek(n: usize) -> Option<u32> {
        let base = XIP_BASE + OFFSET + (n * PAGE) as u32;
        let rd = |o: usize| unsafe { core::ptr::read_volatile((base + o as u32) as *const u8) };
        if (0..4).any(|k| rd(k) != MAGIC[k]) {
            return None;
        }
        Some(u32::from_le_bytes([rd(O_SEQ), rd(O_SEQ + 1), rd(O_SEQ + 2), rd(O_SEQ + 3)]))
    }

    fn seq_of(p: &Page) -> u32 {
        u32::from_le_bytes([p[O_SEQ], p[O_SEQ + 1], p[O_SEQ + 2], p[O_SEQ + 3]])
    }

    fn valid(p: &Page) -> bool {
        let stored = u32::from_le_bytes([p[O_CRC], p[O_CRC + 1], p[O_CRC + 2], p[O_CRC + 3]]);
        p[0..4] == MAGIC && stored == crc32(&p[..O_CRC])
    }

    /// The newest page that passes its CRC: (page index, contents).
    fn newest() -> Option<(usize, Page)> {
        let mut seqs: [Option<u32>; PAGES] = [None; PAGES];
        for n in 0..PAGES {
            seqs[n] = peek(n);
        }
        // Try candidates from newest to oldest until one is intact.
        for _ in 0..PAGES {
            let mut best: Option<usize> = None;
            for n in 0..PAGES {
                if let Some(s) = seqs[n] {
                    if best.map_or(true, |b| s > seqs[b].unwrap_or(0)) {
                        best = Some(n);
                    }
                }
            }
            let n = best?;
            let page = read_page(n);
            if valid(&page) {
                return Some((n, page));
            }
            seqs[n] = None;
        }
        None
    }

    /// First page that is still completely erased.
    fn first_free() -> Option<usize> {
        (0..PAGES).find(|&n| read_page(n).iter().all(|&b| b == 0xFF))
    }

    fn slot_bytes(p: &Page, i: usize) -> &[u8] {
        &p[O_SLOTS + SLOT_LEN * i..O_SLOTS + SLOT_LEN * (i + 1)]
    }

    fn decode(b: &[u8]) -> Option<Record> {
        if b[0] != 1 || b[1] as usize >= profile::PROFILES.len() {
            return None;
        }
        Some(Record {
            profile_id: b[1],
            low_latency_en: b[2] != 0,
            h_offset: i16::from_le_bytes([b[4], b[5]]),
            v_offset: i16::from_le_bytes([b[6], b[7]]),
            auto_detect: b[3] == 1,
        })
    }

    fn encode(r: &Record, out: &mut [u8]) {
        out[0] = 1;
        out[1] = r.profile_id;
        out[2] = r.low_latency_en as u8;
        out[3] = r.auto_detect as u8;
        out[4..6].copy_from_slice(&r.h_offset.to_le_bytes());
        out[6..8].copy_from_slice(&r.v_offset.to_le_bytes());
    }

    /// Park core 1 in RAM, run `f` (the flash access), let core 1 go again.
    /// Returns false if core 1 did not park within 100 ms (nothing is run then)
    /// or if `f` failed.
    fn with_core1_parked(f: impl FnOnce() -> bool) -> bool {
        // Core 1 not started yet (factory reset at boot): nothing to park.
        if hdmi::STAGE.load(Ordering::SeqCst) == 0 {
            return f();
        }
        hdmi::FLASH_PAUSE.store(true, Ordering::SeqCst);
        let t0 = Instant::now();
        while !hdmi::FLASH_PAUSED.load(Ordering::SeqCst) {
            if t0.elapsed().as_millis() > 100 {
                hdmi::FLASH_PAUSE.store(false, Ordering::SeqCst);
                return false;
            }
        }
        let ok = f();
        hdmi::FLASH_PAUSE.store(false, Ordering::SeqCst);
        // Wait until core 1 has really left the park, so a write straight after
        // this one cannot mistake the old FLASH_PAUSED for a fresh handshake.
        let t1 = Instant::now();
        while hdmi::FLASH_PAUSED.load(Ordering::SeqCst) && t1.elapsed().as_millis() < 100 {}
        ok
    }

    impl FlashStore {
        pub fn new(p: Peri<'static, FLASH>) -> Self {
            Self { flash: Flash::new_blocking(p) }
        }

        /// Copy the newest page, apply `edit`, and append the result as a new
        /// page (erasing the sector first only when it is full). Does nothing
        /// when `edit` changes nothing, to spare the flash.
        fn update(&mut self, edit: impl FnOnce(&mut Page)) -> Result<(), ()> {
            let cur = newest();
            let mut page: Page = match &cur {
                Some((_, p)) => *p,
                None => [0xFF; PAGE],
            };
            page[0..4].copy_from_slice(&MAGIC);
            edit(&mut page);
            if let Some((_, p)) = &cur {
                if p[..O_SEQ] == page[..O_SEQ] {
                    return Ok(());
                }
            }
            let seq = cur.as_ref().map_or(1, |(_, p)| seq_of(p).wrapping_add(1));
            page[O_SEQ..O_SEQ + 4].copy_from_slice(&seq.to_le_bytes());
            let crc = crc32(&page[..O_CRC]);
            page[O_CRC..].copy_from_slice(&crc.to_le_bytes());

            // Next free page, or (sector full) erase and start again at page 0.
            // The new page carries the whole state, so the erase loses nothing.
            let (target, erase) = match first_free() {
                Some(n) => (n, false),
                None => (0, true),
            };
            let flash = &mut self.flash;
            let ok = with_core1_parked(|| {
                if erase && flash.blocking_erase(OFFSET, OFFSET + SECTOR).is_err() {
                    return false;
                }
                flash.blocking_write(OFFSET + (target * PAGE) as u32, &page).is_ok()
            });
            if ok { Ok(()) } else { Err(()) }
        }
    }

    impl RecordStore for FlashStore {
        type Error = ();

        async fn load(&mut self, slot: usize) -> Result<Option<Record>, ()> {
            if slot >= RECORD_COUNT {
                return Err(());
            }
            Ok(newest().and_then(|(_, p)| decode(slot_bytes(&p, slot))))
        }

        /// Also makes `slot` the last used one (as the old `slots::save` did),
        /// so the `store_last` that follows in `Actions::save_slot` finds
        /// nothing to change and writes nothing.
        async fn store(&mut self, slot: usize, rec: &Record) -> Result<(), ()> {
            if slot >= RECORD_COUNT {
                return Err(());
            }
            self.update(|p| {
                let o = O_SLOTS + SLOT_LEN * slot;
                encode(rec, &mut p[o..o + SLOT_LEN]);
                p[O_LAST] = slot as u8;
            })
        }

        async fn restore_last(&mut self) -> Result<(Option<usize>, Option<Record>), ()> {
            let Some((_, p)) = newest() else {
                return Ok((None, None));
            };
            let l = p[O_LAST] as usize;
            if l >= RECORD_COUNT {
                return Ok((None, None));
            }
            let rec = decode(slot_bytes(&p, l));
            Ok((rec.as_ref().map(|_| l), rec))
        }

        async fn store_last(&mut self, i: usize) -> Result<(), ()> {
            if i >= RECORD_COUNT {
                return Err(());
            }
            self.update(|p| p[O_LAST] = i as u8)
        }

        /// A new page with every record invalid and no last-used record.
        async fn clear(&mut self) -> Result<(), ()> {
            self.update(|p| {
                p[O_LAST] = 0xFF;
                for i in 0..RECORD_COUNT {
                    let o = O_SLOTS + SLOT_LEN * i;
                    p[o..o + SLOT_LEN].fill(0xFF);
                }
            })
        }
    }
}