//! Five save slots in the last 4 KB sector of flash, kept as an append-only log.
//!
//! A slot keeps what the menu can change: the machine profile, the H and V
//! position (as offsets from that profile's defaults, so retuning a default
//! later doesn't shift saved pictures) and Low latency. The record also says
//! which slot was used last; a power-up loads it.
//!
//! The sector is 16 pages of 256 bytes. Every change programs ONE fresh page
//! holding the complete state (all five slots plus the last-used slot); the
//! newest valid page wins. The sector is only erased when all 16 pages are
//! used, i.e. once per 16 changes. A page program takes about a millisecond
//! (an erase takes tens to hundreds), so core 1 is parked for far less time
//! than with the old erase-every-time layout, and a write cut short by a
//! power loss leaves a page that fails its CRC, so the previous record still
//! wins.
//!
//! Record layout (256 bytes):
//!   0..4    magic "SLT2"
//!   4       last used slot (0xFF = none)
//!   5..8    unused (0xFF)
//!   8 + 8*i slot i = [valid(1)=1, profile, lowlat, 0, h_off i16 LE, v_off i16 LE]
//!   48..52  sequence number (u32 LE, higher = newer)
//!   52..252 unused (0xFF)
//!   252..256 CRC-32 of bytes 0..252 (u32 LE)
//! H offset is in clk_sys clocks (11 per dot), V in lines, + = hdelay/vskip
//! larger than the profile default.
//!
//! A page left by the older single-page layout ("SLT1") has a different magic
//! and is ignored, so slots saved with that version read as empty once.
//!
//! Writing flash stalls execution from flash, so core 1 (HDMI output) is
//! paused in RAM during the write.

use core::sync::atomic::Ordering;

use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::FLASH;
use embassy_time::Instant;

use crate::capture::Params;
use crate::{hdmi, profile};

pub const COUNT: usize = 5;

/// Pico 2 and the PCB's W25Q32 have 4 MiB; the sector at its end is far from
/// the firmware image.
pub const FLASH_SIZE: usize = 4 * 1024 * 1024;
const SECTOR: u32 = 4096;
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

const _: () = assert!(O_SLOTS + COUNT * SLOT_LEN <= O_SEQ);

pub type Store = Flash<'static, FLASH, Blocking, FLASH_SIZE>;

pub fn new_store(p: embassy_rp::Peri<'static, FLASH>) -> Store {
    Flash::new_blocking(p)
}

#[derive(Clone, Copy)]
pub struct Slot {
    pub profile: u8,
    pub lowlat: bool,
    pub h_off: i16,
    pub v_off: i16,
}

type Page = [u8; PAGE];

/// Standard CRC-32 (IEEE, reflected), bit by bit: only ~2000 steps per page.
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

/// Flash is memory-mapped (XIP), readable any time.
fn read_page(n: usize) -> Page {
    let mut b = [0xFFu8; PAGE];
    let base = XIP_BASE + OFFSET + (n * PAGE) as u32;
    for (i, v) in b.iter_mut().enumerate() {
        *v = unsafe { core::ptr::read_volatile((base + i as u32) as *const u8) };
    }
    b
}

/// Sequence number of page `n` if it starts with the magic (not yet checked
/// against its CRC). Reads only 8 bytes, so scanning all pages stays cheap.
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

/// The newest record that passes its CRC: (page index, contents).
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

fn parse(b: &[u8]) -> Option<Slot> {
    if b[0] != 1 || b[1] as usize >= profile::PROFILES.len() {
        return None;
    }
    Some(Slot {
        profile: b[1],
        lowlat: b[2] != 0,
        h_off: i16::from_le_bytes([b[4], b[5]]),
        v_off: i16::from_le_bytes([b[6], b[7]]),
    })
}

pub fn read(i: usize) -> Option<Slot> {
    if i >= COUNT {
        return None;
    }
    let (_, p) = newest()?;
    parse(slot_bytes(&p, i))
}

/// Slot used last, if it still holds data.
pub fn last() -> Option<usize> {
    let (_, p) = newest()?;
    let l = p[O_LAST] as usize;
    if l < COUNT && parse(slot_bytes(&p, l)).is_some() {
        Some(l)
    } else {
        None
    }
}

/// The slot's picture parameters on top of its profile's defaults.
pub fn params(s: &Slot) -> Params {
    let mut p = profile::PROFILES[s.profile as usize].params();
    p.hdelay = (p.hdelay as i32 + s.h_off as i32).max(16) as u32;
    p.vskip = (p.vskip as i32 + s.v_off as i32).max(1) as u32;
    p
}

/// A slot describing the current settings.
pub fn snapshot(params: &Params) -> Slot {
    let idx = profile::active_index();
    let d = profile::active().params();
    Slot {
        profile: idx as u8,
        lowlat: hdmi::GENLOCK.load(Ordering::Relaxed),
        h_off: (params.hdelay as i32 - d.hdelay as i32) as i16,
        v_off: (params.vskip as i32 - d.vskip as i32) as i16,
    }
}

/// Park core 1 in RAM, run `f` (the flash access), let core 1 go again.
/// Returns false if core 1 did not park within 100 ms (nothing is run then)
/// or if `f` failed.
fn with_core1_parked(f: impl FnOnce() -> bool) -> bool {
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

/// Store `slot` in `i` (if given) and make `i` the last used slot.
/// Appends one page; erases the sector only when it is full. Core 1 is
/// paused around the flash access.
pub fn save(flash: &mut Store, i: usize, slot: Option<Slot>) -> bool {
    if i >= COUNT {
        return false;
    }
    let cur = newest();
    let mut page: Page = match &cur {
        Some((_, p)) => *p,
        None => [0xFF; PAGE],
    };
    page[0..4].copy_from_slice(&MAGIC);
    page[O_LAST] = i as u8;
    if let Some(s) = slot {
        let o = O_SLOTS + SLOT_LEN * i;
        page[o] = 1;
        page[o + 1] = s.profile;
        page[o + 2] = s.lowlat as u8;
        page[o + 3] = 0;
        page[o + 4..o + 6].copy_from_slice(&s.h_off.to_le_bytes());
        page[o + 6..o + 8].copy_from_slice(&s.v_off.to_le_bytes());
    }
    if let Some((_, p)) = &cur {
        if p[..O_SEQ] == page[..O_SEQ] {
            return true; // nothing to change, spare the flash
        }
    }
    let seq = cur.as_ref().map_or(1, |(_, p)| seq_of(p).wrapping_add(1));
    page[O_SEQ..O_SEQ + 4].copy_from_slice(&seq.to_le_bytes());
    let crc = crc32(&page[..O_CRC]);
    page[O_CRC..].copy_from_slice(&crc.to_le_bytes());

    // Next free page, or (sector full) erase and start again at page 0. The
    // new record carries the whole state, so nothing is lost by the erase.
    let (target, erase) = match first_free() {
        Some(n) => (n, false),
        None => (0, true),
    };
    with_core1_parked(|| {
        if erase && flash.blocking_erase(OFFSET, OFFSET + SECTOR).is_err() {
            return false;
        }
        flash.blocking_write(OFFSET + (target * PAGE) as u32, &page).is_ok()
    })
}

/// Just remember `i` as the last used slot.
pub fn set_last(flash: &mut Store, i: usize) -> bool {
    save(flash, i, None)
}

/// What to start with: a reboot request wins; a power-up loads the last used
/// slot; otherwise profile 0 with defaults. Returns (profile, slot).
pub fn boot_choice() -> (usize, Option<Slot>) {
    if let Some((idx, slot)) = profile::reboot_request() {
        return (idx, slot.and_then(read));
    }
    if let Some(s) = last().and_then(read) {
        return (s.profile as usize, Some(s));
    }
    (0, None)
}