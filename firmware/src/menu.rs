//! On-screen menu and 5-way direction switch.
//!
//! The switch task debounces five active-low inputs and sends key events to
//! the menu.
//!
//! Items: System (pick a machine profile, PRESS to switch), H/V position,
//! Low latency (genlock on/off), Auto detect, Calibrate, Load, Save, Info
//! (signal, lock, board and version), Restart(UPDATE), Exit. 8 items show at a
//! time, with a scroll bar.

use core::fmt::Write as _;
use core::sync::atomic::Ordering;

use embassy_rp::gpio::Input;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use heapless::String;

use crate::calibrate::Report;
use crate::capture::{Params, SampleFormat, CLKS_PER_DOT, FRAMES, WIDTH, WORDS_PER_LINE};
use crate::profile::{self, PROFILES};
use crate::{autodetect, sync};
use crate::{dvi, overlay};
use crate::board::RECORD_COUNT;
use crate::save::Record;

#[derive(Clone, Copy, PartialEq)]
pub enum Button {
    Up,
    Down,
    Left,
    Right,
    Press,
}

pub static BUTTONS: Channel<CriticalSectionRawMutex, Button, 8> = Channel::new();

/// Poll the switch every 5 ms. Each line is debounced with an integrator in
/// both directions: it counts up while the pin reads low and down while it
/// reads high, and only changes state at the ends of its range (8 samples =
/// 40 ms), so a single noisy or bouncing sample can't end a press or repeat it.
/// Directions auto-repeat every 120 ms after 400 ms.
#[embassy_executor::task]
pub async fn buttons_task(pins: [Input<'static>; 5]) -> ! {
    const KEYMAP: [Button; 5] = [Button::Up, Button::Down, Button::Left, Button::Right, Button::Press];
    const POLL_MS: u32 = 5;
    const MAX: u8 = 8;
    let mut level = [0u8; 5];
    let mut down = [false; 5];
    let mut held_ms = [0u32; 5];
    let mut last_low = [false; 5];
    loop {
        Timer::after_millis(POLL_MS as u64).await;
        for (i, pin) in pins.iter().enumerate() {
            let low = pin.is_low();
            if low != last_low[i] {
                last_low[i] = low;
            }
            if low {
                if level[i] < MAX {
                    level[i] += 1;
                }
            } else if level[i] > 0 {
                level[i] -= 1;
            }

            if !down[i] && level[i] == MAX {
                down[i] = true;
                held_ms[i] = 0;
                let _ = BUTTONS.try_send(KEYMAP[i]);
            } else if down[i] && level[i] == 0 {
                down[i] = false;
            } else if down[i] {
                held_ms[i] += POLL_MS;
                let repeat = i < 4 && held_ms[i] >= 400 && (held_ms[i] - 400) % 120 == 0;
                if repeat {
                    let _ = BUTTONS.try_send(KEYMAP[i]);
                }
            }
        }
    }
}

pub enum Action {
    None,
    /// Settings changed: restart capture with them.
    Restart,
    /// Run automatic calibration.
    Calibrate,
    /// Switch to this profile.
    SetSystem(usize),
    /// Apply save slot `n`.
    LoadSlot(usize),
    /// Store the current settings in slot `n`.
    SaveSlot(usize),
    /// Reset to USB BOOTSEL for updating the firmware.
    Update,
}

// Main menu items, in display order.
const SYSTEM: usize = 0;
const H_POS: usize = 1;
const V_POS: usize = 2;
const LOWLAT: usize = 3;
const AUTO: usize = 4;
const CALIBRATE: usize = 5;
const LOAD: usize = 6;
const SAVE: usize = 7;
const INFO_ITEM: usize = 8;
const UPDATE: usize = 9;
const EXIT: usize = 10;
const ITEMS: usize = 11;

/// Layout: title on row 0, a window of VISIBLE rows (main menu items or
/// the Info page), the help line below it.
const VISIBLE: usize = 8;
const FIRST_ROW: usize = 1;
const HELP_ROW: usize = FIRST_ROW + VISIBLE;
const _: () = assert!(HELP_ROW == overlay::ROWS - 1);
/// The scroll bar's column (the box's last); item text stops before it.
const BAR_COL: usize = overlay::COLS - 1;
const _: () = assert!(VISIBLE >= 3); // arrows + at least one track row

// Colors (CGA indices), Turbo Vision style; the window itself is overlay.rs's.
const BG: u8 = 1; // blue
const FG: u8 = 7; // light gray
const SEL_BG: u8 = 2; // green
const SEL_FG: u8 = 15; // white
const HELP: u8 = 7;
const HELP_KEY: u8 = 12; // light red: the key in "KEY=action"
const BAR_DIM: u8 = 3; // cyan: track, and an arrow with nothing past it
const BAR_LIT: u8 = 11; // light cyan: thumb, and an arrow with more past it

const ARROW_UP: [u8; 8] = [0x00, 0x18, 0x3C, 0x7E, 0xFF, 0x00, 0x00, 0x00];
const ARROW_DOWN: [u8; 8] = [0x00, 0x00, 0x00, 0xFF, 0x7E, 0x3C, 0x18, 0x00];

#[derive(Clone, Copy, PartialEq)]
enum Page {
    Main,
    Info,
}

pub struct Menu {
    pub open: bool,
    page: Page,
    cursor: usize,
    /// First main-menu item in the window.
    first: usize,
    msg: &'static str,
    /// Defaults of the active profile: the H/V position readouts are offsets
    /// from these.
    defaults: Params,
    /// Profile in use, and the one currently shown in the System item.
    active: usize,
    sel: usize,
    /// Slot numbers (0-based) shown in the Load and Save items.
    load_sel: usize,
    save_sel: usize,
    records: [Option<Record>; RECORD_COUNT],
}

impl Menu {
    pub fn new(
        active: usize,
        defaults: Params,
        records: [Option<Record>; RECORD_COUNT],
        last: usize,
    ) -> Self {
        Self {
            open: false, page: Page::Main, cursor: CALIBRATE, first: 0, msg: "", defaults,
            active, sel: active, load_sel: last, save_sel: last, records,
        }
    }

    pub fn set_records(&mut self, records: [Option<Record>; RECORD_COUNT]) {
        self.records = records;
    }

    pub fn set_system(&mut self, idx: usize, defaults: Params) {
        self.active = idx;
        self.sel = idx;
        self.defaults = defaults;
        self.msg = "System switched";
    }

    /// Picture offsets from the defaults, in the direction the picture moves:
    /// + is right / down. H rounds to the nearest dot, because calibration
    /// leaves hdelay up to half a dot off the default's phase.
    fn offsets(&self, p: &Params) -> (i32, i32) {
        let c = CLKS_PER_DOT as i32;
        let h = (self.defaults.hdelay as i32 - p.hdelay as i32 + c / 2).div_euclid(c);
        let v = self.defaults.vskip as i32 - p.vskip as i32;
        (h, v)
    }

    /// Show a message on the help row (results of Load/Save).
    pub fn say(&mut self, msg: &'static str) {
        self.msg = msg;
    }

    // TODO: disable genlock (Low latency) in the menu for MDA/HERC. dvi.rs
    // already ignores it there (50 Hz can't lock), but it can still be switched
    // on, and the Info page then reads ACQUIRING forever instead of NO GENLOCK.
    fn toggle_lowlat() {
        let on = dvi::GENLOCK.load(Ordering::Relaxed);
        dvi::GENLOCK.store(!on, Ordering::Relaxed);
    }

    fn toggle_auto() {
        let on = autodetect::ENABLED.load(Ordering::Relaxed);
        autodetect::ENABLED.store(!on, Ordering::Relaxed);
    }

    /// Scroll the window just enough to keep the cursor in it.
    fn follow_cursor(&mut self) {
        if self.cursor < self.first {
            self.first = self.cursor;
        } else if self.cursor >= self.first + VISIBLE {
            self.first = self.cursor + 1 - VISIBLE;
        }
    }

    pub fn key(&mut self, k: Button, p: &mut Params) -> Action {
        if !self.open {
            if k == Button::Press {
                self.open = true;
                self.page = Page::Main;
                self.cursor = CALIBRATE;
                self.first = 0;
                self.follow_cursor();
                self.sel = self.active;
                self.msg = "";
            }
            return Action::None;
        }
        if self.page == Page::Info {
            return match k {
                Button::Press | Button::Left => {
                    self.page = Page::Main;
                    self.msg = "";
                    Action::None
                }
                Button::Right => {
                    crate::sync::ERRORS.store(0, Ordering::Relaxed);
                    Action::None
                }
                _ => Action::None,
            };
        }
        let action = self.key_main(k, p);
        self.follow_cursor();
        action
    }

    fn key_main(&mut self, k: Button, p: &mut Params) -> Action {
        match k {
            Button::Up => self.cursor = (self.cursor + ITEMS - 1) % ITEMS,
            Button::Down => self.cursor = (self.cursor + 1) % ITEMS,
            Button::Left | Button::Right => {
                let d: i32 = if k == Button::Right { 1 } else { -1 };
                match self.cursor {
                    SYSTEM => {
                        let n = PROFILES.len() as i32;
                        self.sel = (self.sel as i32 + d).rem_euclid(n) as usize;
                    }
                    H_POS => {
                        // Picture right = sample earlier = smaller hdelay.
                        let h = p.hdelay as i32 - d * CLKS_PER_DOT as i32;
                        p.hdelay = h.max(16) as u32;
                        return Action::Restart;
                    }
                    V_POS => {
                        // Picture down = start capture earlier = smaller vskip.
                        let max = profile::active().max_vskip() as i32;
                        p.vskip = (p.vskip as i32 - d).clamp(1, max) as u32;
                        return Action::Restart;
                    }
                    LOWLAT => Self::toggle_lowlat(),
                    AUTO => Self::toggle_auto(),
                    LOAD => self.load_sel = (self.load_sel as i32 + d).rem_euclid(RECORD_COUNT as i32) as usize,
                    SAVE => self.save_sel = (self.save_sel as i32 + d).rem_euclid(RECORD_COUNT as i32) as usize,

                    _ => {}
                }
            }
            Button::Press => match self.cursor {
                SYSTEM => {
                    if self.sel != self.active {
                        self.msg = "Switching...";
                        return Action::SetSystem(self.sel);
                    }
                    self.msg = "Already active";
                }
                CALIBRATE => {
                    self.msg = "Calibrating...";
                    return Action::Calibrate;
                }
                LOWLAT => Self::toggle_lowlat(),
                AUTO => Self::toggle_auto(),
                LOAD => {
                    if self.records[self.load_sel].is_none() {
                        self.msg = "Slot is empty";
                    } else {
                        self.msg = "Loading...";
                        return Action::LoadSlot(self.load_sel);
                    }
                }
                SAVE => {
                    self.msg = "Saving...";
                    return Action::SaveSlot(self.save_sel);
                }
                INFO_ITEM => {
                    self.page = Page::Info;
                    self.msg = "";
                }
                UPDATE => {
                    self.msg = "Rebooting...";
                    return Action::Update;
                }
                EXIT => self.open = false,
                _ => {}
            },
        }
        Action::None
    }

    /// Record a calibration result as a short message.
    pub fn calibrated(&mut self, r: &Report) {
        self.msg = if r.result == "ok" {
            if r.parity.starts_with("was one") {
                "Calibrated: fixed 1 dot"
            } else if r.parity.starts_with("dot check failed") {
                "Calibrated, dot unsure"
            } else {
                "Calibrated OK"
            }
        } else if r.result.contains("detail") {
            "Needs picture detail"
        } else if r.result.contains("changing") {
            "Picture not steady"
        } else {
            "No signal"
        };
    }

    /// One-line notice with the menu closed: "Auto: <profile>" in the
    /// title row, shown on its own.
    pub fn banner(&self, profile: usize) {
        let mut s: String<24> = String::new();
        let _ = write!(s, "Auto: {}", PROFILES[profile].name);
        Self::notice(&s);
    }

    /// Any one-line notice in the title row, shown on its own (menu closed).
    pub fn notice(text: &str) {
        overlay::banner(text);
    }

    /// Redraw the overlay (or hide it when closed).
    pub fn render(&self, p: &Params) {
        if !self.open {
            overlay::show(false);
            return;
        }

        let mut title: String<24> = String::new();
        let _ = match self.page {
            Page::Main => title.push_str("SYSTEM SETUP").map_err(|_| core::fmt::Error),
            Page::Info => write!(title, "{}", crate::FW_VERSION),
        };
        overlay::menu_window(&title);

        let help = match self.page {
            Page::Main => {
                self.render_main(p);
                if !self.msg.is_empty() {
                    self.msg
                } else if self.cursor == SYSTEM {
                    // What the profile being browsed is for.
                    PROFILES[self.sel].note
                } else {
                    "PRESS=select  L/R=adjust"
                }
            }
            Page::Info => {
                self.render_info();
                if self.msg.is_empty() { "PRESS=back  R=clear err" } else { self.msg }
            }
        };
        Self::help_line(help);

        overlay::show(true);
    }

    /// The help row: the key before each `=` in light red, the rest gray
    /// ("PRESS=select  L/R=adjust"). Messages without one are all gray.
    fn help_line(s: &str) {
        overlay::clear_row(HELP_ROW, BG);
        let b = s.as_bytes();
        let mut i = 0;
        while i < b.len() {
            let end = b[i..].iter().position(|&c| c == b' ').map_or(b.len(), |p| i + p);
            let eq = b[i..end].iter().position(|&c| c == b'=').map(|p| i + p);
            for j in i..end {
                let key = eq.is_some_and(|e| j < e);
                overlay::put_char(j, HELP_ROW, b[j], if key { HELP_KEY } else { HELP }, BG);
            }
            i = end + 1;
        }
    }

    fn render_main(&self, p: &Params) {
        let genlock = dvi::GENLOCK.load(Ordering::Relaxed);
        let (h, v) = self.offsets(p);
        for i in 0..VISIBLE {
            let row = FIRST_ROW + i;
            let item = self.first + i;
            if item >= ITEMS {
                overlay::clear_row(row, BG);
                continue;
            }
            let sel = item == self.cursor;
            let (fg, bg) = if sel { (SEL_FG, SEL_BG) } else { (FG, BG) };
            let mut s: String<24> = String::new();
            let _ = s.push(' '); // the highlight bar marks the selection
            let _ = match item {
                SYSTEM => {
                    // '*' marks a choice that isn't applied yet.
                    let mark = if self.sel != self.active { " *" } else { "" };
                    write!(s, "System  {}{}", PROFILES[self.sel].name, mark)
                }
                H_POS => write!(s, "H position   {:+3}", h),
                V_POS => write!(s, "V position   {:+3}", v),
                LOWLAT => write!(s, "Low latency  {}", if genlock { "ON" } else { "OFF" }),
                AUTO => write!(
                    s,
                    "Auto detect  {}",
                    if autodetect::ENABLED.load(Ordering::Relaxed) { "ON" } else { "OFF" }
                ),
                CALIBRATE => write!(s, "Calibrate now"),
                LOAD => match self.records[self.load_sel] {
                    Some(r) => write!(s, "Load {}: {}", self.load_sel + 1, PROFILES[r.profile_id as usize].name),
                    None => write!(s, "Load {}: (empty)", self.load_sel + 1),
                },
                SAVE => write!(s, "Save to slot {}", self.save_sel + 1),
                INFO_ITEM => write!(s, "Info >"),
                UPDATE => write!(s, "Restart(UPDATE)"),
                _ => write!(s, "Exit"),
            };
            overlay::clear_row(row, bg);
            // Keep the text off the scroll bar's column.
            s.truncate(BAR_COL);
            overlay::text(0, row, &s, fg, bg);
        }
        self.render_scroll_bar();
    }

    /// Lines of the newest captured frame whose first / last dot is non-black,
    /// and how many picture lines were checked. For checking a profile's
    /// `hdelay_dots`: with a full-width test pattern on screen both counts
    /// should equal the total. A 0 on one side means the capture window is a
    /// dot off: that edge column is lost and a black one added at the other
    /// side. Reads the frame unheld, so an occasional reading may be torn.
    fn edge_counts() -> Option<(u32, u32, u32)> {
        let (b, _) = FRAMES.newest()?;
        let prof = profile::active();
        let base = FRAMES.buffer_ptr(b);
        let rd = |i: usize| unsafe { core::ptr::read_volatile(base.add(i)) };
        let (mut l, mut r, mut n) = (0u32, 0u32, 0u32);
        match prof.layout.format {
            SampleFormat::Rgbi4 => {
                // 8 dots per word, 4 bits each, leftmost in the low nibble.
                let (top, bot) = prof.active_rows();
                for y in top.max(0) as usize..=bot.max(0) as usize {
                    let px = |x: usize| (rd(y * WORDS_PER_LINE + x / 8) >> ((x % 8) * 4)) & 0xF;
                    l += (px(0) != 0) as u32;
                    r += (px(WIDTH - 1) != 0) as u32;
                    n += 1;
                }
            }
            SampleFormat::Ega6 => {
                // 5 dots per word, 6 bits each from bit 2 (see dvi.rs's
                // convert_chunk_ega6).
                let wpl = prof.layout.words_per_line;
                for y in 0..prof.layout.lines {
                    let px = |x: usize| (rd(y * wpl + x / 5) >> (2 + 6 * (x % 5))) & 0x3F;
                    l += (px(0) != 0) as u32;
                    r += (px(WIDTH - 1) != 0) as u32;
                    n += 1;
                }
            }
            SampleFormat::Mono2 => {
                // 16 dots per word, 2 bits each, leftmost in the low bits.
                let wpl = prof.layout.words_per_line;
                for y in 0..prof.layout.lines {
                    let px = |x: usize| (rd(y * wpl + x / 16) >> (2 * (x % 16))) & 3;
                    l += (px(0) != 0) as u32;
                    r += (px(prof.layout.width - 1) != 0) as u32;
                    n += 1;
                }
            }
        }
        Some((l, r, n))
    }

    /// Up/down arrows in the window's top and bottom cells of BAR_COL (lit
    /// when there are items past that edge), and a track between them with
    /// a thumb showing which part of the list is in view. Nothing when the
    /// whole list fits.
    fn render_scroll_bar(&self) {
        // Clear the column under the highlighted row too.
        overlay::fill(overlay::cell_x(BAR_COL), overlay::row_y(FIRST_ROW), 16, VISIBLE * 8, BG);
        if ITEMS <= VISIBLE {
            return;
        }
        let more_above = self.first > 0;
        let more_below = self.first + VISIBLE < ITEMS;
        let arrow = |lit: bool| if lit { BAR_LIT } else { BAR_DIM };
        overlay::put_glyph(BAR_COL, FIRST_ROW, ARROW_UP, arrow(more_above), BG);
        overlay::put_glyph(BAR_COL, FIRST_ROW + VISIBLE - 1, ARROW_DOWN, arrow(more_below), BG);

        // Track: the rows between the arrows, a 4-dot line centered in the
        // column. Thumb: the share of the list in view, at least 4 lines.
        let (x, w) = (overlay::cell_x(BAR_COL) + 6, 4);
        let top = overlay::row_y(FIRST_ROW + 1);
        let len = (VISIBLE - 2) * 8;
        overlay::fill(x, top, w, len, BAR_DIM);
        let t0 = top + self.first * len / ITEMS;
        let t1 = (top + (self.first + VISIBLE) * len / ITEMS).max(t0 + 4).min(top + len);
        overlay::fill(x, t0, w, t1 - t0, BAR_LIT);
    }

    fn render_info(&self) {
        let p = &PROFILES[self.active];
        let mut rows: [String<24>; VISIBLE] = Default::default();
        let _ = write!(rows[0], "Profile {}", p.name);
        let _ = write!(rows[1], "{}", p.note); // up to the full 24 characters
        // Live from sync.rs. Fixed-point (hundredths of a kHz and of a Hz),
        // so this never pulls in float formatting.
        let lines = sync::LINES.load(Ordering::Relaxed);
        let _ = if lines == 0 {
            write!(rows[2], "Sync    none")
        } else {
            let hk = (sync::LINE_HZ.load(Ordering::Relaxed) + 5) / 10;
            let vh = (sync::FRAME_MHZ.load(Ordering::Relaxed) + 5) / 10;
            write!(rows[2], "Sync {} {}.{:02}k {}.{:02}Hz", lines, hk / 100, hk % 100, vh / 100, vh % 100)
        };
        let lock = if dvi::NO_SIGNAL.load(Ordering::Relaxed) != 0 {
            "NO SIGNAL"
        } else if dvi::LOCKED.load(Ordering::Relaxed) != 0 {
            "LOCKED"
        } else if !dvi::GENLOCK.load(Ordering::Relaxed) {
            "NO GENLOCK"
        } else {
            "ACQUIRING"
        };
        let (hi, vi) = crate::capture::sync_inverted();
        let _ = write!(
            rows[3],
            "Lock {:<10} {}H{}V",
            lock,
            if hi { '-' } else { '+' },
            if vi { '-' } else { '+' }
        );
        let _ = write!(
            rows[4],
            "Phase{:+6} Adj{:+6}",
            dvi::PHASE_ERR.load(Ordering::Relaxed),
            dvi::ADJUST.load(Ordering::Relaxed)
        );
        let _ = write!(
            rows[5],
            "Late {} Underrun {}",
            dvi::LATE.load(Ordering::Relaxed),
            dvi::UNDERRUN.load(Ordering::Relaxed)
        );
        // Glitches, and a line count that doesn't fit the profile (the
        // wrong profile for this source).
        let _ = write!(rows[6], "Sync err {}", sync::ERRORS.load(Ordering::Relaxed));
        if lines != 0 && lines != p.lines {
            let _ = write!(rows[6], "  exp {}L", p.lines);
        } else if lines != 0 {
            // How far VSYNC starts before HSYNC, in tenths of a us.
            let t = (sync::LEAD_NS.load(Ordering::Relaxed) + 50) / 100;
            let _ = write!(rows[6], "  VS {}.{}us", t / 10, t % 10);
            if sync::secondary() {
                let _ = write!(rows[6], " B'"); // EGA secondary color seen
            }
        }
        let _ = match Self::edge_counts() {
            Some((l, r, n)) => write!(rows[7], "Edges L{} R{} of {}", l, r, n),
            None => write!(rows[7], "Edges   no frame"),
        };
        for (i, s) in rows.iter().enumerate() {
            overlay::clear_row(FIRST_ROW + i, BG);
            overlay::text(0, FIRST_ROW + i, s, FG, BG);
        }
    }
}
