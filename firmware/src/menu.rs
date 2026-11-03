//! On-screen menu and 5-way direction switch.
//!
//! The switch task debounces five active-low inputs and sends key events;
//! the console task owns the menu (it already owns the settings and the
//! calibration), handles keys, and redraws the overlay.
//!
//! Items: System (pick a machine profile, PRESS to switch), Calibrate,
//! H/V position, Low latency (genlock on/off), Load and Save, Exit

use core::fmt::Write as _;
use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use embassy_rp::gpio::Input;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Timer;
use heapless::String;

use crate::calibrate::Report;
use crate::capture::{Params, CLKS_PER_DOT};
use crate::profile::{self, PROFILES};
use crate::{hdmi, overlay};
use crate::board::RECORD_COUNT;
use crate::save::Record;

#[derive(Clone, Copy, PartialEq)]
pub enum Key {
    Up,
    Down,
    Left,
    Right,
    Press,
}

pub static KEYS: Channel<CriticalSectionRawMutex, Key, 8> = Channel::new();

/// Diagnostics for the console's `b` command: raw (undebounced) pin levels
/// as seen at each poll (bit i = 1 while pin i reads low) and how many times
/// each pin changed level.
pub static BTN_RAW: AtomicU8 = AtomicU8::new(0);
pub static BTN_EDGES: [AtomicU32; 5] = [
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
];

/// Poll the switch every 5 ms. Each line is debounced with an integrator in
/// both directions: it counts up while the pin reads low and down while it
/// reads high, and only changes state at the ends of its range (8 samples =
/// 40 ms). A single noisy or bouncing sample moves it by one step instead of
/// restarting the whole press, so a held key can no longer fire twice.
/// Directions auto-repeat every 120 ms after 400 ms.
#[embassy_executor::task]
pub async fn buttons_task(pins: [Input<'static>; 5]) -> ! {
    const KEYMAP: [Key; 5] = [Key::Up, Key::Down, Key::Left, Key::Right, Key::Press];
    const POLL_MS: u32 = 5;
    const MAX: u8 = 8;
    let mut level = [0u8; 5];
    let mut down = [false; 5];
    let mut held_ms = [0u32; 5];
    let mut last_low = [false; 5];
    loop {
        Timer::after_millis(POLL_MS as u64).await;
        let mut raw = 0u8;
        for (i, pin) in pins.iter().enumerate() {
            let low = pin.is_low();
            if low != last_low[i] {
                last_low[i] = low;
                BTN_EDGES[i].fetch_add(1, Ordering::Relaxed);
            }
            raw |= (low as u8) << i;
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
                let _ = KEYS.try_send(KEYMAP[i]);
            } else if down[i] && level[i] == 0 {
                down[i] = false;
            } else if down[i] {
                held_ms[i] += POLL_MS;
                let repeat = i < 4 && held_ms[i] >= 400 && (held_ms[i] - 400) % 120 == 0;
                if repeat {
                    let _ = KEYS.try_send(KEYMAP[i]);
                }
            }
        }
        BTN_RAW.store(raw, Ordering::Relaxed);
    }
}

/// What the console should do after a key.
pub enum Action {
    None,
    /// Settings changed: restart capture with them.
    Restart,
    /// Run automatic calibration.
    Calibrate,
    /// Switch to this profile (live, or by rebooting when the clock differs).
    SetSystem(usize),
    /// Apply save slot `n`.
    LoadSlot(usize),
    /// Store the current settings in slot `n`.
    SaveSlot(usize),
    /// reset to usb bootsel for updating firmware
    Update,
}

// Selectable items.
const SYSTEM: usize = 0;
const CALIBRATE: usize = 1;
const H_POS: usize = 2;
const V_POS: usize = 3;
const LOWLAT: usize = 4;
const LOAD: usize = 5;
const SAVE: usize = 6;
const UPDATE: usize = 7;
const EXIT: usize = 8;
const ITEMS: usize = 9;

// Colors (CGA indices).
const BG: u8 = 1; // blue
const FG: u8 = 15; // white
const TITLE_BG: u8 = 3; // cyan
const TITLE_FG: u8 = 0; // black
const SEL_BG: u8 = 14; // yellow
const SEL_FG: u8 = 0;
const INFO: u8 = 11; // light cyan

pub struct Menu {
    pub open: bool,
    cursor: usize,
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
            open: false, cursor: CALIBRATE, msg: "", defaults, active, sel: active,
            load_sel: last, save_sel: last, records,
        }
    }

    pub fn set_records(&mut self, records: [Option<Record>; RECORD_COUNT]) {
        self.records = records;
    }

    /// The console switched profile: new defaults for the position readouts.
    pub fn set_system(&mut self, idx: usize, defaults: Params) {
        self.active = idx;
        self.sel = idx;
        self.defaults = defaults;
        self.msg = "System switched";
    }

    /// Picture offsets from the defaults, in the direction the picture moves:
    /// + is right / down.
    fn offsets(&self, p: &Params) -> (i32, i32) {
        let h = (self.defaults.hdelay as i32 - p.hdelay as i32) / CLKS_PER_DOT as i32;
        let v = self.defaults.vskip as i32 - p.vskip as i32;
        (h, v)
    }

    /// Show a message on the help row (results of Load/Save).
    pub fn say(&mut self, msg: &'static str) {
        self.msg = msg;
    }

    fn toggle_lowlat() {
        let on = hdmi::GENLOCK.load(Ordering::Relaxed);
        hdmi::GENLOCK.store(!on, Ordering::Relaxed);
    }

    pub fn key(&mut self, k: Key, p: &mut Params) -> Action {
        if !self.open {
            if k == Key::Press {
                self.open = true;
                self.cursor = CALIBRATE;
                self.sel = self.active;
                self.msg = "";
            }
            return Action::None;
        }
        match k {
            Key::Up => self.cursor = (self.cursor + ITEMS - 1) % ITEMS,
            Key::Down => self.cursor = (self.cursor + 1) % ITEMS,
            Key::Left | Key::Right => {
                let d: i32 = if k == Key::Right { 1 } else { -1 };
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
                        p.vskip = (p.vskip as i32 - d).max(1) as u32;
                        return Action::Restart;
                    }
                    LOWLAT => Self::toggle_lowlat(),
                    LOAD => self.load_sel = (self.load_sel as i32 + d).rem_euclid(RECORD_COUNT as i32) as usize,
                    SAVE => self.save_sel = (self.save_sel as i32 + d).rem_euclid(RECORD_COUNT as i32) as usize,

                    _ => {}
                }
            }
            Key::Press => match self.cursor {
                SYSTEM => {
                    if self.sel != self.active {
                        self.msg = if profile::needs_reboot(self.active, self.sel) {
                            "Rebooting..."
                        } else {
                            "Switching..."
                        };
                        return Action::SetSystem(self.sel);
                    }
                    self.msg = "Already active";
                }
                CALIBRATE => {
                    self.msg = "Calibrating...";
                    return Action::Calibrate;
                }
                LOWLAT => Self::toggle_lowlat(),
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

    /// Redraw the overlay (or hide it when closed).
    pub fn render(&self, p: &Params) {
        if !self.open {
            overlay::show(false);
            return;
        }

        overlay::clear_row(0, TITLE_BG);
        overlay::text(3, 0, "TANDY2HDMI SETUP", TITLE_FG, TITLE_BG);

        let genlock = hdmi::GENLOCK.load(Ordering::Relaxed);
        let status = if hdmi::NO_SIGNAL.load(Ordering::Relaxed) != 0 {
            "NO SIGNAL"
        } else if hdmi::LOCKED.load(Ordering::Relaxed) != 0 {
            "LOCKED, LOW LATENCY"
        } else if !genlock {
            "BUFFERED, NO GENLOCK"
        } else {
            "ACQUIRING LOCK"
        };
        overlay::clear_row(1, BG);
        overlay::text(1, 1, status, INFO, BG);

        // Description of the profile shown in the System item.
        overlay::clear_row(2, BG);
        overlay::text(0, 2, PROFILES[self.sel].note, INFO, BG);

        let (h, v) = self.offsets(p);
        for item in 0..ITEMS {
            let row = 3 + item;
            let sel = item == self.cursor;
            let (fg, bg) = if sel { (SEL_FG, SEL_BG) } else { (FG, BG) };
            let mut s: String<24> = String::new();
            let _ = s.push_str(if sel { "> " } else { "  " });
            let _ = match item {
                SYSTEM => {
                    // '*' marks a choice that isn't applied yet.
                    let mark = if self.sel != self.active { " *" } else { "" };
                    write!(s, "System  {}{}", PROFILES[self.sel].name, mark)
                }
                CALIBRATE => write!(s, "Calibrate now"),
                H_POS => write!(s, "H position   {:+3}", h),
                V_POS => write!(s, "V position   {:+3}", v),
                LOWLAT => write!(s, "Low latency  {}", if genlock { "ON" } else { "OFF" }),
                LOAD => match self.records[self.load_sel] {
                    Some(r) => write!(s, "Load {}: {}", self.load_sel + 1, PROFILES[r.profile_id as usize].name),
                    None => write!(s, "Load {}: (empty)", self.load_sel + 1),
                },
                SAVE => write!(s, "Save to slot {}", self.save_sel + 1),
                UPDATE => write!(s, "Restart(UPDATE)"),
                _ => write!(s, "Exit"),
            };
            overlay::clear_row(row, bg);
            overlay::text(0, row, &s, fg, bg);
        }

        overlay::clear_row(ITEMS+3, BG);
        let help = if self.cursor == SYSTEM && self.sel != self.active {
            "PRESS=switch system"
        } else if self.msg.is_empty() {
            "PRESS=select  L/R=adjust"
        } else {
            self.msg
        };
        overlay::text(0, 12, help, INFO, BG);

        overlay::show(true);
    }
}
