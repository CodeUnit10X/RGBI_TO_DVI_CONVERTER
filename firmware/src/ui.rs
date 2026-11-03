use core::sync::atomic::Ordering;
use embassy_futures::select::{select3, Either3};
use embassy_time::Timer;
use crate::actions::Actions;
use crate::console::{say, Console};
use crate::menu::{self, Menu};
use crate::{hdmi, profile};
use crate::capture::{detect_sync_polarity, Command, CLKS_PER_DOT, CMD};

async fn switch_system(con: &mut Console, a: &mut Actions, menu: &mut Menu, idx: usize) {
    let name = profile::PROFILES[idx].name;
    if profile::needs_reboot(profile::active_index(), idx) {
        say!(con, "system {}: different clock, rebooting\r\n", name);
        menu.render(&a.params);
        Timer::after_millis(400).await;
        a.reboot_into(idx, None);
    }
    a.switch_live(idx);
    menu.set_system(idx, a.params);
    say!(con, "system {}\r\n", name);
    con.restart_and_report(a).await;
}

async fn load_slot(con: &mut Console, a: &mut Actions, menu: &mut Menu, i: usize) {
    let Some(rec) = a.record(i) else {
        menu.say("Slot is empty");
        return;
    };
    let idx = rec.profile_id as usize;
    a.remember_slot(i).await;
    if profile::needs_reboot(profile::active_index(), idx) {
        say!(con, "slot {}: different clock, rebooting\r\n", i + 1);
        menu.say("Rebooting...");
        menu.render(&a.params);
        Timer::after_millis(400).await;
        a.reboot_into(idx, Some(i));
    }
    a.load_live(&rec);
    menu.set_system(idx, profile::PROFILES[idx].params());
    menu.say("Slot loaded");
    say!(con, "slot {} loaded\r\n", i + 1);
    con.restart_and_report(a).await;
}

async fn save_slot(con: &mut Console, a: &mut Actions, menu: &mut Menu, i: usize) {
    let ok = a.save_slot(i).await;
    if ok {
        menu.set_records(a.records);
    }
    menu.say(if ok { "Saved" } else { "Save failed" });
    say!(con, "slot {} {}\r\n", i + 1, if ok { "saved" } else { "save FAILED" });
}

async fn run_calibration(con: &mut Console, a: &mut Actions, menu: &mut Menu) {
    say!(con, "calibrating...\r\n");
    let r = a.calibrate().await;
    con.report_calibration(&r, a.params).await;
    menu.calibrated(&r);
}
#[embassy_executor::task]
pub async fn ui_task(mut con: Console, mut a: Actions) -> ! {
    detect_sync_polarity();
    a.restart().await;
    Timer::after_millis(100).await;
    con.banner(&mut a).await;

    let mut had_signal = false;
    let mut menu = menu::Menu::new(profile::active_index(),
                                   profile::active().params(),
                                   a.records,
                                   a.last_record());
    loop {
        let r = select3(
            con.read_byte(),
            menu::KEYS.receive(),
            Timer::after_millis(250),
        )
            .await;
        let (key, button) = match r {
            Either3::First(Some(b)) => (Some(b), None),
            Either3::Second(k) => (None, Some(k)),
            _ => (None, None),
        };

        // Direction switch: menu navigation.
        if let Some(k) = button {
            match menu.key(k, &mut a.params) {
                menu::Action::Restart => {
                    CMD.signal(Command::Start(a.params));
                }
                menu::Action::Calibrate => {
                    menu.render(&a.params); // show "Calibrating..."
                    run_calibration(&mut con, &mut a, &mut menu).await;
                }
                menu::Action::SetSystem(i) => {
                    switch_system(&mut con, &mut a, &mut menu, i).await;
                }
                menu::Action::LoadSlot(i) => {
                    load_slot(&mut con, &mut a, &mut menu, i).await;
                }
                menu::Action::SaveSlot(i) => {
                    save_slot(&mut con, &mut a, &mut menu, i).await
                }
                menu::Action::Update => {
                    menu.render(&a.params);
                    Timer::after_millis(400).await;
                    a.bootsel();
                }
                menu::Action::None => {}
            }
            menu.render(&a.params);
        } else if menu.open {
            menu.render(&a.params); // refresh the status line
        }

        // Auto-calibrate when a signal appears.
        let signal = hdmi::NO_SIGNAL.load(Ordering::Relaxed) == 0;
        if signal && !had_signal {
            Timer::after_millis(1000).await;
            run_calibration(&mut con, &mut a, &mut menu).await;
            if menu.open {
                menu.render(&a.params);
            }
        }
        had_signal = signal;

        let Some(k) = key else { continue };
        match k {
            b'c' => run_calibration(&mut con, &mut a, &mut menu).await,
            b',' => {
                a.params.hdelay = a.params.hdelay.saturating_sub(1).max(16);
                con.restart_and_report(&mut a).await;
            }
            b'.' => {
                a.params.hdelay += 1;
                con.restart_and_report(&mut a).await;
            }
            b'<' => {
                a.params.hdelay = a.params.hdelay.saturating_sub(CLKS_PER_DOT).max(16);
                con.restart_and_report(&mut a).await;
            }
            b'>' => {
                a.params.hdelay += CLKS_PER_DOT;
                con.restart_and_report(&mut a).await;
            }
            b'[' => {
                a.params.vskip = a.params.vskip.saturating_sub(1).max(1);
                con.restart_and_report(&mut a).await;
            }
            b']' => {
                a.params.vskip += 1;
                con.restart_and_report(&mut a).await;
            }
            b'n' => {
                let next = (profile::active_index() + 1) % profile::PROFILES.len();
                switch_system(&mut con, &mut a, &mut menu, next).await;
            }
            _ => con.diagnostic(k, &mut a).await,
        }
        // Serial changes to hdelay/vskip show up in the menu's positions.
        if menu.open {
            menu.render(&a.params);
        }
    }
}