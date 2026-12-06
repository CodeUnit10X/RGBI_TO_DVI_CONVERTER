use core::sync::atomic::Ordering;
use embassy_time::{Duration, Timer, WithTimeout};
use crate::actions::Actions;
use crate::menu::{self, Menu};
use crate::{hdmi, profile};
use crate::capture::{Command, CMD};

async fn switch_system(a: &mut Actions, menu: &mut Menu, idx: usize) {
    if profile::needs_reboot(profile::active_index(), idx) {
        menu.render(&a.params);
        Timer::after_millis(400).await;
        a.reboot_into(idx, None);
    }
    a.switch_live(idx);
    menu.set_system(idx, a.params);
    a.restart().await;
}

async fn load_slot(a: &mut Actions, menu: &mut Menu, i: usize) {
    let Some(rec) = a.record(i) else {
        menu.say("Slot is empty");
        return;
    };
    let idx = rec.profile_id as usize;
    a.remember_slot(i).await;
    if profile::needs_reboot(profile::active_index(), idx) {
        menu.say("Rebooting...");
        menu.render(&a.params);
        Timer::after_millis(400).await;
        a.reboot_into(idx, Some(i));
    }
    a.load_live(&rec);
    a.restart().await;
    menu.set_system(idx, profile::PROFILES[idx].params());
    menu.say("Slot loaded");
}

async fn save_slot(a: &mut Actions, menu: &mut Menu, i: usize) {
    let ok = a.save_slot(i).await;
    if ok {
        menu.set_records(a.records);
    }
    menu.say(if ok { "Saved" } else { "Save failed" });
}

async fn run_calibration(a: &mut Actions, menu: &mut Menu) {
    let r = a.calibrate().await;
    menu.calibrated(&r);
}

async fn run_detect(a: &mut Actions, menu: &mut Menu) {
    let p = a.detect().await;
    menu.set_detect(p);
}

#[embassy_executor::task]
pub async fn ui_task(mut a: Actions) -> ! {
    a.restart().await;
    Timer::after_millis(100).await;

    let mut had_signal = false;
    let mut menu = menu::Menu::new(profile::active_index(),
                                   profile::active().params(),
                                   a.records,
                                   a.last_record());
    loop {
        let button = menu::BUTTONS.receive().with_timeout(Duration::from_millis(250)).await.ok();

        // Direction switch: menu navigation.
        if let Some(k) = button {
            match menu.key(k, &mut a.params) {
                menu::Action::Restart => {
                    CMD.signal(Command::Start(a.params));
                }
                menu::Action::Calibrate => {
                    menu.render(&a.params); // show "Calibrating..."
                    run_calibration(&mut a, &mut menu).await;
                }
                menu::Action::Detect => {
                    menu.render(&a.params); // show "Detecting..."
                    run_detect(&mut a, &mut menu).await;
                }
                menu::Action::SetSystem(i) => {
                    switch_system(&mut a, &mut menu, i).await;
                }
                menu::Action::LoadSlot(i) => {
                    load_slot(&mut a, &mut menu, i).await;
                }
                menu::Action::SaveSlot(i) => {
                    save_slot(&mut a, &mut menu, i).await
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
            a.redetect().await;
            run_calibration(&mut a, &mut menu).await;
            if menu.open {
                menu.render(&a.params);
            }
        }
        had_signal = signal;
    }
}