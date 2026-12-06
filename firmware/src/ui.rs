use core::sync::atomic::Ordering;
use embassy_time::{Duration, Instant, Timer, WithTimeout};
use crate::actions::Actions;
use crate::menu::{self, Menu};
use crate::{autodetect, hdmi, profile};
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
        // The reboot carries auto-detect's setting: take the slot's.
        autodetect::ENABLED.store(rec.auto_detect, Ordering::Relaxed);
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

/// Switch where auto-detect says, then say so in a banner. Across clock
/// families this reboots, and the next boot shows the banner.
async fn auto_switch(a: &mut Actions, menu: &mut Menu, t: autodetect::Target) {
    let rec = t.slot.and_then(|i| a.record(i));
    if let Some(i) = t.slot {
        if a.last_slot() != Some(i) {
            a.remember_slot(i).await; // power-up starts here next time
        }
    }
    if profile::needs_reboot(profile::active_index(), t.profile) {
        a.reboot_announced(t.profile, t.slot.filter(|_| rec.is_some()));
    }
    match &rec {
        Some(r) => a.load_live(r),
        None => a.switch_live(t.profile),
    }
    // A slot saved with auto-detect off mustn't turn it off by being picked.
    autodetect::ENABLED.store(true, Ordering::Relaxed);
    a.restart().await;
    menu.set_system(t.profile, a.params);
    run_calibration(a, menu).await;
    menu.banner(t.profile);
}

async fn run_calibration(a: &mut Actions, menu: &mut Menu) {
    let r = a.calibrate().await;
    menu.calibrated(&r);
}

/// How long an auto-detect banner stays up.
const BANNER: Duration = Duration::from_secs(2);

#[embassy_executor::task]
pub async fn ui_task(mut a: Actions) -> ! {
    a.restart().await;
    Timer::after_millis(100).await;

    let mut had_signal = false;
    let mut detector = autodetect::Detector::new();
    // While a banner (one-line notice, menu closed) is up: when it goes.
    let mut banner_until: Option<Instant> = None;
    let mut menu = menu::Menu::new(profile::active_index(),
                                   profile::active().params(),
                                   a.records,
                                   a.last_record());
    if autodetect::ANNOUNCE.load(Ordering::Relaxed) {
        menu.banner(profile::active_index());
        banner_until = Some(Instant::now() + BANNER);
    }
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

        // Auto-detect (paused while the menu is open, so it never switches
        // under someone choosing a profile by hand).
        if menu.open {
            detector.reset();
            banner_until = None;
        } else if let Some(t) = detector.poll(profile::active_index(), &a.records, a.last_slot()) {
            auto_switch(&mut a, &mut menu, t).await;
            banner_until = Some(Instant::now() + BANNER);
        }
        if banner_until.is_some_and(|t| Instant::now() >= t) {
            banner_until = None;
            if !menu.open {
                crate::overlay::show(false);
            }
        }
    }
}