use core::sync::atomic::Ordering;
use embassy_time::{Duration, Instant, Timer, WithTimeout};
use crate::actions::Actions;
use crate::menu::{self, Menu};
use crate::{autodetect, dvi, profile};
use crate::capture::{Command, CMD};

/// Get ready to make `idx` active: a live family switch if it needs one,
/// else nothing. Resets the chip if the live switch fails.
async fn prepare_switch(a: &mut Actions, menu: &mut Menu, idx: usize) {
    let from = profile::active_index();
    if !profile::family_change(from, idx) || a.change_family(idx).await {
        return;
    }
    if menu.open {
        menu.say("Rebooting...");
        menu.render(&a.params);
        Timer::after_millis(400).await;
    }
    a.reset_chip();
}

async fn switch_system(a: &mut Actions, menu: &mut Menu, idx: usize) {
    prepare_switch(a, menu, idx).await;
    a.switch_live(idx);
    menu.set_system(idx, a.params);
    a.redetect().await; // another profile may mean other sync polarity
}

async fn load_slot(a: &mut Actions, menu: &mut Menu, i: usize) {
    let Some(rec) = a.record(i) else {
        menu.say("Slot is empty");
        return;
    };
    let idx = rec.profile_id as usize;
    a.remember_slot(i).await;
    autodetect::ENABLED.store(rec.auto_detect, Ordering::Relaxed);
    prepare_switch(a, menu, idx).await;
    a.load_live(&rec);
    a.redetect().await; // another profile may mean other sync polarity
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

/// Switch to the profile auto-detect picked, with its defaults, then say so
/// in a banner. Save slots, including the power-up one, are left alone.
async fn auto_switch(a: &mut Actions, menu: &mut Menu, idx: usize) {
    prepare_switch(a, menu, idx).await;
    a.switch_live(idx);
    // The new mode may use the other VSYNC polarity (EGA 350 vs 200).
    a.redetect().await;
    menu.set_system(idx, a.params);
    run_calibration(a, menu).await;
    menu.banner(idx);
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
    // A slot restored at power-up counts as the user's choice.
    let mut detector = autodetect::Detector::new(a.has_slot());
    // While a banner (one-line notice, menu closed) is up: when it goes.
    let mut banner_until: Option<Instant> = None;
    let mut menu = menu::Menu::new(profile::active_index(),
                                   profile::active().params(),
                                   a.records,
                                   a.last_record());
    if crate::save::FACTORY_RESET.load(Ordering::Relaxed) {
        // Longer than a switch banner: the monitor may still be waking up.
        Menu::notice("Settings reset");
        banner_until = Some(Instant::now() + Duration::from_secs(5));
    }
    loop {
        // Ticks faster with the menu closed, so auto-detect reacts sooner.
        let tick = Duration::from_millis(if menu.open { 250 } else { 50 });
        let button = menu::BUTTONS.receive().with_timeout(tick).await.ok();

        // Direction switch: menu navigation.
        if let Some(k) = button {
            let was_auto = autodetect::ENABLED.load(Ordering::Relaxed);
            let action = menu.key(k, &mut a.params);
            if !was_auto && autodetect::ENABLED.load(Ordering::Relaxed) {
                detector.recheck();
            }
            match action {
                menu::Action::Restart => {
                    CMD.signal(Command::Start(a.params));
                }
                menu::Action::Calibrate => {
                    menu.render(&a.params); // show "Calibrating..."
                    run_calibration(&mut a, &mut menu).await;
                }
                menu::Action::SetSystem(i) => {
                    switch_system(&mut a, &mut menu, i).await;
                    detector.chosen();
                }
                menu::Action::LoadSlot(i) => {
                    load_slot(&mut a, &mut menu, i).await;
                    detector.chosen();
                }
                menu::Action::SaveSlot(i) => {
                    save_slot(&mut a, &mut menu, i).await;
                    detector.chosen();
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
        let signal = dvi::NO_SIGNAL.load(Ordering::Relaxed) == 0;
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
        } else if let Some(idx) = detector.poll(profile::active_index()) {
            auto_switch(&mut a, &mut menu, idx).await;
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