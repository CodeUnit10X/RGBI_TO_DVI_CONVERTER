//! Everything that differs between the boards this firmware runs on.
//!
//! Default build: the tandy2hdmi PCB.
//!   cargo build --release                      tandy2hdmi PCB (HSTX pairs wired + and - swapped)
//!   cargo build --release --features feather  Adafruit Feather RP2350 + HSTX adapter test rig
//!   cargo build --release --features rev2      Rev 2 prototype soldered on a PCB (Pico DVI sock wiring)
//!
//! The switch pins and the capture pins are peripherals

#[cfg(all(feature = "feather", feature = "rev2"))]
compile_error!("enable at most one of the features `feather` and `rev2`");

/// The five switch inputs in the order menu.rs expects: up, down, left,
/// right, press. Usage: `board::buttons!(p)`.
macro_rules! buttons {
    ($p:ident) => {{
        use ::embassy_rp::gpio::{Input, Pull};

        // tandy2hdmi PCB (nets checked against the saved board 13 Oct 2026).
        #[cfg(not(any(feature = "feather", feature = "rev2")))]
        let b = [
            Input::new($p.PIN_8, Pull::Up),  // up
            Input::new($p.PIN_9, Pull::Up),  // down
            Input::new($p.PIN_6, Pull::Up),  // left
            Input::new($p.PIN_10, Pull::Up), // right
            Input::new($p.PIN_7, Pull::Up),  // press
        ];
        // Rev 2 prototype.
        #[cfg(feature = "rev2")]
        let b = [
            Input::new($p.PIN_8, Pull::Up),  // up
            Input::new($p.PIN_26, Pull::Up), // down
            Input::new($p.PIN_10, Pull::Up), // left
            Input::new($p.PIN_9, Pull::Up),  // right
            Input::new($p.PIN_27, Pull::Up), // press
        ];
        // Feather test rig.
        #[cfg(feature = "feather")]
        let b = [
            Input::new($p.PIN_1, Pull::Up),  // up
            Input::new($p.PIN_0, Pull::Up),  // down
            Input::new($p.PIN_8, Pull::Up),  // left
            Input::new($p.PIN_3, Pull::Up),  // right
            Input::new($p.PIN_2, Pull::Up),  // press
        ];
        b
    }};
}
pub(crate) use buttons;

/// The six capture pins as PIO pins: R, G, B, I, HSYNC, VSYNC, starting at
/// PIN_BASE. Usage: `board::capture_pins!(common, p)`.
macro_rules! capture_pins {
    ($common:ident, $p:ident) => {{
        #[cfg(not(feature = "feather"))]
        let pins = [
            $common.make_pio_pin($p.PIN_0), // R
            $common.make_pio_pin($p.PIN_1), // G
            $common.make_pio_pin($p.PIN_2), // B
            $common.make_pio_pin($p.PIN_3), // I
            $common.make_pio_pin($p.PIN_4), // HSYNC
            $common.make_pio_pin($p.PIN_5), // VSYNC
        ];
        #[cfg(feature = "feather")]
        let pins = [
            $common.make_pio_pin($p.PIN_24),
            $common.make_pio_pin($p.PIN_25),
            $common.make_pio_pin($p.PIN_26),
            $common.make_pio_pin($p.PIN_27),
            $common.make_pio_pin($p.PIN_28),
            $common.make_pio_pin($p.PIN_29),
        ];
        pins
    }};
}
pub(crate) use capture_pins;

/// TMDS lane (0 = blue / D0, 1 = green / D1, 2 = red / D2) -> HSTX output bit
/// (bit n = GP12 + n). The clock is on bits 2 and 3 (GP14/15) on every board.
///   PCB and Pico DVI sock: D0 on GP12/13, D2 on GP16/17, D1 on GP18/19.
///   Feather HSTX port:     D2 on GP12/13, D1 on GP16/17, D0 on GP18/19.
#[cfg(not(feature = "feather"))]
pub const LANE_TO_BIT: [usize; 3] = [0, 6, 4];
#[cfg(feature = "feather")]
pub const LANE_TO_BIT: [usize; 3] = [6, 4, 0];

/// True when every HSTX pair is wired with + and - swapped (the tandy2hdmi PCB:
/// the net labels D0+/D0- etc. are swapped at U1 so the pairs route without
/// crossing). The INV bit then goes on the even pin of each pair instead of the
/// odd one. The Feather and the Rev 2 prototype are wired straight.
#[cfg(not(any(feature = "feather", feature = "rev2")))]
pub const SWAP_POLARITY: bool = true;
#[cfg(any(feature = "feather", feature = "rev2"))]
pub const SWAP_POLARITY: bool = false;

/// First of the six capture pins (R, G, B, I, HSYNC, VSYNC): GP0 on the PCB and
/// the Rev 2 prototype, GP24 on the Feather (D24, D25, A0, A1, A2, A3).
#[cfg(not(feature = "feather"))]
pub const PIN_BASE: usize = 0;
#[cfg(feature = "feather")]
pub const PIN_BASE: usize = 24;
