//! Board specific configurations
//!
//! Default build: the tandy2hdmi PCB.
//!   cargo build --release --feature rev2      Current R2 boards
//!   cargo build --release --feature rev1      Current R1 boards
//!   cargo build --release --features feather  Adafruit Feather RP2350 + HSTX adapter test rig
//!   cargo build --release --features proto    Prototype  R1 soldered on a PCB (Pico DVI sock wiring)
//!

const _: () = assert!(
    cfg!(feature = "rev1") as u8
        + cfg!(feature = "rev2") as u8
        + cfg!(feature = "proto") as u8
        + cfg!(feature = "feather") as u8
        <= 1,
    "enable at most one board feature: rev1, rev2, proto or feather"
);

/// The mutli directional switch mapping in the order menu.rs expects: up, down, left,
/// right, press. Usage: `board::buttons!(p)`.
macro_rules! buttons {
    ($p:ident) => {{
        use ::embassy_rp::gpio::{Input, Pull};


        #[cfg(feature = "rev2")]
        let b = [
            Input::new($p.PIN_23, Pull::Up),  // up
            Input::new($p.PIN_24, Pull::Up),  // down
            Input::new($p.PIN_11, Pull::Up),  // left
            Input::new($p.PIN_25, Pull::Up), // right
            Input::new($p.PIN_10, Pull::Up),  // press
        ];
        #[cfg(feature = "rev1")]
        let b = [
            Input::new($p.PIN_8, Pull::Up),  // up
            Input::new($p.PIN_9, Pull::Up),  // down
            Input::new($p.PIN_6, Pull::Up),  // left
            Input::new($p.PIN_10, Pull::Up), // right
            Input::new($p.PIN_7, Pull::Up),  // press
        ];
        //  Prototype R1
        #[cfg(feature = "proto")]
        let b = [
            Input::new($p.PIN_8, Pull::Up),  // up
            Input::new($p.PIN_26, Pull::Up), // down
            Input::new($p.PIN_10, Pull::Up), // left
            Input::new($p.PIN_9, Pull::Up),  // right
            Input::new($p.PIN_27, Pull::Up), // press
        ];
        // breadboard test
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

#[cfg(feature = "rev2")]
pub const SYNC_OFF: usize = 6;  // HSYNC at PIN_BASE+6, VSYNC at +7
#[cfg(not(feature = "rev2"))]
pub const SYNC_OFF: usize = 4;

#[cfg(feature = "rev2")]
pub const CAPTURE_PINS: usize = 8;
#[cfg(not(feature = "rev2"))]
pub const CAPTURE_PINS: usize = 6;

/// The capture pins, R1/Prototypes PIO pins: R, G, B, I, HSYNC, VSYNC, starting at
/// PIN_BASE.
/// R2 PIO pins: R,G,B,I,B',R',HSYNC, VSYNC
/// Usage: `board::capture_pins!(common, p)`.
macro_rules! capture_pins {
    ($common:ident, $p:ident) => {{

        #[cfg(feature = "rev2")]
        let pins = [
            $common.make_pio_pin($p.PIN_0), // R
            $common.make_pio_pin($p.PIN_1), // G
            $common.make_pio_pin($p.PIN_2), // B
            $common.make_pio_pin($p.PIN_3), // I
            $common.make_pio_pin($p.PIN_4), // B'
            $common.make_pio_pin($p.PIN_5), // R'
            $common.make_pio_pin($p.PIN_6), // HSYNC
            $common.make_pio_pin($p.PIN_7), // VSYNC
        ];
        #[cfg(any(feature = "rev1", feature = "proto"))]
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

cfg_if::cfg_if! {
        if #[cfg(feature = "rev2")] {
            pub mod storage {
                /// 7-bit I2C address of the EEPROM. On the 24C08/24C16 the A2..A0 pins
                /// are ignored (they become block-select bits), so this is always 0x50.
                pub const I2C_ADDR: u8 = 0x50;
            }
        } else {
            pub mod storage {
                pub const FLASH_SIZE: usize = 4 * 1024 * 1024; // Pico 2 / W25Q32
                pub const SECTOR: u32 = 4096;
            }
        }
    }

pub const RECORD_COUNT: usize = 5;


/// EEPROM bus: (I2C instance, device address, (SCL, SDA)).
/// Usage: `board::eeprom_bus!(p)`.
#[cfg(feature = "rev2")]
macro_rules! eeprom_bus {
    ($p:ident) => {
        (
            $p.I2C0,
            $crate::board::storage::I2C_ADDR,
            ($p.PIN_9, $p.PIN_8), // PLACEHOLDER: set from the rev2 schematic
        )
    };
}
#[cfg(feature = "rev2")]
pub(crate) use eeprom_bus;

#[cfg(feature = "rev2")]
pub type EepromI2c = embassy_rp::peripherals::I2C0;

#[cfg(feature = "rev2")]
macro_rules! open_store {
    ($p:ident, $irqs:expr) => {{
        let (i2c, addr, pins) = $crate::board::eeprom_bus!($p);
        $crate::save::EepromStore::new(i2c, addr, pins, $irqs)
    }};
}
#[cfg(not(feature = "rev2"))]
macro_rules! open_store {
    ($p:ident, $irqs:expr) => {
        $crate::save::FlashStore::new($p.FLASH)
    };
}

pub(crate) use open_store;

/// TMDS lane (0 = blue / D0, 1 = green / D1, 2 = red / D2) -> HSTX output bit
/// (bit n = GP12 + n). The clock is on bits 2 and 3 (GP14/15) on every board.
///   Prototype/R1: D0 on GP12/13, D2 on GP16/17, D1 on GP18/19.
///   Adafruit Feather HSTX port: D2 on GP12/13, D1 on GP16/17, D0 on GP18/19.
#[cfg(not(feature = "feather"))]
pub const LANE_TO_BIT: [usize; 3] = [0, 6, 4];
#[cfg(feature = "feather")]
pub const LANE_TO_BIT: [usize; 3] = [6, 4, 0];

/// True when every HSTX pair is wired with + and - swapped PCBs:
/// the net labels D0+/D0- etc. are swapped at U1 so the pairs route without
/// crossing). The INV bit then goes on the even pin of each pair instead of the
/// odd one. The Feather and the prototype are wired as normal
cfg_if::cfg_if! {
        if #[cfg(any(feature = "rev1", feature = "rev2"))] {
            pub const SWAP_POLARITY: bool = true;
        } else {
            pub const SWAP_POLARITY: bool = false;
        }
    }

/// First of the six capture pins (R, G, B, I, HSYNC, VSYNC): GP0 on the PCB and
/// the prototype, GP24 on the Feather (D24, D25, A0, A1, A2, A3).
#[cfg(not(feature = "feather"))]
pub const PIN_BASE: usize = 0;
#[cfg(feature = "feather")]
pub const PIN_BASE: usize = 24;
