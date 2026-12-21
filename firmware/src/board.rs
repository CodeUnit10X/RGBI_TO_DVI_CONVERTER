//! Board-specific configurations.
//!
//!   cargo build --release                       Rev 1.1 PCB (default)
//!   cargo build --release --no-default-features --features rev1
//!                                               Rev 1 PCB
//!   cargo build --release --no-default-features --features kit
//!                                               Through-hole kit carrier (K1) for the
//!                                               Adafruit Feather RP2350 with HSTX port
//!
//! What each board has:
//!   rev1:   6 capture pins (no EGA), settings in flash
//!   rev1.1: 8 capture pins (EGA), settings in the I2C EEPROM
//!   kit:    8 capture pins (EGA), settings in the Feather's flash
//!

const _: () = assert!(
    cfg!(feature = "rev1") as u8
        + cfg!(feature = "rev1_1") as u8
        + cfg!(feature = "kit") as u8
        == 1,
    "enable exactly one board feature: rev1, rev1_1 or kit (rev1 and kit need --no-default-features)"
);

/// these must match the ordering below in the buttons array
#[allow(dead_code)]
pub const BTN_UP: usize = 0;
#[allow(dead_code)]
pub const BTN_DOWN: usize = 1;
#[allow(dead_code)]
pub const BTN_LEFT: usize = 2;
#[allow(dead_code)]
pub const BTN_RIGHT: usize = 3;
pub const BTN_PRESS: usize = 4;


/// The 5-way switch inputs in the order menu.rs expects: up, down, left, right,
/// press. Usage: `board::buttons!(p)`.
macro_rules! buttons {
    ($p:ident) => {{
        use ::embassy_rp::gpio::{Input, Pull};


        #[cfg(feature = "rev1_1")]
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
        // Kit: SW1 (5-way) on the Feather's D5, D6, D9, MI and D4 pins.
        #[cfg(feature = "kit")]
        let b = [
            Input::new($p.PIN_5, Pull::Up),  // up    (D5)
            Input::new($p.PIN_6, Pull::Up),  // down  (D6)
            Input::new($p.PIN_9, Pull::Up),  // left  (D9)
            Input::new($p.PIN_20, Pull::Up), // right (MI)
            Input::new($p.PIN_4, Pull::Up),  // press (D4)
        ];
        b
    }};
}
pub(crate) use buttons;

#[cfg(any(feature = "rev1_1", feature = "kit"))]
pub const SYNC_OFF: usize = 6;  // HSYNC at PIN_BASE+6, VSYNC at +7
#[cfg(not(any(feature = "rev1_1", feature = "kit")))]
pub const SYNC_OFF: usize = 4;

/// The external crystal, in Hz.
pub const XOSC: u32 = 12_000_000;

/// Board revision, shown on the menu's Info page.
#[cfg(feature = "rev1_1")]
pub const NAME: &str = "rev1.1";
#[cfg(feature = "rev1")]
pub const NAME: &str = "rev1";
#[cfg(feature = "kit")]
pub const NAME: &str = "kit";

/// Whether the capture pins include EGA's secondary color inputs (B', R'),
/// which the EGA 350 profile needs. Keep in step with the `#[cfg]` on that
/// profile in profile.rs.
pub const HAS_EGA: bool = cfg!(any(feature = "rev1_1", feature = "kit"));

#[cfg(any(feature = "rev1_1", feature = "kit"))]
pub const CAPTURE_PINS: usize = 8;
#[cfg(not(any(feature = "rev1_1", feature = "kit")))]
pub const CAPTURE_PINS: usize = 6;

/// The capture pins, in PIO order starting at PIN_BASE.
///   rev1: R, G, B, I, HSYNC, VSYNC
///   rev1.1 and kit: R, G, B, I, B', R', HSYNC, VSYNC
/// Usage: `board::capture_pins!(common, p)`.
macro_rules! capture_pins {
    ($common:ident, $p:ident) => {{

        #[cfg(feature = "rev1_1")]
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
        #[cfg(feature = "rev1")]
        let pins = [
            $common.make_pio_pin($p.PIN_0), // R
            $common.make_pio_pin($p.PIN_1), // G
            $common.make_pio_pin($p.PIN_2), // B
            $common.make_pio_pin($p.PIN_3), // I
            $common.make_pio_pin($p.PIN_4), // HSYNC
            $common.make_pio_pin($p.PIN_5), // VSYNC
        ];
        #[cfg(feature = "kit")]
        let pins = [
            $common.make_pio_pin($p.PIN_22), // R      (SCK)
            $common.make_pio_pin($p.PIN_23), // G      (MO)
            $common.make_pio_pin($p.PIN_24), // B      (D24)
            $common.make_pio_pin($p.PIN_25), // I      (D25)
            $common.make_pio_pin($p.PIN_26), // B'     (A0)
            $common.make_pio_pin($p.PIN_27), // R'     (A1)
            $common.make_pio_pin($p.PIN_28), // HSYNC  (A2)
            $common.make_pio_pin($p.PIN_29), // VSYNC  (A3)
        ];
        pins
    }};
}
pub(crate) use capture_pins;

cfg_if::cfg_if! {
        if #[cfg(feature = "rev1_1")] {
            pub mod storage {
                /// 7-bit I2C address of the EEPROM.
                pub const I2C_ADDR: u8 = 0x50;
                /// Bus speed at the boot clk_sys (157.5 MHz). The divider is
                /// set once and the bus follows clk_sys, so this leaves room
                /// to stay under 400 kHz at 178.8 MHz.
                pub const I2C_HZ: u32 = 350_000;
                /// Size in bytes: Microchip 24LC08BT (1 KB).
                pub const EEPROM_BYTES: u16 = 1024;
                /// Page write buffer. A single write must not cross a page
                /// boundary.
                pub const PAGE_SIZE: u16 = 16;
                /// Longest internal write cycle.
                pub const WRITE_MS: u64 = 5;
            }
        } else {
            pub mod storage {
                /// The settings sector is the last 4 KB of this size. The Feather
                /// RP2350 has 8 MB of QSPI flash; rev1 has 4 MB (W25Q32).
                #[cfg(feature = "kit")]
                pub const FLASH_SIZE: usize = 8 * 1024 * 1024;
                #[cfg(not(feature = "kit"))]
                pub const FLASH_SIZE: usize = 4 * 1024 * 1024; // Pico 2 / W25Q32
                pub const SECTOR: u32 = 4096;
            }
        }
    }

pub const RECORD_COUNT: usize = 5;


/// EEPROM bus: (I2C instance, device address, (SCL, SDA)).
/// Usage: `board::eeprom_bus!(p)`.
#[cfg(feature = "rev1_1")]
macro_rules! eeprom_bus {
    ($p:ident) => {
        (
            $p.I2C0,
            $crate::board::storage::I2C_ADDR,
            ($p.PIN_9, $p.PIN_8), // SCL GP9, SDA GP8
        )
    };
}
#[cfg(feature = "rev1_1")]
pub(crate) use eeprom_bus;

#[cfg(feature = "rev1_1")]
pub type EepromI2c = embassy_rp::peripherals::I2C0;

#[cfg(feature = "rev1_1")]
macro_rules! open_store {
    ($p:ident, $irqs:expr) => {{
        let (i2c, addr, pins) = $crate::board::eeprom_bus!($p);
        $crate::save::EepromStore::new(i2c, addr, pins, $irqs)
    }};
}
#[cfg(not(feature = "rev1_1"))]
macro_rules! open_store {
    ($p:ident, $irqs:expr) => {
        $crate::save::FlashStore::new($p.FLASH)
    };
}

pub(crate) use open_store;

/// TMDS lane (0 = blue / D0, 1 = green / D1, 2 = red / D2) -> HSTX output bit
/// (bit n = GP12 + n). The clock is on bits 2 and 3 (GP14/15) on every board.
///   rev1 and rev1.1: D0 on GP12/13, D2 on GP16/17, D1 on GP18/19
///   kit:           D2 on GP12/13, D1 on GP16/17, D0 on GP18/19
#[cfg(not(feature = "kit"))]
pub const LANE_TO_BIT: [usize; 3] = [0, 6, 4];
#[cfg(feature = "kit")]
pub const LANE_TO_BIT: [usize; 3] = [6, 4, 0];

/// True when + and - are swapped in every HSTX pair (- on the even GPIO), as on
/// the rev1 and rev1.1 PCBs.
pub const SWAP_POLARITY: bool = !cfg!(feature = "kit");

/// First capture pin (R): GP0 on the PCBs, GP22 (SCK) on the kit.
#[cfg(not(feature = "kit"))]
pub const PIN_BASE: usize = 0;
#[cfg(feature = "kit")]
pub const PIN_BASE: usize = 22;
