//! Board specific configurations
//!
//! Default build: the tandy2hdmi PCB.
//!   cargo build --release --features rev2      Current R2 boards
//!   cargo build --release --features rev1      Current R1 boards
//!

const _: () = assert!(
    cfg!(feature = "rev1") as u8
        + cfg!(feature = "rev2") as u8
        == 1,
    "enable at most one board feature: rev1, rev2"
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
        b
    }};
}
pub(crate) use buttons;

#[cfg(feature = "rev2")]
pub const SYNC_OFF: usize = 6;  // HSYNC at PIN_BASE+6, VSYNC at +7
#[cfg(not(feature = "rev2"))]
pub const SYNC_OFF: usize = 4;

/// Board revision, shown on the menu's Info page.
#[cfg(feature = "rev2")]
pub const NAME: &str = "rev2";
#[cfg(feature = "rev1")]
pub const NAME: &str = "rev1";

/// Whether the capture pins include EGA's secondary colour inputs (B', R'),
/// which the EGA 350 profile needs. Keep in step with the
/// `#[cfg(feature = "rev2")]` on that profile in profile.rs.
pub const HAS_EGA: bool = cfg!(feature = "rev2");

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
        #[cfg(feature = "rev1")]
        let pins = [
            $common.make_pio_pin($p.PIN_0), // R
            $common.make_pio_pin($p.PIN_1), // G
            $common.make_pio_pin($p.PIN_2), // B
            $common.make_pio_pin($p.PIN_3), // I
            $common.make_pio_pin($p.PIN_4), // HSYNC
            $common.make_pio_pin($p.PIN_5), // VSYNC
        ];
        pins
    }};
}
pub(crate) use capture_pins;

cfg_if::cfg_if! {
        if #[cfg(feature = "rev2")] {
            pub mod storage {
                /// 7-bit I2C address of the EEPROM.
                pub const I2C_ADDR: u8 = 0x50;
                /// Bus speed: 400 kHz fast mode, supported by both parts.
                pub const I2C_HZ: u32 = 400_000;
                /// Usable size in bytes. Final boards: Microchip 24LC08BT (1 KB). The
                /// prototype's AT24C16 is 2 KB, but using only the first 1 KB is fine.
                pub const EEPROM_BYTES: u16 = 1024;
                /// Page write buffer, 16 bytes on both parts. A single write must not
                /// cross a page boundary.
                pub const PAGE_SIZE: u16 = 16;
                /// Longest internal write cycle (5 ms on both parts).
                pub const WRITE_MS: u64 = 5;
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
            ($p.PIN_9, $p.PIN_8), // SCL GP9, SDA GP8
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
/// Currently rev 1 and 2 use the same mapping, some prototypes used to require
/// different mappings.
pub const LANE_TO_BIT: [usize; 3] = [0, 6, 4];

/// True when every HSTX pair is wired with + and - swapped PCBs:
/// the net labels D0+/D0- etc. Can be inverted for boards like the
/// feather.
pub const SWAP_POLARITY: bool = true;

/// First of the six capture pins (R, G, B, I, HSYNC, VSYNC): GP0 on the PCB and
/// the prototype
pub const PIN_BASE: usize = 0;
