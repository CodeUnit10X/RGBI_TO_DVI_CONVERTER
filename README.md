## 1. Introduction

This is a converter for RGBI TTL video formats into DVI-D.  These digital output formats were common on PC type computers
in the mid 80's to early 90's.  It uses an RP2350's PIO and HSTX to efficiently convert RGBI TTL signals into DVI compatible 
signal over a HDMI connector. It works with most DVI/HDMI monitors and TV's.

The motivation for this project was to see what I could do with the RP2350A's PIO and HSTX blocks, and create a low
cost RGBI converter, that would meet the needs of those playing games on vintage PC's.  

While there is a great product out there already RGBIToHDMI that does pretty much everything under the sun, I wanted to
create something that would check most the boxes and cost approximately $25-$35.  I think(I hope) I've achieved that with this
design.  I've pretty hit the ceiling with what the HSTX can do, it can't handle 720p and we are close to using all
available ram on the RP2350A for buffering etc.  So we get most vintage PC graphics modes output at 640x480@60hz.  
Personally I think that's fine for retro gaming, if you want up scaling etc then RGBIToHDMI is what you need.

Currently supported modes are shown in the following table.

| Mode | BIOS Mode # | Resolution | Colors | Notes |
|---|---|---|---|---|
| Text 40x25  | 0h | | 2 | 8x8 character cell |
| Text 40x25  | 1h | | 16 | 8x8 character cell |
| Text 80x25 | 2h || 2| 8x8 character cell|
| Text 80x25  | 3h |  | 16 | 8x8 character cell|
| Text 80x25| 7h|| Mono| 9x14 character cell|
| PCjr CGA| 8h | 160x200 | 16 | |
| CGA| 4h | 320x200 | 4 | |
| CGA| 5h| 320x200| 2||
| PCjr/Tandy - CGA | 9h | 320x200 | 16 | 1000/1000A/1000SX/1000TX|
| CGA | 6h | 640x200 | 2 | |
| PCjr/Tandy 1000 - CGA | * | 640x200 | 4 | |
| Tandy 1000 (II) | * | 640x200 | 16 | 1000 RL/RLX/SL/TL |
| EGA| Dh| 320x200| 16||
| EGA  | Eh  | 640 x 200 | 16 | |
| EGA HI-Res| Fh| 640 x 350| 2 ||
| EGA Hi-Res| 10h| 640 x 350| 16||
| Plantronics ColorPlus | ** | 320x200, 640x200 | 16 / 4 |  <br/>|
| Commodore 128 | ** | 640x200 | 16 (RGBI) |  |


* These modes do not have BIOS int 10h, they are used by writing directly to video memory.
** Untested I don't own a Commodore/Plantronics.

Only TTL outputs are currently supported, there are no plans for composite outputs.

## 2. Features

| Feature | Summary |  
|---|---|
| Six source profiles | Tandy Video I and II, IBM CGA / Plantronics, C128 80-column, EGA 200-line, EGA 350-line (64 colours, rev2 only) |
| Exact dot-clock sampling | clk_sys = 11 × source dot clock; one sample per dot, phase adjustable in 1/11-dot steps |
| Automatic sync polarity | Sync pads are inverted in hardware when the source uses negative sync, so the PIO programs never change |
| Genlock ("Low latency") | Output frame timing tracks the source; rows are read from the live capture |
| EGA 350 double-buffered genlock | 527-line output frame (59.70 Hz) locked to the source; the display reads the newest complete buffer |
| Auto-calibration | Finds the best sampling phase within a dot, and fixes a whole-dot error from 320-wide pixel pairing |
| Live sync measurement | Lines per frame, line rate and frame rate, measured all the time on a second PIO block |
| Auto-detect | Switches profile when the measured timing stops fitting the active one |
| Live profile switching | No reboot, even between clock families; the monitor keeps sync |
| On-screen menu | 5-way switch; System, H/V position, Low latency, Auto detect, Calibrate, Load, Save, Info, Update, Exit |
| Info page | Live sync, lock state, phase error, late/underrun counters, sync errors, edge check | `menu.rs` |
| Save slots | 5 slots: profile, H/V offsets, Low latency, Auto detect. The last-used slot is restored at power-up |
| Factory reset | Hold the center button 3 s at power-up |
| Firmware update | Menu → Update reboots into the RP2350 USB bootloader (BOOTSEL) |
| Self-recovering output | A watchdog rebuilds the HSTX/DMA pipeline if it falls out of step |




![PCB Assembly](docs/images/pcbv2.jpg)

![PCB Assembly](docs/images/connection.jpg)

![kq5](docs/images/kq5.jpg)

![Ultima](docs/images/screen.jpg)

![3D Printed Enclosure](docs/images/enclosure.jpg)




## Hardware

- Bare RP2350A
- USB-C connector, HDMI-A style connector, header for a short cable to the source machine
- Optional fuse footprint on HDMI +5V
- 3D-printed enclosure with screws into printed bosses


## Status

v1.1 of the board is complete along with firmware supporting up to EGA 640x350@16 colors.

## Availability 

I could make PCB's available if there is enough interest, this would require assembly and this board isn't really 
practical for hand soldering even with a hot air rework station unless your a pro.  Selling complete boards is a bit more
of an issue as it would require FCC 15b certification, to sell legally.  That can be a bit expensive process.  If there
was a large demand I might be willing to pursue that.  As it stands now I have a limited number of units for my testing.

## Menus

The system is controlled via the on screen display.  

Depress the joystick to enable the OSD.  Navigate menu items with up and down stick movement.  Make adjustments with the 
left and right stick movements.

To enter the Info submenu depress the joystick while that menu item is selected.

- **System** menu item allows the selection of several presets, EGA 200, EGA 350, Tandy 1/2, IBM CGA, C128.  Right and left 
  to select, push to enable.
- **H position** Shifts horizontal capture left or right
- **V position** Shifts vertical capture left or right
- **Low Latency** enables genlock for lossless conversion
- **Auto detect** enables auto detection of mode changes.  This is useful for example when you start a game on a dos system it will generally change modes
- **Calibrate Now** force calibration of the signal
- **Load <N>**  Allows you to toggle through saved slots
- **Save** Save the current settings to a slot
- **Info** Display diagnostic info
- **Restart(update)** reboots the MCU into update mode so new firmware can be loaded.  This is the same as depressing bootsel at power on.
- **Exit** Exit the osd menu

![OSD1](docs/images/osd1.jpg)
![OSD2](docs/images/osd2.jpg)
![OSD3](docs/images/osd3.jpg)
![OSD4](docs/images/osd4.jpg)

