## 1. Introduction

This is a converter for RGBI TTL video formats into DVI-D.  These digital output formats were common on PC (and other) type computers
in the mid 80's to early 90's.  It uses an RP2350's PIO and HSTX to efficiently convert RGBI TTL signals into DVI compatible 
signal over a HDMI style connector. It should works with most DVI/HDMI monitors and TV's.

The motivation for this project was to create a converter that would meet the needs of most people using vintage computers, at a lower
cost and complexity of other options available.  The RP2350 was a good candidate for this based on low cost, and it's PIO and HSTX blocks.

At the start of the project the main hobbyist type converter out there is the RGBIToHDMI converter.  Its a great converter and has a very 
complete feature set.  It provides a lot of great features and if you have alot of different systems it's a great choice.

If you just want to convert standard CGA/EGA/Tandy video to 640x480 output to an HDMI monitor then my project is lower cost option, and
should be building by any hobbyist (at least one version of the design).

### 1.a Sopported modes

The supported modes were driven first by the capabilities of the hardware design and secondly what I felt were most popular for vintage 
gaming.  Of course I know this probably skips popular platforms, but if they can be added and supported by hardware; we can look at it.
That said I am mainly interested in Tandy 1000's and PC Clones (CGA/EGA).  So I was only able to test with those systems.  I took a stab
at Plantronics and C128 as they were easy to add.  That said this is an experimental project, you assume all responsibility and liabilty 
if you decide to build on of these things for your own experimentation. 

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

### 1.b  Features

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


## 2. Hardware

There are two hardware designs, one based off the RP2350 reference design, and another carrier board intended for hobbyist.

![PCBS](docs/images/latestpcbs.jpg)

Both are functionally the same, with the exception that the carrier board style uses the RP2350 internal flash to store profiles and the 
v1.1 design has a dedicated eeprom.

The v1.1 pcb results in a smaller footprint, as you don't have to make room in the enclosure for the feather board.

A few notes on the designs; the v1.1 design the first one I did.  It is not really buildable by hobbyist even with a relow station, I'm sure 
some pros could do it but that wasnt the target.  I also cannot provide them as populated board, as they haven't undergone FCC 15b certs).  If
there was alot of interest I might be willing to pursue the certication.  It's not exactly cheap, so pretty unlikely.  

Hence the carrier board version, as I thought it would a shame todo all this work and not be able to share to hobbyist and experimenters and the 
like.

There are few options for the daughter board (the board being carried, whatever), Waveshare makes a nice DVI board with an RP2350A, Adafruit makes
some socks and cowbells that require a pico 2.  Adafruit also makes a nice featherboard(Product ID.  6000) with a HSTX port.  It's a little bit more expensive as it
requires a fpc cable, and hdmi connector.  The fpc cable and seperate hdmi connector give us a lot of flexibility in the placement of the hdmi connector.  This allows
us to make several enclosure versions etc.  The feather board also comes in a psram option as well, which might a have a use at a later date.

The Waveshare board is cheaper if you order directly from them but after shipping and transit times from China, I don't think you save any money.  Anyway Adafruit is
US based has good prices and usually stock.  So I designed the carrier board around getting as many parts as possible sourced through them and the rest can be found on
amazon.  Of course Digikey and Mouser as well.  

![KITPARTS](docs/images/kitparts.jpg)

Above you see the parts you'll need sans adafruit feather board/fpc/hdmi adapter.  


| Ref | Qty | Part | Source |
|---|---|---|---|
| J1 | 1 | 2x5 2.54 mm shrouded (keyed) box header, right angle | Digikey, Mouser, Amazone |
| R1-R8 | 8 | 220R 5% 1/4 W axial | Adafruit #2780 (pack of 25) Ceramic are fine |
| RN1 | 1 | 10k x 8 bussed resistor network, SIP-9. Pin 1 (dot) = common = GND. | Amazon has these,  Bourns 4609X-101-103LF from Digi-Key or Mouser. |
| U1 | 1 | SN74LVC245AN (TI, DIP-20). DIR (pin 1) is tied to 3.3 V for A to B, and ~OE (pin 19) to GND. | Adafruit #735, "74LVC245 - Breadboard Friendly 8-bit Logic Level Shifter" |
| (U1 socket) | 1 | 20-pin 0.3" IC socket | Adafruit #2204 (pack of 3) optional |
| C1 | 1 | 100 nF ceramic, 5 mm pitch | Adafruit #753 (pack of 10) |
| SW1 | 1 | 5-way navigation switch, through-hole (Alps SKQUCAA010 type) | Adafruit #504, "Thru-hole 5-way Navigation switch", also Amazon |
| A1 | 1 | 1x16 + 1x12 female headers, 2.54 mm (Feather sockets) | Adafruit #2886, "Header Kit for Feather - 12-pin and 16-pin Female Header Set" |
| Feather RP2350 with HSTX port | Adafruit #6000 (no PSRAM) or #6130 (8 MB PSRAM) |
| 22-pin FPC to DVI adapter | Adafruit #6055, "Adafruit RP2350 22-pin FPC HSTX to DVI Adapter for HDMI Displays" |
| 22-pin 0.5 mm FPC cable | Adafruit #6034 (5 cm), #6035 (10 cm) or #6036 (20 cm) |


### 2.a Cables

Since RGBI is a standard DB-9(or DE-9 if you want to be picky) I decided to use standard old coms cable pin out like those found the computers of yesteryear.  These cables are cheap of
amazon and also very easy to make with crimp cables kits.  This allows some flexibility in making custom lengths etc, allthough obviously I wouldn't make it to long.

![CABLES](docs/images/cables.jpg)

## Mechanical

I'll provide some example 3d printable enclosures.  Their not beatiful but they work.

![PCBS](docs/images/latestenc.jpg)

The v1.1 version measures approximately 75mmx55mmx20mm, the later version 75mmx65mmx40mm.  The latter is with the feather board socketed
on the carrier board so its removable.

So there are many 5 way switches that will have the proper footprint for the carrier board, and their all a little different.  So there is a key you can print out to determine the size
of the opening on the joystick.  The joystick is intended to press onto the switch and fit snuggly.  you shouldnt have to man handled it, but if its to loose it wont give you nice positive
acutations of the switch.  So print the key test fit it and then print a joystick.

## Status

v1.1 of the board is complete along with firmware supporting up to EGA 640x350@16 colors.
Carrier board version is complete along with firmware same as above.

## Availability 

I have a bunch of Carrier board pcb's I might make avaiable if people are interested, I need to check some FCC rules pertaining to this.

I could make v1.1 PCB's available if there is enough interest, this would require assembly and this board isn't really 
practical for hand soldering even with a hot air rework station unless your a pro.  Selling complete boards is a bit more
of an issue as it would require FCC 15b certification, to sell legally.  That can be a bit expensive process.  If there
was a large demand I might be willing to pursue that.  As it stands now I have a limited number of units for my testing.


## Software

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


## Misc Screen shots
![GAME1](docs/images/screen.jpg)
![GAME1](docs/images/kq5.jpg)



## Known issues limitations


