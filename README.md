# CGA / EGA / Tandy 1000 to HDMI Converter (RGBI TTL to DVI)

![Rev 1.1 Assembled in box](docs/images/r1_1assm.jpg)

## 1. Introduction

This is a converter for RGBI TTL video formats into DVI-D.  These digital output formats were common on PC (and other) type computers
in the mid 80's to early 90's.  It uses an RP2350's PIO and HSTX to efficiently convert RGBI TTL signals into a DVI compatible 
signal over an HDMI style connector. It should work with most DVI/HDMI monitors/TVs, as DVI and HDMI video signals are compatible.

The motivation for this project was to create a converter that would meet the needs of most people using vintage computers, at a lower
cost and complexity of other options available.  The RP2350 was a good candidate for this based on low cost, and its PIO and HSTX blocks.

At the start of the project the main hobbyist type converter out there was the RGBIToHDMI converter.  It's a great converter and has a very 
complete feature set.  It provides a lot of great features and if you have a lot of different systems it's a great choice.

If you just want to convert standard CGA/EGA/Tandy video to 640x480 output to an HDMI monitor then this approach might be of interest.

### 1.a Supported modes

The supported modes were driven first by the capabilities of the hardware design and secondly what I felt were most popular for vintage 
gaming.  Of course I know this probably skips popular platforms, but if they can be added and supported by hardware, we can look at it.
That said I am mainly interested in Tandy 1000s and PC clones (CGA/EGA).  So I was only able to test with those systems.  I took a stab
at Plantronics and C128 as they were easy to add.  That said this is an experimental project; see the [Disclaimer](#disclaimer).

| Mode | BIOS Mode # | Resolution | Colors | Notes |
|---|---|---|---|---|
| Text 40x25  | 0h | | 2 | 8x8 character cell |
| Text 40x25  | 1h | | 16 | 8x8 character cell |
| Text 80x25 | 2h || 2| 8x8 character cell|
| Text 80x25  | 3h |  | 16 | 8x8 character cell|
| Text 40x25  | 0h, 1h | 320x350 | 16 | EGA card on a 350-line monitor, 8x14 character cell. v1.1 PCB and carrier board |
| MDA/Hercules Text 80x25| 7h| 720x350 | Mono| 9x14 character cell, output as 720x480. v1.1 PCB and carrier board. \*\*\* |
| Hercules graphics | \* | 720x348 | Mono | *untested, v1.1 PCB and carrier board |
| PCjr CGA| 8h | 160x200 | 16 | |
| CGA| 4h | 320x200 | 4 | |
| CGA| 5h| 320x200| 2||
| PCjr/Tandy - CGA | 9h | 320x200 | 16 | 1000/1000A/1000SX/1000TX|
| CGA | 6h | 640x200 | 2 | |
| PCjr/Tandy 1000 - CGA | \* | 640x200 | 4 | |
| Tandy 1000 (II) | \* | 640x200 | 16 | 1000 RL/SL/TL |
| EGA| Dh| 320x200| 16| Tested on Grace EGA|
| EGA  | Eh  | 640 x 200 | 16 | Tested on Grace EGA|
| EGA HI-Res| Fh| 640 x 350| 2 | Tested on Grace EGA|
| EGA Hi-Res| 10h| 640 x 350| 16| Tested on Grace EGA|
| Plantronics ColorPlus | \*\* | 320x200, 640x200 | 16 / 4 |  *untested|
| Commodore 128 | \*\* | 640x200 | 16 (RGBI) |  *untested|

\* These modes do not have a BIOS int 10h mode number, programs set them up by writing directly to the video hardware.  
\*\* Untested, I don't own a Commodore/Plantronics.  
\*\*\* Tested only with an EGA card set to it's monochrome MDA mode, not with a real MDA or Hercules card.  Hercules graphics format is untested.

Only TTL outputs are currently supported, there are no plans for composite inputs.

### 1.b Output Modes

For all input modes other than MDA, the output is 640x480p.  For MDA output is 720x480, with the 720 pixels mapped 1:1 and 350 lines have 65 blank lines above and below.  The rp2350's HSTX 
cannot handle 720p or beyond so if you want scaling etc then the RGBIToHDMI is what you need.

### 1.c  Features

| Feature | Summary |  
|---|---|
| Eight source profiles | Tandy Video I and II, IBM CGA / Plantronics, C128 80-column, EGA 200-line, and on the v1.1 PCB and carrier board only: EGA 350-line (64 colours), EGA 350-line 40-column text, MDA/Hercules |
| Exact dot-clock sampling | clk_sys = 11 × source dot clock; one sample per dot, phase adjustable in 1/11-dot steps |
| Automatic sync polarity | Sync pads are inverted in hardware, when the source uses negative sync |
| Genlock ("Low latency") | Output frame timing tracks the source; lines are read from the live capture |
| Auto-calibration | Finds the best sampling phase within a dot|
| Live sync measurement | Lines per frame, line rate and frame rate, measured continously|
| Auto-detect | Switches profile when the measured timing stops fitting the active profile |
| Live profile switching | No reboot, even between clock families; the monitor keeps sync. The exception is MDA/Hercules: its 720x480(requires different dot clock) |
| On-screen menu | 5-way switch; System, H/V position, Low latency, Auto detect, Calibrate, Load, Save, Info, Update, Exit |
| Info page | Live sync, lock state, phase error, late/underrun counters, sync errors, edge check |
| Save slots | 5 slots: profile, H/V offsets, Low latency, Auto detect. The last-used slot is restored at power-up |
| Factory reset | Hold the center button 3 s at power-up |
| Firmware update | Menu → Update reboots into the RP2350 USB bootloader (BOOTSEL) |


## 2. Hardware

There are two hardware designs, one based on the RP2350 reference design, and another carrier board intended for hobbyists.

![carrier board](docs/images/carrier.jpg)
Figure 2.1 - Carrier board version

![PCB REV v1.1](docs/images/rev1_1.jpg)
Figure 2.2 - Rev 1.1 PCB

Both are functionally the same, with the exception that the carrier board style uses the RP2350 internal flash to store profiles and the 
v1.1 design has a dedicated EEPROM.

The v1.1 PCB results in a smaller footprint, as you don't have to make room in the enclosure for the Feather board.

A few notes on the designs; the v1.1 design was the first one I did.  It is not really buildable by hobbyists even with a reflow station, I'm sure 
some pros could do it but that wasn't the target.  I'm also not offering them as populated boards right now, as they haven't been through FCC Part 15B (Class B) emissions testing.
As far as I can tell this design would fall under a Supplier's Declaration of Conformity (SDoC) rather than full certification, but it still
means paying for lab testing.  If there is enough interest I'll look into it.

Hence the carrier board version, as I thought it would be a shame to do all this work and not be able to share it with hobbyists and experimenters and the 
like.

There are a few options for the daughter board (the board being carried, whatever), Waveshare makes a nice DVI board with an RP2350A, Adafruit makes
some socks and cowbells that require a Pico 2.  Adafruit also makes a nice Feather board (Product ID 6000) with an HSTX port.  It's a little bit more expensive as it
requires an FPC cable and HDMI connector.  The FPC cable and separate HDMI connector give us a lot of flexibility in the placement of the HDMI connector.  This allows
us to make several enclosure versions etc.  The Feather board also comes in a PSRAM option, which might have a use at a later date.

The Waveshare board is cheaper if you order directly from them but after shipping and transit times from China, I don't think you save any money.  Anyway Adafruit is
US based, has good prices and usually stock.  So I designed the carrier board around getting as many parts as possible sourced through them and the rest can be found on
Amazon.  Of course Digikey and Mouser as well.  

![KITPARTS](docs/images/kitparts.jpg)
Figure 2.3 - Above you see the parts you'll need sans Adafruit Feather board/FPC/HDMI adapter.  

![Populated carrier](docs/images/pop_carrier.jpg)
Figure 2.4 - Carrier board populated

![Assembled Carrier](docs/images/assm_carrier.jpg)
Figure 2.5 - Carrier board assembly

| Ref | Qty | Part | Source |
|---|---|---|---|
| J1 | 1 | 2x5 2.54 mm shrouded (keyed) box header, right angle | Digikey, Mouser, Amazon |
| R1-R8 | 8 | 220R 5% 1/4 W axial | Adafruit #2780 (pack of 25) Ceramic is fine |
| RN1 | 1 | 10k x 8 bussed resistor network, SIP-9. Pin 1 (dot) = common = GND. | Amazon has these,  Bourns 4609X-101-103LF from Digi-Key or Mouser. |
| U1 | 1 | SN74LVC245AN (TI, DIP-20). DIR (pin 1) is tied to 3.3 V for A to B, and ~OE (pin 19) to GND. | Adafruit #735, "74LVC245 - Breadboard Friendly 8-bit Logic Level Shifter" |
| (U1 socket) | 1 | 20-pin 0.3" IC socket | Adafruit #2204 (pack of 3) optional |
| C1 | 1 | 100 nF ceramic, 5 mm pitch | Adafruit #753 (pack of 10) |
| SW1 | 1 | 5-way navigation switch, through-hole (Alps SKQUCAA010 type) | Adafruit #504, "Thru-hole 5-way Navigation switch", also Amazon |
| A1 | 1 | 1x16 + 1x12 female headers, 2.54 mm (Feather sockets) | Adafruit #2886, "Header Kit for Feather - 12-pin and 16-pin Female Header Set" |
| (A1 module) | 1 | Feather RP2350 with HSTX port | Adafruit #6000 (no PSRAM) or #6130 (8 MB PSRAM) |
| - | 1 | 22-pin FPC to DVI adapter | Adafruit #6055, "Adafruit RP2350 22-pin FPC HSTX to DVI Adapter for HDMI Displays" |
| - | 1 | 22-pin 0.5 mm FPC cable | Adafruit #6034 (5 cm), #6035 (10 cm) or #6036 (20 cm) |


### 2.a Cables

Since RGBI is a standard DB-9 (or DE-9 if you want to be picky) I decided to use a standard old COM cable pinout like those found on the computers of yesteryear.  These cables are cheap on
Amazon and also very easy to make with crimp cable kits.  This allows some flexibility in making custom lengths etc, although obviously I wouldn't make it too long.

![RGBI cable pinout: 2x5 header, ribbon and DE-9](docs/images/cable-compact.svg)

> **WARNING: Tandy 1000, 1000A and 1000HD owners: clip wire 4 before connecting.** These three models put +12 V on pin 7 of the RGBI
> connector, which will damage the converter (v1.1 PCB and carrier board). Wire 4 of the ribbon, counting
> the red stripe as wire 1, goes to that pin. With the cable unplugged, clip wire 4 and keep the cut ends apart, because the end on
> the computer side still carries +12 V. Cutting pin 7 off the DE-9 plug, flush with the plastic, works too. Then check with a meter
> that DE-9 pin 7 no longer connects to pin 4 of the converter's 2x5 header.

Those machines send no video on pin 7, so nothing is lost. The clipped cable also works for every other source except EGA, which needs
pin 7 for part of its color.

**Unless your machine is listed here, clip wire 4, or measure pin 7 against the connector shell first.** Other computers, especially ones
with built-in video, may put power on it too. According to their documentation, these don't need clipping:

- Tandy 1000 EX, HX, SX, TX, SL and RL (a copy of green)
- IBM CGA card (unused)
- IBM PCjr with IBM's own color display cable (not wired). Check a homemade or third-party cable with a meter, and never wire one from
  the PCjr's TV connector, which carries +12 V.
- Commodore 128 (monochrome video, about 2 V)
- EGA cards (secondary blue; don't clip)


## Mechanical

I'll provide some example 3D printable enclosures.  They're not beautiful but they work.

![PCBS](docs/images/latestenc.jpg)

The v1.1 version measures approximately 75mmx55mmx20mm, the carrier board version 75mmx65mmx40mm.  The latter is with the Feather board socketed
on the carrier board so it's removable.

So there are many 5 way switches that will have the proper footprint for the carrier board, and they're all a little different.  So there is a key you can print out to determine the size
of the opening on the joystick.  The joystick is intended to press onto the switch and fit snugly.  You shouldn't have to manhandle it, but if it's too loose it won't give you nice positive
actuations of the switch.  So print the key, test fit it and then print a joystick.


## Software

The system is controlled via the on-screen display.

Depress the joystick to enable the OSD.  Navigate menu items with up and down stick movement.  Make adjustments with the 
left and right stick movements.

To enter the Info submenu depress the joystick while that menu item is selected.

- **System** menu item allows the selection of several presets, EGA 200, EGA 350, EGA 350 40C (40-column text), MDA/HERC, Tandy 1/2, IBM CGA, C128.  Right and left 
  to select, push to enable.
- **H position** Shifts horizontal capture left or right
- **V position** Shifts vertical capture up or down
- **Low Latency** Enables genlock for lossless conversion
- **Auto detect** Enables auto detection of mode changes.  This is useful for example when you start a game on a DOS system, as it will generally change modes
- **Calibrate Now** Force calibration of the signal
- **Load \<N\>**  Allows you to toggle through saved slots
- **Save** Save the current settings to a slot
- **Info** Display diagnostic info
- **Restart (update)** Reboots the MCU into update mode so new firmware can be loaded.  This is the same as pressing BOOTSEL at power on.
- **Exit** Exit the OSD menu

![OSD1](docs/images/osd1a.jpg)
![OSD2](docs/images/osd2a.jpg)
![OSD4](docs/images/osd4a.jpg)


## Misc Screenshots
![GAME1](docs/images/screen.jpg)
![GAME1](docs/images/kq5.jpg)

## Disclaimer

This is an experimental hobby project, provided "as is", without warranty of any kind. Build and use it at your own risk. I am not
responsible for damage to your computer, monitor, or other equipment, or for any injury or loss resulting from its use. Check your
wiring and your computer's video pinout before connecting anything.

This is not a finished commercial product.  It has not been tested for, or declared compliant with, FCC Part 15 or any other regulatory
requirements.  If it causes interference to radio or TV reception, stop using it.

Hardware schematics, and PCB files have not been publicly released yet.

> **WARNING: Tandy 1000, 1000A and 1000HD owners:** these computers put +12 V on pin 7 of the RGBI connector, which will damage the
> v1.1 PCB and the carrier board. Clip wire 4 of the cable (it goes to pin 7) before connecting, see [Cables](#2a-cables).

## Status

v1.1 of the board is complete along with firmware supporting up to EGA 640x350@16 colors and MDA/Hercules mono text.
Carrier board version is complete along with firmware same as above.

## Availability

I have a bunch of bare Carrier board PCBs I can make available if people are interested.  These are unpopulated boards only; you source
the parts (see the parts list in [Hardware](#2-hardware)) and assemble it yourself.

Assembled v1.1 boards are not available at this time.  The v1.1 board isn't really practical for hand soldering, even with a hot air rework
station, unless you're a pro, so it would need to be sold assembled.  Before I could do that it would need FCC Part 15B emissions testing
and a Supplier's Declaration of Conformity (SDoC).  That cost is easier to justify spread over a number of boards, so if you would want an
assembled v1.1 board, please open an issue and let me know.  If there is enough interest I'll get it tested.



