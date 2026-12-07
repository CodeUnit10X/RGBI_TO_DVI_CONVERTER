# Introduction

This is a converter for RGBI TTL video formats into DVI-D.  It uses an RP2350's PIO and HSTX to efficiently convert RGBI TTL signals into DVI compatible signal over and HDMI connector. It works with most HDMI monitors and TV's.

I started this project with the intention of creating a lower cost board that would target subset of vintage video outputs.  While there are already a few great tools out there that support a broad variety of video outputs (RGBIToHDMI), I was looking to create something a bit simpler that would satisfy a large segment of the community for retro gaming systems.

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
| Plantronics ColorPlus |  | 320x200, 640x200 | 16 / 4 |  |
| Commodore 128 | ** | 640x200 | 16 (RGBI) |  |


* These modes do not have BIOS int 10h, they are used by writing directly to video memory.
** Untested I don't own a Commodore.

Only TTL outputs are currently supported, there are no plans for composite outputs.

![PCB Assembly](docs/images/pcbv2.jpg)

![Screen](docs/images/screen.jpg)

![PCB Assembly](docs/images/connection.jpg)

![3D Printed Enclosure](docs/images/enclosure.jpg)


## Features

- **Direct DVI style output**: HSTX drives DVI straight from the RP2350 on a purpose-built board, with no external encoder or Pico carrier.  Video Only!!
- **640x480p @ 60Hz output**:  Should work with almost almost DVI/HDMI monitors.
- **Tandy 1000 support**: Video I (SX/TX) and Video II (RL) graphics and text modes.
- **Multi-system profiles**: CGA, PCjr, Plantronics ColorPlus and Commodore 128 80-column.
- **On-screen menu**: navigated with a 5-way switch on the board, which stays reachable from outside the case.
- **5 save slots**: settings are stored per slot, and the last used slot loads at power-up.
- **Low latency mode**: on by default for minimal delay. Turn it off for games with unusual timing.
- **No-signal detection**: the console and OSD report when no signal is present, and the menu and HDMI output keep working.
- **Stable sync lock**: locks cleanly to HSYNC/VSYNC from the source.
- **Buffered TTL input**: 74LVC245 level buffering from the 5 V RGBI source.
- **Simple firmware updates**: USB-C with BOOTSEL, with no debug probe needed.

## Hardware

- Bare RP2350A
- USB-C connector, HDMI-A styke connector, header for a short cable to the source machine
- Optional fuse footprint on HDMI +5V
- 3D-printed enclosure with screws into printed bosses


## Status

v1.1 of the board is complete along with firmware supporting up to EGA 640x350@16 colors.

## Availablity 

I could make PCB's available if there is enough interest, this would require assembly and this board isn't really 
practical for hand soldering even with a hot air rework station unless your a pro.  Selling complete boards is a bit more
of an issue as it would require FCC 15b certification, to sell legally.  That can be a bit expensive process.  If there
was a large demand I might be willing to pursue that.  As it stands now I have a limited number of units for my testing.

