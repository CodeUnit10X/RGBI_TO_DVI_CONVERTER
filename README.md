# Introduction

This is a converter for RGBI TTL video formats into DVI-D.  It uses an RP2350's PIO and HSTX to effiecently convert RGBI TTL signals into DVI compatible signal over and HDMI connector. It works with most HDMI monitors and TV's.

I started this project with the intention of creating a lower cost board that would target subset of vintage video outputs.  While there are already a few great tools out there that support a broad variety of video outputs (RGBIToHDMI), I was looking to create somthing a bit simplier that would satisfy a large segment of the community for retro gaming systems.

Currently supported modes are shown in the following table.

| System | Mode | Resolution | Colors | Notes |
|---|---|---|---|---|
| Tandy 1000 (Video I) | Text 40x25 | 320x200 | 16 | 8x8 character cell |
| Tandy 1000 (Video I) | Text 80x25 | 640x200 | 16 | |
| Tandy 1000 (Video I) | Graphics | 160x200 | 16 | |
| Tandy 1000 (Video I) | Graphics (CGA-compatible) | 320x200 | 4 | |
| Tandy 1000 (Video I) | Graphics | 320x200 | 16 | |
| Tandy 1000 (Video I) | Graphics (CGA-compatible) | 640x200 | 2 | |
| Tandy 1000 (Video I) | Graphics | 640x200 | 4 | |
| Tandy 1000 (Video II) | Graphics | 640x200 | 16 | Video II only (e.g. 1000 RL) |
| IBM CGA | Text 40x25 / 80x25 | 320x200 / 640x200 | 16 | Phase 2 |
| IBM CGA | Graphics | 320x200 | 4 | Phase 2 |
| IBM CGA | Graphics | 640x200 | 2 | Phase 2 |
| IBM PCjr | Graphics | 160x200, 320x200, 640x200 | 16 / 16 / 4 | Phase 2 |
| Plantronics ColorPlus | Graphics | 320x200, 640x200 | 16 / 4 | Phase 2 |
| Commodore 128 | 80-column (VDC) | 640x200 | 16 (RGBI) | Phase 2 |

Only TTL outputs are currently supported, there are no plans for composite outputs.  I may support EGA if I respin the board.

![Screen](docs/images/screen.jpg)

![PCB Assembly](docs/images/pcbassembly_connected.jpg)

![PCB Assembly](docs/images/connection.jpg)

![3D Printed Enclosure](docs/images/enclosure.jpg)


## Features

- **Direct DVI style output**: HSTX drives DVI straight from the RP2350 on a purpose-built board, with no external encoder or Pico carrier.  Video Only!!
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
- USB-C connector, HDMI-A connector, header for a short cable to the source machine
- Optional fuse footprint on HDMI +5V
- 3D-printed enclosure with screws into printed bosses


##Status

Currently the rev 1.0 is completed and I have a limited set of PCB on hand.  The firmware is complete for the listed features.  Whether this moves forward and become available to people, would depend on the interest shown.