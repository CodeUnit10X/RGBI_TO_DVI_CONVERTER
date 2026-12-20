# rgbi_to_dvi

Firmware for the tandy2hdmi board (RP2350): converts TTL RGBI video
(Tandy 1000, CGA/PCjr, C128 80-column) and EGA to a 640x480 DVI
signal. Every source pixel is captured and shown; 200-line modes are line
doubled, EGA 350-line is shown 1:1, letterboxed.

## Profiles

| Profile | Sources | clk_sys |
|---|---|---|
| TANDY VID I | Tandy 1000/A/EX/HX/SX/TX | 157.5 MHz |
| TANDY VID II | Tandy 1000 SL/TL/RL | 157.5 MHz |
| IBM CGA | IBM CGA, Plantronics ColorPlus | 157.5 MHz |
| EGA 200 | EGA card in 200-line modes | 157.5 MHz |
| C128 80COL | Commodore 128 VDC | 176 MHz |
| EGA 350 | EGA card in 350-line modes, 64 colors (rev1.1 and kit) | 178.8 MHz |
| EGA 350 40C | EGA 40-column text, such as Sierra's text screens (rev1.1 and kit) | 178.8 MHz |
| MDA/HERC | MDA, Hercules, or an EGA card set up for a mono monitor (rev1.1 and kit) | 178.8 MHz |

Switching profiles doesn't reboot (src/clock.rs), and the monitor normally
keeps its signal. The exception is MDA/HERC: its 720 dots need a 720x480 output
with another DVI clock, so the monitor syncs again when switching to or from
it. With Auto detect on, the board picks the profile from the measured line
count and line rate. It is on until you save a slot; after that the last-used
slot's setting applies at power-up.

## Building and flashing

```
cargo build --release                                      # rev1.1 board (default)
cargo build --release --no-default-features --features rev1   # rev1 board
cargo run --release                                        # flash with picotool (BOOTSEL)
```

After a rev1 build, build rev1.1 again last if rev1.1 is the image you ship.

The version shown on the Info page comes from `git describe` against `v*`
tags: `v2.0.0` on the tag, `v2.0.0+3` three commits past it, `*` for
uncommitted changes.

## Cable

The RGBI cable runs from the computer's DE-9 to the board's 2x5 header. With a
ribbon cable and crimp-on connectors, DE-9 pins 1, 6, 2, 7, 3, 8, 4, 9, 5 land on
header pins 1 to 9 in that order.

> **WARNING: Tandy 1000, 1000A and 1000HD owners: clip pin 7 before
> connecting.** These three models put +12 V on pin 7 of the RGBI connector,
> which will damage the converter (rev1.1 and kit). With the cable unplugged, cut pin 7
> off the DE-9 plug that goes into the computer, flush with the plastic. Or cut
> wire 4 of the ribbon, counting from the pin 1 edge (usually the red stripe).
> Then check with a meter that DE-9 pin 7 no longer connects to header pin 4.

Those machines send no video on pin 7, so nothing is lost. The clipped cable also
works for every other source except EGA, which needs pin 7 for part of its color.

**Unless your machine is listed here, clip pin 7, or measure it against the
connector shell first.** Other computers, especially ones with built-in video,
may put power on it too. According to their documentation, these don't need
clipping:

- Tandy 1000 EX, HX, SX, TX, SL and RL (a copy of green)
- IBM CGA card (unused)
- IBM PCjr with IBM's own color display cable (not wired). Check a homemade or
  third-party cable with a meter, and never wire one from the PCjr's TV
  connector, which carries +12 V.
- Commodore 128 (monochrome video, about 2 V)
- EGA cards (secondary blue; don't clip)

Some CGA clones put composite video on pin 7. It's low voltage, but Auto detect
may take the card for EGA. If it does, pick IBM CGA under System.

## Using it

The 5-way switch opens the menu: System, H position, V position, Low
latency, Auto detect, Calibrate, Load, Save, Info, Update, Exit.

- **Calibrate** finds the best sampling point within a dot; it needs a
  still picture with some detail.
- **H/V position** move the capture window in whole dots and lines. Info's
  Edges line checks it: with a screen that has a 1-dot border, both counts
  equal the line total when no column is lost.
- **Save/Load** keep up to 5 slots (profile, H/V, Low latency, Auto
  detect). The last one used comes back at power-up.
- **Update** reboots into the RP2350's USB bootloader for a new .uf2.

**Factory reset:** hold the center button while powering up and keep it
held for 3 seconds. Every slot is cleared and "Settings reset" shows once
the picture is up.

## Known limitations

- **Horizontal start varies by mode.** The EGA card and the Tandys start the
  picture at different points in different video modes (up to about 10
  dots apart), so no single profile default is exact for every mode. Each
  default sits in the middle of the measured range. For a mode that loses a
  column, save a slot with its own H position. On an EGA card the
  640-wide modes 6 and 0Eh need H +7, V −1 against EGA 200's default. Tandy
  modes 8 and 9 can also move a few dots between mode sets.
- **EGA 350 can tear while calibrating.** Calibration holds one of EGA
  350's two frame buffers. Harmless, and the menu is open at the time.
- **C128 repeats a frame about every 3.6 s.** Its 59.65 Hz is too far from
  the output's 59.93 Hz to genlock, so the output runs free and shows a
  frame twice now and then. No tearing.
- **MDA/Hercules is tested only with an EGA card in mono text mode**, not with a
  real MDA or Hercules card or in Hercules graphics. It runs at about 50 Hz and
  the output at 59.94 Hz, so one frame in five is shown twice: no tearing, but
  scrolling isn't perfectly even. Low latency has no effect.
- 50 Hz (PAL) color sources aren't supported.
