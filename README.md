# Grey partial refresh on the reTerminal Sticky

A small ESP-IDF project that shows a partial refresh which keeps and makes
greys on the Sticky's 3.97" panel, on both controllers the Sticky ships with:
the SSD1677 on earlier units and the SSD2677 on later ones. One firmware runs
on both and finds out which it has at start-up.

It is a bring-up and a demonstration, not a product: one page, drawn with
filled rectangles, that changes a tile or a bar segment at a time.

## Status

**This standalone build has been flashed and watched on one unit of each
controller**, at about 22 C: both ran the demo loop with grey partials, at the
times given below (a tile about 290 ms on the SSD2677 and 320 ms on the
SSD1677, a bar segment 77 ms and about 285 ms). That was before the changes
listed under "Cold" below; the build with them compiles and has not been
flashed from this repository. The measurements further down were taken with
the same panel code inside a larger firmware, the Tesserae device firmware,
which carries this driver from version 1.74.0. On the SSD1677 a
light grey made by a partial does not match a stock light grey exactly; the
difference is visible side by side.

What the measurements below are, and are not:

- Taken with a webcam pointed at the panels, on **one unit of each
  controller**, at about **27 C**. The section "Cold" has what was seen
  between 11 and 26 C, on the same two units.
- Levels are on a scale where 0 is the black and 1 the white that the panel's
  own whole refresh leaves. The camera rig is good to about 0.05.
- Nothing here has been tried on a second unit, above 27 C, or over long
  runs.

Custom waveforms are at your own risk. The panel's own whole refresh is
untouched and remains the way back: `sticky_epd_display()` always prints with
the stock four-grey waveform from a fresh init.

## What you should see

After flashing, the panel shows a page with a dark grey header, six light grey
tiles with black squares in them, and an empty bar at the bottom. Then, every
1.5 seconds, one thing changes through a partial refresh: a tile turns black,
dark grey or back to light grey, or a bar segment fills with dark grey or
empties. The greys that are not being changed stay as they are. After two
rounds (32 partials) the page is printed afresh with a whole refresh.

The serial log (115200 baud) names the controller found and gives the time of
every update.

## Build and flash

Needs [PlatformIO](https://platformio.org/). The first build downloads the
ESP-IDF toolchain.

```
pio run                                   # build
pio run -t upload --upload-port <port>    # flash over the Sticky's USB port
pio device monitor --port <port>          # log
```

Flashing replaces the firmware on the device. The partition table keeps the
settings area (NVS) where the Tesserae device firmware has it, and the demo
stores a single byte there (the SSD2677's measured VCOM, namespace `epd_s26`).

On an SSD2677 unit the very first whole refresh is preceded by a VCOM
measurement of about 5 seconds, during which the picture is disturbed. It
happens once per device.

## Using it in your own code

```c
#include "sticky_epd.h"

nvs_flash_init();
sticky_epd_init();                         // pins, power, find the controller
sticky_epd_display(frame);                 // whole refresh, stock waveform
/* change some pixels in frame ... */
sticky_epd_partial(frame, x, y, w, h);     // only the changed pixels are driven
```

A frame is 480 x 800, two bits a pixel (0 black, 1 dark grey, 2 light grey,
3 white), four pixels a byte, 96000 bytes. The driver keeps its own copy of
what the glass shows and compares against it, so the caller only says where
to look.

Files:

| File | What it is |
| --- | --- |
| `src/sticky_epd.c`, `.h` | The panel code for both controllers |
| `src/main.c` | The demo page and loop |
| `src/busy_sleep.c`, `.h` | Waiting on the BUSY pin in light sleep |
| `src/sht4x.c`, `src/i2c_bus.c` | The onboard temperature sensor |

## How it works

### SSD2677

The controller's own partial waveform has four codes (black to black, black to
white, white to black, white to white) and every one of them drives the pixel.
There is no code that leaves a pixel alone, so a grey anywhere on the panel is
pushed towards black or white by the first partial. That is why greys do not
survive it.

This partial does not use that waveform. It:

1. Puts the controller in register mode (panel setting 0x00 with the LUT_EN
   bit) and loads a small table of its own with command 0x20, in which code 0
   drives nothing.
2. Limits the scan to the changed rect with the partial window command
   (0x83). The data stream then carries only the window.
3. Runs up to two short refreshes with the high voltage kept up between them:

   - **Pass 1, 14 frames, to the ends.** Pixels going to black get 12 frames
     of black, pixels going to white 14 frames of white. A black pixel that is
     to become grey is taken to white. A grey that is to become the other grey
     gets 7 frames of white. Skipped when the rect has no such pixel.
   - **Pass 2, 5 frames, the greys.** From white, 2 frames towards black make
     the light grey and 4 make the dark grey. A white pixel that is to become
     grey needs only this pass.

At 85 frames a second (PLL 0x05) pass 1 takes about 177 ms and pass 2 about
72 ms.

The table is 536 bytes: 8 header bytes, then six blocks (a timeline, the four
pixel codes, the border) of 8 rows of 11 bytes. A row holds up to six phases,
each with a frame count and, per code, a level: towards white, towards black,
or not driven. Counts are stored active low with the bits in an order of the
controller's own. `s26_build_table()` in `src/sticky_epd.c` builds it from a
few characters per code, for example `".KK.."` for the dark grey pulse. No
table read from a controller is included in this repository.

**VCOM.** In register mode the controller does not take VCOM from its one-time
memory, and with it unset the blacks lift a little at every refresh. The
controller can measure it itself (command 0x80, read back with 0x81). That
takes about 5 seconds and disturbs the picture, so it is done once per device,
just before a whole refresh, and kept in NVS. On the unit measured, pixels
that were not being driven held best with VCOM set 0.45 V below the measured
value; that offset is a constant in the code and is one unit's number.

**Temperature.** The pulse lengths were set near 27 C and held from 18 C up
on a unit warming from the cold. Outside 18 to 32 C (read from the onboard
SHT40) a partial is answered with a whole refresh instead. See "Cold".

Findings along the way that may be useful:

- A weaker drive towards black (both level bits of a phase set) gave greys
  that depended on how long the white had been sitting: the same pulse read
  0.59 to 0.78. Full-strength pulses did not show this.
- Whitening a grey for the full 14 frames before its pulse leaves it too white
  for the pulse. 7 frames is right on the unit measured.
- After the VCOM measurement the stock greys print darker until the controller
  is reset and initialised again, so the code does that.

### SSD1677

The stock partial on this controller is black and white only and takes about
620 ms whatever changed. This code already had a faster partial that loads
its own short waveform into the LUT register (0x32) and makes greys in a
second step. Its light grey came out nearly black. The cause:

**Whatever a code drives in the last frame of a register waveform, the
controller keeps driving after the waveform ends, for as long as its voltages
stay up.** A 5-frame pulse towards black that ended on the last frame read
0.15, where 4 frames read 0.88.

The fix is one more frame at the end in which nothing is driven. With it:

- Step 1, to the ends: 32 frames plus the undriven frame when greys follow,
  12 frames when the update is black and white only.
- Step 2, the greys: 5 frames towards black from white for the light grey,
  4 frames towards white from black for the dark grey, plus the undriven
  frame.

The update also sorts the changed pixels once instead of walking the frame for
every plane, which took most of the time of a large update.

## Measurements

One unit of each controller, about 27 C, SPI at 16 MHz. Times are for the
whole call, including sorting and sending.

| | SSD2677 | SSD1677 |
| --- | --- | --- |
| Whole refresh, stock four-grey | 1.44 s | not timed in this round |
| Partial, a button-sized area, black and white | 191 ms | 173 ms |
| Partial, a small grey area on white | 86 ms | 143 ms light, 284 ms dark |
| Partial, a full-width row | 321 to 328 ms | 366 to 399 ms |
| Partial, 480 x 640 | 632 ms | about 0.8 s |
| First partial after a whole refresh | 126 ms more (set-up) | |

Levels after a partial, all sixteen changes from each level to each level,
three generations one after another:

| Level | SSD2677 | Stock on that unit | SSD1677 | Stock on that unit |
| --- | --- | --- | --- | --- |
| Black | 0.01 to 0.07 | 0 | 0.00 to 0.06 | 0 |
| Dark grey | 0.33 to 0.45 | 0.34 to 0.38 | 0.30 to 0.33 | about 0.37 |
| Light grey | 0.66 to 0.75 | about 0.70 | 0.64 to 0.81 | about 0.80 |
| White | 0.91 to 0.99 | 1 | 0.90 to 1.00 | 1 |

The reference bands painted by the stock refresh next to the test area did not
move during these runs.

## Cold

Both units were cooled in a fridge and measured as they warmed, from about
11 C to 26 C by the board's own sensor. One unit of each controller.

- **SSD2677, whole refresh.** The stock driver switches waveform code at
  15 C and below (0xF1 for 0xFA). On the unit measured 0xF1 is a two-tone
  waveform: it printed dark grey as white and light grey as black, at 15 C
  and at 26 C alike. This code uses 0xFA at every temperature. Its greys get
  darker as the glass gets colder: dark and light grey read 0.10 and 0.35 at
  11 C, 0.17 and 0.45 at 15 C, 0.23 and 0.55 at 20 C, 0.31 and 0.65 at 24 C.
- **SSD2677, partial.** From 18 C up the room-temperature pulses gave the
  same greys as at 27 C. Between 14 and 18 C a dark grey pulse of 5 frames
  for 4 came closer to the stock level (0.25 to 0.31, where 4 frames gave
  0.33 to 0.41 and the stock refresh about 0.22 at that temperature). Longer
  pulses for below 14 C are in the code as a prediction and have not been
  measured. Neither band is reached unless `EPD_SSD2677_GREY_T_MIN` is
  lowered from 18.
- **SSD1677, partial.** Step 1 went from 24 to 32 frames. Black to white
  read 0.82 at 14 to 16 C and 0.95 at 24 C with 24 frames, 0.91 and 0.99
  with 32, for about 41 ms more. The times in the table below were taken
  with 24.
- Over about 400 partials of the same pattern the whites read lower by
  about 0.10, and were back after some twenty minutes' rest. Not explained.

## Known limits and open questions

- **Temperature.** The SSD2677 partial refuses outside 18 to 32 C, and
  nothing is measured above 27 C. The SSD1677 fast partial has no temperature
  check and no compensation.
- **Unit spread.** One unit of each. The pulse lengths and the VCOM offset may
  not suit another panel batch.
- **Long runs.** Not tested: many partials without a whole refresh between
  them, and what builds up on pixels that are never driven.
- **SSD1677, dark grey on a pixel that is already black** prints too dark
  (0.14 to 0.34): the pulse starts from a black that has sat.
- **SSD1677** takes its voltages down after every partial. Keeping them up
  between partials would save time and is not done.
- The SSD2677 comes back to a whole refresh whenever the driver has no record
  of the glass, for example after the MCU restarts. So does the SSD1677.

Questions a panel vendor could answer better than a camera: an official
partial waveform with grey states and temperature tables for this glass, and
whether a factory VCOM value can be read instead of measured.

## Credits

- The table format work stands on "E-paper LUT research" by Jonas Niesner,
  <https://github.com/jonasniesner/epaper-lut-research>, which showed that
  the tables of this controller family can be read back and replaced.
- The whole-refresh sequences follow Seeed's own drivers for both controllers.

## Licence

The code derives from the Tesserae device firmware, which is under the GNU
Affero General Public License v3.0, and this repository is under the same
licence: see `LICENSE`. Other terms can be discussed for the parts written for
that firmware, which include all of the SSD2677 code.
