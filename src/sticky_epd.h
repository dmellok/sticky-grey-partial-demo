/*
 * sticky_epd.h -- the reTerminal Sticky's panel, four greys, with a partial
 * refresh that keeps and makes greys on both controllers it ships with
 * (SSD1677 on earlier units, SSD2677 on later ones; found at run time).
 *
 * A frame is 480 x 800, two bits a pixel, four pixels a byte with the first
 * pixel in the top bits, rows top to bottom: 96000 bytes. Levels: 0 black,
 * 1 dark grey, 2 light grey, 3 white.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define EPD_WIDTH      480
#define EPD_HEIGHT     800
#define EPD_BUF_BYTES  ((EPD_WIDTH * EPD_HEIGHT) / 4)

#define EPD_BLACK      0
#define EPD_DARK_GREY  1
#define EPD_LIGHT_GREY 2
#define EPD_WHITE      3

/* Bus and pins, panel power, find the controller, init. Call
 * nvs_flash_init() first: the SSD2677's measured VCOM is kept in NVS. */
esp_err_t sticky_epd_init(void);

/* Which controller was found (valid after sticky_epd_init). */
bool sticky_epd_is_ssd2677(void);

/* Whole refresh of a frame with the panel's own four-grey waveform. About
 * 1.4 s. On an SSD2677 the first one after a power-up of a device that has no
 * VCOM stored yet measures it first, which takes about 5 s, once. */
void sticky_epd_display(const uint8_t *frame);

/* Partial refresh: bring the rect (x, y, w, h) of the glass to what `frame`
 * holds there, driving only the pixels that changed. Greys outside and inside
 * the rect are kept, and new greys are made. `frame` is the whole frame; the
 * driver remembers what the glass shows.
 *
 * Falls back to a whole refresh of `frame` when it has no record of the glass
 * (no whole refresh since the MCU started), without memory, and on an SSD2677
 * outside 18 to 32 C. */
void sticky_epd_partial(const uint8_t *frame, int x, int y, int w, int h);

/* Controller to deep sleep and panel power off. Call sticky_epd_init() again
 * before the next update; the record of the glass is kept. */
void sticky_epd_sleep(void);
