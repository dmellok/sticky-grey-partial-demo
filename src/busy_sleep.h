/*
 * busy_sleep.h -- light-sleep the SoC while the panel controller is busy.
 *
 * epd_busy_sleep() arms a GPIO level wake on the BUSY pin plus a timer
 * backstop and enters light sleep, so the MCU does not spin while the panel
 * refreshes. Light sleep is only legal while the radios are down (this demo
 * has none up); it degrades to vTaskDelay when not allowed, when a
 * USB-Serial-JTAG console has a host attached, or under -DEPD_NO_LIGHT_SLEEP.
 *
 * Kept as the Tesserae device firmware has it, because the timings in the
 * README were taken with it.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"

/* Gate: light sleep is legal only while no radio is up. Whatever starts a
 * radio reports it here; the default (nothing reported) is "down". */
void epd_light_sleep_set_wifi(bool up);
void epd_light_sleep_set_ble(bool up);
bool epd_light_sleep_allowed(void);

/* Sleep for up to `ms`, ending early when `pin` reads `ready_level`, and
 * return the REAL milliseconds that passed (esp_timer, which is compensated
 * across light sleep; the FreeRTOS tick is not). Drivers keep their own loop
 * + timeout around it and re-read the pin afterwards, and must add the
 * returned value to their elapsed budget rather than the nominal `ms`: a nap
 * can run to EPD_NAP_MIN_MS (200 ms) when the pin stays busy, so a counter
 * that assumes 10 ms per call would stretch a 60 s cap into 20 minutes. */
uint32_t epd_busy_sleep(gpio_num_t pin, int ready_level, uint32_t ms);

/* Count of light-sleep entries this boot, for the paint log line. */
uint32_t epd_light_sleep_count(void);
