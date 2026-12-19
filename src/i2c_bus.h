/*
 * i2c_bus.h -- shared I2C master bus accessor.
 *
 * The ESP-IDF i2c-master driver allows a port to be created only once, so every
 * driver that wants a bus goes through this get-or-create helper rather than
 * calling i2c_new_master_bus() itself.
 */
#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

/* Get the master bus for `port`, creating it (SDA/SCL, internal pull-ups,
 * default clock) if it does not exist yet. Safe to call from any driver in any
 * order. Per-device clock speed is set when adding a device, not here, so
 * devices sharing a bus may run at different rates. */
esp_err_t i2c_bus_get(int port, int sda_gpio, int scl_gpio,
                      i2c_master_bus_handle_t *out);
