/* Minimal SHT4x temperature/humidity reader for the Sticky. */
#pragma once

#include "esp_err.h"

typedef struct {
    float temperature_c;
    float humidity_pct;
} sht4x_sample_t;

/* Read one high-precision sample. Leaves the output untouched on failure. */
esp_err_t sht4x_read(sht4x_sample_t *out);
