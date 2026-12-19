/*
 * Grey partial refresh demo for the Seeed reTerminal Sticky.
 *
 * Paints a page with a dark grey header, six light grey tiles with black
 * icons and a segmented bar, with one whole refresh. Then it changes one tile
 * or one bar segment at a time through partial refreshes, for ever, and logs
 * how long each took. Every FULL_EVERY partials it repaints the whole page.
 *
 * The page is drawn with filled rectangles only, to keep this file about the
 * panel calls: sticky_epd_init(), sticky_epd_display(), sticky_epd_partial().
 */
#include <string.h>

#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "sticky_epd.h"

static const char *TAG = "demo";

#define PAUSE_MS    1500   /* between partials */
#define FULL_EVERY  32     /* partials between whole refreshes: two rounds of the steps below */

/* The microSD slot shares the panel's SPI lines. */
#define SD_PIN_CS   8
#define SD_PIN_EN   10

static uint8_t *s_frame;

typedef struct { int x, y, w, h; } rect_t;

static void fill(rect_t r, uint8_t level)
{
    for (int y = r.y; y < r.y + r.h; y++) {
        uint8_t *row = s_frame + (size_t)y * (EPD_WIDTH / 4);
        for (int x = r.x; x < r.x + r.w; x++) {
            const int shift = (3 - (x & 3)) * 2;
            row[x >> 2] = (uint8_t)((row[x >> 2] & ~(3 << shift)) | (level << shift));
        }
    }
}

/* Six tiles, two across and three down. */
static rect_t tile_rect(int i)
{
    return (rect_t){30 + 220 * (i % 2), 120 + 200 * (i / 2), 200, 170};
}

typedef enum { TILE_OFF, TILE_ON, TILE_DIM } tile_state_t;

/* Off: light grey with a black icon. On: black with a white icon. Dim: dark
 * grey with a white icon. */
static rect_t draw_tile(int i, tile_state_t state)
{
    const rect_t r = tile_rect(i);
    const uint8_t ground = state == TILE_OFF ? EPD_LIGHT_GREY : state == TILE_ON ? EPD_BLACK : EPD_DARK_GREY;
    const uint8_t icon   = state == TILE_OFF ? EPD_BLACK : EPD_WHITE;
    fill(r, ground);
    fill((rect_t){r.x + 70, r.y + 55, 60, 60}, icon);
    return r;
}

/* The bar: six segments in a dark grey frame, dark grey when on. */
static rect_t draw_segment(int i, bool on)
{
    const rect_t r = {34 + i * 69, 724, 65, 42};
    fill(r, on ? EPD_DARK_GREY : EPD_WHITE);
    return r;
}

static void draw_page(void)
{
    fill((rect_t){0, 0, EPD_WIDTH, EPD_HEIGHT}, EPD_WHITE);
    fill((rect_t){0, 0, EPD_WIDTH, 90}, EPD_DARK_GREY);          /* header */
    fill((rect_t){30, 716, 420, 58}, EPD_DARK_GREY);             /* bar frame */
    fill((rect_t){34, 720, 412, 50}, EPD_WHITE);
    for (int i = 0; i < 6; i++) draw_tile(i, TILE_OFF);
}

/* One change to the page. */
typedef struct { bool segment; int index; int state; } step_t;

static const step_t STEPS[] = {
    {false, 0, TILE_ON},  {false, 3, TILE_ON},
    {true, 0, 1}, {true, 1, 1}, {true, 2, 1}, {true, 3, 1},
    {false, 0, TILE_OFF}, {false, 1, TILE_DIM}, {false, 3, TILE_OFF},
    {false, 4, TILE_ON},  {false, 1, TILE_OFF},
    {true, 3, 0}, {true, 2, 0},
    {false, 4, TILE_OFF},
    {true, 1, 0}, {true, 0, 0},
};
#define N_STEPS ((int)(sizeof STEPS / sizeof STEPS[0]))

void app_main(void)
{
    /* Deselect the card and cut its rail, so a fitted card can never sit
     * half-selected on the panel's SPI lines. */
    gpio_config_t sd = {
        .pin_bit_mask = (1ULL << SD_PIN_CS) | (1ULL << SD_PIN_EN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&sd);
    gpio_set_level(SD_PIN_CS, 1);
    gpio_set_level(SD_PIN_EN, 0);

    /* The SSD2677's measured VCOM is kept in NVS. Not erased on failure: the
     * board may carry another firmware's settings there. Without NVS the
     * value is measured again after each power-up. */
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) ESP_LOGW(TAG, "nvs init: %s (VCOM will not be kept)", esp_err_to_name(err));

    s_frame = heap_caps_malloc(EPD_BUF_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_frame) { ESP_LOGE(TAG, "no memory for the frame"); return; }

    ESP_ERROR_CHECK(sticky_epd_init());
    ESP_LOGI(TAG, "controller: %s", sticky_epd_is_ssd2677() ? "SSD2677" : "SSD1677");

    draw_page();
    int64_t t0 = esp_timer_get_time();
    sticky_epd_display(s_frame);
    ESP_LOGI(TAG, "whole refresh: %d ms", (int)((esp_timer_get_time() - t0) / 1000));
    vTaskDelay(pdMS_TO_TICKS(PAUSE_MS));

    int partials = 0;
    for (;;) {
        for (int i = 0; i < N_STEPS; i++) {
            const step_t *s = &STEPS[i];
            const rect_t r = s->segment ? draw_segment(s->index, s->state != 0)
                                        : draw_tile(s->index, (tile_state_t)s->state);
            t0 = esp_timer_get_time();
            sticky_epd_partial(s_frame, r.x, r.y, r.w, r.h);
            ESP_LOGI(TAG, "partial %d (%s %d): %d ms", ++partials, s->segment ? "segment" : "tile", s->index,
                     (int)((esp_timer_get_time() - t0) / 1000));
            vTaskDelay(pdMS_TO_TICKS(PAUSE_MS));
        }
        if (partials % FULL_EVERY == 0) {
            /* The page is back where it started: the same picture, printed
             * afresh with the panel's own waveform. */
            t0 = esp_timer_get_time();
            sticky_epd_display(s_frame);
            ESP_LOGI(TAG, "whole refresh: %d ms", (int)((esp_timer_get_time() - t0) / 1000));
            vTaskDelay(pdMS_TO_TICKS(PAUSE_MS));
        }
    }
}
