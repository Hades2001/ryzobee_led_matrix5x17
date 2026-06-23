/*
 * SPDX-FileCopyrightText: 2021-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/rmt_tx.h"

#define RMT_LED_STRIP_RESOLUTION_HZ 10000000 // 10MHz resolution, 1 tick = 0.1us (led strip needs a high resolution)
#define RMT_LED_STRIP_GPIO_NUM      13

#define EXAMPLE_LED_NUMBERS         17*5

#define EXAMPLE_FRAME_DURATION_MS   20
#define EXAMPLE_ANGLE_INC_FRAME     0.02
#define EXAMPLE_ANGLE_INC_LED       0.3

static const char *TAG = "example";

static uint8_t led_strip_pixels[EXAMPLE_LED_NUMBERS * 3];
static uint32_t led_matrix[17][5];

/* 5x4 digit font, each row packed into high 4 bits (bit7..bit4) */
static const uint8_t font_dictionary[10][5] = {
    /* 0 */ { 0x60, 0x50, 0xA0, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 1 0 1 0 / 1 0 1 0 / 1 1 0 0
    /* 1 */ { 0x20, 0x60, 0x40, 0x40, 0x80 }, // 0 0 1 0 / 0 1 1 0 / 0 1 0 0 / 0 1 0 0 / 1 0 0 0
    /* 2 */ { 0x60, 0x10, 0xE0, 0x80, 0xC0 }, // 0 1 1 0 / 0 0 0 1 / 1 1 1 0 / 1 0 0 0 / 1 1 0 0
    /* 3 */ { 0x60, 0x10, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 0 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* 4 */ { 0x40, 0x50, 0x60, 0x20, 0x40 }, // 0 1 0 0 / 0 1 0 1 / 0 1 1 0 / 0 0 1 0 / 0 1 0 0
    /* 5 */ { 0x60, 0x40, 0xC0, 0x20, 0xC0 }, // 0 1 1 0 / 0 1 0 0 / 1 1 0 0 / 0 0 1 0 / 1 1 0 0
    /* 6 */ { 0x60, 0x50, 0xC0, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 1 1 0 0 / 1 0 1 0 / 1 1 0 0
    /* 7 */ { 0x60, 0x10, 0x20, 0x20, 0x40 }, // 0 1 1 0 / 0 0 0 1 / 0 0 1 0 / 0 0 1 0 / 0 1 0 0
    /* 8 */ { 0x60, 0x50, 0xE0, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 1 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* 9 */ { 0x60, 0x50, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
};

static const rmt_symbol_word_t ws2812_zero = {
    .level0 = 1,
    .duration0 = 0.3 * RMT_LED_STRIP_RESOLUTION_HZ / 1000000, // T0H=0.3us
    .level1 = 0,
    .duration1 = 0.9 * RMT_LED_STRIP_RESOLUTION_HZ / 1000000, // T0L=0.9us
};

static const rmt_symbol_word_t ws2812_one = {
    .level0 = 1,
    .duration0 = 0.9 * RMT_LED_STRIP_RESOLUTION_HZ / 1000000, // T1H=0.9us
    .level1 = 0,
    .duration1 = 0.3 * RMT_LED_STRIP_RESOLUTION_HZ / 1000000, // T1L=0.3us
};

//reset defaults to 50uS
static const rmt_symbol_word_t ws2812_reset = {
    .level0 = 0,
    .duration0 = RMT_LED_STRIP_RESOLUTION_HZ / 1000000 * 50 / 2,
    .level1 = 0,
    .duration1 = RMT_LED_STRIP_RESOLUTION_HZ / 1000000 * 50 / 2,
};

typedef struct led_init_t{
    rmt_channel_handle_t led_chan;
    rmt_encoder_handle_t simple_encoder;
    rmt_transmit_config_t tx_config;
}led_matrix_t;

led_matrix_t leds_info;

static size_t encoder_callback(const void *data, size_t data_size,
                               size_t symbols_written, size_t symbols_free,
                               rmt_symbol_word_t *symbols, bool *done, void *arg)
{
    // We need a minimum of 8 symbol spaces to encode a byte. We only
    // need one to encode a reset, but it's simpler to simply demand that
    // there are 8 symbol spaces free to write anything.
    if (symbols_free < 8) {
        return 0;
    }

    // We can calculate where in the data we are from the symbol pos.
    // Alternatively, we could use some counter referenced by the arg
    // parameter to keep track of this.
    size_t data_pos = symbols_written / 8;
    uint8_t *data_bytes = (uint8_t*)data;
    if (data_pos < data_size) {
        // Encode a byte
        size_t symbol_pos = 0;
        for (int bitmask = 0x80; bitmask != 0; bitmask >>= 1) {
            if (data_bytes[data_pos]&bitmask) {
                symbols[symbol_pos++] = ws2812_one;
            } else {
                symbols[symbol_pos++] = ws2812_zero;
            }
        }
        // We're done; we should have written 8 symbols.
        return symbol_pos;
    } else {
        //All bytes already are encoded.
        //Encode the reset, and we're done.
        symbols[0] = ws2812_reset;
        *done = 1; //Indicate end of the transaction.
        return 1; //we only wrote one symbol
    }
}


void led_init(struct led_init_t *led_init){

    ESP_LOGI(TAG, "Create RMT TX channel");
    led_init->led_chan = NULL;
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT, // select source clock
        .gpio_num = RMT_LED_STRIP_GPIO_NUM,
        .mem_block_symbols = 64, // increase the block size can make the LED less flickering
        .resolution_hz = RMT_LED_STRIP_RESOLUTION_HZ,
        .trans_queue_depth = 4, // set the number of transactions that can be pending in the background
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &led_init->led_chan));

    ESP_LOGI(TAG, "Create simple callback-based encoder");
    led_init->simple_encoder = NULL;
    const rmt_simple_encoder_config_t simple_encoder_cfg = {
        .callback = encoder_callback
        //Note we don't set min_chunk_size here as the default of 64 is good enough.
    };
    ESP_ERROR_CHECK(rmt_new_simple_encoder(&simple_encoder_cfg, &led_init->simple_encoder));

    ESP_LOGI(TAG, "Enable RMT TX channel");
    ESP_ERROR_CHECK(rmt_enable(led_init->led_chan));

    ESP_LOGI(TAG, "Start LED rainbow chase");
    led_init->tx_config.loop_count = 0; // no transfer loop
}

void conversion_matrix(){
    int temp = 0;
    for (int y = 0; y < 5; y++) {
        for (int x = 0; x < 17; x++) {
            temp = ( x % 2 == 1 ) ? ((x * 5) + ( 4 - y )) : ((x * 5) + y);
            led_strip_pixels[temp * 3 + 2] = led_matrix[x][y] & 0xFF;
            led_strip_pixels[temp * 3 + 0] = (led_matrix[x][y] >> 8) & 0xFF;
            led_strip_pixels[temp * 3 + 1] = (led_matrix[x][y] >> 16) & 0xFF;
        }
    }
}

void set_pixel(int x, int y, uint32_t color){
    int temp = 0;
    x = 16 - x;
    y = 4 - y;
    temp = ( x % 2 == 1 ) ? ((x * 5) + ( 4 - y )) : ((x * 5) + y);
    led_strip_pixels[temp * 3 + 2] = color & 0xFF;
    led_strip_pixels[temp * 3 + 0] = (color >> 8) & 0xFF;
    led_strip_pixels[temp * 3 + 1] = (color >> 16) & 0xFF;
}

void set_pixel_with_alpha(int x, int y, uint32_t color){
    int temp = 0;
    x = 16 - x;
    y = 4 - y;
    temp = ( x % 2 == 1 ) ? ((x * 5) + ( 4 - y )) : ((x * 5) + y);

    uint8_t alpha = (color >> 24) & 0xFF;
    if (alpha == 0) {
        return;
    }

    int idx = temp * 3;
    uint8_t src_r = (color >> 16) & 0xFF;
    uint8_t src_g = (color >> 8) & 0xFF;
    uint8_t src_b = color & 0xFF;

    if (alpha == 255) {
        led_strip_pixels[idx + 0] = src_r;
        led_strip_pixels[idx + 1] = src_g;
        led_strip_pixels[idx + 2] = src_b;
        return;
    }

    uint8_t inv_alpha = 255 - alpha;
    uint8_t dst_r = led_strip_pixels[idx + 0];
    uint8_t dst_g = led_strip_pixels[idx + 1];
    uint8_t dst_b = led_strip_pixels[idx + 2];

    led_strip_pixels[idx + 0] = (src_r * alpha + dst_r * inv_alpha + 127) / 255;
    led_strip_pixels[idx + 1] = (src_g * alpha + dst_g * inv_alpha + 127) / 255;
    led_strip_pixels[idx + 2] = (src_b * alpha + dst_b * inv_alpha + 127) / 255;
}

void clear_pixel(int x, int y){
    memset(led_strip_pixels, 0, EXAMPLE_LED_NUMBERS * 3);
}

void flush_pixels(){
    ESP_ERROR_CHECK(rmt_transmit(leds_info.led_chan, leds_info.simple_encoder, led_strip_pixels, sizeof(led_strip_pixels), &leds_info.tx_config));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(leds_info.led_chan, portMAX_DELAY));
}

void display_number(uint8_t x, uint8_t number, uint32_t color,uint32_t background_color,bool point_on,uint32_t point_color)
{
    if (number > 9) {
        return;
    }
    for (int row = 0; row < 5; row++) {
        uint8_t row_data = font_dictionary[number][row];
        for (int col = 0; col < 4; col++) {
            int px = x + col;
            if (px >= 17) {
                continue;
            }
            if (row_data & (0x80 >> col)) {
                set_pixel_with_alpha(px, row, color);
            } else {
                set_pixel_with_alpha(px, row, background_color);
            }
        }
    }
    if (point_on) {
        set_pixel_with_alpha(x + 3, 5, point_color);
    }
}

typedef uint32_t (*color_callback_ptr)(uint8_t x, uint8_t y, uint32_t param);

void display_number_colorcallback(uint8_t x, uint8_t number, color_callback_ptr color_callback_ptr, uint32_t param){
    if (number > 9) {
        return;
    }
    for (int row = 0; row < 5; row++) {
        uint8_t row_data = font_dictionary[number][row];
        for (int col = 0; col < 4; col++) {
            int px = x + col;
            if (px >= 17) {
                continue;
            }
            if (row_data & (0x80 >> col)) {
                set_pixel(px, row, color_callback_ptr(px, row, param));
            } else {
                set_pixel(px, row, 0);
            }
        }
    }
}

uint32_t led_strip_hsv2rgb(uint32_t h, uint32_t s, uint32_t v)
{
    h %= 360; // h -> [0,360]
    uint32_t rgb_max = v * 2.55f;
    uint32_t rgb_min = rgb_max * (100 - s) / 100.0f;

    uint32_t i = h / 60;
    uint32_t diff = h % 60;

    // RGB adjustment amount by hue
    uint32_t rgb_adj = (rgb_max - rgb_min) * diff / 60;
    uint8_t r,g,b;
    
    switch (i) {
    case 0:
        r = rgb_max;
        g = rgb_min + rgb_adj;
        b = rgb_min;
        break;
    case 1:
        r = rgb_max - rgb_adj;
        g = rgb_max;
        b = rgb_min;
        break;
    case 2:
        r = rgb_min;
        g = rgb_max;
        b = rgb_min + rgb_adj;
        break;
    case 3:
        r = rgb_min;
        g = rgb_max - rgb_adj;
        b = rgb_max;
        break;
    case 4:
        r = rgb_min + rgb_adj;
        g = rgb_min;
        b = rgb_max;
        break;
    default:
        r = rgb_max;
        g = rgb_min;
        b = rgb_max - rgb_adj;
        break;
    }
    return (r << 16) | (g << 8) | b; 
}

void rainbow_chase(int offset){
    for(int i = 0; i < 17; i++){
        for(int j = 0; j < 5; j++){
            set_pixel(i, j, led_strip_hsv2rgb(i * 4 + j + offset, 100, 15));
        }
    }
    flush_pixels();
}

uint32_t rainbow_color_callback(uint8_t x, uint8_t y, uint32_t param){
    return led_strip_hsv2rgb(x * 4 + y + param, 100, 30);
}

void app_main(void)
{
    ESP_LOGI(TAG, "Create RMT TX channel");
    led_init(&leds_info);
    int offset = 0;
    //display_number(0, 8, 0x200000, 0x000000, true, 0x00007f);
    //display_number(4, 9, 0x200000, 0x000000, false, 0x000000);
    //display_number(8, 0, 0x200000, 0x000000, false, 0x000000);
    //display_number(12, 1, 0x200000, 0x000000, false, 0x000000);

    flush_pixels();
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(EXAMPLE_FRAME_DURATION_MS));

        display_number_colorcallback(0 , 8, rainbow_color_callback, offset);
        display_number_colorcallback(4 , 9, rainbow_color_callback, offset);
        display_number_colorcallback(8 , 0, rainbow_color_callback, offset);
        display_number_colorcallback(12, 1, rainbow_color_callback, offset);
        flush_pixels();
        //set_pixel(offset % 17, offset / 17, 0x200000);
        //flush_pixels();
        //rainbow_chase(offset);
        offset += 1;
    }
}
