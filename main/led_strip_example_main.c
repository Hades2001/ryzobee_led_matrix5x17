/*
 * SPDX-FileCopyrightText: 2021-2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_sntp.h"
#include "nvs_flash.h"
#include "driver/rmt_tx.h"

#define RMT_LED_STRIP_RESOLUTION_HZ 10000000 // 10MHz resolution, 1 tick = 0.1us (led strip needs a high resolution)
#define RMT_LED_STRIP_GPIO_NUM      13

#define EXAMPLE_LED_NUMBERS         19*5

#define EXAMPLE_FRAME_DURATION_MS   20
#define TIME_ANIM_SIGMA             12.0f
#define TIME_ANIM_MIN_FACTOR        0.01f
#define EXAMPLE_ANGLE_INC_FRAME     0.02
#define EXAMPLE_ANGLE_INC_LED       0.3

#define EXAMPLE_WIFI_SSID           "CMCC-SORZ"
#define EXAMPLE_WIFI_PASSWORD       "666999..."
#define EXAMPLE_TIMEZONE            "CST-8"
#define EXAMPLE_NTP_SERVER          "ntp1.aliyun.com"

#define WIFI_MAXIMUM_RETRY          10

static const char *TAG = "example";

typedef enum {
    WIFI_STATUS_IDLE = 0,
    WIFI_STATUS_CONNECTING,
    WIFI_STATUS_CONNECTED,
    WIFI_STATUS_FAILED,
} wifi_status_t;

typedef enum {
    NTP_STATUS_IDLE = 0,
    NTP_STATUS_SYNCING,
    NTP_STATUS_SYNCED,
    NTP_STATUS_FAILED,
} ntp_status_t;

typedef struct {
    wifi_status_t wifi_status;
    ntp_status_t ntp_status;
} network_time_status_t;

static wifi_status_t s_wifi_status = WIFI_STATUS_IDLE;
static ntp_status_t s_ntp_status = NTP_STATUS_IDLE;
static int s_wifi_retry_num = 0;
static bool s_sntp_started = false;

static uint8_t led_strip_pixels[EXAMPLE_LED_NUMBERS * 3];

/* 5x4 digit font, each row packed into high 4 bits (bit7..bit4) */
static const uint8_t font_dictionary[17][5] = {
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
    /* a */ { 0x60, 0x50, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* b */ { 0x60, 0x50, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* c */ { 0x60, 0x50, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* d */ { 0x60, 0x50, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* e */ { 0x60, 0x50, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* f */ { 0x60, 0x50, 0x60, 0xA0, 0xC0 }, // 0 1 1 0 / 0 1 0 1 / 0 1 1 0 / 1 0 1 0 / 1 1 0 0
    /* : */ { 0x00, 0x20, 0x00, 0x40, 0x00 }, // 0 0 0 0 / 0 0 1 0 / 0 0 0 0 / 0 1 0 0 / 0 0 0 0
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

typedef struct color_rgb{
    uint8_t a; uint8_t r;uint8_t g;uint8_t b;
}color_rgb_t;
typedef struct color_hsv{
    uint16_t h;uint8_t s;uint8_t v;
}color_hsv_t;
typedef union led_color
{
    color_rgb_t rgb;
    color_hsv_t hsv;
}led_color_t;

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


static led_color_t canvas[19][5];
static led_color_t canvas_animation[19][5];

const int pixelmapping[5][19] = {
    { 00, 01, 02, 03, 04, 05, 06, 07,  8,  9, 10, 11, 12, 13, 14, 15, 16, 17, 18 }, 
    { 36, 35, 34, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 21, 20, 19, 93 }, 
    { 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55 }, 
    { 73, 72, 71, 70, 69, 68, 67, 66, 65, 64, 63, 62, 61, 60, 59, 58, 57, 56, 94 }, 
    { 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92 }
};

void set_pixel(int x, int y, uint32_t color){
    if (x > 18 || y > 4)  return;
    int temp = 0;
    //temp = ( x % 2 == 1 ) ? ((x * 5) + ( 4 - y )) : ((x * 5) + y);
    temp = pixelmapping[4 - y][18 - x];
    led_strip_pixels[temp * 3 + 2] = color & 0xFF;
    led_strip_pixels[temp * 3 + 0] = (color >> 8) & 0xFF;
    led_strip_pixels[temp * 3 + 1] = (color >> 16) & 0xFF;
}

void set_pixel_with_alpha(int x, int y, uint32_t color){
    if (x > 18 || y > 4)  return;   
    int temp = 0;
    //temp = ( x % 2 == 1 ) ? ((x * 5) + ( 4 - y )) : ((x * 5) + y);
    temp = pixelmapping[4 - y][18 - x];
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

void clear_pixel(){
    memset(led_strip_pixels, 0, EXAMPLE_LED_NUMBERS * 3);
}

void flush_pixels(){
    ESP_ERROR_CHECK(rmt_transmit(leds_info.led_chan, leds_info.simple_encoder, led_strip_pixels, sizeof(led_strip_pixels), &leds_info.tx_config));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(leds_info.led_chan, portMAX_DELAY));
}

void clear_canvas(led_color_t (*canvas)[5]){
    memset(canvas, 0, 19*5*sizeof(led_color_t));
}

void push_hsvcanvas2led_strip(led_color_t (*canvas)[5]){
    for (int y = 0; y < 5; y++) {
        for (int x = 0; x < 19; x++) {
            set_pixel(x, y, led_strip_hsv2rgb(canvas[x][y].hsv.h, canvas[x][y].hsv.s, canvas[x][y].hsv.v));
        }
    }
    flush_pixels();
}

typedef uint32_t (*color_callback_ptr)(uint8_t x, uint8_t y, uint32_t param);
typedef led_color_t (*canvas_callback_ptr)(uint8_t x, uint8_t y, uint32_t param);

void display_number(uint8_t x, uint8_t number, uint32_t color,uint32_t background_color,bool point_on,uint32_t point_color)
{
    if (number > 16) {
        return;
    }
    for (int row = 0; row < 5; row++) {
        uint8_t row_data = font_dictionary[number][row];
        for (int col = 0; col < 4; col++) {
            int px = x + col;
            if (px >= 19) {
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

void display_number_colorcallback(uint8_t x, uint8_t number, color_callback_ptr color_callback_ptr, uint32_t param){
    if (number > 16) {
        return;
    }
    for (int row = 0; row < 5; row++) {
        uint8_t row_data = font_dictionary[number][row];
        for (int col = 0; col < 4; col++) {
            int px = x + col;
            if (px >= 19) {
                continue;
            }
            if (row_data & (0x80 >> col)) {
                set_pixel(px, row, color_callback_ptr(px, row, param));
            }
        }
    }
}

void display_number_canvas_callback(led_color_t (*canvas)[5],uint8_t x, uint8_t number, canvas_callback_ptr canvas_callback_ptr, uint32_t param){
    if (number > 16) {
        return;
    }
    for (int row = 0; row < 5; row++) {
        uint8_t row_data = font_dictionary[number][row];
        for (int col = 0; col < 4; col++) {
            int px = x + col;
            if (px >= 19) {
                continue;
            }
            if (row_data & (0x80 >> col)) {
                canvas[px][row] = canvas_callback_ptr(px, row, param);
            }
        }
    }
}

void display_timeHHMM_canvas_callback(led_color_t (*canvas)[5],uint8_t hh, uint8_t mm, canvas_callback_ptr canvas_callback_ptr, uint32_t param){
    display_number_canvas_callback(canvas, 1 , hh/10, canvas_callback_ptr, param);
    display_number_canvas_callback(canvas, 5 , hh%10, canvas_callback_ptr, param);
    display_number_canvas_callback(canvas, 11, mm/10, canvas_callback_ptr, param);
    display_number_canvas_callback(canvas, 15, mm%10, canvas_callback_ptr, param);
}

void display_timeHHMM_colorcallback(uint8_t hh, uint8_t mm, color_callback_ptr color_callback_ptr, uint32_t param){
    display_number_colorcallback(1 , hh/10, color_callback_ptr, param);
    display_number_colorcallback(5 , hh%10, color_callback_ptr, param);
    //display_number_colorcallback(8 , 16,    color_callback_ptr, param);
    display_number_colorcallback(11, mm/10, color_callback_ptr, param);
    display_number_colorcallback(15, mm%10, color_callback_ptr, param);
}

float wave_func(float x, float T)
{
    float u = fmod(x, T);
    if (u < 0) u += T;

    float rise_T = 9.0f * T / 10.0f;
    float fall_T = 1.0f * T / 10.0f;

    if (u < rise_T) {
        return 1.0f - cosf(M_PI * u / rise_T);
    } else {
        return 1.0f + cosf(M_PI * (u - rise_T) / fall_T);
    }
}

float wave_func_signal(float x, float T)
{
    if(x < 0 || x > T) return 0;

    float u = fmod(x, T);
    if (u < 0) u += T;

    float rise_T = 9.0f * T / 10.0f;
    float fall_T = 1.0f * T / 10.0f;

    if (u < rise_T) {
        return 1.0f - cosf(M_PI * u / rise_T);
    } else {
        return 1.0f + cosf(M_PI * (u - rise_T) / fall_T);
    }
}

void wave_animation(int offset){
    for(int i = 0; i < 19; i++){
        for(int j = 0; j < 5; j++){
            canvas[i][j].hsv.h = (18-i) * 5 + j*2;
            canvas[i][j].hsv.s = 100;
            canvas[i][j].hsv.v = wave_func_signal(i+offset, 50) * 20;
        }
    }
    push_hsvcanvas2led_strip(canvas);
}

led_color_t rainbow_canvas_callback(uint8_t x, uint8_t y, uint32_t param){
    return (led_color_t){
        .hsv = {
            .h = (18-x) * 2 + y + param/3,
            .s = 100,
            .v = (param < 20) ? param : 20,
        }
    };
}

led_color_t rainbow_canvas_callback_point(uint8_t x, uint8_t y, uint32_t param){
    return (led_color_t){
        .hsv = {
            .h = (18-x) * 2 + y + param/3,
            .s = 100,
            .v = sinf(((18-x)+param)*2*M_PI/100) * 10 + 10,
        }
    };
}

network_time_status_t network_time_get_status(void)
{
    network_time_status_t status = {
        .wifi_status = s_wifi_status,
        .ntp_status = s_ntp_status,
    };
    return status;
}

static void sntp_sync_notification_cb(struct timeval *tv)
{
    (void)tv;
    s_ntp_status = NTP_STATUS_SYNCED;
    time_t now;
    struct tm timeinfo;
    time(&now);
    localtime_r(&now, &timeinfo);
    ESP_LOGI(TAG, "NTP synced: %s", asctime(&timeinfo));
}

static void start_sntp(void)
{
    if (s_sntp_started) {
        s_ntp_status = NTP_STATUS_SYNCING;
        return;
    }

    setenv("TZ", EXAMPLE_TIMEZONE, 1);
    tzset();

    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, EXAMPLE_NTP_SERVER);
    esp_sntp_set_time_sync_notification_cb(sntp_sync_notification_cb);
    esp_sntp_init();

    s_sntp_started = true;
    s_ntp_status = NTP_STATUS_SYNCING;
    ESP_LOGI(TAG, "NTP sync started");
}

static void stop_sntp(void)
{
    if (!s_sntp_started) {
        return;
    }
    esp_sntp_stop();
    s_sntp_started = false;
    s_ntp_status = NTP_STATUS_IDLE;
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        s_wifi_status = WIFI_STATUS_CONNECTING;
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        stop_sntp();
        if (s_wifi_retry_num < WIFI_MAXIMUM_RETRY) {
            s_wifi_status = WIFI_STATUS_CONNECTING;
            esp_wifi_connect();
            s_wifi_retry_num++;
            ESP_LOGI(TAG, "Retry connect to WiFi (%d/%d)", s_wifi_retry_num, WIFI_MAXIMUM_RETRY);
        } else {
            s_wifi_status = WIFI_STATUS_FAILED;
            ESP_LOGE(TAG, "Failed to connect to WiFi after %d retries", WIFI_MAXIMUM_RETRY);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_wifi_retry_num = 0;
        s_wifi_status = WIFI_STATUS_CONNECTED;
        start_sntp();
    }
}

static void wifi_init_sta(void)
{
    s_wifi_status = WIFI_STATUS_CONNECTING;
    s_ntp_status = NTP_STATUS_IDLE;
    s_wifi_retry_num = 0;

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        &instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = EXAMPLE_WIFI_SSID,
            .password = EXAMPLE_WIFI_PASSWORD,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "WiFi init done, connecting to SSID: %s", EXAMPLE_WIFI_SSID);
}

static void get_local_time(uint8_t *hour, uint8_t *minute,uint8_t *second)
{
    time_t now;
    struct tm timeinfo;

    time(&now);
    localtime_r(&now, &timeinfo);
    *hour = (uint8_t)timeinfo.tm_hour;
    *minute = (uint8_t)timeinfo.tm_min;
    *second = (uint8_t)timeinfo.tm_sec;
}

static float time_anim_gaussian_factor(float pos, float param)
{
    float diff = pos - param;
    float g = expf(-(diff * diff) / (2.0f * TIME_ANIM_SIGMA * TIME_ANIM_SIGMA));
    return 1.0f - (1.0f - TIME_ANIM_MIN_FACTOR) * g;
}

static void display_time_animation(led_color_t (*canvas)[5], led_color_t (*canvas_animation)[5], uint32_t param)
{
    for (int i = 0; i < 19; i++) {
        for (int j = 0; j < 5; j++) {
            if (canvas[i][j].hsv.v == 0) {
                continue;
            }
            if((((float)param - TIME_ANIM_SIGMA * 4 ) >= 0) && (((float)param - TIME_ANIM_SIGMA * 4 ) < 19)){
                if( i > ((float)param - TIME_ANIM_SIGMA * 4 )){
                    canvas[i][j].hsv = canvas_animation[i][j].hsv;
                }
            }
            uint8_t base_v = canvas[i][j].hsv.v;
            float factor = time_anim_gaussian_factor(i, (float)param - TIME_ANIM_SIGMA * 4);
            canvas[i][j].hsv.v = (uint8_t)(base_v * factor);
        }
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "Create RMT TX channel");
    led_init(&leds_info);

    wifi_init_sta();

    uint32_t offset = 0;
    network_time_status_t status = network_time_get_status();
    while ((status.wifi_status != WIFI_STATUS_CONNECTED) || (status.ntp_status != NTP_STATUS_SYNCED)) {
        vTaskDelay(pdMS_TO_TICKS(200));
        for(int i = 0; i < 80; i++){
            wave_animation(50-i);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        status = network_time_get_status();
    }

    clear_pixel();
    flush_pixels();

    uint8_t hour,minute,second = 0,second_old = 0;
    int frame_count = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(EXAMPLE_FRAME_DURATION_MS));
        status = network_time_get_status();
        if (status.ntp_status == NTP_STATUS_SYNCED) {
            get_local_time(&hour, &minute, &second);
        }
        if( second != second_old ){
            if( second == 59 ){
                ESP_LOGI(TAG, "Second changed to 59");
                frame_count = 0;
                memcpy(canvas_animation, canvas, sizeof(canvas));
            }
            second_old = second;
        }

        clear_canvas(canvas);
        display_timeHHMM_canvas_callback(canvas, hour, minute, rainbow_canvas_callback, offset);
        display_number_canvas_callback(canvas, 8 , 16,rainbow_canvas_callback_point, offset);

        if(frame_count < (int)(TIME_ANIM_SIGMA * 10)){
            display_time_animation(canvas, canvas_animation, frame_count);
            frame_count++;
        }

        push_hsvcanvas2led_strip(canvas);
        offset += 1;
    }
}
