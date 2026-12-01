#include "rgb_led.h"

#include "cmsis_os2.h"
#include "spi.h"
#include "global.h"

#include <string.h>

#define RGB_LED_COUNT 2u
#define RGB_BITS_PER_LED 24u
#define RGB_SPI_BITS_PER_DATA_BIT 3u
#define RGB_DATA_BYTES ((RGB_LED_COUNT * RGB_BITS_PER_LED * RGB_SPI_BITS_PER_DATA_BIT) / 8u)

/* SPI1 runs at 84 MHz / 32 = 2.625 MHz. 120 zero bytes hold the line low
 * for about 366 us, before and after pixel data. The leading reset guarantees
 * a clean first frame even if RGB_DAT was not low during MCU startup. */
#define RGB_RESET_BYTES 120u
#define RGB_TX_BYTES (RGB_RESET_BYTES + RGB_DATA_BYTES + RGB_RESET_BYTES)
#define RGB_TEST_LEVEL 8u /* Approximately 3% of full scale. */
#define RGB_STATUS_LEVEL 8u /* Approximately 3% of full scale. */

#define RGB_SYMBOL_ZERO 0x4u /* 100: 0.381 us high, 0.762 us low */
#define RGB_SYMBOL_ONE  0x6u /* 110: 0.762 us high, 0.381 us low */

static uint8_t tx_buffer[RGB_TX_BYTES];
static uint8_t colors[RGB_LED_COUNT][3]; /* Stored as R, G, B. */
static uint8_t last_tx_colors[RGB_LED_COUNT][3];
static uint8_t have_transmitted;
static uint8_t colors_dirty;
static uint8_t status_ready;
static volatile uint8_t status_internal_fault;
static volatile uint8_t host_color_pending;
static volatile uint8_t pending_host_rgb[3];

static void append_symbol(uint16_t *bit_index, uint8_t symbol)
{
    for(int8_t bit = 2; bit >= 0; --bit) {
        if(symbol & (uint8_t)(1u << bit)) {
            uint16_t byte_index = (uint16_t)(RGB_RESET_BYTES + (*bit_index / 8u));
            uint8_t bit_in_byte = (uint8_t)(7u - (*bit_index % 8u));
            tx_buffer[byte_index] |= (uint8_t)(1u << bit_in_byte);
        }
        ++(*bit_index);
    }
}

static void encode_frame(void)
{
    uint16_t bit_index = 0u;
    memset(tx_buffer, 0, sizeof(tx_buffer));
    for(uint8_t led = 0u; led < RGB_LED_COUNT; ++led) {
        /* WS2812B wire order is GRB, with each channel sent MSB first. */
        const uint8_t grb[3] = {colors[led][1], colors[led][0], colors[led][2]};
        for(uint8_t channel = 0u; channel < 3u; ++channel) {
            for(int8_t bit = 7; bit >= 0; --bit) {
                uint8_t symbol = (grb[channel] & (uint8_t)(1u << bit)) ?
                    RGB_SYMBOL_ONE : RGB_SYMBOL_ZERO;
                append_symbol(&bit_index, symbol);
            }
        }
    }
}

void rgb_led_init(void)
{
    memset(colors, 0, sizeof(colors));
    memset(last_tx_colors, 0, sizeof(last_tx_colors));
    memset(tx_buffer, 0, sizeof(tx_buffer));
    have_transmitted = 0u;
    colors_dirty = 1u;
    host_color_pending = 0u;
}

HAL_StatusTypeDef rgb_led_set_color(uint8_t led, uint8_t red, uint8_t green,
                                   uint8_t blue)
{
    if(led >= RGB_LED_COUNT) return HAL_ERROR;
    if(colors[led][0] == red && colors[led][1] == green &&
       colors[led][2] == blue) return rgb_led_flush();
    colors[led][0] = red;
    colors[led][1] = green;
    colors[led][2] = blue;
    colors_dirty = 1u;
    return rgb_led_flush();
}

HAL_StatusTypeDef rgb_led_flush(void)
{
    if(!colors_dirty) return HAL_OK;
    if(HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY) return HAL_BUSY;
    if(have_transmitted && memcmp(colors, last_tx_colors, sizeof(colors)) == 0) {
        colors_dirty = 0u;
        return HAL_OK;
    }

    encode_frame();
    HAL_StatusTypeDef result = HAL_SPI_Transmit_DMA(&hspi1, tx_buffer,
                                                     (uint16_t)sizeof(tx_buffer));
    if(result == HAL_OK) {
        have_transmitted = 1u;
        memcpy(last_tx_colors, colors, sizeof(last_tx_colors));
        colors_dirty = 0u;
    }
    return result;
}

HAL_StatusTypeDef rgb_led_wait_for_transfer(uint32_t timeout_ms)
{
    uint32_t started = HAL_GetTick();
    while(HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY) {
        if((uint32_t)(HAL_GetTick() - started) >= timeout_ms) return HAL_TIMEOUT;
        osDelay(1u);
    }
    return HAL_OK;
}

static void set_and_wait(uint8_t led, uint8_t red, uint8_t green, uint8_t blue)
{
    if(rgb_led_set_color(led, red, green, blue) != HAL_OK ||
       rgb_led_wait_for_transfer(20u) != HAL_OK) {
        Error_Handler();
    }
}

static void hold_color(uint32_t duration_ms)
{
    osDelay(duration_ms);
}

static void identify_led(uint32_t chirps)
{
    /* Use the existing buzzer task and allow its 30 ms timer to finish the chirps. */
    if(buzzer_didi(buzzers[0], 2000u, 100u, 100u, chirps) != 0) {
        Error_Handler();
    }
    osDelay(chirps * 210u + 100u);
}

void rgb_led_hardware_test_once(void)
{
    static const uint8_t primary[3][3] = {
        {RGB_TEST_LEVEL, 0u, 0u}, /* dim red */
        {0u, RGB_TEST_LEVEL, 0u}, /* dim green */
        {0u, 0u, RGB_TEST_LEVEL}, /* dim blue */
    };

    /* Both LEDs off, then exercise RGB2 (the second pixel) first. */
    set_and_wait(0u, 0u, 0u, 0u);
    set_and_wait(1u, 0u, 0u, 0u);
    hold_color(1000u);
    identify_led(2u);
    for(uint8_t color = 0u; color < 3u; ++color) {
        set_and_wait(1u, primary[color][0], primary[color][1], primary[color][2]);
        hold_color(700u);
    }

    /* Blank RGB2, then identify and exercise RGB1 (the first pixel). */
    set_and_wait(1u, 0u, 0u, 0u);
    identify_led(1u);
    for(uint8_t color = 0u; color < 3u; ++color) {
        set_and_wait(0u, primary[color][0], primary[color][1], primary[color][2]);
        hold_color(700u);
    }

    /* Final blanking is silent. */
    set_and_wait(0u, 0u, 0u, 0u);
    set_and_wait(1u, 0u, 0u, 0u);
}

void rgb_led_status_start(void)
{
    status_ready = 0u;
    status_internal_fault = 0u;
    /* RGB1 stays black; RGB2 is blue until application initialization ends. */
    (void)rgb_led_set_color(1u, 0u, 0u, RGB_STATUS_LEVEL);
}

void rgb_led_status_mark_ready(void)
{
    status_ready = 1u;
}

void rgb_led_status_report_internal_fault(void)
{
    status_internal_fault = 1u;
}

void rgb_led_status_set_host_color(uint8_t red, uint8_t green, uint8_t blue)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pending_host_rgb[0] = red;
    pending_host_rgb[1] = green;
    pending_host_rgb[2] = blue;
    host_color_pending = 1u;
    __set_PRIMASK(primask);
}

void rgb_led_status_service(uint32_t now_ms)
{
    uint8_t red = 0u;
    uint8_t green = 0u;
    uint8_t blue = 0u;
    uint8_t host_rgb[3];
    uint8_t apply_host_color = 0u;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if(host_color_pending) {
        host_rgb[0] = pending_host_rgb[0];
        host_rgb[1] = pending_host_rgb[1];
        host_rgb[2] = pending_host_rgb[2];
        host_color_pending = 0u;
        apply_host_color = 1u;
    }
    __set_PRIMASK(primask);

    if(apply_host_color) {
        (void)rgb_led_set_color(0u, host_rgb[0], host_rgb[1], host_rgb[2]);
    }
    BatteryShutdownMode battery_mode = battery_shutdown_mode_get();

    if(battery_mode == BATTERY_SHUTDOWN_BATTERY_PROTECTION) {
        red = RGB_STATUS_LEVEL;
    } else if(status_internal_fault) {
        if((now_ms % 500u) < 250u) red = RGB_STATUS_LEVEL;
    } else if(battery_shutdown_test_voltage_enabled()) {
        /* A short blue pulse once per second marks diagnostic injection. */
        if((now_ms % 1000u) < 100u) blue = RGB_STATUS_LEVEL;
    } else if(battery_shutdown_undervoltage_pending()) {
        red = RGB_STATUS_LEVEL;
        green = 3u;
    } else if(!status_ready) {
        blue = RGB_STATUS_LEVEL;
    } else {
        green = RGB_STATUS_LEVEL;
    }

    /* Status owns RGB2 only. The RGB1 pixel remains off for future host control. */
    (void)rgb_led_set_color(1u, red, green, blue);
    (void)rgb_led_flush();
}
