#include "rgb_led.h"

#include "cmsis_os2.h"
#include "spi.h"
#include "global.h"
#include "discrete_leds.h"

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
static RGBStatusLogic rgb1_status;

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
    rgb_status_logic_init(&rgb1_status, HAL_GetTick());
}

HAL_StatusTypeDef rgb_led_set_color(uint8_t led, uint8_t red, uint8_t green,
                                   uint8_t blue)
{
    if(led >= RGB_LED_COUNT) return HAL_ERROR;
    if(red != 0u || green != 0u || blue != 0u) {
        uint32_t now_ms = HAL_GetTick();
        if(battery_shutdown_mode_get() ==
           BATTERY_SHUTDOWN_BATTERY_PROTECTION) return HAL_OK;
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        uint8_t terminal = rgb_status_logic_final_display_complete(
            &rgb1_status, now_ms);
        __set_PRIMASK(primask);
        if(terminal) return HAL_OK;
    }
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
    rgb_status_logic_init(&rgb1_status, HAL_GetTick());
    /* RGB1 is red until an explicit host lifecycle declaration arrives. */
    colors[0][0] = RGB_STATUS_LEVEL;
    colors[0][1] = 0u;
    colors[0][2] = 0u;
    /* RGB2 keeps its existing controller-initializing indication. */
    colors[1][0] = 0u;
    colors[1][1] = 0u;
    colors[1][2] = RGB_STATUS_LEVEL;
    colors_dirty = 1u;
    (void)rgb_led_flush();
}

void rgb_led_status_mark_ready(void)
{
    status_ready = 1u;
}

void rgb_led_status_report_internal_fault(void)
{
    status_internal_fault = 1u;
}

uint8_t rgb_led_status_accept_host_payload(const uint8_t *payload,
                                           uint8_t length, uint32_t now_ms)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t battery_protection = battery_shutdown_mode_get() ==
        BATTERY_SHUTDOWN_BATTERY_PROTECTION;
    uint8_t accepted = rgb_status_logic_accept_protected(
        &rgb1_status, payload, length, now_ms, battery_protection);
    __set_PRIMASK(primask);
    return accepted;
}

void rgb_led_status_service(uint32_t now_ms)
{
    uint8_t led2_slots = 0u;
    uint8_t led3_slots = 0u;
    RGBStatusLogic rgb1_snapshot;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    rgb1_snapshot = rgb1_status;
    __set_PRIMASK(primask);

    BatteryShutdownMode battery_mode = battery_shutdown_mode_get();
    uint8_t protected = battery_mode == BATTERY_SHUTDOWN_BATTERY_PROTECTION;
    RGBStatusColor rgb1;
    RGBStatusColor rgb2;
    rgb_status_logic_render_rgb_pixels(&rgb1_snapshot, now_ms, status_ready,
        battery_shutdown_undervoltage_pending(),
        battery_shutdown_test_voltage_enabled(), status_internal_fault,
        protected, &rgb1, &rgb2);
    rgb_status_logic_render_discrete(&rgb1_snapshot, now_ms, protected,
        battery_shutdown_protection_started_get(), &led2_slots, &led3_slots);
    (void)rgb_led_set_color(0u, rgb1.red, rgb1.green, rgb1.blue);
    (void)rgb_led_set_color(1u, rgb2.red, rgb2.green, rgb2.blue);
    discrete_leds_set_slots(led2_slots, led3_slots);
    (void)rgb_led_flush();
}

#ifdef PD10_PD11_HOST_DIAGNOSTIC
void rgb_led_diagnostic_snapshot(uint32_t now_ms,
                                 RGBLedDiagnosticSnapshot *snapshot)
{
    if(snapshot == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    snapshot->host_state = rgb1_status.state;
    snapshot->host_seen = rgb1_status.host_seen;
    snapshot->final_latched = rgb1_status.final_latched;
    snapshot->final_complete = rgb_status_logic_final_display_complete(
        &rgb1_status, now_ms);
    snapshot->final_started_ms = rgb1_status.final_started_ms;
    snapshot->final_grace_ms = rgb1_status.final_grace_ms;
    __set_PRIMASK(primask);
}
#endif
