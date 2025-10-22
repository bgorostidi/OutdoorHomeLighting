#ifndef LEDS_H
#define LEDS_H

#include "esp_err.h"

/**
 * @brief List the LEDs types
 */
enum leds_type_n
{
    LED_TYPE_CONNECTIVITY = 0,
    LED_TYPE_CHARGE,

    LED_TYPE_MAX,
};

/**
 * @brief List the possible LEDs colors
 *
 */
enum leds_color_n
{
    LED_COLOR_OFF = 0,

    LED_COLOR_BLUE,
    LED_COLOR_GREEN,
    LED_COLOR_CYAN,
    LED_COLOR_RED,
    LED_COLOR_PURPLE,
    LED_COLOR_YELLOW,
    LED_COLOR_WHITE,

    LED_COLOR_MAX,
};

/**
 * @brief Initialize the LEDs driver
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t leds_init(void);

/**
 * @brief Set the color of a LED
 *
 * @param type       The type of the LED to set
 * @param color      The color of the LED to set
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t leds_set_color(enum leds_type_n type, enum leds_color_n color);

/**
 * @brief Set the color of a LED that will blink with an interval
 *
 * @param type       The type of the LED to set
 * @param color      The color of the LED to set
 * @param interval_ms   The interval in ms of the LED between blinks
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t leds_blink_color(enum leds_type_n type, enum leds_color_n color, uint32_t interval_ms);

/**
 * @brief Set the color of a LED that will hearthbeat
 *
 * @param type       The type of the LED to set
 * @param color      The color of the LED to set
 * @param interval_on_ms   The interval in ms of the LED is ON
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t leds_hearthbeat_color(enum leds_type_n type, enum leds_color_n color, uint32_t interval_on_ms);

/**
 * @brief Set the color of a LED that will blink with an interval
 *
 * @param type       The type of the LED to set
 * @param color      The color of the LED to set
 * @param interval_ms   The time in ms of the LED between LED to the lowest and LED to the highest
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t leds_breath_color(enum leds_type_n type, enum leds_color_n color, uint32_t interval_ms);

#endif // LEDS_H
