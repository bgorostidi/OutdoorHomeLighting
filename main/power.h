/**
 * @file power.h
 * @author Mehdi MIGAULT (mehdi.migault@4mod.fr)
 * @brief Power measurement interface declaration
 */

#ifndef POWER_H
#define POWER_H

#include "common.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef GPIO_ENABLE_ZEROCROSS_VOLTAGE_INT
#define GPIO_ENABLE_ZEROCROSS_VOLTAGE_INT false
#endif

#if GPIO_ENABLE_ZEROCROSS_VOLTAGE_INT
#define POWER_ZERO_GPIO_NUM GPIO_NUM_19
#endif

#define POWER_OCP_GPIO_NUM GPIO_NUM_35


/**
 * @brief Initilize the power measurement
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t power_init();

void power_relay_open(void);

void power_relay_close(void);

/**
 * @brief Enable the overcurrent detection on Hardware
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t enable_hardware_overcurrent_detection(void);

/**
 * @brief Disable the overcurrent detection on Hardware
 *
 * @retval ESP_OK if success
 * @retval A meaningfull esp_err_t otherwise
 */
esp_err_t disable_hardware_overcurrent_detection(void);

/**
 * @brief Get the plug current when overcurrent occured
 *
 * @retval The current when overcurrent occured
 */
uint16_t get_overcurrent_value(void);

/**
 * @brief Get the plug power current power
 *
 * @param current_power    Get current power
 */
void get_current_power(double *current_power);

/**
 * @brief Get the plug power mean of current charge
 *
 * @param mean_power    The mean power of current charge
 * @param charging_time    The charging time of current charge
 */
void get_power_mean(double *mean_power_end, uint32_t *charging_time_end);

/**
 * @brief Reset the power values
 *
 */
void reset_power_values(void);

#endif // POWER_H
