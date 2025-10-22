/**
 * @file power.c
 * @author Mehdi MIGAULT (mehdi.migault@4mod.fr)
 * @brief Power measurement interface implementation
 *
 * Vref = 1.218V
 * R1 = 510 Ohm = 0.51 KOhm
 * R2 = (5 * 390000 Ohm) = 1950 KOhm
 * RL = 0.001 Ohm = 1 mOhm
 */

#include "power.h"

#define LOG_LOCAL_LEVEL ESP_LOG_INFO
#include "esp_log.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"

#include "esp_event.h"
#include "esp_timer.h"

#include "leds.h"
#include "events.h"


#define TAG "POWER_CONTROLLER"

#define RELAY_PIN GPIO_NUM_27
#define POWER_UART_NUM UART_NUM_2
#define POWER_UART_TX_GPIO_NUM GPIO_NUM_4
#define POWER_UART_RX_GPIO_NUM GPIO_NUM_5
#define POWER_UART_BUFF_SIZE (UART_FIFO_LEN + 1)
#define POWER_UART_DEFAULT_TIMEOUT_MS 50

#define BL0942_CMD_RD 0x58
#define BL0942_CMD_WR 0xA8
#define BL0942_MAX_REG_SIZE 3
#define NB_DATA_CHARGE_CAUSE 10
#define OVERCURRENT_FAST_THRESHOLD_MA 18500
#define OVERCURRENT_SLOW_THRESHOLD_MA 17500
#define OVERCURRENT_TIME_MAX_MS 120000

#define REMOTE_CONTROL_TYPE_SWITCH          0x04C1
#define REMOTE_CONTROL_TYPE_PUSH_BUTTON     0x04CC
#define REMOTE_CONTROL_TYPE_MOTION_SENSOR   0x0541




ESP_EVENT_DEFINE_BASE(REMOTE_CONTROL_EVENTS);

// clang-format off
enum register_n {
    REG_I_WAVE          = 0x01,
    REG_V_WAVE          = 0x02,
    REG_I_RMS           = 0x03,
    REG_V_RMS           = 0x04,
    REG_I_FAST_RMS      = 0x05,
    REG_WATT            = 0x06,
    REG_CF_CNT          = 0x07,
    REG_FREQ            = 0x08,
    REG_STATUS          = 0x09,

    REG_I_RMSOS         = 0x12,
    REG_WA_CREEP        = 0x14,
    REG_I_FAST_RMS_TH   = 0x15,
    REG_I_FAST_RMS_CYC  = 0x16,
    REG_FREQ_CYC        = 0x17,
    REG_OT_FUNX         = 0x18,
    REG_MODE            = 0x19,
    REG_GAIN_CR         = 0x1A,
    REG_SOFT_RESET      = 0x1C,
    REG_USR_WRPROT      = 0x1D,
};
// clang-format on

static double power_mean = 0;
static uint32_t charging_time = 0;
static uint32_t current_power_sent = 0;
static uint32_t last_power = 0;


static uint16_t last_i_values[NB_DATA_CHARGE_CAUSE];

static uint16_t current_remote_control_type = 0;
static esp_timer_handle_t lighting_timeout_timer;


///////////////////
// Event Handler //
///////////////////
static void remote_control_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    switch (event_id) {
        case REMOTE_CONTROL_EVENT_CONNECTED:
            current_remote_control_type = *(uint16_t *)event_data;

            switch(current_remote_control_type){
                case REMOTE_CONTROL_TYPE_SWITCH:
                    ESP_LOGI(TAG, "Wall Switch connected");
                    ESP_ERROR_CHECK(leds_set_color(LED_TYPE_CHARGE, LED_COLOR_YELLOW));
                    power_relay_close();
                    break;
                case REMOTE_CONTROL_TYPE_PUSH_BUTTON:
                    ESP_LOGI(TAG, "Push Button connected");
                    if(esp_timer_is_active(lighting_timeout_timer)){
                        esp_timer_stop(lighting_timeout_timer);
                    }
                    esp_timer_start_once(lighting_timeout_timer, ((uint64_t)CONFIG_OHL_TIMEOUT_PUSHBUTTON * 60ULL * 1000ULL * 1000ULL));
                    ESP_ERROR_CHECK(leds_blink_color(LED_TYPE_CHARGE, LED_COLOR_YELLOW, 500));
                    power_relay_close();
                    break;
                case REMOTE_CONTROL_TYPE_MOTION_SENSOR:
                    ESP_LOGI(TAG, "Motion Sensor connected");
                    if(esp_timer_is_active(lighting_timeout_timer) == false){
                        esp_timer_start_once(lighting_timeout_timer, ((uint64_t)CONFIG_OHL_TIMEOUT_MOTIONSENSOR * 60ULL * 1000ULL * 1000ULL));
                        ESP_ERROR_CHECK(leds_blink_color(LED_TYPE_CHARGE, LED_COLOR_YELLOW, 500));
                        power_relay_close();
                    }       
                    break;
                default:
                    ESP_LOGI(TAG, "Unknown device connected");
                    break;
            }
            break;

        case REMOTE_CONTROL_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "REMOTE_CONTROL_EVENT_DISCONNECTED");
            if(current_remote_control_type == REMOTE_CONTROL_TYPE_SWITCH)
            {
                ESP_LOGI(TAG, "Turn OFF the Outdoor Lighting");
                current_remote_control_type = 0;
                ESP_ERROR_CHECK(leds_set_color(LED_TYPE_CHARGE, LED_COLOR_OFF));
                power_relay_open();
            }
            break;

        default:
            break;
    }
  
    return;
}


////////////////////
// Timer Handler //
////////////////////

static void lighting_timeout_timer_callback(void *arg)
{
    ESP_LOGI(TAG, "Turn OFF the Outdoor Lighting");
    current_remote_control_type = 0;
    ESP_ERROR_CHECK(leds_set_color(LED_TYPE_CHARGE, LED_COLOR_OFF));
    power_relay_open();
}


////////////////////////
// Internal Functions //
////////////////////////

/**
 * @brief Compute the I_FAST_RMS_TH register value for a given current in mA
 *
 * @param[in] mamax Current in mA
 *
 * @return The I_FAST_RMS_TH register value for the given mamax
 */
static inline uint16_t compute_I_FAST_RMS_TH_value(double mamax)
{
    // REG_I_FAST_RMS_TH = (305978 * 0.363 * Amax) / (Vref * 256) = 356.2 * Amax

    return (uint16_t)(0.35621284251847290640394088669951 * mamax);
}

/** Relay **/

/**
 * @brief Open the charge relay
 */
void power_relay_open(void)
{
    gpio_set_level(RELAY_PIN, false);
}

/**
 * @brief Close the charge relay
 */
void power_relay_close(void)
{
    gpio_set_level(RELAY_PIN, true);
}

/** Energy meter **/
static esp_err_t power_uart_send(const uint8_t *data, size_t len)
{
    while (len > 0)
    {
        int nb_written = uart_write_bytes(POWER_UART_NUM, (const char *)data, MIN(len, POWER_UART_BUFF_SIZE));
        if (nb_written < 0)
        {
            return ESP_FAIL;
        }

        ESP_LOGD(TAG, "TX %d:", nb_written);
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, data, nb_written, ESP_LOG_DEBUG);

        len -= nb_written;
        data += nb_written;
    }

    return ESP_OK;
}

static esp_err_t power_write_register(enum register_n reg, const uint8_t *data, uint8_t len)
{
    if ((len <= 0) || (len > BL0942_MAX_REG_SIZE))
    {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t buff[BL0942_MAX_REG_SIZE + 3] = {
        [0] = BL0942_CMD_WR,
        [1] = (uint8_t)reg,
    };

    uint8_t chksm = (buff[0] + buff[1]);

    for (uint8_t i = 0; i < len; i++)
    {
        buff[i + 2] = data[i];
        chksm += data[i];
    }

    buff[sizeof(buff) - 1] = (~chksm);

    return power_uart_send(buff, sizeof(buff));
}

static esp_err_t power_write_register_value(enum register_n reg, uint32_t value, uint8_t bits_nb)
{
    if ((bits_nb <= 0) || (bits_nb > (BL0942_MAX_REG_SIZE * 8)))
    {
        return ESP_ERR_INVALID_SIZE;
    }

    value &= ((1 << bits_nb) - 1);

    uint8_t buff[BL0942_MAX_REG_SIZE] = {
        [0] = value,
        [1] = (value >> 8),
        [2] = (value >> 16),
    };

    return power_write_register(reg, buff, sizeof(buff));
}

/**
 * Should be called from UART task only
 */
static esp_err_t power_read_register(const enum register_n reg, uint32_t *const val, const uint32_t timeout_ms)
{
    if (val == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t tx_buff[] = {BL0942_CMD_RD, reg};
    uint8_t rx_buff[BL0942_MAX_REG_SIZE + 1];

    // Make sure RX fifo is empty (so that we won't mistakes old data for the answer)
    esp_err_t ret = uart_flush_input(POWER_UART_NUM);
    if (ret != ESP_OK)
    {
        return ret;
    }

    // Send read command
    if (uart_write_bytes(POWER_UART_NUM, (const char *)tx_buff, sizeof(tx_buff)) != sizeof(tx_buff))
    {
        return ESP_FAIL;
    }

    ret = uart_wait_tx_done(POWER_UART_NUM, pdMS_TO_TICKS(POWER_UART_DEFAULT_TIMEOUT_MS));
    if (ret != ESP_OK)
    {
        return ret;
    }

    // Read response
    {
        int total_read = 0;
        while (total_read < sizeof(rx_buff))
        {
            int nb_read = uart_read_bytes(POWER_UART_NUM, (rx_buff + total_read), (sizeof(rx_buff) - total_read), pdMS_TO_TICKS(timeout_ms));
            if (nb_read <= 0)
            {
                ESP_LOGW(TAG, "No response");
                return ESP_FAIL;
            }

            //ESP_LOGD(TAG, "RX %d:", nb_read);
            //ESP_LOG_BUFFER_HEX_LEVEL(TAG, (rx_buff + total_read), nb_read, ESP_LOG_DEBUG);

            total_read += nb_read;
        }

        // Check length
        if (total_read < sizeof(rx_buff))
        {
            ESP_LOGW(TAG, "%s:%d Too short %d", __func__, __LINE__, total_read);
            return ESP_ERR_INVALID_SIZE;
        }
        else if (total_read > sizeof(rx_buff))
        {
            ESP_LOGW(TAG, "%s:%d Too long %d", __func__, __LINE__, total_read);
            return ESP_ERR_INVALID_SIZE;
        }
    };

    // Verify checksum
    {
        uint8_t chksm = 0;
        for (uint8_t i = 0; i < sizeof(tx_buff); i++)
        {
            chksm += tx_buff[i];
        }
        for (uint8_t i = 0; i < (sizeof(rx_buff) - 1); i++)
        {
            chksm += rx_buff[i];
        }
        chksm = (~chksm);

        if (chksm != (rx_buff[sizeof(rx_buff) - 1]))
        {
            ESP_LOGW(TAG, "%s:%d Invalid CRC (0x%02X != 0x%02X)", __func__, __LINE__, chksm, (rx_buff[sizeof(rx_buff) - 1]));
            return ESP_ERR_INVALID_CRC;
        }
    };

    // Format register value
    (*val) = ((rx_buff[2] << 16) + (rx_buff[1] << 8) + rx_buff[0]);

    return ESP_OK;
}

static inline double power_convert_watt(uint32_t watt_reg)
{
    // Convert to signed (bit 23 indicates sign)
    int32_t s_watt_reg = (watt_reg | ((watt_reg & (1 << 23)) ? (((uint32_t)-1) << 23) : 0));

    // Watt = ((s_watt_reg * (Vref * Vref) * (R1 + R2)) / (3537 * RL * R1 * 1000))
    // Vref in V
    // R1 and R2 in Kohm
    // RL in mOhm

    return (s_watt_reg * 0.00160412246849274060769345906301);
}

static inline double power_convert_i_rms(uint32_t i_rms_reg)
{
    // Irms = ((i_rms_reg * Vref) / (305978 * RL))
    // Vref in V
    // RL in mOhm

    return (i_rms_reg * 3.9806783494238147840694429011236e-6);
}

static inline double power_convert_v_rms(uint32_t v_rms_reg)
{
    // Vrms = ((v_rms_reg * Vref * (R1 + R2)) / (73989 * R1 * 1000))
    // Vref in V
    // R1 and R2 in Kohm

    return (v_rms_reg * 6.2959045581497408597303414736531e-5);
}


/**
 * Enable the overcurrent detection on Hardware
 */
esp_err_t enable_hardware_overcurrent_detection(void)
{
    return power_write_register_value(REG_OT_FUNX, 0x24 | ((0b10 << 4) | (0b01 << 0)), 16);
}

/**
 * Disable the overcurrent detection on Hardware
 */
esp_err_t disable_hardware_overcurrent_detection(void)
{
    // Configure CF1 as overpower alarm and ZX as Voltage Zero Cross alarm
    return power_write_register_value(REG_OT_FUNX, 0x24, 16);
}

esp_err_t power_init(void)
{
    esp_log_level_set(TAG, ESP_LOG_DEBUG);

    // Initialize RELAY output
    {

        gpio_reset_pin(RELAY_PIN);
        /* Set the GPIO as a push/pull output */
        gpio_set_direction(RELAY_PIN, GPIO_MODE_OUTPUT);

        power_relay_close();
        vTaskDelay(K_SECONDS(5));
        power_relay_open();
    };

    ESP_ERROR_CHECK(uart_driver_install(POWER_UART_NUM, POWER_UART_BUFF_SIZE, POWER_UART_BUFF_SIZE, 0, NULL, 0));

    {
        uart_config_t power_uart_config = {
            .baud_rate = 9600,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_APB,
        };

        ESP_ERROR_CHECK(uart_param_config(POWER_UART_NUM, &power_uart_config));
    };

    ESP_ERROR_CHECK(uart_set_pin(POWER_UART_NUM, POWER_UART_TX_GPIO_NUM, POWER_UART_RX_GPIO_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // Enable WR access (valid until reset)
    ESP_ERROR_CHECK(power_write_register_value(REG_USR_WRPROT, 0x55, 8));
    vTaskDelay(pdMS_TO_TICKS(250));

    // Soft reset
    ESP_ERROR_CHECK(power_write_register_value(REG_SOFT_RESET, 0x5A5A5A, 24));
    vTaskDelay(pdMS_TO_TICKS(250));

    // Enable WR access (valid until reset)
    ESP_ERROR_CHECK(power_write_register_value(REG_USR_WRPROT, 0x55, 8));
    vTaskDelay(pdMS_TO_TICKS(250));

    // Configure the I_FAST_RMS_TH for overcurrent interrupt
    ESP_ERROR_CHECK(power_write_register_value(REG_I_FAST_RMS_TH, compute_I_FAST_RMS_TH_value(OVERCURRENT_FAST_THRESHOLD_MA), 16));
    vTaskDelay(pdMS_TO_TICKS(250));

    ESP_ERROR_CHECK(disable_hardware_overcurrent_detection());

    ESP_ERROR_CHECK(esp_event_handler_register(REMOTE_CONTROL_EVENTS, ESP_EVENT_ANY_ID, &remote_control_event_handler, NULL));

    const esp_timer_create_args_t lighting_timeout_timer_args = {
        .callback = lighting_timeout_timer_callback,
        .arg = (void *)&lighting_timeout_timer,
        .name = "lighting-timeout",
    };
    ESP_ERROR_CHECK(esp_timer_create(&lighting_timeout_timer_args, &lighting_timeout_timer));

    return ESP_OK;
}

void reset_i_values(void)
{
    for (uint8_t i = 0; i < NB_DATA_CHARGE_CAUSE; i++)
    {
        last_i_values[i] = 0;
    }
}

void update_i_values(uint16_t ma)
{
    for (uint8_t i = 1; i < NB_DATA_CHARGE_CAUSE; i++)
    {
        last_i_values[i] = last_i_values[i - 1];
    }
    last_i_values[0] = ma;
}

void get_current_power(double *current_power)
{
    *current_power = (double)current_power_sent;
}


void get_power_mean(double *mean_power_end, uint32_t *charging_time_end)
{
    *mean_power_end = (double)power_mean;
    *charging_time_end = charging_time;
}

void reset_power_values(void)
{
    power_mean = 0;
    charging_time = 0;
}

