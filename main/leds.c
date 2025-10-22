#include "leds.h"
#include "esp_timer.h"
#include "common.h"

// TODO Should use fade features of LEDC driver
//TODO should we add a mutex

#define LOG_LOCAL_LEVEL ESP_LOG_DEBUG
#include "esp_log.h"

#include "driver/ledc.h"

#include "freertos/FreeRTOS.h"

#define LEDS_TAG "LEDS"
#define LEDS_OVERRIDE_JTAG 1
#define LEDS_SEGMENT_NB 3
#define HEARTHBEAT_PERIOD 2000

// clang-format off
static const uint8_t gamma8[256] = {
    0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
    0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   1,   1,   1,   1,
    1,   1,   1,   1,   1,   1,   1,   1,   1,   2,   2,   2,   2,   2,   2,   2,
    2,   3,   3,   3,   3,   3,   3,   3,   4,   4,   4,   4,   4,   5,   5,   5,
    5,   6,   6,   6,   6,   7,   7,   7,   7,   8,   8,   8,   9,   9,   9,  10,
   10,  10,  11,  11,  11,  12,  12,  13,  13,  13,  14,  14,  15,  15,  16,  16,
   17,  17,  18,  18,  19,  19,  20,  20,  21,  21,  22,  22,  23,  24,  24,  25,
   25,  26,  27,  27,  28,  29,  29,  30,  31,  32,  32,  33,  34,  35,  35,  36,
   37,  38,  39,  39,  40,  41,  42,  43,  44,  45,  46,  47,  48,  49,  50,  50,
   51,  52,  54,  55,  56,  57,  58,  59,  60,  61,  62,  63,  64,  66,  67,  68,
   69,  70,  72,  73,  74,  75,  77,  78,  79,  81,  82,  83,  85,  86,  87,  89,
   90,  92,  93,  95,  96,  98,  99, 101, 102, 104, 105, 107, 109, 110, 112, 114,
  115, 117, 119, 120, 122, 124, 126, 127, 129, 131, 133, 135, 137, 138, 140, 142,
  144, 146, 148, 150, 152, 154, 156, 158, 160, 162, 164, 167, 169, 171, 173, 175,
  177, 180, 182, 184, 186, 189, 191, 193, 196, 198, 200, 203, 205, 208, 210, 213,
  215, 218, 220, 223, 225, 228, 231, 233, 236, 239, 241, 244, 247, 249, 252, 255,
};

static const union leds_color_s {
    struct {
        uint8_t r;
        uint8_t g;
        uint8_t b;
    } rgb;
    uint8_t segments[LEDS_SEGMENT_NB];
} leds_colors[] = {
    [LED_COLOR_OFF]    = {.rgb = {0x00, 0x00, 0x00}},
    [LED_COLOR_BLUE]   = {.rgb = {0x00, 0x00, 0xFF}},
    [LED_COLOR_GREEN]  = {.rgb = {0x00, 0xFF, 0x00}},
    [LED_COLOR_CYAN]   = {.rgb = {0x00, 0xFF, 0xFF}},
    [LED_COLOR_RED]    = {.rgb = {0xFF, 0x00, 0x00}},
    [LED_COLOR_PURPLE] = {.rgb = {0xFF, 0x00, 0xFF}},
    [LED_COLOR_YELLOW] = {.rgb = {0xFF, 0xFF, 0x00}},
    [LED_COLOR_WHITE]  = {.rgb = {0xFF, 0xFF, 0xFF}},
};

enum led_state_n{
    LED_STATE_OFF = 0,
    LED_STATE_ON,
    LED_STATE_BLINKING,
    LED_STATE_HEARTHBEAT,
    LED_STATE_BREATH_UP,
    LED_STATE_BREATH_DOWN,
};

struct leds_current_state_s {
    union leds_color_s color_goal;
    union leds_color_s color_current;
    enum led_state_n led_state;
    uint32_t interval_mode;
    uint32_t interval_counter;
};

static struct leds_current_state_s led_current_state[LED_TYPE_MAX];

static esp_timer_handle_t led_timer;

static void led_timer_callback(void *arg);

static const ledc_channel_config_t ledc_channels[LED_TYPE_MAX][LEDS_SEGMENT_NB] = {
    [LED_TYPE_CONNECTIVITY] = {
        {
            .channel = LEDC_CHANNEL_0,
            .duty = 0,
            .gpio_num = 32,
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .hpoint = 0,
            .timer_sel = LEDC_TIMER_0
        },
        {
            .channel = LEDC_CHANNEL_1,
            .duty = 0,
            .gpio_num = 33,
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .hpoint = 0,
            .timer_sel = LEDC_TIMER_0
        },
        {
            .channel = LEDC_CHANNEL_2,
            .duty = 0,
            .gpio_num = 25,
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .hpoint = 0,
            .timer_sel = LEDC_TIMER_0
        },
    },
    [LED_TYPE_CHARGE] = {
        {
            .channel = LEDC_CHANNEL_3,
            .duty = 0,
            .gpio_num = 14,
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .hpoint = 0,
            .timer_sel = LEDC_TIMER_0
        },
        {
            .channel = LEDC_CHANNEL_4,
            .duty = 0,
            .gpio_num = 12,
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .hpoint = 0,
            .timer_sel = LEDC_TIMER_0
        },
        {
            .channel = LEDC_CHANNEL_5,
            .duty = 0,
            .gpio_num = 13,
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .hpoint = 0,
            .timer_sel = LEDC_TIMER_0
        },
    },
};
// clang-format on

esp_err_t leds_init(void)
{
    esp_log_level_set(LEDS_TAG, ESP_LOG_DEBUG);

    esp_err_t ret;

    {
        ledc_timer_config_t ledc_timer = {
            .duty_resolution = LEDC_TIMER_8_BIT,
            .freq_hz = 5000,
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .timer_num = LEDC_TIMER_0,
            .clk_cfg = LEDC_AUTO_CLK,
        };
        ret = ledc_timer_config(&ledc_timer);
        if (ret != ESP_OK)
        {
            return ret;
        }
    };

    // Initialize LED blink  timeout timer
    {
        const esp_timer_create_args_t led_timer_args = {
            .callback = led_timer_callback,
            .arg = (void *)&led_timer,
            .name = "led",
        };
        ESP_ERROR_CHECK(esp_timer_create(&led_timer_args, &led_timer));

        esp_err_t ret_code = esp_timer_start_periodic(led_timer, (1000));
        if (ret_code != ESP_OK)
        {
            return ret_code;
        }
    };

    for (uint8_t i = 0; i < ARRAY_SIZE(ledc_channels); i++)
    {
#if !LEDS_OVERRIDE_JTAG
        if (i == LED_TYPE_CHARGE)
        {
            continue;
        }
#endif

        for (uint8_t j = 0; j < ARRAY_SIZE(ledc_channels[0]); j++)
        {
            ret = ledc_channel_config(&ledc_channels[i][j]);
            if (ret != ESP_OK)
            {
                return ret;
            }
        }

        ret = leds_set_color(i, LED_COLOR_OFF);
        if (ret != ESP_OK)
        {
            return ret;
        }
    }

    return ret;
}

static esp_err_t leds_set(enum leds_type_n type, union leds_color_s color)
{
    //ESP_LOGI(LEDS_TAG, "T:%d --> R:%d G:%d B:%d", type, color.rgb.r, color.rgb.g, color.rgb.b);

#if !LEDS_OVERRIDE_JTAG
    if (type == LED_TYPE_CHARGE)
    {
        return ESP_OK;
    }
#endif

    led_current_state[type].color_current = color;

    for (uint8_t i = 0; i < ARRAY_SIZE(color.segments); i++)
    {
        const ledc_channel_config_t *const ch = &ledc_channels[type][i];

        esp_err_t ret = ledc_set_duty(ch->speed_mode, ch->channel, gamma8[color.segments[i]]);
        if (ret != ESP_OK)
        {
            return ret;
        }

        ret = ledc_update_duty(ch->speed_mode, ch->channel);
        if (ret != ESP_OK)
        {
            return ret;
        }
    }

    return ESP_OK;
}

esp_err_t leds_set_color(enum leds_type_n type, enum leds_color_n color)
{
    if (type >= ARRAY_SIZE(ledc_channels))
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (color >= ARRAY_SIZE(leds_colors))
    {
        return ESP_ERR_INVALID_ARG;
    }

    led_current_state[type].color_goal = leds_colors[color];
    if (color != LED_COLOR_OFF)
    {
        led_current_state[type].led_state = LED_STATE_ON;
    }
    else
    {
        led_current_state[type].led_state = LED_STATE_OFF;
    }

    led_current_state[type].interval_mode = 0;
    led_current_state[type].interval_counter = 0;

    return leds_set(type, leds_colors[color]);
}

esp_err_t leds_blink_color(enum leds_type_n type, enum leds_color_n color, uint32_t interval_ms)
{
    if (type >= ARRAY_SIZE(ledc_channels))
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (color >= ARRAY_SIZE(leds_colors))
    {
        return ESP_ERR_INVALID_ARG;
    }

    led_current_state[type].color_goal = leds_colors[color];
    led_current_state[type].led_state = LED_STATE_BLINKING;
    led_current_state[type].interval_mode = interval_ms;
    led_current_state[type].interval_counter = 0;

    return leds_set(type, leds_colors[color]);
}

esp_err_t leds_hearthbeat_color(enum leds_type_n type, enum leds_color_n color, uint32_t interval_on_ms)
{
    if (type >= ARRAY_SIZE(ledc_channels))
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (color >= ARRAY_SIZE(leds_colors))
    {
        return ESP_ERR_INVALID_ARG;
    }

    led_current_state[type].color_goal = leds_colors[color];
    led_current_state[type].led_state = LED_STATE_HEARTHBEAT;
    led_current_state[type].interval_mode = interval_on_ms;
    led_current_state[type].interval_counter = 0;

    return leds_set(type, leds_colors[color]);
}

esp_err_t leds_breath_color(enum leds_type_n type, enum leds_color_n color, uint32_t interval_ms)
{
    if (type >= ARRAY_SIZE(ledc_channels))
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (color >= ARRAY_SIZE(leds_colors))
    {
        return ESP_ERR_INVALID_ARG;
    }

    led_current_state[type].color_goal = leds_colors[color];
    led_current_state[type].led_state = LED_STATE_BREATH_UP;
    led_current_state[type].interval_mode = interval_ms;
    led_current_state[type].interval_counter = 0;

    return leds_set(type, leds_colors[LED_COLOR_OFF]);
}

static void led_timer_callback(void *arg)
{
    for (uint8_t i = 0; i < LED_TYPE_MAX; i++)
    {
        if (led_current_state[i].led_state == LED_STATE_BLINKING)
        {
            led_current_state[i].interval_counter++;

            if (led_current_state[i].interval_counter > led_current_state[i].interval_mode)
            {
                led_current_state[i].interval_counter = 0;
                if (led_current_state[i].color_current.rgb.r != 0 || led_current_state[i].color_current.rgb.g != 0 || led_current_state[i].color_current.rgb.b != 0)
                {
                    leds_set(i, leds_colors[LED_COLOR_OFF]);
                }
                else
                {
                    leds_set(i, led_current_state[i].color_goal);
                }
            }
        }

        if (led_current_state[i].led_state == LED_STATE_HEARTHBEAT)
        {
            led_current_state[i].interval_counter++;

            if (led_current_state[i].interval_counter > led_current_state[i].interval_mode)
            {
                if(led_current_state[i].interval_counter >= HEARTHBEAT_PERIOD)
                {
                    led_current_state[i].interval_counter = 0;
                }

                leds_set(i, leds_colors[LED_COLOR_OFF]);
            } else {
                leds_set(i, led_current_state[i].color_goal);
            }
        }

        if (led_current_state[i].led_state == LED_STATE_BREATH_UP || led_current_state[i].led_state == LED_STATE_BREATH_DOWN)
        {
            led_current_state[i].interval_counter++;
            uint16_t step = 0;

            if (led_current_state[i].interval_mode >= 256)
            {
                //On vérifie si les LEDs sont au max et on doit inverser
                if ((led_current_state[i].led_state == LED_STATE_BREATH_UP && led_current_state[i].color_current.rgb.r == 0xFF) ||
                    (led_current_state[i].led_state == LED_STATE_BREATH_UP && led_current_state[i].color_current.rgb.g == 0xFF) ||
                    (led_current_state[i].led_state == LED_STATE_BREATH_UP && led_current_state[i].color_current.rgb.b == 0xFF))
                {
                    led_current_state[i].led_state = LED_STATE_BREATH_DOWN;
                }
                else if ((led_current_state[i].led_state == LED_STATE_BREATH_DOWN && led_current_state[i].color_current.rgb.r == 0) &&
                         (led_current_state[i].led_state == LED_STATE_BREATH_DOWN && led_current_state[i].color_current.rgb.g == 0) &&
                         (led_current_state[i].led_state == LED_STATE_BREATH_DOWN && led_current_state[i].color_current.rgb.b == 0))
                {
                    led_current_state[i].led_state = LED_STATE_BREATH_UP;
                }
                if (led_current_state[i].interval_mode != 0)
                {
                    step = led_current_state[i].interval_mode / 256;
                }
                else
                {
                    step = 1;
                }

                if (led_current_state[i].led_state == LED_STATE_BREATH_UP)
                {
                    if (led_current_state[i].interval_counter >= step)
                    {
                        led_current_state[i].interval_counter = 0;
                        if (led_current_state[i].color_goal.rgb.r != 0)
                        {
                            led_current_state[i].color_current.rgb.r++;
                        }
                        if (led_current_state[i].color_goal.rgb.g != 0)
                        {
                            led_current_state[i].color_current.rgb.g++;
                        }
                        if (led_current_state[i].color_goal.rgb.b != 0)
                        {
                            led_current_state[i].color_current.rgb.b++;
                        }
                        leds_set(i, led_current_state[i].color_current);
                    }
                }
                else if (led_current_state[i].led_state == LED_STATE_BREATH_DOWN)
                {
                    if (led_current_state[i].interval_counter >= step)
                    {
                        led_current_state[i].interval_counter = 0;

                        if (led_current_state[i].color_goal.rgb.r != 0)
                        {
                            led_current_state[i].color_current.rgb.r--;
                        }
                        if (led_current_state[i].color_goal.rgb.g != 0)
                        {
                            led_current_state[i].color_current.rgb.g--;
                        }
                        if (led_current_state[i].color_goal.rgb.b != 0)
                        {
                            led_current_state[i].color_current.rgb.b--;
                        }
                        leds_set(i, led_current_state[i].color_current);
                    }
                }
            }
            else
            {
                if (led_current_state[i].interval_mode != 0)
                {
                    step = 256 / led_current_state[i].interval_mode;
                }
                else
                {
                    step = 1;
                }

                //On vérifie si les LEDs sont au max et on doit inverser
                if ((led_current_state[i].led_state == LED_STATE_BREATH_UP && ((int16_t)((int16_t)(led_current_state[i].color_current.rgb.r) + step) >= 0xFF)) ||
                    (led_current_state[i].led_state == LED_STATE_BREATH_UP && ((int16_t)((int16_t)(led_current_state[i].color_current.rgb.g) + step) >= 0xFF)) ||
                    (led_current_state[i].led_state == LED_STATE_BREATH_UP && ((int16_t)((int16_t)(led_current_state[i].color_current.rgb.b) + step) >= 0xFF)))
                {
                    led_current_state[i].led_state = LED_STATE_BREATH_DOWN;
                }
                else if ((led_current_state[i].led_state == LED_STATE_BREATH_DOWN && ((int16_t)((int16_t)(led_current_state[i].color_current.rgb.r) - step) <= 0)) &&
                         (led_current_state[i].led_state == LED_STATE_BREATH_DOWN && ((int16_t)((int16_t)(led_current_state[i].color_current.rgb.r) - step) <= 0)) &&
                         (led_current_state[i].led_state == LED_STATE_BREATH_DOWN && ((int16_t)((int16_t)(led_current_state[i].color_current.rgb.r) - step) <= 0)))
                {
                    led_current_state[i].led_state = LED_STATE_BREATH_UP;
                }

                if (led_current_state[i].led_state == LED_STATE_BREATH_UP)
                {
                    if (led_current_state[i].color_goal.rgb.r != 0)
                    {
                        led_current_state[i].color_current.rgb.r += step;
                    }
                    if (led_current_state[i].color_goal.rgb.g != 0)
                    {
                        led_current_state[i].color_current.rgb.g += step;
                    }
                    if (led_current_state[i].color_goal.rgb.b != 0)
                    {
                        led_current_state[i].color_current.rgb.b += step;
                    }
                    leds_set(i, led_current_state[i].color_current);
                }
                else if (led_current_state[i].led_state == LED_STATE_BREATH_DOWN)
                {
                    if (led_current_state[i].color_goal.rgb.r != 0)
                    {
                        led_current_state[i].color_current.rgb.r -= step;
                    }
                    if (led_current_state[i].color_goal.rgb.g != 0)
                    {
                        led_current_state[i].color_current.rgb.g -= step;
                    }
                    if (led_current_state[i].color_goal.rgb.b != 0)
                    {
                        led_current_state[i].color_current.rgb.b -= step;
                    }
                    leds_set(i, led_current_state[i].color_current);
                }
            }
        }
    }
}