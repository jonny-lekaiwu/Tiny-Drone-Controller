/**
 * Tiny-Drone-Controller Firmware
 *
 * Copyright (C) 2025-2026 Jonny Chan (LEKAIWU)
 *
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * This file is part of Tiny-Drone-Controller.
 *
 * Tiny-Drone-Controller is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 3 as published
 * by the Free Software Foundation.
 *
 * Tiny-Drone-Controller is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Tiny-Drone-Controller. If not, see <https://www.gnu.org/licenses/>.
 */

#include "app_common.h"
#include "web_ota.h"
#include <math.h>
#include "wifi_task.h"  

#include "joystick.h" 
 
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_io_spi.h" 
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_types.h"
#include "esp_lcd_panel_st7789.h"

#include "esp_log.h"
#include "esp_heap_caps.h"

#include "driver/spi_master.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h" 

 

#define LCD_PIXEL_CLOCK_HZ (60 * 1000 * 1000)
#define LCD_HOST SPI2_HOST
#define LCD_CMD_BITS 8
#define LCD_PARAM_BITS 8
#define BITS_PER_PIXEL 16  

#define LCD_H_RES 320
#define LCD_V_RES 240
 
#define LCD_BUF_NUM     3
/* The JPEG decoder outputs at most 16 lines per block. */
#define LCD_BUF_LINES   32

#define LCD_TEST_SCREEN_COUNT       3
#define LCD_TEST_HOOK_LENGTH        24
#define LCD_TEST_HOOK_THICKNESS     3

#define FONT_W     8
#define FONT_H     16 
 
#define LCD_JOY_STICK_RAW_TEXT_Y     (LCD_V_RES - FONT_H)
#define LCD_STATUS_TEXT_Y            (0)
#define LCD_GUIDE_LINE1_Y            (188)
#define LCD_GUIDE_LINE2_Y            (205)
#define LCD_GUIDE_TEXT_X             (16)
#define LCD_YAW_LOCK_TEXT_X          (4)
#define LCD_CAREFREE_TEXT_X          (252)
#define LCD_FLIGHT_MODE_TEXT_Y       (LCD_V_RES - FONT_H)
#define LCD_BATTERY_TEXT_X           (74)
#define LCD_BATTERY_TEXT_Y           (LCD_V_RES - FONT_H)
#define LCD_ALTITUDE_TEXT_X          (148)
#define LCD_ALTITUDE_TEXT_Y          (LCD_V_RES - FONT_H)

/* RGB565 big-endian color constants matching ST7789 SPI byte order. */
#define RGB565_BE(rgb) ((uint16_t)((((uint16_t)(rgb) & 0xFFU) << 8) | (((uint16_t)(rgb) >> 8) & 0xFFU)))
#define COLOR_BLACK      ((uint16_t)0x0000U)
#define COLOR_WHITE      ((uint16_t)0xFFFFU)
#define COLOR_CYAN       RGB565_BE(0x07FFU)
#define COLOR_YELLOW     RGB565_BE(0xFFE0U)
#define COLOR_GREEN      RGB565_BE(0x2FE6U)
#define COLOR_RED        RGB565_BE(0xF986U)
#define COLOR_GRAY       RGB565_BE(0xB596U)
#define COLOR_DARK_GREEN RGB565_BE(0x0362U)
#define COLOR_TRACK_BG   RGB565_BE(0x2104U)

#define  MAX_YAW_ANGLE 360


static esp_lcd_panel_io_handle_t io_handle = NULL;
static esp_lcd_panel_handle_t panel_handle = NULL;


EventGroupHandle_t key_event_group;  

#define TAG "main_task" 

static void log_internal_heap(const char *stage)
{
    const uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    printf("[HEAP] %s: free=%u, min=%u, largest=%u\r\n",
           stage,
           (unsigned)heap_caps_get_free_size(caps),
           (unsigned)heap_caps_get_minimum_free_size(caps),
           (unsigned)heap_caps_get_largest_free_block(caps));
}

int nvs_data_write(const char * key, const void * w_data, size_t w_len) ;
int nvs_data_read(const char * key, void * r_data, size_t r_len) ;

extern void wifi_task(void *pvParameter); 
extern void led_task(void *parameter);
extern void key_task(void *pvParameter);

extern void joy_stick_adc_init(uint8_t adc_unit); 
 

uint8_t *lcd_get_free_buffer(void);
void lcd_release_buffer(uint8_t *buf); 
void lcd_set_text_osd(uint8_t *fb,
                      int fb_width,
                      int block_lines,
                      int block_y,
                      int text_x,
                      int text_y,
                      const char *text);
void lcd_set_text_pos(uint16_t x,
                      uint16_t y,
                      const char *text);
void lcd_set_text_pos_color(uint16_t x,
                            uint16_t y,
                            const char *text,
                            uint16_t color);
void lcd_set_text_osd_color(uint8_t *fb,
                            int fb_width,
                            int block_lines,
                            int block_y,
                            int text_x,
                            int text_y,
                            const char *text,
                            uint16_t color);
static void lcd_draw_test_pattern(uint8_t screen_index);
static void lcd_queue_solid_rect(uint16_t x,
                                 uint16_t y,
                                 uint16_t width,
                                 uint16_t height,
                                 uint16_t color);

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "freertos/event_groups.h"

typedef void ut_queue_t;  

ut_queue_t *_queue_create(size_t length, size_t itemSize)
{ 
    return (ut_queue_t *)xQueueCreate(length, itemSize);
}

static bool _queue_send(ut_queue_t *queue, const void *item, int timeout_ms)
{
    if (!queue)
    {
        return false;
    }
    int ticks = timeout_ms < 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xQueueSend((QueueHandle_t)queue, item, ticks) == pdTRUE;
}

static bool _queue_receive(ut_queue_t *queue, void *out, int timeout_ms)
{
    if (!queue)
    {
        return false;
    }
    int ticks = timeout_ms < 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xQueueReceive((QueueHandle_t)queue, out, ticks) == pdTRUE;
}
 
joystick_t joy_thrust = 
{
    .type = JOY_THRUST,  
    .x_adc_channel = ADC_CHANNEL_2,//yaw
    .y_adc_channel = ADC_CHANNEL_3,//thrust
    .dead_zone = 5,
    .x_min = -MAX_YAW_ANGLE,
    .x_max = MAX_YAW_ANGLE,
    .y_min = -1,
    .y_max = -1,
    .x_reserved = 1,
    .y_reserved = 1,
}; 

joystick_t joy_control = 
{
    .type = JOY_DIRECTION, 
    .x_adc_channel = ADC_CHANNEL_1,//roll
    .y_adc_channel = ADC_CHANNEL_4,//pitch
    .dead_zone = 5,
    .x_min = -15,
    .x_max = 15,
    .y_min = -15,
    .y_max = 15,
    .x_reserved = 0,
    .y_reserved = 1,
};  

static sys_cfg_t sys_cfg = {0}; 
static uint32_t tick_lock = 0;

static SemaphoreHandle_t _mux; 

bool _sys_lock(uint32_t timeout_ms)
{  
    if (NULL == _mux)
    { 
        _mux = xSemaphoreCreateMutex(); 
    }

    const TickType_t timeout_ticks = (timeout_ms == 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);

    return xSemaphoreTake(_mux, timeout_ticks) == pdTRUE; 
}

void _sys_unlock(void)
{   
    xSemaphoreGive(_mux);  
} 

static volatile bool lcd_ready;
static volatile bool settings_lcd_ready;
static volatile uint8_t system_state = S_DISCONNECTED; 
static CRTPPacket drone_packet;

static volatile bool unlocked = false;  
static volatile bool yaw_locked = true; 
static volatile bool video_frame_received = false;
static volatile TickType_t last_video_frame_tick = 0;
static volatile bool video_rx_seen = false;
static volatile TickType_t last_video_rx_complete_tick = 0;
static volatile bool video_decoder_busy = false;
static volatile uint32_t last_video_pipeline_ms = 0;
static volatile uint32_t lcd_video_frames_done = 0;
static volatile uint32_t video_display_fps_x10 = 0;

#define VIDEO_FRAME_ACTIVE_TIMEOUT_MS  500

static bool video_frame_is_active(void)
{
    const TickType_t now = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(VIDEO_FRAME_ACTIVE_TIMEOUT_MS);
    if (video_rx_seen && (now - last_video_rx_complete_tick <= timeout))
    {
        return true;
    }
    return video_frame_received && (now - last_video_frame_tick <= timeout);
}

uint8_t sys_get_state(void)
{
    return system_state;
}   

#define CONFIG_BEGINNER_THROTTLE_CURVE   1

#define THROTTLE_INPUT_MIN               200U
#define THROTTLE_INPUT_MAX               4095U
#define THROTTLE_OUTPUT_MIN              0U
#define THROTTLE_OUTPUT_MAX              55000U

/*
 * Three-point beginner curve:
 *   200  ->     0
 *   2500 -> 33000
 *   3600 -> 45000
 *   4095 -> 55000
 *
 * The middle segment is intentionally flatter for finer control around the
 * usual hover range. The final segment becomes steeper again so full thrust
 * authority is unchanged.
 */
#define THROTTLE_CURVE_INPUT_LOW         2500U
#define THROTTLE_CURVE_OUTPUT_LOW        33000U
#define THROTTLE_CURVE_INPUT_HIGH        3600U
#define THROTTLE_CURVE_OUTPUT_HIGH       45000U

static uint16_t map_throttle_segment(uint16_t input,
                                     uint16_t input_min,
                                     uint16_t input_max,
                                     uint16_t output_min,
                                     uint16_t output_max)
{
    const uint32_t input_range = input_max - input_min;
    const uint32_t output_range = output_max - output_min;
    const uint32_t scaled = (uint32_t)(input - input_min) * output_range +
                            input_range / 2U;

    return (uint16_t)(scaled / input_range + output_min);
}

uint16_t thrust_value_round(uint16_t input) 
{
    const uint16_t input_min = THROTTLE_INPUT_MIN;
    const uint16_t input_max = THROTTLE_INPUT_MAX;
    const uint16_t output_min = THROTTLE_OUTPUT_MIN;
    const uint16_t output_max = THROTTLE_OUTPUT_MAX;

    if (input >= 60000)
    {
        return 0;
    }
    
    if (input <= input_min) return output_min;
    if (input >= input_max) return output_max;
    
#if CONFIG_BEGINNER_THROTTLE_CURVE
    if (input <= THROTTLE_CURVE_INPUT_LOW)
    {
        return map_throttle_segment(input,
                                    input_min,
                                    THROTTLE_CURVE_INPUT_LOW,
                                    output_min,
                                    THROTTLE_CURVE_OUTPUT_LOW);
    }

    if (input <= THROTTLE_CURVE_INPUT_HIGH)
    {
        return map_throttle_segment(input,
                                    THROTTLE_CURVE_INPUT_LOW,
                                    THROTTLE_CURVE_INPUT_HIGH,
                                    THROTTLE_CURVE_OUTPUT_LOW,
                                    THROTTLE_CURVE_OUTPUT_HIGH);
    }

    return map_throttle_segment(input,
                                THROTTLE_CURVE_INPUT_HIGH,
                                input_max,
                                THROTTLE_CURVE_OUTPUT_HIGH,
                                output_max);
#else
    return map_throttle_segment(input,
                                input_min,
                                input_max,
                                output_min,
                                output_max);
#endif
}

#define ALT_HOLD_THRUST_CENTER           32767U
#define ASSISTED_STICK_CENTER_LOW        1750U
#define ASSISTED_STICK_CENTER_HIGH       2450U
#define ASSISTED_DESCEND_OUTPUT_MIN      1000U
#define ASSISTED_DESCEND_OUTPUT_MAX      29400U
#define ASSISTED_ASCEND_OUTPUT_MIN       36150U
#define ASSISTED_ASCEND_OUTPUT_MAX       65535U

static volatile bool assisted_neutral_latch = false;
static volatile bool manual_zero_armed = false;
static volatile bool assisted_stick_ready = false;
static volatile TickType_t flight_steady_since_tick = 0;
static volatile bool video_camera_error = false;

static uint16_t thrust_value_assisted(uint16_t input)
{
    if (input >= 60000U || input <= THROTTLE_INPUT_MIN)
    {
        return 0U;
    }

    if (input < ASSISTED_STICK_CENTER_LOW)
    {
        return map_throttle_segment(input,
                                    THROTTLE_INPUT_MIN,
                                    ASSISTED_STICK_CENTER_LOW,
                                    ASSISTED_DESCEND_OUTPUT_MIN,
                                    ASSISTED_DESCEND_OUTPUT_MAX);
    }

    if (input <= ASSISTED_STICK_CENTER_HIGH)
    {
        return ALT_HOLD_THRUST_CENTER;
    }

    if (input >= THROTTLE_INPUT_MAX)
    {
        return ASSISTED_ASCEND_OUTPUT_MAX;
    }

    return map_throttle_segment(input,
                                ASSISTED_STICK_CENTER_HIGH,
                                THROTTLE_INPUT_MAX,
                                ASSISTED_ASCEND_OUTPUT_MIN,
                                ASSISTED_ASCEND_OUTPUT_MAX);
}

bool sys_yaw_is_locked(void)
{
    return yaw_locked;
}

bool sys_ui_is_english(void)
{
    return sys_cfg.language == UI_LANG_EN;
}

/* Compute initial yaw lock state for the current flight mode:
 * - If user explicitly set Yaw ON/OFF in Settings, always honor that setting.
 * - Otherwise (default / never set):
 *     POSHOLD (定点定高) -> yaw enabled (unlocked);
 *     STABILIZE (自稳定) & ALTHOLD (定高) -> yaw disabled (locked). */
static bool sys_compute_default_yaw_locked(uint8_t flight_mode)
{
    if (sys_cfg.yaw_cfg == YAW_CFG_ON)
    {
        return false;
    }
    if (sys_cfg.yaw_cfg == YAW_CFG_OFF)
    {
        return true;
    }
    return (flight_mode != DRONE_FLIGHT_MODE_POSHOLD);
}

#define MAX_ROLL_ANGLE        15.0f
#define MAX_PITCH_ANGLE       15.0f
#define MAX_TRIM_ANGLE        5.0f 
#define XMODE_MAX_YAW_ANGLE   90.0f 

#define CONFIG_TRIM_STEP     0.1f
#define ROLL_TRIM_TRIGGER  (MAX_ROLL_ANGLE / 3.0f)
#define PITCH_TRIM_TRIGGER (MAX_PITCH_ANGLE / 3.0f)
#define CONFIG_TRIM_REPEAT_DELAY_MS   400
#define CONFIG_TRIM_REPEAT_PERIOD_MS  150

static float constrain_float(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }

    if (value > max_value) {
        return max_value;
    }

    return value;
}

static void update_drone_packet(CRTPPacket *pack)
{
    const uint8_t flight_mode = udp_get_drone_flight_mode();
    const bool is_poshold = (flight_mode == DRONE_FLIGHT_MODE_POSHOLD);
    const bool is_assisted = (flight_mode == DRONE_FLIGHT_MODE_ALTHOLD || is_poshold);
    const bool effective_carefree = (!is_poshold && sys_cfg.carefree != 0U);
    const float roll_trim = is_poshold ? 0.0f : sys_cfg.roll_trim;
    const float pitch_trim = is_poshold ? 0.0f : sys_cfg.pitch_trim;

    pack->size = sizeof(struct crtp_data_t)+1; 
    pack->header = CRTP_HEADER(CRTP_PORT_SETPOINT, 0x00); 
    pack->reserved = effective_carefree ? 1U : 0U;
    struct crtp_data_t *out_values = (struct crtp_data_t *)pack->data;

    out_values->roll = constrain_float(joy_control.x + roll_trim, -MAX_ROLL_ANGLE, MAX_ROLL_ANGLE);
    out_values->pitch = constrain_float(joy_control.y + pitch_trim, -MAX_PITCH_ANGLE, MAX_PITCH_ANGLE);

    if (!effective_carefree)
    {
        out_values->yaw = yaw_locked ? 0 : constrain_float(joy_thrust.x, -XMODE_MAX_YAW_ANGLE, XMODE_MAX_YAW_ANGLE); 
    }
    else
    {
        out_values->yaw = yaw_locked ? 0 : joy_thrust.x; 
    } 

    if (is_assisted)
    {
        out_values->thrust = assisted_neutral_latch
            ? ALT_HOLD_THRUST_CENTER
            : thrust_value_assisted(joy_thrust.y_raw);
    }
    else
    {
        out_values->thrust = manual_zero_armed
            ? thrust_value_round(joy_thrust.y_raw)
            : 0U;
    }
}

static void update_land_packet(CRTPPacket *pack)
{ 
    pack->size = sizeof(struct data_land_2) + 1;
    pack->header = CRTP_HEADER(CRTP_PORT_SETPOINT_HL, 0x00);

    pack->data[0] = COMMAND_LAND_2;

    struct data_land_2 *out_values = (struct data_land_2 *)&pack->data[1];

    out_values->groupMask = 0;
 
    out_values->height = 0.0f;
 
    out_values->yaw = 0.0f;
    out_values->useCurrentYaw = true;
 
    out_values->duration = 3.0f;
}

static void update_takeoff_packet(CRTPPacket *pack)
{
    pack->size = sizeof(struct data_takeoff_with_velocity) + 1;
    pack->header = CRTP_HEADER(CRTP_PORT_SETPOINT_HL, 0x00);
    pack->data[0] = COMMAND_TAKEOFF_WITH_VELOCITY;

    struct data_takeoff_with_velocity *out_values =
        (struct data_takeoff_with_velocity *)&pack->data[1];
    out_values->groupMask = 0;
    /* The drone treats this packet as a safe ALTHOLD takeoff request. These
     * fields keep the packet compatible with the standard high-level format. */
    out_values->height = 0.4f;
    out_values->heightIsRelative = true;
    out_values->yaw = 0.0f;
    out_values->useCurrentYaw = true;
    out_values->velocity = 0.16f;
}

static void update_landing_keepalive_packet(CRTPPacket *pack)
{
    pack->header = CRTP_HEADER(CRTP_PORT_SETPOINT, 0x00);
    pack->reserved = sys_cfg.carefree;

    pack->size = sizeof(struct crtp_data_t);

    struct crtp_data_t *values =  (struct crtp_data_t *)pack->data;

    values->roll = 0.0f;
    values->pitch = 0.0f;
    values->yaw = 0.0f;

    /*
     * 保持非零，表示仍处于飞行控制状态。
     * 实际推力会被转换成Hover高度控制。
     */
    values->thrust = 1;
}

void joystick_task(void *parameter) 
{  
    joy_stick_adc_init(SENSOR_ADC_UNIT);

    joystick_init(&joy_thrust);
    joystick_init(&joy_control); 

    for (;;)
    {   
        joystick_read(&joy_thrust);
        joystick_read(&joy_control);
 
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

const uint8_t font16_table [] = 
{
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,/*" ",0*/
    0x00,0x00,0x00,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x00,0x00,0x10,0x10,0x00,0x00,/*"!",1*/
    0x00,0x12,0x24,0x24,0x48,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,/*""",2*/
    0x00,0x00,0x00,0x12,0x12,0x12,0x7E,0x24,0x24,0x24,0x7E,0x24,0x24,0x24,0x00,0x00,/*"#",3*/
    0x00,0x00,0x08,0x3C,0x4A,0x4A,0x48,0x38,0x0C,0x0A,0x0A,0x4A,0x4A,0x3C,0x08,0x08,/*"$",4*/
    0x00,0x00,0x00,0x44,0xA4,0xA8,0xA8,0xB0,0x54,0x1A,0x2A,0x2A,0x4A,0x44,0x00,0x00,/*"%",5*/
    0x00,0x00,0x00,0x30,0x48,0x48,0x48,0x50,0x6E,0xA4,0x94,0x98,0x89,0x76,0x00,0x00,/*"&",6*/
    0x00,0x60,0x20,0x20,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,/*"'",7*/
    0x00,0x02,0x04,0x08,0x08,0x10,0x10,0x10,0x10,0x10,0x10,0x08,0x08,0x04,0x02,0x00,/*"(",8*/
    0x00,0x40,0x20,0x10,0x10,0x08,0x08,0x08,0x08,0x08,0x08,0x10,0x10,0x20,0x40,0x00,/*")",9*/
    0x00,0x00,0x00,0x00,0x10,0x10,0xD6,0x38,0x38,0xD6,0x10,0x10,0x00,0x00,0x00,0x00,/*"*",10*/
    0x00,0x00,0x00,0x00,0x00,0x08,0x08,0x08,0x7F,0x08,0x08,0x08,0x00,0x00,0x00,0x00,/*"+",11*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x20,0x20,0x40,/*",",12*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00,0x00,0x00,0x00,/*"-",13*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x60,0x60,0x00,0x00,/*".",14*/
    0x00,0x00,0x02,0x04,0x04,0x04,0x08,0x08,0x10,0x10,0x10,0x20,0x20,0x40,0x40,0x00,/*"/",15*/
    0x00,0x00,0x00,0x18,0x24,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x24,0x18,0x00,0x00,/*"0",16*/
    0x00,0x00,0x00,0x08,0x38,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x3E,0x00,0x00,/*"1",17*/
    0x00,0x00,0x00,0x3C,0x42,0x42,0x42,0x02,0x04,0x08,0x10,0x20,0x42,0x7E,0x00,0x00,/*"2",18*/
    0x00,0x00,0x00,0x3C,0x42,0x42,0x02,0x04,0x18,0x04,0x02,0x42,0x42,0x3C,0x00,0x00,/*"3",19*/
    0x00,0x00,0x00,0x04,0x0C,0x0C,0x14,0x24,0x24,0x44,0x7F,0x04,0x04,0x1F,0x00,0x00,/*"4",20*/
    0x00,0x00,0x00,0x7E,0x40,0x40,0x40,0x78,0x44,0x02,0x02,0x42,0x44,0x38,0x00,0x00,/*"5",21*/
    0x00,0x00,0x00,0x18,0x24,0x40,0x40,0x5C,0x62,0x42,0x42,0x42,0x22,0x1C,0x00,0x00,/*"6",22*/
    0x00,0x00,0x00,0x7E,0x42,0x04,0x04,0x08,0x08,0x10,0x10,0x10,0x10,0x10,0x00,0x00,/*"7",23*/
    0x00,0x00,0x00,0x3C,0x42,0x42,0x42,0x24,0x18,0x24,0x42,0x42,0x42,0x3C,0x00,0x00,/*"8",24*/
    0x00,0x00,0x00,0x38,0x44,0x42,0x42,0x42,0x46,0x3A,0x02,0x02,0x24,0x18,0x00,0x00,/*"9",25*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00,0x00,0x00,0x00,0x18,0x18,0x00,0x00,/*":",26*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x10,0x00,0x00,0x00,0x00,0x00,0x10,0x10,0x10,/*";",27*/
    0x00,0x00,0x00,0x02,0x04,0x08,0x10,0x20,0x40,0x20,0x10,0x08,0x04,0x02,0x00,0x00,/*"<",28*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x7E,0x00,0x00,0x7E,0x00,0x00,0x00,0x00,0x00,0x00,/*"=",29*/
    0x00,0x00,0x00,0x40,0x20,0x10,0x08,0x04,0x02,0x04,0x08,0x10,0x20,0x40,0x00,0x00,/*">",30*/
    0x00,0x00,0x00,0x3C,0x42,0x42,0x62,0x04,0x08,0x08,0x08,0x00,0x18,0x18,0x00,0x00,/*"?",31*/
    0x00,0x00,0x00,0x38,0x44,0x5A,0xAA,0xAA,0xAA,0xAA,0xAA,0x5C,0x42,0x3C,0x00,0x00,/*"@",32*/
    0x00,0x00,0x00,0x10,0x10,0x18,0x28,0x28,0x24,0x3C,0x44,0x42,0x42,0xE7,0x00,0x00,/*"A",33*/
    0x00,0x00,0x00,0xF8,0x44,0x44,0x44,0x78,0x44,0x42,0x42,0x42,0x44,0xF8,0x00,0x00,/*"B",34*/
    0x00,0x00,0x00,0x3E,0x42,0x42,0x80,0x80,0x80,0x80,0x80,0x42,0x44,0x38,0x00,0x00,/*"C",35*/
    0x00,0x00,0x00,0xF8,0x44,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x44,0xF8,0x00,0x00,/*"D",36*/
    0x00,0x00,0x00,0xFC,0x42,0x48,0x48,0x78,0x48,0x48,0x40,0x42,0x42,0xFC,0x00,0x00,/*"E",37*/
    0x00,0x00,0x00,0xFC,0x42,0x48,0x48,0x78,0x48,0x48,0x40,0x40,0x40,0xE0,0x00,0x00,/*"F",38*/
    0x00,0x00,0x00,0x3C,0x44,0x44,0x80,0x80,0x80,0x8E,0x84,0x44,0x44,0x38,0x00,0x00,/*"G",39*/
    0x00,0x00,0x00,0xE7,0x42,0x42,0x42,0x42,0x7E,0x42,0x42,0x42,0x42,0xE7,0x00,0x00,/*"H",40*/
    0x00,0x00,0x00,0x7C,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x7C,0x00,0x00,/*"I",41*/
    0x00,0x00,0x00,0x3E,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x88,0xF0,/*"J",42*/
    0x00,0x00,0x00,0xEE,0x44,0x48,0x50,0x70,0x50,0x48,0x48,0x44,0x44,0xEE,0x00,0x00,/*"K",43*/
    0x00,0x00,0x00,0xE0,0x40,0x40,0x40,0x40,0x40,0x40,0x40,0x40,0x42,0xFE,0x00,0x00,/*"L",44*/
    0x00,0x00,0x00,0xEE,0x6C,0x6C,0x6C,0x6C,0x6C,0x54,0x54,0x54,0x54,0xD6,0x00,0x00,/*"M",45*/
    0x00,0x00,0x00,0xC7,0x62,0x62,0x52,0x52,0x4A,0x4A,0x4A,0x46,0x46,0xE2,0x00,0x00,/*"N",46*/
    0x00,0x00,0x00,0x38,0x44,0x82,0x82,0x82,0x82,0x82,0x82,0x82,0x44,0x38,0x00,0x00,/*"O",47*/
    0x00,0x00,0x00,0xFC,0x42,0x42,0x42,0x42,0x7C,0x40,0x40,0x40,0x40,0xE0,0x00,0x00,/*"P",48*/
    0x00,0x00,0x00,0x38,0x44,0x82,0x82,0x82,0x82,0x82,0x82,0xB2,0x4C,0x38,0x06,0x00,/*"Q",49*/
    0x00,0x00,0x00,0xFC,0x42,0x42,0x42,0x7C,0x48,0x48,0x44,0x44,0x42,0xE3,0x00,0x00,/*"R",50*/
    0x00,0x00,0x00,0x3E,0x42,0x42,0x40,0x20,0x18,0x04,0x02,0x42,0x42,0x7C,0x00,0x00,/*"S",51*/
    0x00,0x00,0x00,0xFE,0x92,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x38,0x00,0x00,/*"T",52*/
    0x00,0x00,0x00,0xE7,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x42,0x3C,0x00,0x00,/*"U",53*/
    0x00,0x00,0x00,0xE7,0x42,0x42,0x44,0x24,0x24,0x28,0x28,0x18,0x10,0x10,0x00,0x00,/*"V",54*/
    0x00,0x00,0x00,0xD6,0x54,0x54,0x54,0x54,0x54,0x6C,0x28,0x28,0x28,0x28,0x00,0x00,/*"W",55*/
    0x00,0x00,0x00,0xE7,0x42,0x24,0x24,0x18,0x18,0x18,0x24,0x24,0x42,0xE7,0x00,0x00,/*"X",56*/
    0x00,0x00,0x00,0xEE,0x44,0x44,0x28,0x28,0x10,0x10,0x10,0x10,0x10,0x38,0x00,0x00,/*"Y",57*/
    0x00,0x00,0x00,0x7E,0x84,0x04,0x08,0x08,0x10,0x20,0x20,0x42,0x42,0xFC,0x00,0x00,/*"Z",58*/
    0x00,0x1E,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x1E,0x00,/*"[",59*/
    0x00,0x00,0x40,0x20,0x20,0x20,0x10,0x10,0x10,0x08,0x08,0x04,0x04,0x04,0x02,0x02,/*"\",60*/
    0x00,0x78,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x78,0x00,/*"]",61*/
    0x00,0x18,0x24,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,/*"^",62*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF,/*"_",63*/
    0x00,0x60,0x10,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,/*"`",64*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x38,0x44,0x0C,0x34,0x44,0x4C,0x36,0x00,0x00,/*"a",65*/
    0x00,0x00,0x00,0x00,0xC0,0x40,0x40,0x58,0x64,0x42,0x42,0x42,0x64,0x58,0x00,0x00,/*"b",66*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x1C,0x22,0x40,0x40,0x40,0x22,0x1C,0x00,0x00,/*"c",67*/
    0x00,0x00,0x00,0x00,0x06,0x02,0x02,0x3E,0x42,0x42,0x42,0x42,0x46,0x3B,0x00,0x00,/*"d",68*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3C,0x42,0x42,0x7E,0x40,0x42,0x3C,0x00,0x00,/*"e",69*/
    0x00,0x00,0x00,0x00,0x0C,0x12,0x10,0x7C,0x10,0x10,0x10,0x10,0x10,0x7C,0x00,0x00,/*"f",70*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3E,0x44,0x44,0x38,0x40,0x3C,0x42,0x42,0x3C,/*"g",71*/
    0x00,0x00,0x00,0x00,0xC0,0x40,0x40,0x5C,0x62,0x42,0x42,0x42,0x42,0xE7,0x00,0x00,/*"h",72*/
    0x00,0x00,0x00,0x30,0x30,0x00,0x00,0x70,0x10,0x10,0x10,0x10,0x10,0x7C,0x00,0x00,/*"i",73*/
    0x00,0x00,0x00,0x0C,0x0C,0x00,0x00,0x1C,0x04,0x04,0x04,0x04,0x04,0x04,0x44,0x78,/*"j",74*/
    0x00,0x00,0x00,0x00,0xC0,0x40,0x40,0x4E,0x48,0x50,0x70,0x48,0x44,0xEE,0x00,0x00,/*"k",75*/
    0x00,0x00,0x00,0x10,0x70,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x10,0x7C,0x00,0x00,/*"l",76*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFE,0x49,0x49,0x49,0x49,0x49,0xED,0x00,0x00,/*"m",77*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xDC,0x62,0x42,0x42,0x42,0x42,0xE7,0x00,0x00,/*"n",78*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3C,0x42,0x42,0x42,0x42,0x42,0x3C,0x00,0x00,/*"o",79*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xD8,0x64,0x42,0x42,0x42,0x64,0x58,0x40,0xE0,/*"p",80*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x1A,0x26,0x42,0x42,0x42,0x26,0x1A,0x02,0x07,/*"q",81*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xEE,0x32,0x20,0x20,0x20,0x20,0xF8,0x00,0x00,/*"r",82*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3E,0x42,0x40,0x3C,0x02,0x42,0x7C,0x00,0x00,/*"s",83*/
    0x00,0x00,0x00,0x00,0x00,0x10,0x10,0x7C,0x10,0x10,0x10,0x10,0x12,0x0C,0x00,0x00,/*"t",84*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xC6,0x42,0x42,0x42,0x42,0x46,0x3B,0x00,0x00,/*"u",85*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xEE,0x44,0x44,0x28,0x28,0x10,0x10,0x00,0x00,/*"v",86*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xDB,0x89,0x4A,0x5A,0x54,0x24,0x24,0x00,0x00,/*"w",87*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x76,0x24,0x18,0x18,0x18,0x24,0x6E,0x00,0x00,/*"x",88*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xE7,0x42,0x24,0x24,0x18,0x18,0x10,0x10,0x60,/*"y",89*/
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x7E,0x44,0x08,0x10,0x10,0x22,0x7E,0x00,0x00,/*"z",90*/
    0x00,0x03,0x04,0x04,0x04,0x04,0x04,0x04,0x08,0x04,0x04,0x04,0x04,0x04,0x03,0x00,/*"{",91*/
    0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,0x08,/*"|",92*/
    0x00,0xC0,0x20,0x20,0x20,0x20,0x20,0x20,0x10,0x20,0x20,0x20,0x20,0x20,0xC0,0x00,/*"}",93*/
    0x20,0x5A,0x04,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,/*"~",94*/
};

#include "zh_font16.h"

static const uint8_t *find_zh_glyph16(uint16_t codepoint)
{
    int lo = 0;
    int hi = (int)ZH_FONT16_COUNT - 1;
    while (lo <= hi)
    {
        const int mid = (lo + hi) >> 1;
        const uint16_t mid_cp = zh_font16_table[mid].codepoint;
        if (mid_cp == codepoint)
        {
            return zh_font16_table[mid].bitmap;
        }
        if (mid_cp < codepoint)
        {
            lo = mid + 1;
        }
        else
        {
            hi = mid - 1;
        }
    }
    return NULL;
}

static uint32_t utf8_next_char(const char **cursor, int *out_width)
{
    const uint8_t *s = (const uint8_t *)(*cursor);
    if (*s == 0)
    {
        *out_width = 0;
        return 0;
    }
    if (*s < 0x80U)
    {
        *cursor += 1;
        *out_width = FONT_W;
        return *s;
    }
    if ((*s & 0xE0U) == 0xC0U && (s[1] & 0xC0U) == 0x80U)
    {
        uint32_t cp = ((uint32_t)(s[0] & 0x1FU) << 6) | (uint32_t)(s[1] & 0x3FU);
        *cursor += 2;
        *out_width = FONT_W * 2;
        return cp;
    }
    if ((*s & 0xF0U) == 0xE0U &&
        (s[1] & 0xC0U) == 0x80U &&
        (s[2] & 0xC0U) == 0x80U)
    {
        uint32_t cp = ((uint32_t)(s[0] & 0x0FU) << 12) |
                      ((uint32_t)(s[1] & 0x3FU) << 6) |
                      (uint32_t)(s[2] & 0x3FU);
        *cursor += 3;
        *out_width = FONT_W * 2;
        return cp;
    }
    *cursor += 1;
    *out_width = FONT_W;
    return '?';
}

static uint16_t lcd_measure_text_px(const char *text)
{
    if (!text)
    {
        return 0;
    }
    uint32_t total = 0;
    const char *p = text;
    while (*p)
    {
        int w = 0;
        (void)utf8_next_char(&p, &w);
        total += (uint32_t)w;
    }
    return total > 65535U ? 65535U : (uint16_t)total;
}

#define LCD_TEXT_SLOT_NUM  18

typedef struct
{
    bool used;
    uint16_t x;
    uint16_t y;
    uint16_t previous_width;
    uint16_t previous_color;
    bool has_prev;
    char previous_text[72];
} lcd_text_slot_t;

static lcd_text_slot_t text_slots[LCD_TEXT_SLOT_NUM];

static lcd_text_slot_t *lcd_get_text_slot(uint16_t x, uint16_t y)
{
    lcd_text_slot_t *free_slot = NULL;

    for (int i = 0; i < LCD_TEXT_SLOT_NUM; i++)
    {
        if (text_slots[i].used)
        {
            if (text_slots[i].x == x && text_slots[i].y == y)
            {
                return &text_slots[i];
            }
        }
        else if (!free_slot)
        {
            free_slot = &text_slots[i];
        }
    }

    if (free_slot)
    {
        free_slot->used = true;
        free_slot->x = x;
        free_slot->y = y;
        free_slot->previous_width = 0;
    }

    return free_slot;
}

void lcd_reset_text_slot(void)
{
    memset(text_slots, 0, sizeof(text_slots)); 
} 

static void lcd_clear_text_line(uint16_t y)
{
    if (y >= LCD_V_RES || y + FONT_H > LCD_V_RES)
        return;

    lcd_queue_solid_rect(0, y, LCD_H_RES, FONT_H, 0x0000);

    /* The whole row is now blank, so discard every cached text slot on it. */
    for (int i = 0; i < LCD_TEXT_SLOT_NUM; i++)
    {
        if (text_slots[i].used && text_slots[i].y == y)
        {
            memset(&text_slots[i], 0, sizeof(text_slots[i]));
        }
    }
}

void lcd_reset_text(void)
{ 
    lcd_clear_text_line(LCD_STATUS_TEXT_Y);
    lcd_clear_text_line(LCD_JOY_STICK_RAW_TEXT_Y);
} 

void lcd_fill_screen(uint16_t color)
{ 
    lcd_queue_solid_rect(0, 0, LCD_H_RES, LCD_V_RES, color);

    lcd_reset_text_slot();
} 

/* 240*240*2 = 115200 Bytes */
static uint8_t *framebuffer = NULL;

static void lcd_spi_init(void)
{
    spi_bus_config_t bus_cfg = {
        .sclk_io_num = CONFIG_PIN_LCD_SCK,
        .mosi_io_num = CONFIG_PIN_LCD_MOSI,
        .miso_io_num = -1,

        .quadwp_io_num = -1,
        .quadhd_io_num = -1,

        .max_transfer_sz = LCD_H_RES * LCD_V_RES * 2,
    };

    ESP_ERROR_CHECK(spi_bus_initialize( LCD_HOST, &bus_cfg, SPI_DMA_CH_AUTO));
} 

typedef struct
{
    uint8_t *buf;

    uint16_t x;
    uint16_t y;

    uint16_t width;
    uint16_t height;

    bool frame_end;
    TickType_t frame_start_tick;

} lcd_flush_msg_t;

typedef struct
{
    uint8_t *buf;
    bool frame_end;
    TickType_t frame_start_tick;
} lcd_inflight_msg_t;

extern QueueHandle_t lcd_queue;
extern QueueHandle_t free_buf_queue;
extern QueueHandle_t lcd_inflight_queue;

void framebuffer_init(void);

uint8_t *lcd_get_free_buffer(void);
void lcd_release_buffer(uint8_t *buf);

QueueHandle_t lcd_queue;
QueueHandle_t free_buf_queue;
QueueHandle_t lcd_inflight_queue;

static uint8_t *lcd_buf_pool[LCD_BUF_NUM];

void framebuffer_init(void)
{
    for (int i = 0; i < LCD_BUF_NUM; i++)
    {
        lcd_buf_pool[i] = heap_caps_malloc(LCD_H_RES *LCD_BUF_LINES *2,MALLOC_CAP_DMA);

        if (!lcd_buf_pool[i])
        {
            printf("alloc fb[%d] fail\r\n",i);

            while (1)
            {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }

        ESP_LOGI(TAG, "fb[%d]=%p", i, lcd_buf_pool[i]);

        xQueueSend(free_buf_queue, &lcd_buf_pool[i], portMAX_DELAY);
    }

    log_internal_heap("after LCD DMA buffers");
}

uint8_t *lcd_get_free_buffer(void)
{
    uint8_t *buf = NULL;

    xQueueReceive(free_buf_queue, &buf, portMAX_DELAY);

    return buf;
}

void lcd_release_buffer(uint8_t *buf)
{
    xQueueSend(free_buf_queue, &buf, portMAX_DELAY);
}

static bool lcd_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                 esp_lcd_panel_io_event_data_t *edata,
                                 void *user_ctx)
{
    lcd_inflight_msg_t msg = {0};
    BaseType_t task_woken = pdFALSE;

    if (xQueueReceiveFromISR(lcd_inflight_queue, &msg, &task_woken) == pdTRUE)
    {
        if (msg.frame_end)
        {
            ++lcd_video_frames_done;
            last_video_pipeline_ms =
                (uint32_t)((xTaskGetTickCountFromISR() -
                            msg.frame_start_tick) * portTICK_PERIOD_MS);
        }

        xQueueSendFromISR(free_buf_queue, &msg.buf, &task_woken);
    }

    return task_woken == pdTRUE;
}

static void lcd_queue_solid_rect(uint16_t x,
                                 uint16_t y,
                                 uint16_t width,
                                 uint16_t height,
                                 uint16_t color)
{
    while (height > 0)
    {
        const uint16_t block_height =
            height > LCD_BUF_LINES ? LCD_BUF_LINES : height;
        uint16_t *buf = (uint16_t *)lcd_get_free_buffer();

        for (uint32_t i = 0; i < (uint32_t)width * block_height; i++)
        {
            buf[i] = color;
        }

        lcd_flush_msg_t msg =
        {
            .buf = (uint8_t *)buf,
            .x = x,
            .y = y,
            .width = width,
            .height = block_height,
        };

        xQueueSend(lcd_queue, &msg, portMAX_DELAY);
        y += block_height;
        height -= block_height;
    }
}

static void lcd_draw_horizontal_line(uint16_t x,
                                     uint16_t y,
                                     uint16_t length,
                                     uint16_t thickness,
                                     uint16_t color)
{
    lcd_queue_solid_rect(x, y, length, thickness, color);
}

static void lcd_draw_vertical_line(uint16_t x,
                                   uint16_t y,
                                   uint16_t length,
                                   uint16_t thickness,
                                   uint16_t color)
{
    lcd_queue_solid_rect(x, y, thickness, length, color);
}

/* The screen coordinates follow the same 180-degree setting as LCD text. */
static void lcd_unlock_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (sys_cfg.rotation == ROTATION_180)
    {
        x = LCD_H_RES - x - w;
        y = LCD_V_RES - y - h;
    }
    lcd_queue_solid_rect(x, y, w, h, color);
}

static void lcd_draw_connecting_screen(void)
{
    const bool en = sys_ui_is_english();
    lcd_fill_screen(COLOR_BLACK);
    if (en)
    {
        lcd_set_text_pos_color(48, 72, "Searching for drone Wi-Fi...", COLOR_CYAN);
        lcd_set_text_pos_color(40, 106, "Power on drone near controller", COLOR_WHITE);
        lcd_set_text_pos_color(48, 150, "Hold button: Controller menu", COLOR_GRAY);
    }
    else
    {
        lcd_set_text_pos_color(60, 72, "正在搜索并连接无人机...", COLOR_CYAN);
        lcd_set_text_pos_color(48, 106, "请开启无人机电源并靠近遥控器", COLOR_WHITE);
        lcd_set_text_pos_color(68, 150, "长按按键:进入遥控器设置", COLOR_GRAY);
    }
}

static void lcd_draw_unlock_guide(void)
{
    const bool en = sys_ui_is_english();
    lcd_fill_screen(COLOR_BLACK);
    if (en)
    {
        lcd_set_text_pos_color(40, 6, "Drone Connected - Unlock Guide", COLOR_CYAN);
    }
    else
    {
        lcd_set_text_pos_color(40, 6, "无人机已连接 · 遥控器解锁引导", COLOR_CYAN);
    }

    /* Draw the stick gates, neutral positions, and outward arrows. */
    for (unsigned stick = 0; stick < 2; ++stick)
    {
        const int x = stick == 0 ? 80 : 240;
        const int tip = x + (stick == 0 ? -55 : 55);
        const int back = stick == 0 ? 1 : -1;
        lcd_unlock_rect(x - 28, 34, 56, 2, COLOR_WHITE);
        lcd_unlock_rect(x - 28, 88, 56, 2, COLOR_WHITE);
        lcd_unlock_rect(x - 28, 34, 2, 56, COLOR_WHITE);
        lcd_unlock_rect(x + 26, 34, 2, 56, COLOR_WHITE);
        lcd_unlock_rect(x - 7, 54, 14, 14, COLOR_CYAN);
        lcd_unlock_rect(stick == 0 ? tip : x, 59, 55, 4, COLOR_GREEN);
        for (int step = 0; step < 11; ++step)
        {
            const int head_x = tip + step * back;
            lcd_unlock_rect(head_x, 61 - step, 3, 2 * step + 1, COLOR_GREEN);
        }
    }

    if (en)
    {
        lcd_set_text_pos_color(8, 98, "L:Throttle(no-center)", COLOR_YELLOW);
        lcd_set_text_pos_color(184, 98, "R:Move F/B/L/R", COLOR_WHITE);
        lcd_set_text_pos_color(8, 118, "Up/Dn:Alt  L/R:Yaw", COLOR_GRAY);
        lcd_set_text_pos_color(184, 118, "Auto-centers", COLOR_GRAY);
        lcd_set_text_pos_color(32, 144, "Unlock: Push both sticks outward", COLOR_GREEN);
        lcd_set_text_pos_color(28, 166, "Takeoff/Land: Double-click button", COLOR_WHITE);
        lcd_set_text_pos_color(56, 188, "Hold button: Open Settings", COLOR_GRAY);
    }
    else
    {
        lcd_set_text_pos_color(8, 98, "左杆:油门(上下不回中)", COLOR_YELLOW);
        lcd_set_text_pos_color(180, 98, "右杆:前后左右移动", COLOR_WHITE);
        lcd_set_text_pos_color(8, 118, "上下控高 / 左右转向", COLOR_GRAY);
        lcd_set_text_pos_color(180, 118, "松手回中定点悬停", COLOR_GRAY);
        lcd_set_text_pos_color(44, 144, "解锁操作:两摇杆同时向外拨到底", COLOR_GREEN);
        lcd_set_text_pos_color(40, 166, "起飞/降落:解锁后双击按键最稳妥", COLOR_WHITE);
        lcd_set_text_pos_color(68, 188, "长按按键:进入遥控器设置", COLOR_GRAY);
    }
}

static void lcd_draw_test_pattern(uint8_t screen_index)
{
    static const uint16_t background_colors[LCD_TEST_SCREEN_COUNT] =
    {
        0x00F8, /* red   */
        0xE007, /* green */
        0x1F00, /* blue  */
    };
    const uint16_t hook_color = 0xFFFF;

    if (screen_index >= LCD_TEST_SCREEN_COUNT)
    {
        return;
    }

    /* Background is also submitted through lcd_queue in 16-line blocks. */
    lcd_queue_solid_rect(0,
                         0,
                         LCD_H_RES,
                         LCD_V_RES,
                         background_colors[screen_index]);

    /* Top-left and top-right corners. */
    lcd_draw_horizontal_line(0, 0,
                             LCD_TEST_HOOK_LENGTH,
                             LCD_TEST_HOOK_THICKNESS,
                             hook_color);
    lcd_draw_vertical_line(0, 0,
                           LCD_TEST_HOOK_LENGTH,
                           LCD_TEST_HOOK_THICKNESS,
                           hook_color);
    lcd_draw_horizontal_line(LCD_H_RES - LCD_TEST_HOOK_LENGTH, 0,
                             LCD_TEST_HOOK_LENGTH,
                             LCD_TEST_HOOK_THICKNESS,
                             hook_color);
    lcd_draw_vertical_line(LCD_H_RES - LCD_TEST_HOOK_THICKNESS, 0,
                           LCD_TEST_HOOK_LENGTH,
                           LCD_TEST_HOOK_THICKNESS,
                           hook_color);

    /* Bottom-left and bottom-right corners. */
    lcd_draw_horizontal_line(0, LCD_V_RES - LCD_TEST_HOOK_THICKNESS,
                             LCD_TEST_HOOK_LENGTH,
                             LCD_TEST_HOOK_THICKNESS,
                             hook_color);
    lcd_draw_vertical_line(0, LCD_V_RES - LCD_TEST_HOOK_LENGTH,
                           LCD_TEST_HOOK_LENGTH,
                           LCD_TEST_HOOK_THICKNESS,
                           hook_color);
    lcd_draw_horizontal_line(LCD_H_RES - LCD_TEST_HOOK_LENGTH,
                             LCD_V_RES - LCD_TEST_HOOK_THICKNESS,
                             LCD_TEST_HOOK_LENGTH,
                             LCD_TEST_HOOK_THICKNESS,
                             hook_color);
    lcd_draw_vertical_line(LCD_H_RES - LCD_TEST_HOOK_THICKNESS,
                           LCD_V_RES - LCD_TEST_HOOK_LENGTH,
                           LCD_TEST_HOOK_LENGTH,
                           LCD_TEST_HOOK_THICKNESS,
                           hook_color);

    lcd_reset_text_slot();
}

static void lcd_flush_task(void *arg)
{
    lcd_flush_msg_t msg;

    while (1)
    {
        if (xQueueReceive(
                lcd_queue,
                &msg,
                portMAX_DELAY))
        {
            lcd_inflight_msg_t inflight =
            {
                .buf = msg.buf,
                .frame_end = msg.frame_end,
                .frame_start_tick = msg.frame_start_tick,
            };

            xQueueSend(lcd_inflight_queue, &inflight, portMAX_DELAY);

            esp_lcd_panel_draw_bitmap(panel_handle,
                msg.x,msg.y,
                msg.x + msg.width,msg.y + msg.height,
                msg.buf);
        }
    }
}

static void lcd_init(void)
{
    lcd_spi_init();

    esp_lcd_panel_io_spi_config_t io_config = 
    {
        .dc_gpio_num = CONFIG_PIN_LCD_DC,
        .cs_gpio_num = CONFIG_PIN_LCD_CS, 
        .pclk_hz = LCD_PIXEL_CLOCK_HZ, 
        .lcd_cmd_bits = LCD_CMD_BITS,
        .lcd_param_bits = LCD_PARAM_BITS, 
        .spi_mode = 0, 
        .trans_queue_depth = 10,
        .on_color_trans_done = lcd_color_trans_done,
    };

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_io_spi(
            (esp_lcd_spi_bus_handle_t)LCD_HOST,
            &io_config,
            &io_handle));

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = CONFIG_PIN_LCD_RST,

        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,

        .bits_per_pixel = BITS_PER_PIXEL,
    };

    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle,&panel_config,&panel_handle));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));

    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));

    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));

    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(panel_handle, 0, 0));
    
    esp_lcd_panel_swap_xy(panel_handle, true);

    /*使能sway后，xy传入的参数交换了*/

    if (ROTATION_0 == sys_cfg.rotation)
    {
        esp_lcd_panel_mirror(panel_handle, true, false);
    }
    else
    {
        esp_lcd_panel_swap_xy(panel_handle, true); 
        esp_lcd_panel_mirror(panel_handle, false, true);
    } 
 
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true)); 

    framebuffer_init(); 
    
    xTaskCreate(lcd_flush_task,"lcd_flush",4096,NULL,6,NULL);

    #if LCD_TEST_ENABLE 

    xTaskCreate(
        test_lcd_task_s,
        "lcd_test",
        4096,
        NULL,
        5,
        NULL);  
    
    #endif  
} 

#if 0
[HEAP] after task creation: free=160924, min=160924, largest=114688
wifi scan started
[HEAP] after LCD DMA buffers: free=101380, min=101380, largest=73728
[HEAP] after JPEG receive buffer: free=76188, min=76188, largest=53248
#endif

#define VIDEO_PORT         5000
#define MAX_PACKET_SIZE    1400

#define JPEG_MAX_SIZE      (32 * 1024)

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "esp_jpeg_common.h"
#include "esp_jpeg_dec.h"

typedef struct
{
    uint32_t frame_id;
    uint32_t total_size;
    uint16_t total_packets;
    uint16_t seq_num;
    uint16_t data_len;
} __attribute__((packed)) packet_header_t;

typedef struct
{
    char top_text[72];
    uint16_t top_color;
    char guide1[72];
    uint16_t guide1_color;
    char guide2[72];
    uint16_t guide2_color;
    char yaw_text[24];
    uint16_t yaw_color;
    char battery_text[24];
    uint16_t battery_color;
    char altitude_text[24];
    uint16_t altitude_color;
    char mode_text[24];
    uint16_t mode_color;
    bool show_gauge;
    bool is_assisted;
    bool neutral_latched;
    bool manual_armed;
    uint16_t stick_y_raw;
} flight_hud_snapshot_t;

static void osd_dim_rect_stripe(uint8_t *fb,
                                int fb_width,
                                int block_lines,
                                int block_y,
                                int rx,
                                int ry,
                                int rw,
                                int rh)
{
    if (!fb || rw <= 0 || rh <= 0)
    {
        return;
    }
    if (ROTATION_180 == sys_cfg.rotation)
    {
        rx = LCD_H_RES - rx - rw;
        ry = LCD_V_RES - ry - rh;
    }
    int x0 = rx < 0 ? 0 : rx;
    int x1 = (rx + rw) > fb_width ? fb_width : (rx + rw);
    int y0 = ry < block_y ? block_y : ry;
    int y1 = (ry + rh) > (block_y + block_lines) ? (block_y + block_lines) : (ry + rh);
    if (x0 >= x1 || y0 >= y1)
    {
        return;
    }
    uint16_t *dst = (uint16_t *)fb;
    for (int sy = y0; sy < y1; ++sy)
    {
        uint16_t *row = dst + (sy - block_y) * fb_width;
        for (int sx = x0; sx < x1; ++sx)
        {
            const uint16_t px = row[sx];
            const uint16_t native = __builtin_bswap16(px);
            const uint16_t dimmed = (uint16_t)((native & 0xE79CU) >> 2);
            row[sx] = __builtin_bswap16(dimmed);
        }
    }
}

static void osd_fill_rect_stripe(uint8_t *fb,
                                 int fb_width,
                                 int block_lines,
                                 int block_y,
                                 int rx,
                                 int ry,
                                 int rw,
                                 int rh,
                                 uint16_t color)
{
    if (!fb || rw <= 0 || rh <= 0)
    {
        return;
    }
    if (ROTATION_180 == sys_cfg.rotation)
    {
        rx = LCD_H_RES - rx - rw;
        ry = LCD_V_RES - ry - rh;
    }
    int x0 = rx < 0 ? 0 : rx;
    int x1 = (rx + rw) > fb_width ? fb_width : (rx + rw);
    int y0 = ry < block_y ? block_y : ry;
    int y1 = (ry + rh) > (block_y + block_lines) ? (block_y + block_lines) : (ry + rh);
    if (x0 >= x1 || y0 >= y1)
    {
        return;
    }
    uint16_t *dst = (uint16_t *)fb;
    for (int sy = y0; sy < y1; ++sy)
    {
        uint16_t *row = dst + (sy - block_y) * fb_width;
        for (int sx = x0; sx < x1; ++sx)
        {
            row[sx] = color;
        }
    }
}

/* Visualizes the vertically non-centering left throttle stick (y = 52..175)
 * and clearly marks the Green Hover Zone (1750..2450 -> y = 105..126). */
static void osd_draw_throttle_gauge_stripe(uint8_t *fb,
                                           int fb_width,
                                           int block_lines,
                                           int block_y,
                                           const flight_hud_snapshot_t *hud)
{
    if (!hud || !hud->show_gauge)
    {
        return;
    }
    if (block_y >= 178 || (block_y + block_lines) <= 50)
    {
        return;
    }

    osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 3, 52, 8, 124, COLOR_BLACK);
    osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 4, 54, 6, 120, COLOR_TRACK_BG);

    uint16_t raw = hud->stick_y_raw;
    if (raw >= 60000U || raw < THROTTLE_INPUT_MIN)
    {
        raw = THROTTLE_INPUT_MIN;
    }
    else if (raw > THROTTLE_INPUT_MAX)
    {
        raw = THROTTLE_INPUT_MAX;
    }
    const int pos_y = 173 - (int)(((uint32_t)(raw - THROTTLE_INPUT_MIN) * 119U) /
                                  (THROTTLE_INPUT_MAX - THROTTLE_INPUT_MIN));

    if (hud->is_assisted)
    {
        /* Green Hover Zone: 1750..2450 maps to y = 105..126 */
        osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 4, 105, 6, 22, COLOR_DARK_GREEN);
        osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 3, 105, 8, 1, COLOR_GREEN);
        osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 3, 126, 8, 1, COLOR_GREEN);
        osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 3, 115, 9, 1, COLOR_GREEN);

        if (hud->neutral_latched)
        {
            osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 3, 113, 8, 5, COLOR_GREEN);
            osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 2, pos_y - 1, 10, 3, COLOR_GRAY);
        }
        else
        {
            uint16_t cur_color = COLOR_GREEN;
            if (raw > ASSISTED_STICK_CENTER_HIGH)
            {
                cur_color = COLOR_CYAN;
            }
            else if (raw < ASSISTED_STICK_CENTER_LOW)
            {
                cur_color = COLOR_YELLOW;
            }
            osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 2, pos_y - 2, 10, 5, cur_color);
        }
    }
    else
    {
        if (hud->manual_armed && pos_y < 173)
        {
            osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 4, pos_y, 6, 174 - pos_y, COLOR_CYAN);
        }
        osd_fill_rect_stripe(fb, fb_width, block_lines, block_y, 2, pos_y - 2, 10, 4,
                             hud->manual_armed ? COLOR_WHITE : COLOR_YELLOW);
    }
}

static void build_flight_hud_snapshot(flight_hud_snapshot_t *hud, bool video_active)
{
    memset(hud, 0, sizeof(*hud));
    hud->top_color = COLOR_WHITE;
    hud->guide1_color = COLOR_WHITE;
    hud->guide2_color = COLOR_WHITE;
    hud->yaw_color = COLOR_GRAY;
    hud->battery_color = COLOR_WHITE;
    hud->altitude_color = COLOR_WHITE;
    hud->mode_color = COLOR_WHITE;

    _sys_lock(0);
    const uint8_t cur_state = sys_get_state();
    _sys_unlock();

    const bool wf_connected = wifi_is_connected();
    const uint8_t flight_mode = udp_get_drone_flight_mode();
    const bool is_assisted = (flight_mode == DRONE_FLIGHT_MODE_ALTHOLD ||
                              flight_mode == DRONE_FLIGHT_MODE_POSHOLD);
    const bool is_holding = udp_is_drone_altitude_holding();
    const bool is_taking_off = udp_is_drone_taking_off();
    const bool is_landing = udp_is_drone_landing();
    const uint32_t armed_idle_ms = udp_get_drone_armed_idle_ms();
    const uint8_t poshold_phase = udp_get_drone_poshold_phase();
    const uint16_t stick_y = joy_thrust.y_raw;
    const uint16_t raw_assisted_thrust = thrust_value_assisted(stick_y);
    const bool neutral_latched = assisted_neutral_latch;
    const bool manual_armed = manual_zero_armed;
    const TickType_t now = xTaskGetTickCount();

    const bool en = sys_ui_is_english();
    hud->show_gauge = (cur_state == S_FREE_CONTROL);
    hud->is_assisted = is_assisted;
    hud->neutral_latched = neutral_latched;
    hud->manual_armed = manual_armed;
    hud->stick_y_raw = stick_y;

    if (cur_state == S_LOCKED)
    {
        snprintf(hud->top_text, sizeof(hud->top_text),
                 en ? "Waiting for unlock" : "等待摇杆解锁");
        hud->top_color = COLOR_YELLOW;
    }
    else if (udp_get_status_hint(hud->top_text, sizeof(hud->top_text)))
    {
        hud->top_color = (strncmp(hud->top_text, "体检正常", strlen("体检正常")) == 0 ||
                          strncmp(hud->top_text, "Motor check OK", strlen("Motor check OK")) == 0)
            ? COLOR_GREEN
            : COLOR_YELLOW;
    }
    else if (video_camera_error)
    {
        snprintf(hud->top_text, sizeof(hud->top_text),
                 en ? "Camera connect failed" : "摄像头连接异常");
        hud->top_color = COLOR_RED;
    }
    else if (video_active)
    {
        const uint32_t fps = video_display_fps_x10;
        if (fps > 0)
        {
            snprintf(hud->top_text, sizeof(hud->top_text),
                     en ? "FPS: %lu.%lu" : "帧率: %lu.%lu",
                     (unsigned long)(fps / 10U), (unsigned long)(fps % 10U));
        }
        else
        {
            snprintf(hud->top_text, sizeof(hud->top_text),
                     en ? "FPS: --" : "帧率: --");
        }
        hud->top_color = COLOR_WHITE;
    }
    else if (wf_connected)
    {
        snprintf(hud->top_text, sizeof(hud->top_text),
                 en ? "Waiting for video..." : "等待图传画面...");
        hud->top_color = COLOR_YELLOW;
    }

    if (cur_state == S_FREE_CONTROL && wf_connected)
    {
        const bool steady_hover = is_assisted && is_holding && !is_landing &&
            (neutral_latched || raw_assisted_thrust == ALT_HOLD_THRUST_CENTER);
        if (steady_hover)
        {
            if (flight_steady_since_tick == 0)
            {
                flight_steady_since_tick = now;
            }
        }
        else
        {
            flight_steady_since_tick = 0;
        }
        const bool show_full_hover_tips =
            (flight_steady_since_tick == 0) ||
            ((now - flight_steady_since_tick) < pdMS_TO_TICKS(8000U));

        if (is_assisted)
        {
            if (is_landing)
            {
                snprintf(hud->guide1, sizeof(hud->guide1),
                         en ? "Auto landing... wait for stop" : "正在自动降落... 触地后自动停桨");
                hud->guide1_color = COLOR_YELLOW;
                snprintf(hud->guide2, sizeof(hud->guide2),
                         en ? "Pull non-centering L-stick down" : "停桨后请将不回中的左杆下拉到底");
                hud->guide2_color = COLOR_WHITE;
            }
            else if (is_taking_off)
            {
                snprintf(hud->guide1, sizeof(hud->guide1),
                         en ? "Auto takeoff... R-stick trims XY" : "正在自动起飞... 右杆可微调位置");
                hud->guide1_color = COLOR_CYAN;
                snprintf(hud->guide2, sizeof(hud->guide2),
                         en ? "Double-click button to land" : "如需随时降落:双击按键即可降落");
                hud->guide2_color = COLOR_WHITE;
            }
            else if (is_holding)
            {
                if (neutral_latched)
                {
                    if (show_full_hover_tips)
                    {
                        snprintf(hud->guide1, sizeof(hud->guide1),
                                 en ? "Hovering! R-stick moves F/B/L/R" : "自动悬停中! 右杆:前后左右平移");
                        hud->guide1_color = COLOR_GREEN;
                        snprintf(hud->guide2, sizeof(hud->guide2),
                                 en ? "2xClick:Land | L->Green:Alt ctrl" : "降落:双击按键 | 调高:左杆推到绿区");
                        hud->guide2_color = COLOR_WHITE;
                    }
                    else
                    {
                        snprintf(hud->guide2, sizeof(hud->guide2),
                                 en ? "2xClick:Land | L->Green:Altitude" : "降落:双击按键 | 调高度:左杆推至绿区");
                        hud->guide2_color = COLOR_WHITE;
                    }
                }
                else if (raw_assisted_thrust > ALT_HOLD_THRUST_CENTER)
                {
                    snprintf(hud->guide1, sizeof(hud->guide1),
                             en ? "Climbing: pull L to green=hover" : "上升中:左杆不回中,拉回绿区即悬停");
                    hud->guide1_color = COLOR_CYAN;
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "Land: 2xClick or pull L all down" : "降落:双击按键 或将左杆下拉到底");
                    hud->guide2_color = COLOR_WHITE;
                }
                else if (raw_assisted_thrust < ALT_HOLD_THRUST_CENTER)
                {
                    snprintf(hud->guide1, sizeof(hud->guide1),
                             en ? "Descending: push L to green=hover" : "下降中:推回左侧绿区即可恢复悬停");
                    hud->guide1_color = COLOR_YELLOW;
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "Hold L at bottom to touch & stop" : "继续下拉到底保持,触地自动停桨降落");
                    hud->guide2_color = COLOR_WHITE;
                }
                else if (show_full_hover_tips)
                {
                    snprintf(hud->guide1, sizeof(hud->guide1),
                             en ? "Hover (L in green) R-stick moves" : "悬停中(左杆在绿区) 右杆控前后左右");
                    hud->guide1_color = COLOR_GREEN;
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "Land: 2xClick or hold L at bottom" : "降落:双击按键  或左杆下拉到底保持");
                    hud->guide2_color = COLOR_WHITE;
                }
                else
                {
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "2xClick:Land | L-stick:Up/Down" : "双击按键:降落 | 左杆:上推升 下拉降");
                    hud->guide2_color = COLOR_WHITE;
                }
            }
            else
            {
                if (!assisted_stick_ready && raw_assisted_thrust > 35000U)
                {
                    snprintf(hud->guide1, sizeof(hud->guide1),
                             en ? "Landed: pull L-stick down first" : "已降落:左杆不回中,请先拉回底部");
                    hud->guide1_color = COLOR_YELLOW;
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "Then 2xClick button to takeoff" : "拉回后双击按键可再次一键起飞");
                    hud->guide2_color = COLOR_WHITE;
                }
                else if (poshold_phase == DRONE_POSHOLD_PHASE_ESTOP)
                {
                    snprintf(hud->guide1, sizeof(hud->guide1),
                             en ? "Safety lock: pull L-stick down" : "保护锁定:请将左杆下拉到底解锁");
                    hud->guide1_color = COLOR_YELLOW;
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "Keep level, then 2xClick takeoff" : "放平机身,解锁后双击按键起飞");
                    hud->guide2_color = COLOR_WHITE;
                }
                else if (armed_idle_ms > 0U)
                {
                    snprintf(hud->guide1, sizeof(hud->guide1),
                             en ? "Motor check... keep drone level" : "电机体检中... 请保持机身水平静置");
                    hud->guide1_color = COLOR_YELLOW;
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "2xClick:Takeoff | Hold:Stop check" : "双击按键:直接起飞 | 长按:停止体检");
                    hud->guide2_color = COLOR_WHITE;
                }
                else
                {
                    snprintf(hud->guide1, sizeof(hud->guide1),
                             en ? "Takeoff: 2xClick or push L>green" : "起飞:双击按键(推荐) 或左杆推过绿区");
                    hud->guide1_color = COLOR_CYAN;
                    snprintf(hud->guide2, sizeof(hud->guide2),
                             en ? "L no-center | 1x:Yaw Hold:Check" : "左杆上下不回中 | 单击:转向 长按:体检");
                    hud->guide2_color = COLOR_WHITE;
                }
            }
        }
        else
        {
            if (!manual_armed)
            {
                snprintf(hud->guide1, sizeof(hud->guide1),
                         en ? "L no-center: pull down to zero" : "左杆上下不回中:请先下拉到底归零");
                hud->guide1_color = COLOR_YELLOW;
                snprintf(hud->guide2, sizeof(hud->guide2),
                         en ? "Then ease L up; pull down to stop" : "归零后缓推左杆起飞,下拉到底停桨");
                hud->guide2_color = COLOR_WHITE;
            }
            else if (stick_y <= THROTTLE_INPUT_MIN + 50U)
            {
                snprintf(hud->guide1, sizeof(hud->guide1),
                         en ? "Stabilize: ease L up, down=land" : "自稳模式:缓推左杆起飞 下拉到底降落");
                hud->guide1_color = COLOR_CYAN;
                snprintf(hud->guide2, sizeof(hud->guide2),
                         en ? "L no-center! 1x:Yaw Hold:Check" : "左杆不回中勿猛推 | 单击转向 长按体检");
                hud->guide2_color = COLOR_WHITE;
            }
            else
            {
                snprintf(hud->guide2, sizeof(hud->guide2),
                         en ? "Manual throttle: pull L down=land" : "手动油门(左杆不回中) 下拉到底降落");
                hud->guide2_color = COLOR_WHITE;
            }
        }
    }

    if (cur_state == S_FREE_CONTROL)
    {
        if (yaw_locked)
        {
            snprintf(hud->yaw_text, sizeof(hud->yaw_text), en ? "Yaw:Off" : "转向:关");
            hud->yaw_color = COLOR_GRAY;
        }
        else
        {
            snprintf(hud->yaw_text, sizeof(hud->yaw_text), en ? "Yaw:On" : "转向:开");
            hud->yaw_color = COLOR_GREEN;
        }

        if (flight_mode == DRONE_FLIGHT_MODE_POSHOLD)
        {
            snprintf(hud->mode_text, sizeof(hud->mode_text), en ? "POSHOLD" : "定点模式");
            hud->mode_color = COLOR_GREEN;
        }
        else if (flight_mode == DRONE_FLIGHT_MODE_ALTHOLD)
        {
            snprintf(hud->mode_text, sizeof(hud->mode_text), en ? "ALTHOLD" : "定高模式");
            hud->mode_color = COLOR_CYAN;
        }
        else if (sys_cfg.carefree)
        {
            snprintf(hud->mode_text, sizeof(hud->mode_text), en ? "CAREFREE" : "无头自稳");
            hud->mode_color = COLOR_YELLOW;
        }
        else
        {
            snprintf(hud->mode_text, sizeof(hud->mode_text), en ? "MANUAL" : "自稳模式");
            hud->mode_color = COLOR_WHITE;
        }
    }

    if (wf_connected)
    {
        const uint32_t battery_mv = udp_get_battery_voltage_mv();
        if (battery_mv > 0U)
        {
            const uint32_t tenths = (battery_mv + 50U) / 100U;
            snprintf(hud->battery_text, sizeof(hud->battery_text),
                     en ? "%lu.%luV" : "电%lu.%lu伏",
                     (unsigned long)(tenths / 10U), (unsigned long)(tenths % 10U));
            hud->battery_color = battery_mv < 3350U ? COLOR_RED
                               : (battery_mv < 3550U ? COLOR_YELLOW : COLOR_WHITE);
        }
        else
        {
            snprintf(hud->battery_text, sizeof(hud->battery_text),
                     en ? "--.-V" : "电--伏");
            hud->battery_color = COLOR_GRAY;
        }

        int32_t relative_height_mm = 0;
        if (udp_get_alt_hold_relative_height_mm(&relative_height_mm))
        {
            snprintf(hud->altitude_text, sizeof(hud->altitude_text),
                     en ? "%.1fm" : "高%.1f米",
                     relative_height_mm / 1000.0f);
            hud->altitude_color = is_holding ? COLOR_GREEN : COLOR_WHITE;
        }
    }
}

static esp_err_t jpeg_decode_to_lcd(
    uint8_t *jpeg_data,
    uint32_t jpeg_size,
    TickType_t frame_start_tick,
    uint8_t **persist_block_buf,
    int *persist_block_cap)
{
    esp_err_t decode_result = ESP_OK;

    jpeg_error_t ret;

    jpeg_dec_config_t config = DEFAULT_JPEG_DEC_CONFIG();

    config.output_type = JPEG_PIXEL_FORMAT_RGB565_BE;

    config.block_enable = true;

    jpeg_dec_handle_t jpeg_dec = NULL;

    ret = jpeg_dec_open(
        &config,
        &jpeg_dec);

    if (ret != JPEG_ERR_OK)
    {
        printf("open dec failed\r\n");

        return ESP_FAIL;
    }

    jpeg_dec_io_t io = {0};

    jpeg_dec_header_info_t info = {0};

    io.inbuf = jpeg_data;
    io.inbuf_len = jpeg_size;

    ret = jpeg_dec_parse_header(
        jpeg_dec,
        &io,
        &info);

    if (ret != JPEG_ERR_OK)
    { 
        printf("dec ret:%d\r\n", ret);

        jpeg_dec_close(jpeg_dec);
        return ESP_FAIL;
    }

    if (info.width != LCD_H_RES || info.height != LCD_V_RES)
    {
        ESP_LOGE(TAG, "Unsupported JPEG size: %ux%u (LCD: %ux%u)",
                 info.width, info.height, LCD_H_RES, LCD_V_RES);
        jpeg_dec_close(jpeg_dec);
        return ESP_ERR_INVALID_SIZE;
    }
 
    const int row_bytes = info.width * sizeof(uint16_t);
    const int lcd_buf_bytes = LCD_BUF_LINES * row_bytes;
    int outbuf_len = 0;
    ret = jpeg_dec_get_outbuf_len(jpeg_dec, &outbuf_len);
    if (ret != JPEG_ERR_OK || outbuf_len <= 0 ||
        outbuf_len > lcd_buf_bytes || outbuf_len % row_bytes != 0)
    {
        ESP_LOGE(TAG, "Invalid JPEG block capacity: ret=%d size=%d", ret, outbuf_len);
        jpeg_dec_close(jpeg_dec);
        return ESP_ERR_INVALID_SIZE;
    }

    if (*persist_block_buf == NULL || *persist_block_cap < outbuf_len)
    {
        if (*persist_block_buf != NULL)
        {
            jpeg_free_align(*persist_block_buf);
            *persist_block_buf = NULL;
            *persist_block_cap = 0;
        }
        *persist_block_buf = jpeg_calloc_align(outbuf_len, 16);
        if (*persist_block_buf == NULL)
        {
            printf("calloc block_buf failed\r\n");
            jpeg_dec_close(jpeg_dec);
            return ESP_FAIL;
        }
        *persist_block_cap = outbuf_len;
    }

    uint8_t *block_buf = *persist_block_buf;
    io.outbuf = block_buf;

    int process_count = 0; 

    ret = jpeg_dec_get_process_count(jpeg_dec, &process_count);

    if ((ret != JPEG_ERR_OK) ||
        (process_count <= 0))
    {
        printf("get_process ret:%d, process_count:%d\r\n", ret, process_count);
        jpeg_dec_close(jpeg_dec);
        return ESP_FAIL;
    }

    /* Build one immutable OSD snapshot per JPEG frame. */
    flight_hud_snapshot_t hud;
    build_flight_hud_snapshot(&hud, true);
    const uint16_t top_w = lcd_measure_text_px(hud.top_text);
    const uint16_t g1_w = lcd_measure_text_px(hud.guide1);
    const uint16_t g2_w = lcd_measure_text_px(hud.guide2);

    const uint8_t flip_flags = camera_flip_current();
    const bool flip_enabled = (flip_flags & CAMERA_FLIP_ENABLED) != 0;
    const bool flip_horizontal = flip_enabled && (flip_flags & CAMERA_FLIP_HORIZONTAL);
    const bool flip_vertical = flip_enabled && (flip_flags & CAMERA_FLIP_VERTICAL);
    int current_y = 0;
    int stripe_y = 0;
    int stripe_lines = 0;
    uint8_t *fb = NULL;

    for (int i = 0; i < process_count; i++)
    {
        ret = jpeg_dec_process(jpeg_dec, &io);
        if (ret != JPEG_ERR_OK)
        {
            ESP_LOGE(TAG, "JPEG block decode failed: ret=%d, block=%d/%d",
                     ret, i + 1, process_count);
            decode_result = ESP_FAIL;
            break;
        }

        const int block_lines = io.out_size / row_bytes;
        if (io.out_size <= 0 || io.out_size > outbuf_len ||
            io.out_size % row_bytes != 0 ||
            current_y + block_lines > info.height ||
            stripe_lines + block_lines > LCD_BUF_LINES)
        {
            ESP_LOGE(TAG, "Invalid JPEG block: size=%d, lines=%d, y=%d",
                     io.out_size, block_lines, current_y);
            decode_result = ESP_ERR_INVALID_SIZE;
            break;
        }

        if (fb == NULL)
        {
            fb = lcd_get_free_buffer();
            stripe_y = current_y;
        }

        /* For vertical flip, assemble each stripe from its bottom end. */
        const int dst_line = flip_vertical ?
            LCD_BUF_LINES - stripe_lines - block_lines : stripe_lines;
        uint8_t *dest = fb + dst_line * row_bytes;
        if (!flip_horizontal && !flip_vertical)
        {
            memcpy(dest, block_buf, io.out_size);
        }
        else
        {
            for (int row = 0; row < block_lines; ++row)
            {
                const int source_row = flip_vertical ? block_lines - 1 - row : row;
                const uint8_t *source = block_buf + source_row * row_bytes;
                uint8_t *dest_row = dest + row * row_bytes;
                if (!flip_horizontal)
                {
                    memcpy(dest_row, source, row_bytes);
                    continue;
                }

                const uint16_t *source_pixels = (const uint16_t *)source;
                uint16_t *dest_pixels = (uint16_t *)dest_row;
                for (int x = 0; x < info.width; ++x)
                    dest_pixels[x] = source_pixels[info.width - 1 - x];
            }
        }

        stripe_lines += block_lines;
        current_y += block_lines;
        const bool last_block = i + 1 == process_count;
        if (!last_block && (LCD_BUF_LINES - stripe_lines) * row_bytes >= outbuf_len)
            continue;

        if (last_block && current_y != info.height)
        {
            decode_result = ESP_ERR_INVALID_SIZE;
            break;
        }

        /* The DMA queue owns the base pointer, even for the short final stripe. */
        if (flip_vertical && stripe_lines != LCD_BUF_LINES)
        {
            memmove(fb, fb + (LCD_BUF_LINES - stripe_lines) * row_bytes,
                    stripe_lines * row_bytes);
        }
        const int display_y = flip_vertical ? info.height - current_y : stripe_y;

        if (top_w > 0U)
        {
            osd_dim_rect_stripe(fb, info.width, stripe_lines, display_y,
                                0, 0, (int)top_w + 8, FONT_H + 1);
            lcd_set_text_osd_color(fb, info.width, stripe_lines, display_y,
                                   4, 0, hud.top_text, hud.top_color);
        }

        osd_draw_throttle_gauge_stripe(fb, info.width, stripe_lines, display_y, &hud);

        if (g1_w > 0U)
        {
            osd_dim_rect_stripe(fb, info.width, stripe_lines, display_y,
                                LCD_GUIDE_TEXT_X - 3, LCD_GUIDE_LINE1_Y - 1,
                                (int)g1_w + 6, FONT_H + 1);
            lcd_set_text_osd_color(fb, info.width, stripe_lines, display_y,
                                   LCD_GUIDE_TEXT_X, LCD_GUIDE_LINE1_Y,
                                   hud.guide1, hud.guide1_color);
        }

        if (g2_w > 0U)
        {
            osd_dim_rect_stripe(fb, info.width, stripe_lines, display_y,
                                LCD_GUIDE_TEXT_X - 3, LCD_GUIDE_LINE2_Y - 1,
                                (int)g2_w + 6, FONT_H + 1);
            lcd_set_text_osd_color(fb, info.width, stripe_lines, display_y,
                                   LCD_GUIDE_TEXT_X, LCD_GUIDE_LINE2_Y,
                                   hud.guide2, hud.guide2_color);
        }

        osd_dim_rect_stripe(fb, info.width, stripe_lines, display_y,
                            0, LCD_FLIGHT_MODE_TEXT_Y - 2,
                            info.width, FONT_H + 2);

        if (hud.yaw_text[0] != '\0')
        {
            lcd_set_text_osd_color(fb, info.width, stripe_lines, display_y,
                                   LCD_YAW_LOCK_TEXT_X, LCD_FLIGHT_MODE_TEXT_Y,
                                   hud.yaw_text, hud.yaw_color);
        }
        if (hud.battery_text[0] != '\0')
        {
            lcd_set_text_osd_color(fb, info.width, stripe_lines, display_y,
                                   LCD_BATTERY_TEXT_X, LCD_BATTERY_TEXT_Y,
                                   hud.battery_text, hud.battery_color);
        }
        if (hud.altitude_text[0] != '\0')
        {
            lcd_set_text_osd_color(fb, info.width, stripe_lines, display_y,
                                   LCD_ALTITUDE_TEXT_X, LCD_ALTITUDE_TEXT_Y,
                                   hud.altitude_text, hud.altitude_color);
        }
        if (hud.mode_text[0] != '\0')
        {
            lcd_set_text_osd_color(fb, info.width, stripe_lines, display_y,
                                   LCD_CAREFREE_TEXT_X, LCD_FLIGHT_MODE_TEXT_Y,
                                   hud.mode_text, hud.mode_color);
        }

        lcd_flush_msg_t msg =
        {
            .buf = fb,
            .x = 0,
            .y = display_y,
            .width = info.width,
            .height = stripe_lines,
            .frame_end = last_block,
            .frame_start_tick = frame_start_tick,
        };

        xQueueSend(lcd_queue, &msg, portMAX_DELAY);

        fb = NULL;
        stripe_lines = 0;
    }

    if (fb != NULL)
        lcd_release_buffer(fb);

    jpeg_dec_close(jpeg_dec);

    if (decode_result == ESP_OK)
    {
        last_video_frame_tick = xTaskGetTickCount();
        video_frame_received = true;
    }

    return decode_result;
}

void lcd_set_text_osd_color(uint8_t *fb,
                            int fb_width,
                            int block_lines,
                            int block_y,
                            int text_x,
                            int text_y,
                            const char *text,
                            uint16_t color)
{
    if (!fb || !text || text[0] == '\0')
    {
        return;
    }

    const int text_width = (int)lcd_measure_text_px(text);
    if (text_width <= 0)
    {
        return;
    }

    const bool rot180 = (ROTATION_180 == sys_cfg.rotation);
    const int eff_x = rot180 ? (LCD_H_RES - text_x - text_width) : text_x;
    const int eff_y = rot180 ? (LCD_V_RES - text_y - FONT_H) : text_y;

    if (eff_y >= block_y + block_lines || eff_y + FONT_H <= block_y)
    {
        return;
    }

    uint16_t *dst = (uint16_t *)fb;
    const char *p = text;
    int pen_x = 0;

    while (*p)
    {
        int char_w = 0;
        const uint32_t cp = utf8_next_char(&p, &char_w);
        if (char_w <= 0)
        {
            break;
        }

        const uint8_t *ascii_glyph = NULL;
        const uint8_t *zh_glyph = NULL;
        if (cp >= 0x20U && cp <= 0x7EU)
        {
            ascii_glyph = &font16_table[(cp - 0x20U) * FONT_H];
        }
        else if (cp > 0x7FU && cp <= 0xFFFFU)
        {
            zh_glyph = find_zh_glyph16((uint16_t)cp);
        }

        if (ascii_glyph || zh_glyph)
        {
            for (int row = 0; row < FONT_H; row++)
            {
                const int screen_y = rot180 ? (eff_y + FONT_H - 1 - row) : (eff_y + row);
                if (screen_y < block_y || screen_y >= block_y + block_lines)
                {
                    continue;
                }
                const int dst_y = screen_y - block_y;
                const uint16_t row_bits = ascii_glyph
                    ? (uint16_t)ascii_glyph[row]
                    : (((uint16_t)zh_glyph[row * 2] << 8) | (uint16_t)zh_glyph[row * 2 + 1]);
                const uint16_t msb_mask = ascii_glyph ? 0x80U : 0x8000U;

                for (int col = 0; col < char_w; col++)
                {
                    if (!(row_bits & (msb_mask >> col)))
                    {
                        continue;
                    }
                    const int dst_x = rot180
                        ? (eff_x + text_width - 1 - (pen_x + col))
                        : (eff_x + pen_x + col);
                    if (dst_x >= 0 && dst_x < fb_width)
                    {
                        dst[dst_y * fb_width + dst_x] = color;
                    }
                }
            }
        }
        pen_x += char_w;
    }
}

void lcd_set_text_osd(uint8_t *fb,
                      int fb_width,
                      int block_lines,
                      int block_y,
                      int text_x,
                      int text_y,
                      const char *text)
{
    lcd_set_text_osd_color(fb, fb_width, block_lines, block_y,
                           text_x, text_y, text, COLOR_WHITE);
}
 
static void lcd_draw_string_block_pos(uint16_t *fb,
                                      int buffer_width,
                                      int block_start,
                                      int block_lines,
                                      int text_offset_x,
                                      const char *text,
                                      uint16_t color)
{
    if (!fb || !text || text[0] == '\0')
    {
        return;
    }

    const int text_width = (int)lcd_measure_text_px(text);
    const bool rot180 = (ROTATION_180 == sys_cfg.rotation);
    const char *p = text;
    int pen_x = 0;

    while (*p)
    {
        int char_w = 0;
        const uint32_t cp = utf8_next_char(&p, &char_w);
        if (char_w <= 0)
        {
            break;
        }

        const uint8_t *ascii_glyph = NULL;
        const uint8_t *zh_glyph = NULL;
        if (cp >= 0x20U && cp <= 0x7EU)
        {
            ascii_glyph = &font16_table[(cp - 0x20U) * FONT_H];
        }
        else if (cp > 0x7FU && cp <= 0xFFFFU)
        {
            zh_glyph = find_zh_glyph16((uint16_t)cp);
        }

        if (ascii_glyph || zh_glyph)
        {
            for (int row = 0; row < FONT_H; row++)
            {
                const int text_y = rot180 ? (FONT_H - 1 - row) : row;
                if (text_y < block_start || text_y >= block_start + block_lines)
                {
                    continue;
                }
                const int dst_y = text_y - block_start;
                const uint16_t row_bits = ascii_glyph
                    ? (uint16_t)ascii_glyph[row]
                    : (((uint16_t)zh_glyph[row * 2] << 8) | (uint16_t)zh_glyph[row * 2 + 1]);
                const uint16_t msb_mask = ascii_glyph ? 0x80U : 0x8000U;

                for (int col = 0; col < char_w; col++)
                {
                    if (!(row_bits & (msb_mask >> col)))
                    {
                        continue;
                    }
                    const int dst_x = rot180
                        ? (text_offset_x + text_width - 1 - (pen_x + col))
                        : (text_offset_x + pen_x + col);
                    if (dst_x >= 0 && dst_x < buffer_width)
                    {
                        fb[dst_y * buffer_width + dst_x] = color;
                    }
                }
            }
        }
        pen_x += char_w;
    }
}

void lcd_set_text_pos_color(uint16_t x, uint16_t y, const char *text, uint16_t color)
{
    if (!text)
        return;

    if (x >= LCD_H_RES ||
        y >= LCD_V_RES ||
        y + FONT_H > LCD_V_RES)
    {
        return;
    }

    lcd_text_slot_t *slot = lcd_get_text_slot(x, y);

    if (!slot)
        return;

    if (slot->has_prev &&
        slot->previous_color == color &&
        strncmp(slot->previous_text, text, sizeof(slot->previous_text) - 1U) == 0)
    {
        return;
    }

    uint16_t current_width = lcd_measure_text_px(text);

    if (current_width > LCD_H_RES - x)
        current_width = LCD_H_RES - x;

    uint16_t area_width = current_width;

    if (slot->previous_width > area_width)
        area_width = slot->previous_width;

    slot->previous_width = current_width;
    slot->previous_color = color;
    slot->has_prev = true;
    snprintf(slot->previous_text, sizeof(slot->previous_text), "%s", text);

    if (area_width == 0)
        return;

    for (int block_start = 0;
         block_start < FONT_H;
         block_start += LCD_BUF_LINES)
    {
        int block_lines = FONT_H - block_start;

        if (block_lines > LCD_BUF_LINES)
            block_lines = LCD_BUF_LINES;

        uint16_t *buf =
            (uint16_t *)lcd_get_free_buffer();

        if (!buf)
            return;

        memset(buf, 0, area_width * block_lines * sizeof(uint16_t));

        int text_offset_x = 0;

        if (ROTATION_180 == sys_cfg.rotation)
        {
            text_offset_x = area_width - current_width;
        } 

        lcd_draw_string_block_pos(
            buf,
            area_width,
            block_start,
            block_lines,
            text_offset_x,
            text,
            color);

        lcd_flush_msg_t msg =
        {
            .buf    = (uint8_t *)buf,
            .width  = area_width,
            .height = block_lines,
        };

        msg.x = x;
        msg.y = y + block_start;

        if (ROTATION_180 == sys_cfg.rotation)
        {
            msg.x = LCD_H_RES - x - area_width;

            msg.y = LCD_V_RES - y - FONT_H + block_start;
        } 

        if (xQueueSend(
                lcd_queue,
                &msg,
                portMAX_DELAY) != pdTRUE)
        {
            lcd_release_buffer((uint8_t *)buf);

            return;
        }
    }
}

void lcd_set_text_pos(uint16_t x, uint16_t y, const char *text)
{
    lcd_set_text_pos_color(x, y, text, COLOR_WHITE);
}

#define JPEG_PACKET_PAYLOAD_SIZE    (MAX_PACKET_SIZE - sizeof(packet_header_t))
#define VIDEO_SLOT_COUNT            3
#define VIDEO_SLOT_MAX_SIZE         (16 * 1024)
#define MAX_JPEG_PACKETS            16
#define VIDEO_RX_STATS_INTERVAL_MS  2000
#define VIDEO_FRAME_RESYNC_MS       500

typedef struct
{
    uint8_t *data;
    uint32_t size;
    uint32_t frame_id;
    TickType_t frame_tick;
} video_frame_slot_t;

static portMUX_TYPE video_mailbox_mux = portMUX_INITIALIZER_UNLOCKED;
static video_frame_slot_t video_slots[VIDEO_SLOT_COUNT];
static int video_mailbox_slot = 1;
static bool video_mailbox_has_frame = false;
static volatile bool video_slots_ready = false;
static TaskHandle_t jpeg_decoder_task_handle = NULL;

static volatile uint32_t video_stat_rx_complete = 0;
static volatile uint32_t video_stat_superseded = 0;
static volatile uint32_t video_stat_incomplete = 0;
static volatile uint32_t video_stat_oversize = 0;
static volatile uint32_t video_stat_invalid_jpeg = 0;
static volatile uint32_t video_stat_rx_ticks = 0;

static bool jpeg_check_markers(const uint8_t *data, uint32_t size)
{
    if (!data || size < 4)
        return false;

    if (data[0] != 0xFF || data[1] != 0xD8)
        return false;

    if (data[size - 2] != 0xFF || data[size - 1] != 0xD9)
        return false;

    return true;
}

static void video_mailbox_clear(void)
{
    portENTER_CRITICAL(&video_mailbox_mux);
    video_mailbox_has_frame = false;
    portEXIT_CRITICAL(&video_mailbox_mux);
}

/* Dedicated Priority-5 UDP port-5000 drainer:
 * Empties lwIP recvmbox immediately even while software JPEG decoding takes
 * ~32 ms on the single-core ESP32-C3, preventing FIFO tail-drop congestion
 * collapse and always publishing the newest complete frame to the mailbox. */
static void video_rx_task(void *arg)
{
    while (!video_slots_ready)
    {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    int sock = -1;
    int rx_slot = 0;
    uint8_t packet_bitmap[MAX_JPEG_PACKETS] = {0};
    uint32_t current_frame_id = UINT32_MAX;
    uint16_t expected_packets = 0;
    uint16_t received_packets = 0;
    uint32_t frame_size = 0;
    TickType_t frame_tick = 0;
    uint8_t packet[MAX_PACKET_SIZE];

    while (1)
    {
        const bool wifi = wifi_is_connected();
        _sys_lock(0);
        const uint8_t cur_state = sys_get_state();
        _sys_unlock();

        if (!wifi || cur_state != S_FREE_CONTROL)
        {
            if (sock >= 0)
            {
                close(sock);
                sock = -1;
            }
            video_mailbox_clear();
            current_frame_id = UINT32_MAX;
            expected_packets = 0;
            received_packets = 0;
            frame_size = 0;
            memset(packet_bitmap, 0, sizeof(packet_bitmap));
            vTaskDelay(pdMS_TO_TICKS(40));
            continue;
        }

        if (sock < 0)
        {
            struct sockaddr_in listen_addr = {
                .sin_family = AF_INET,
                .sin_port = htons(VIDEO_PORT),
                .sin_addr.s_addr = htonl(INADDR_ANY),
            };

            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
            if (sock < 0)
            {
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }

            struct timeval timeout = {
                .tv_sec = 0,
                .tv_usec = 40000,
            };
            (void)setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

            if (bind(sock, (struct sockaddr *)&listen_addr, sizeof(listen_addr)) < 0)
            {
                close(sock);
                sock = -1;
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }

            current_frame_id = UINT32_MAX;
            expected_packets = 0;
            received_packets = 0;
            frame_size = 0;
            memset(packet_bitmap, 0, sizeof(packet_bitmap));
        }

        struct sockaddr_in src_addr;
        socklen_t addr_len = sizeof(src_addr);
        int len = recvfrom(sock, packet, sizeof(packet), 0,
                           (struct sockaddr *)&src_addr, &addr_len);
        if (len < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                continue;
            }
            close(sock);
            sock = -1;
            continue;
        }

        for (int burst = 0; ; ++burst)
        {
            if (len == (int)sizeof(packet_header_t))
            {
                const packet_header_t *hdr = (const packet_header_t *)packet;
                if (hdr->frame_id == UINT32_MAX)
                {
                    video_camera_error = true;
                }
            }
            else if (len > (int)sizeof(packet_header_t))
            {
                const packet_header_t *header = (const packet_header_t *)packet;
                const uint8_t *payload = packet + sizeof(packet_header_t);
                const int actual_payload_len = len - (int)sizeof(packet_header_t);

                if (header->total_size > VIDEO_SLOT_MAX_SIZE)
                {
                    if (header->seq_num == 0)
                    {
                        __atomic_fetch_add(&video_stat_oversize, 1U, __ATOMIC_RELAXED);
                    }
                }
                else if (header->total_size > 0 &&
                         header->total_packets > 0 &&
                         header->total_packets <= MAX_JPEG_PACKETS)
                {
                    const uint16_t calculated_packets =
                        (uint16_t)((header->total_size + JPEG_PACKET_PAYLOAD_SIZE - 1U) /
                                   JPEG_PACKET_PAYLOAD_SIZE);
                    const uint32_t offset = (uint32_t)header->seq_num * JPEG_PACKET_PAYLOAD_SIZE;
                    const uint32_t remaining = (offset < header->total_size)
                        ? (header->total_size - offset)
                        : 0U;
                    const uint16_t expected_data_len = (uint16_t)(
                        remaining > JPEG_PACKET_PAYLOAD_SIZE
                            ? JPEG_PACKET_PAYLOAD_SIZE
                            : remaining);

                    if (header->total_packets == calculated_packets &&
                        header->data_len > 0 &&
                        header->data_len <= JPEG_PACKET_PAYLOAD_SIZE &&
                        actual_payload_len == (int)header->data_len &&
                        offset < header->total_size &&
                        header->data_len == expected_data_len &&
                        offset + header->data_len <= header->total_size)
                    {
                        if (header->frame_id != current_frame_id)
                        {
                            const TickType_t received_at = xTaskGetTickCount();
                            const bool stale_ooo =
                                (current_frame_id != UINT32_MAX) &&
                                ((uint32_t)(header->frame_id - current_frame_id) >= 0x80000000U) &&
                                ((received_at - frame_tick) < pdMS_TO_TICKS(VIDEO_FRAME_RESYNC_MS));
                            if (!stale_ooo)
                            {
                                if (current_frame_id != UINT32_MAX &&
                                    expected_packets > 0 &&
                                    received_packets != expected_packets)
                                {
                                    __atomic_fetch_add(&video_stat_incomplete, 1U, __ATOMIC_RELAXED);
                                }
                                current_frame_id = header->frame_id;
                                expected_packets = header->total_packets;
                                received_packets = 0;
                                frame_size = header->total_size;
                                frame_tick = received_at;
                                memset(packet_bitmap, 0, sizeof(packet_bitmap));
                            }
                        }

                        if (header->frame_id == current_frame_id &&
                            expected_packets > 0 &&
                            header->total_size == frame_size &&
                            header->total_packets == expected_packets &&
                            header->seq_num < expected_packets &&
                            !packet_bitmap[header->seq_num])
                        {
                            memcpy(video_slots[rx_slot].data + offset, payload, header->data_len);
                            packet_bitmap[header->seq_num] = 1U;
                            received_packets++;

                            if (received_packets == expected_packets)
                            {
                                const TickType_t now_tick = xTaskGetTickCount();
                                const TickType_t cost = now_tick - frame_tick;
                                __atomic_fetch_add(&video_stat_rx_complete, 1U, __ATOMIC_RELAXED);
                                __atomic_fetch_add(&video_stat_rx_ticks, (uint32_t)cost, __ATOMIC_RELAXED);

                                if (jpeg_check_markers(video_slots[rx_slot].data, frame_size))
                                {
                                    video_slots[rx_slot].size = frame_size;
                                    video_slots[rx_slot].frame_id = current_frame_id;
                                    video_slots[rx_slot].frame_tick = frame_tick;

                                    bool superseded = false;
                                    portENTER_CRITICAL(&video_mailbox_mux);
                                    const int prev_mailbox = video_mailbox_slot;
                                    superseded = video_mailbox_has_frame;
                                    video_mailbox_slot = rx_slot;
                                    video_mailbox_has_frame = true;
                                    rx_slot = prev_mailbox;
                                    portEXIT_CRITICAL(&video_mailbox_mux);

                                    if (superseded)
                                    {
                                        __atomic_fetch_add(&video_stat_superseded, 1U, __ATOMIC_RELAXED);
                                    }
                                    video_camera_error = false;
                                    last_video_rx_complete_tick = now_tick;
                                    video_rx_seen = true;
                                    if (jpeg_decoder_task_handle != NULL)
                                    {
                                        xTaskNotifyGive(jpeg_decoder_task_handle);
                                    }
                                }
                                else
                                {
                                    __atomic_fetch_add(&video_stat_invalid_jpeg, 1U, __ATOMIC_RELAXED);
                                }

                                expected_packets = 0;
                                received_packets = 0;
                                frame_size = 0;
                            }
                        }
                    }
                }
            }

            if (burst >= 24)
            {
                break;
            }
            addr_len = sizeof(src_addr);
            len = recvfrom(sock, packet, sizeof(packet), MSG_DONTWAIT,
                           (struct sockaddr *)&src_addr, &addr_len);
            if (len < 0)
            {
                break;
            }
        }
    }
}

static void jpeg_decoder_task(void *arg)
{
    jpeg_decoder_task_handle = xTaskGetCurrentTaskHandle();
    lcd_init();

    for (int i = 0; i < VIDEO_SLOT_COUNT; ++i)
    {
        video_slots[i].data = malloc(VIDEO_SLOT_MAX_SIZE);
        if (!video_slots[i].data)
        {
            ESP_LOGE(TAG, "JPEG slot[%d] allocation failed", i);
            for (int j = 0; j < i; ++j)
            {
                free(video_slots[j].data);
                video_slots[j].data = NULL;
            }
            lcd_ready = true;
            vTaskDelete(NULL);
            return;
        }
    }

    log_internal_heap("after 3-slot JPEG mailbox");
    video_slots_ready = true;
    lcd_ready = true;

    int dec_slot = 2;
    uint8_t *persist_block_buf = NULL;
    int persist_block_cap = 0;
    TickType_t stats_tick = xTaskGetTickCount();
    uint32_t last_displayed = lcd_video_frames_done;
    unsigned frames_queued = 0;
    unsigned decode_failures = 0;
    uint32_t decode_ticks = 0;

    while (1)
    {
        const bool wifi = wifi_is_connected();

        _sys_lock(0);
        const uint8_t decoder_sys_state = sys_get_state();
        _sys_unlock();

        if (!wifi || decoder_sys_state != S_FREE_CONTROL)
        {
            video_decoder_busy = false;
            video_display_fps_x10 = 0;
            video_rx_seen = false;
            video_frame_received = false;
            if (decoder_sys_state == S_CONFIG)
            {
                settings_lcd_ready = true;
            }
            vTaskDelay(pdMS_TO_TICKS(30));
            stats_tick = xTaskGetTickCount();
            last_displayed = lcd_video_frames_done;
            frames_queued = 0;
            decode_failures = 0;
            decode_ticks = 0;
            continue;
        }

        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(40));

        const TickType_t now = xTaskGetTickCount();
        if (now - stats_tick >= pdMS_TO_TICKS(VIDEO_RX_STATS_INTERVAL_MS))
        {
            const uint32_t displayed = lcd_video_frames_done;
            const uint32_t elapsed_ms = (now - stats_tick) * portTICK_PERIOD_MS;
            const uint32_t display_count = displayed - last_displayed;
            video_display_fps_x10 = (display_count * 10000U + elapsed_ms / 2U) / elapsed_ms;

            const uint32_t rx_complete = __atomic_exchange_n(&video_stat_rx_complete, 0U, __ATOMIC_RELAXED);
            const uint32_t superseded = __atomic_exchange_n(&video_stat_superseded, 0U, __ATOMIC_RELAXED);
            const uint32_t incomplete = __atomic_exchange_n(&video_stat_incomplete, 0U, __ATOMIC_RELAXED);
            const uint32_t oversize = __atomic_exchange_n(&video_stat_oversize, 0U, __ATOMIC_RELAXED);
            const uint32_t invalid_jpg = __atomic_exchange_n(&video_stat_invalid_jpeg, 0U, __ATOMIC_RELAXED);
            const uint32_t rx_ticks = __atomic_exchange_n(&video_stat_rx_ticks, 0U, __ATOMIC_RELAXED);

            if (rx_complete || incomplete || oversize || display_count || decode_failures || invalid_jpg)
            {
                ESP_LOGI(TAG,
                         "VIDEO %lu ms: rx_ok=%lu sup=%lu dec=%u lcd=%lu inc=%lu ovr=%lu err=%u rx_avg=%lu ms dec_avg=%lu ms pipe=%lu ms",
                         (unsigned long)elapsed_ms,
                         (unsigned long)rx_complete,
                         (unsigned long)superseded,
                         frames_queued,
                         (unsigned long)display_count,
                         (unsigned long)incomplete,
                         (unsigned long)oversize,
                         (unsigned)(decode_failures + invalid_jpg),
                         (unsigned long)(rx_complete ? (rx_ticks * portTICK_PERIOD_MS) / rx_complete : 0U),
                         (unsigned long)(frames_queued ? (decode_ticks * portTICK_PERIOD_MS) / frames_queued : 0U),
                         (unsigned long)last_video_pipeline_ms);
            }
            stats_tick = now;
            last_displayed = displayed;
            frames_queued = 0;
            decode_failures = 0;
            decode_ticks = 0;
        }

        bool got_frame = false;
        portENTER_CRITICAL(&video_mailbox_mux);
        if (video_mailbox_has_frame)
        {
            const int ready = video_mailbox_slot;
            video_mailbox_slot = dec_slot;
            video_mailbox_has_frame = false;
            dec_slot = ready;
            got_frame = true;
        }
        portEXIT_CRITICAL(&video_mailbox_mux);

        if (!got_frame)
        {
            continue;
        }

        _sys_lock(0);
        const uint8_t check_state = sys_get_state();
        _sys_unlock();
        if (check_state != S_FREE_CONTROL || !wifi_is_connected())
        {
            continue;
        }

        video_decoder_busy = true;
        const TickType_t decode_start = xTaskGetTickCount();
        const esp_err_t decode_ret = jpeg_decode_to_lcd(
            video_slots[dec_slot].data,
            video_slots[dec_slot].size,
            video_slots[dec_slot].frame_tick,
            &persist_block_buf,
            &persist_block_cap);
        video_decoder_busy = false;

        if (decode_ret != ESP_OK)
        {
            ++decode_failures;
        }
        else
        {
            ++frames_queued;
            decode_ticks += xTaskGetTickCount() - decode_start;
        }

        /* Yield 1 tick (1 ms at 1000 Hz) after each frame so IDLE0 runs and
         * resets the Task Watchdog on single-core ESP32-C3 even under 36 FPS load. */
        vTaskDelay(1);
    }
} 

int nvs_data_read(const char * key, void * r_data, size_t r_len) 
{
    nvs_handle_t r_handle;
    esp_err_t err = ESP_OK;

    // Open
    err = nvs_open("trim", NVS_READWRITE, &r_handle);
    if (err != ESP_OK) return err;

    // Read
    err = nvs_get_blob(r_handle, key, r_data, &r_len);
    if (err != ESP_OK) return err;

    // Close
    nvs_close(r_handle);
    return ESP_OK;
}

int nvs_data_write(const char * key, const void * w_data, size_t w_len) 
{
    nvs_handle_t w_handle;
    esp_err_t err = ESP_OK;

    // Open
    err = nvs_open("trim", NVS_READWRITE, &w_handle);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(w_handle, key, w_data, w_len);
    if (err == ESP_OK)
        err = nvs_commit(w_handle);
    nvs_close(w_handle);
    return err;
}

static esp_err_t sys_save_cfg(const sys_cfg_t *cfg)
{
    esp_err_t err = nvs_data_write("sys", cfg, sizeof(*cfg));
    if (err != ESP_OK)
        return err;

    const uint32_t magic = CONFIG_NVS_SIGN_MAGIC;
    return nvs_data_write("magic", &magic, sizeof(magic));
}

static void cmd_tx_task(void *pvParameters)
{
    uint32_t now = xTaskGetTickCount();

    tick_lock = now;
 
    uint32_t tick_send = now; 
    uint32_t tick_print = now;  
      
    uint32_t magic = 0;
    int err = nvs_data_read("magic", &magic, sizeof(uint32_t));
    printf("read: err: %d  magic: 0x[%lx]\r\n", err, magic);

    char value_str[64]={0};

    bool need_write = false;

    if (magic != CONFIG_NVS_SIGN_MAGIC) 
    {
        magic = CONFIG_NVS_SIGN_MAGIC;

        memset(&sys_cfg, 0, sizeof(sys_cfg));
        sys_cfg.roll_trim = 0.0f;
        sys_cfg.pitch_trim = 0.0f; 
        sys_cfg.rotation = ROTATION_0; 
        sys_cfg.carefree = 0;
        sys_cfg.language = UI_LANG_ZH;
        sys_cfg.yaw_cfg = YAW_CFG_AUTO;
        sys_cfg.cfg_flags = 0;

        nvs_data_write("sys", &sys_cfg, sizeof(sys_cfg_t));  
        
        need_write = true;
    }
    else
    {
        nvs_data_read("sys", &sys_cfg, sizeof(sys_cfg_t));   

        snprintf(value_str, sizeof(value_str), "roll trim:%.1f, pitch trim:%0.1f", sys_cfg.roll_trim, sys_cfg.pitch_trim);   

        if (sys_cfg.rotation >= ROTATION_MAX)
        {
            sys_cfg.rotation = ROTATION_0; 
            need_write = true;
        }

        /* If user never explicitly saved settings in this firmware generation,
         * apply the new factory default: carefree OFF, Chinese UI, Auto Yaw. */
        if ((sys_cfg.cfg_flags & SYS_CFG_FLAG_USER_SAVED) == 0U)
        {
            if (sys_cfg.carefree != 0U)
            {
                sys_cfg.carefree = 0U;
                need_write = true;
            }
            if (sys_cfg.language != UI_LANG_ZH)
            {
                sys_cfg.language = UI_LANG_ZH;
                need_write = true;
            }
            if (sys_cfg.yaw_cfg != YAW_CFG_AUTO)
            {
                sys_cfg.yaw_cfg = YAW_CFG_AUTO;
                need_write = true;
            }
        }

        if (sys_cfg.carefree > 1U)
        {
            sys_cfg.carefree = 0U;
            need_write = true;
        }

        if (sys_cfg.language >= UI_LANG_MAX)
        {
            sys_cfg.language = UI_LANG_ZH;
            need_write = true;
        }

        if (sys_cfg.yaw_cfg >= YAW_CFG_MAX)
        {
            sys_cfg.yaw_cfg = YAW_CFG_AUTO;
            need_write = true;
        }

        if (sys_cfg.roll_trim > 5.0f || sys_cfg.roll_trim < -5.0f)
        {
            sys_cfg.roll_trim = 0.0f;
            need_write = true;
        }

        if (sys_cfg.pitch_trim > 5.0f || sys_cfg.pitch_trim < -5.0f)
        {
            sys_cfg.pitch_trim = 0.0f;
            need_write = true;
        }
 
        printf("%s, rotation:%d, carefree:%d, lang:%d, yaw_cfg:%d\r\n",
               value_str, sys_cfg.rotation, sys_cfg.carefree,
               sys_cfg.language, sys_cfg.yaw_cfg);  
    } 

    if (need_write)
    {
        sys_save_cfg(&sys_cfg);
    }

    yaw_locked = sys_compute_default_yaw_locked(udp_get_drone_flight_mode());

    static bool landing = false;
    enum { MENU_MAIN, MENU_TRIM, MENU_FLIP, MENU_TEST, MENU_RESET } menu_page = MENU_MAIN;
    unsigned menu_item = 0;
    uint8_t test_screen = 0;
    bool menu_needs_clear = true;
    bool menu_stick_ready = false;
    bool unlock_guide_visible = false;
    bool connecting_screen_visible = false;
    bool fallback_hud_was_video = false;
    int last_fallback_gauge_y = -999;
    uint8_t last_fallback_gauge_mode = 0xFFU;
    bool yaw_manual_override = false;
    uint8_t yaw_last_applied_mode = 0xFFU;
    char last_stick_text[72] = "";
    char menu_ip_last[64] = "";
    bool wait_unlock_gesture_release = false;
    static const char *const menu_labels_zh[] = {
        "无头模式", "转向控制", "界面语言", "摇杆微调",
        "画面翻转", "屏幕检测", "保存并退出", "恢复出厂设置"
    };
    static const char *const menu_labels_en[] = {
        "Carefree", "Yaw control", "Language", "Stick trim",
        "Camera flip", "LCD test", "Save and exit", "Factory reset"
    };

    for (;;)
    {  
        static uint8_t system_state_last = -1;

        now = xTaskGetTickCount();  

        uint8_t wf_is_connected = wifi_is_connected();

        _sys_lock(0);
        uint8_t sys_state = sys_get_state();
        _sys_unlock();
 
        const bool show_connecting = sys_state == S_DISCONNECTED;
        if (lcd_ready && show_connecting && !connecting_screen_visible && !video_decoder_busy)
        {
            lcd_draw_connecting_screen();
            connecting_screen_visible = true;
        }
        else if (!show_connecting)
        {
            connecting_screen_visible = false;
        }

        const bool show_unlock_guide = wf_is_connected && sys_state == S_LOCKED;
        if (lcd_ready && show_unlock_guide && !unlock_guide_visible && !video_decoder_busy)
        {
            lcd_draw_unlock_guide();
            last_stick_text[0] = '\0';
            unlock_guide_visible = true;
        }
        else if (!show_unlock_guide)
        {
            unlock_guide_visible = false;
        }

        /* JPEG frames carry their own translucent OSD. Only use the direct
         * LCD path when no video is arriving, otherwise its black clearing
         * rectangle would cover part of the image. */
        const bool video_active_now = video_frame_is_active();
        if (sys_state == S_FREE_CONTROL && video_active_now)
        {
            fallback_hud_was_video = true;
        }
        else if (lcd_ready && sys_state == S_FREE_CONTROL && !video_active_now && !video_decoder_busy)
        {
            if (fallback_hud_was_video)
            {
                lcd_reset_text_slot();
                last_fallback_gauge_y = -999;
                fallback_hud_was_video = false;
            }

            flight_hud_snapshot_t hud;
            build_flight_hud_snapshot(&hud, false);

            lcd_set_text_pos_color(4, LCD_STATUS_TEXT_Y, hud.top_text, hud.top_color);
            lcd_set_text_pos_color(LCD_GUIDE_TEXT_X, LCD_GUIDE_LINE1_Y, hud.guide1, hud.guide1_color);
            lcd_set_text_pos_color(LCD_GUIDE_TEXT_X, LCD_GUIDE_LINE2_Y, hud.guide2, hud.guide2_color);
            lcd_set_text_pos_color(LCD_YAW_LOCK_TEXT_X, LCD_FLIGHT_MODE_TEXT_Y, hud.yaw_text, hud.yaw_color);
            lcd_set_text_pos_color(LCD_BATTERY_TEXT_X, LCD_BATTERY_TEXT_Y, hud.battery_text, hud.battery_color);
            lcd_set_text_pos_color(LCD_ALTITUDE_TEXT_X, LCD_ALTITUDE_TEXT_Y, hud.altitude_text, hud.altitude_color);
            lcd_set_text_pos_color(LCD_CAREFREE_TEXT_X, LCD_FLIGHT_MODE_TEXT_Y, hud.mode_text, hud.mode_color);

            uint16_t raw = hud.stick_y_raw;
            if (raw >= 60000U || raw < THROTTLE_INPUT_MIN)
                raw = THROTTLE_INPUT_MIN;
            else if (raw > THROTTLE_INPUT_MAX)
                raw = THROTTLE_INPUT_MAX;
            const int pos_y = 173 - (int)(((uint32_t)(raw - THROTTLE_INPUT_MIN) * 119U) /
                                          (THROTTLE_INPUT_MAX - THROTTLE_INPUT_MIN));
            const uint8_t gauge_mode = (uint8_t)((hud.is_assisted ? 1U : 0U) |
                                                 (hud.neutral_latched ? 2U : 0U) |
                                                 (hud.manual_armed ? 4U : 0U));
            if (pos_y != last_fallback_gauge_y || gauge_mode != last_fallback_gauge_mode)
            {
                last_fallback_gauge_y = pos_y;
                last_fallback_gauge_mode = gauge_mode;
                lcd_unlock_rect(2, 51, 10, 126, COLOR_BLACK);
                lcd_unlock_rect(4, 54, 6, 120, COLOR_TRACK_BG);
                if (hud.is_assisted)
                {
                    lcd_unlock_rect(4, 105, 6, 22, COLOR_DARK_GREEN);
                    lcd_unlock_rect(3, 105, 8, 1, COLOR_GREEN);
                    lcd_unlock_rect(3, 126, 8, 1, COLOR_GREEN);
                    lcd_unlock_rect(3, 115, 9, 1, COLOR_GREEN);
                    if (hud.neutral_latched)
                    {
                        lcd_unlock_rect(3, 113, 8, 5, COLOR_GREEN);
                        lcd_unlock_rect(2, (uint16_t)(pos_y - 1), 10, 3, COLOR_GRAY);
                    }
                    else
                    {
                        const uint16_t cur_color = (raw > ASSISTED_STICK_CENTER_HIGH)
                            ? COLOR_CYAN
                            : ((raw < ASSISTED_STICK_CENTER_LOW) ? COLOR_YELLOW : COLOR_GREEN);
                        lcd_unlock_rect(2, (uint16_t)(pos_y - 2), 10, 5, cur_color);
                    }
                }
                else
                {
                    if (hud.manual_armed && pos_y < 173)
                    {
                        lcd_unlock_rect(4, (uint16_t)pos_y, 6, (uint16_t)(174 - pos_y), COLOR_CYAN);
                    }
                    lcd_unlock_rect(2, (uint16_t)(pos_y - 2), 10, 4,
                                    hud.manual_armed ? COLOR_WHITE : COLOR_YELLOW);
                }
            }
        }
        else if (sys_state != S_FREE_CONTROL)
        {
            fallback_hud_was_video = false;
            last_fallback_gauge_y = -999;
        }

        /* Always consume every key event. The current system state decides
         * whether an event is actionable, so events cannot leak into a later
         * state and trigger an unexpected delayed operation. */
        EventBits_t key_bits = xEventGroupWaitBits(
            key_event_group,
            SYS_KEY_CLICKED | SYS_KEY_DOUBLE_CLICKED | SYS_KEY_LONG_PRESSED,
            pdTRUE,
            pdFALSE,
            0);

        switch (sys_state)
        { 
            case S_CONFIG:
            {
                if (!settings_lcd_ready)
                    break;

                int move = 0;
                const bool hold = (key_bits & SYS_KEY_LONG_PRESSED) != 0;
                bool enter = false;
                bool back = false;
                const float stick_x = joy_control.x;
                const float stick_y = joy_control.y;
                const float abs_x = fabsf(stick_x);
                const float abs_y = fabsf(stick_y);

                /* Require centering between actions, including after entering trim. */
                if (abs_x < ROLL_TRIM_TRIGGER / 2 && abs_y < PITCH_TRIM_TRIGGER / 2)
                    menu_stick_ready = true;

                if (menu_page != MENU_TRIM && menu_stick_ready &&
                    (abs_x >= ROLL_TRIM_TRIGGER || abs_y >= PITCH_TRIM_TRIGGER))
                {
                    menu_stick_ready = false;
                    if (abs_y >= PITCH_TRIM_TRIGGER && abs_y >= abs_x)
                        move = stick_y > 0 ? 1 : -1;
                    else if (abs_x >= ROLL_TRIM_TRIGGER)
                    {
                        enter = stick_x > 0;
                        back = stick_x < 0;
                    }
                }
                char line[72];
                const bool redraw = menu_needs_clear;
                if (redraw)
                {
                    lcd_fill_screen(COLOR_BLACK);
                    menu_needs_clear = false;
                }

                if (menu_page == MENU_MAIN)
                {
                    const unsigned count = sizeof(menu_labels_zh) / sizeof(menu_labels_zh[0]);
                    bool lang_changed = false;
                    if (move)
                        menu_item = (menu_item + count + move) % count;
                    if (enter)
                    {
                        switch (menu_item)
                        {
                            case 0:
                                sys_cfg.carefree = !sys_cfg.carefree;
                                break;
                            case 1:
                                sys_cfg.yaw_cfg = (uint8_t)((sys_cfg.yaw_cfg + 1U) % YAW_CFG_MAX);
                                break;
                            case 2:
                                sys_cfg.language = (sys_cfg.language == UI_LANG_ZH) ? UI_LANG_EN : UI_LANG_ZH;
                                lang_changed = true;
                                break;
                            case 3: menu_page = MENU_TRIM; break;
                            case 4: menu_page = MENU_FLIP; break;
                            case 5: menu_page = MENU_TEST; test_screen = 0; break;
                            case 7: menu_page = MENU_RESET; break;
                            case 6:
                            {
                                sys_cfg.cfg_flags |= SYS_CFG_FLAG_USER_SAVED;
                                if (sys_save_cfg(&sys_cfg) != ESP_OK)
                                {
                                    lcd_set_text_pos_color(
                                        8, 2,
                                        sys_ui_is_english()
                                            ? "Save failed - Right to retry"
                                            : "保存失败，请右拨右杆重试",
                                        COLOR_RED);
                                    break;
                                }
                                yaw_manual_override = false;
                                yaw_last_applied_mode = 0xFFU;
                                yaw_locked = sys_compute_default_yaw_locked(udp_get_drone_flight_mode());
                                connecting_screen_visible = false;
                                unlock_guide_visible = false;
                                _sys_lock(0);
                                wait_unlock_gesture_release = true;
                                system_state = wf_is_connected ? S_LOCKED : S_DISCONNECTED;
                                _sys_unlock();
                                break;
                            }
                        }
                        if (menu_page != MENU_MAIN)
                        {
                            menu_item = 0;
                            menu_stick_ready = false;
                            menu_needs_clear = true;
                            if (menu_page == MENU_TEST)
                            {
                                lcd_draw_test_pattern(test_screen);
                                menu_needs_clear = false;
                            }
                            break;
                        }
                        if (menu_item == 6)
                            break;
                    }
                    const bool en = sys_ui_is_english();
                    const char *const *labels = en ? menu_labels_en : menu_labels_zh;
                    char ip_line[64];
                    char *ip = wifi_get_ip_address();
                    if (wf_is_connected && wifi_is_valid_ipv4_address(ip))
                        snprintf(ip_line, sizeof(ip_line),
                                 en ? "IP: %s" : "遥控器地址: %s", ip);
                    else
                        snprintf(ip_line, sizeof(ip_line),
                                 en ? "Wi-Fi: Not connected" : "无线状态: 未连接无人机");

                    if (redraw || lang_changed || strcmp(ip_line, menu_ip_last) != 0)
                    {
                        lcd_set_text_pos_color(8, 220, ip_line, COLOR_GRAY);
                        snprintf(menu_ip_last, sizeof(menu_ip_last), "%s", ip_line);
                    }
                    if (!move && !enter && !redraw)
                        break;
                    lcd_set_text_pos_color(
                        8, 2,
                        en ? "Settings: Up/Down, Right select" : "遥控器设置  右杆上下选/右拨确认",
                        COLOR_CYAN);
                    for (unsigned i = 0; i < count; ++i)
                    {
                        const char *value = "";
                        if (i == 0)
                        {
                            value = en ? (sys_cfg.carefree ? ": On" : ": Off")
                                       : (sys_cfg.carefree ? ": 开启" : ": 关闭");
                        }
                        else if (i == 1)
                        {
                            if (sys_cfg.yaw_cfg == YAW_CFG_ON)
                                value = en ? ": On" : ": 开启";
                            else if (sys_cfg.yaw_cfg == YAW_CFG_OFF)
                                value = en ? ": Off" : ": 关闭";
                            else
                                value = en ? ": Auto(PosHold)" : ": 默认(定点开)";
                        }
                        else if (i == 2)
                        {
                            value = en ? ": English" : ": 中文";
                        }
                        snprintf(line, sizeof(line), "%c %s%s", i == menu_item ? '>' : ' ', labels[i], value);
                        lcd_set_text_pos_color(8, 24 + i * 24, line,
                                               i == menu_item ? COLOR_GREEN : COLOR_WHITE);
                    }
                    break;
                }

                if (menu_page == MENU_RESET)
                {
                    const bool en = sys_ui_is_english();
                    if (move)
                        menu_item ^= 1U;

                    if (back || (enter && menu_item == 0))
                    {
                        menu_page = MENU_MAIN;
                        menu_item = 7;
                        menu_needs_clear = true;
                        break;
                    }

                    if (enter && menu_item == 1)
                    {
                        const esp_err_t reset_result = nvs_flash_erase();
                        if (reset_result == ESP_OK)
                            esp_restart();

                        ESP_LOGE(TAG, "Factory reset failed: %s", esp_err_to_name(reset_result));
                        lcd_set_text_pos_color(
                            8, 160,
                            en ? "Reset failed. Left to cancel." : "清除失败，请左拨右杆返回",
                            COLOR_RED);
                        break;
                    }

                    if (redraw || move)
                    {
                        lcd_set_text_pos_color(8, 8, en ? "Factory reset" : "恢复出厂设置", COLOR_CYAN);
                        lcd_set_text_pos_color(8, 40,
                                               en ? "Erase all saved settings?" : "确认清除所有已保存的遥控器设置？",
                                               COLOR_WHITE);
                        lcd_set_text_pos_color(8, 66,
                                               en ? "Controller will restart." : "确认后遥控器将自动重启",
                                               COLOR_YELLOW);
                        lcd_set_text_pos_color(8, 102,
                                               menu_item == 0
                                                   ? (en ? "> Cancel" : "> 取消并返回")
                                                   : (en ? "  Cancel" : "  取消并返回"),
                                               menu_item == 0 ? COLOR_GREEN : COLOR_WHITE);
                        lcd_set_text_pos_color(8, 130,
                                               menu_item == 1
                                                   ? (en ? "> Erase and restart" : "> 确认清除并重启")
                                                   : (en ? "  Erase and restart" : "  确认清除并重启"),
                                               menu_item == 1 ? COLOR_RED : COLOR_WHITE);
                        lcd_set_text_pos_color(8, 216,
                                               en ? "Up/Down, Right select, Left back"
                                                  : "右杆: 上下选择 / 右拨确认 / 左拨返回",
                                               COLOR_GRAY);
                    }
                    break;
                }

                if (menu_page == MENU_TEST)
                {
                    if (back)
                    {
                        menu_page = MENU_MAIN;
                        menu_item = 5;
                        menu_needs_clear = true;
                    }
                    else if (move)
                    {
                        test_screen = (test_screen + LCD_TEST_SCREEN_COUNT + move) % LCD_TEST_SCREEN_COUNT;
                        lcd_draw_test_pattern(test_screen);
                    }
                    break;
                }

                if (menu_page == MENU_FLIP)
                {
                    const bool en = sys_ui_is_english();
                    static const char *const labels_zh[] = {
                        "启用画面翻转", "水平翻转(左右)", "垂直翻转(上下)", "返回上级菜单"
                    };
                    static const char *const labels_en[] = {
                        "Camera flip", "Horizontal", "Vertical", "Back"
                    };
                    const char *const *labels = en ? labels_en : labels_zh;
                    static const uint8_t bits[] = {
                        CAMERA_FLIP_ENABLED, CAMERA_FLIP_HORIZONTAL, CAMERA_FLIP_VERTICAL
                    };
                    if (move)
                        menu_item = (menu_item + 4U + move) % 4U;
                    if (back || (enter && menu_item == 3))
                    {
                        menu_page = MENU_MAIN;
                        menu_item = 4;
                        menu_needs_clear = true;
                        break;
                    }
                    if (!move && !enter && !redraw)
                        break;

                    uint8_t flags;
                    esp_err_t err = camera_flip_load(&flags);
                    if (enter && err == ESP_OK &&
                        (menu_item == 0 || (flags & CAMERA_FLIP_ENABLED)))
                    {
                        const uint8_t new_flags = flags ^ bits[menu_item];
                        err = camera_flip_save(new_flags);
                        if (err == ESP_OK)
                            flags = new_flags;
                    }
                    lcd_set_text_pos_color(
                        8, 2,
                        en ? "Camera flip: Right set, Left back" : "画面翻转  右拨切换 / 左拨返回",
                        COLOR_CYAN);
                    for (unsigned i = 0; i < 4; ++i)
                    {
                        const char *value = i == 3 ? ""
                            : err != ESP_OK ? (en ? ": NVS error" : ": 存储错误")
                            : (i != 0 && !(flags & CAMERA_FLIP_ENABLED)) ? (en ? ": Disabled" : ": 未启用")
                            : (flags & bits[i]) ? (en ? ": On" : ": 开启") : (en ? ": Off" : ": 关闭");
                        snprintf(line, sizeof(line), "%c %s%s", i == menu_item ? '>' : ' ', labels[i], value);
                        lcd_set_text_pos_color(8, 32 + i * 32, line,
                                               i == menu_item ? COLOR_GREEN : COLOR_WHITE);
                    }
                    lcd_set_text_pos_color(
                        8, 216,
                        en ? "Up/Down, Right toggle, Left back" : "右杆: 上下选择 / 右拨切换 / 左拨返回",
                        COLOR_GRAY);
                    break;
                }

                if (hold)
                {
                    menu_page = MENU_MAIN;
                    menu_item = 3;
                    menu_stick_ready = false;
                    menu_needs_clear = true;
                    break;
                }
                const bool en_trim = sys_ui_is_english();
                if (redraw)
                {
                    lcd_set_text_pos_color(
                        8, 8,
                        en_trim ? "Stick trim (move right stick)" : "摇杆微调 (拨动右杆调整姿态偏移)",
                        COLOR_CYAN);
                    lcd_set_text_pos_color(
                        8, 84,
                        en_trim ? "Tip: PosHold auto-levels (no trim)" : "提示: 定点模式下自动锁水平无需微调",
                        COLOR_GRAY);
                    lcd_set_text_pos_color(
                        8, 216,
                        en_trim ? "Hold button: Back to menu" : "长按按键: 返回上级菜单",
                        COLOR_YELLOW);
                }
                const float old_roll_trim = sys_cfg.roll_trim;
                const float old_pitch_trim = sys_cfg.pitch_trim;

                static int8_t last_roll_dir = 0;
                static int8_t last_pitch_dir = 0;
                static TickType_t roll_press_tick = 0;
                static TickType_t pitch_press_tick = 0;
                static TickType_t roll_repeat_tick = 0;
                static TickType_t pitch_repeat_tick = 0;

                TickType_t trim_now = xTaskGetTickCount();
                int8_t roll_dir = (menu_stick_ready && abs_x > ROLL_TRIM_TRIGGER) ? (stick_x > 0 ? 1 : -1) : 0;
                int8_t pitch_dir = (menu_stick_ready && abs_y > PITCH_TRIM_TRIGGER) ? (stick_y > 0 ? 1 : -1) : 0;

                if (roll_dir == 0) 
                {
                    last_roll_dir = 0;
                } 
                else if (roll_dir != last_roll_dir) 
                {
                    sys_cfg.roll_trim = constrain_float(sys_cfg.roll_trim + roll_dir * CONFIG_TRIM_STEP, -MAX_TRIM_ANGLE, MAX_TRIM_ANGLE);
                    roll_press_tick = trim_now;
                    roll_repeat_tick = trim_now;
                    last_roll_dir = roll_dir;
                } 
                else if ((trim_now - roll_press_tick) >= pdMS_TO_TICKS(CONFIG_TRIM_REPEAT_DELAY_MS) &&
                        (trim_now - roll_repeat_tick) >= pdMS_TO_TICKS(CONFIG_TRIM_REPEAT_PERIOD_MS)) 
                {
                    sys_cfg.roll_trim = constrain_float(sys_cfg.roll_trim + roll_dir * CONFIG_TRIM_STEP, -MAX_TRIM_ANGLE, MAX_TRIM_ANGLE);
                    roll_repeat_tick = trim_now;
                }

                if (pitch_dir == 0) {
                    last_pitch_dir = 0;
                } else if (pitch_dir != last_pitch_dir) {
                    sys_cfg.pitch_trim = constrain_float(sys_cfg.pitch_trim + pitch_dir * CONFIG_TRIM_STEP, -MAX_TRIM_ANGLE, MAX_TRIM_ANGLE);
                    pitch_press_tick = trim_now;
                    pitch_repeat_tick = trim_now;
                    last_pitch_dir = pitch_dir;
                } else if ((trim_now - pitch_press_tick) >= pdMS_TO_TICKS(CONFIG_TRIM_REPEAT_DELAY_MS) &&
                        (trim_now - pitch_repeat_tick) >= pdMS_TO_TICKS(CONFIG_TRIM_REPEAT_PERIOD_MS)) {
                    sys_cfg.pitch_trim = constrain_float(sys_cfg.pitch_trim + pitch_dir * CONFIG_TRIM_STEP, -MAX_TRIM_ANGLE, MAX_TRIM_ANGLE);
                    pitch_repeat_tick = trim_now;
                }
 
                char show_cfg[72] = {0};
                snprintf(show_cfg, sizeof(show_cfg),
                         en_trim ? "Roll: %+.1f   Pitch: %+.1f" : "左右微调: %+.1f   前后微调: %+.1f",
                         sys_cfg.roll_trim, sys_cfg.pitch_trim);
                if (redraw || sys_cfg.roll_trim != old_roll_trim || sys_cfg.pitch_trim != old_pitch_trim)
                {
                    lcd_set_text_pos_color(8, 48, show_cfg, COLOR_GREEN);
                }

                char show_ip[64] = {0};
                char *check_ip = wifi_get_ip_address();
                if (redraw && wifi_is_valid_ipv4_address(check_ip))
                { 
                    snprintf(show_ip, sizeof(show_ip),
                             en_trim ? "IP: %s" : "遥控器地址: %s", check_ip);
                    lcd_set_text_pos_color(8, 120, show_ip, COLOR_GRAY);
                } 
            }
            break;

            case S_DISCONNECTED:
            {
                if (lcd_ready && (key_bits & SYS_KEY_LONG_PRESSED))
                {
                    settings_lcd_ready = false;
                    menu_page = MENU_MAIN;
                    menu_item = 0;
                    menu_stick_ready = false;
                    menu_needs_clear = true;
                    _sys_lock(0);
                    system_state = S_CONFIG;
                    _sys_unlock();
                    break;
                }

                if (wf_is_connected)
                {
                    wait_unlock_gesture_release = true;
                    _sys_lock(0);
                    system_state = S_LOCKED;
                    _sys_unlock();
                }
            }
            break;

            case S_FREE_CONTROL:
            {   
                static bool was_airborne = false;
                static bool latch_stick_started_low = false;
                static TickType_t neutral_latch_tick = 0;
                static TickType_t last_auto_takeoff_tick = 0;
                static TickType_t last_estop_clear_tick = 0;

                const uint8_t cur_flight_mode = udp_get_drone_flight_mode();
                if (!yaw_manual_override && cur_flight_mode != yaw_last_applied_mode)
                {
                    yaw_locked = sys_compute_default_yaw_locked(cur_flight_mode);
                    yaw_last_applied_mode = cur_flight_mode;
                }

                const bool is_assisted = udp_is_drone_assisted_mode();
                const bool is_airborne = udp_is_drone_airborne();
                const uint16_t raw_assisted_thrust = thrust_value_assisted(joy_thrust.y_raw);

                if (!manual_zero_armed && joy_thrust.y_raw <= THROTTLE_INPUT_MIN + 35U)
                {
                    manual_zero_armed = true;
                }

                if (!is_assisted)
                {
                    assisted_neutral_latch = false;
                    assisted_stick_ready = false;
                    was_airborne = false;
                }
                else
                {
                    if (was_airborne && !is_airborne)
                    {
                        assisted_stick_ready = (raw_assisted_thrust <= 35000U);
                    }
                    was_airborne = is_airborne;

                    if (assisted_neutral_latch)
                    {
                        if (!latch_stick_started_low || raw_assisted_thrust >= 31000U)
                        {
                            /* Pilot raised the physical throttle stick into/above neutral: hand over. */
                            assisted_neutral_latch = false;
                        }
                        else if ((now - neutral_latch_tick) >= pdMS_TO_TICKS(1500U) &&
                                 !is_airborne &&
                                 udp_get_drone_armed_idle_ms() == 0U)
                        {
                            assisted_neutral_latch = false;
                        }
                    }

                    if (!is_airborne &&
                        udp_get_drone_poshold_phase() == DRONE_POSHOLD_PHASE_ESTOP &&
                        joy_thrust.y_raw <= THROTTLE_INPUT_MIN + 20U &&
                        (now - last_estop_clear_tick) >= pdMS_TO_TICKS(1500U))
                    {
                        last_estop_clear_tick = now;
                        (void)udp_request_poshold_cmd(DRONE_POSHOLD_CMD_CLEAR_ESTOP);
                    }

                    if (!is_airborne && raw_assisted_thrust <= 35000U)
                    {
                        assisted_stick_ready = true;
                    }
                    else if (is_airborne)
                    {
                        assisted_stick_ready = false;
                    }

                    if (!is_airborne &&
                        assisted_stick_ready &&
                        raw_assisted_thrust >= 39500U &&
                        udp_get_drone_armed_idle_ms() == 0U &&
                        udp_get_drone_poshold_phase() != DRONE_POSHOLD_PHASE_ESTOP &&
                        (now - last_auto_takeoff_tick) >= pdMS_TO_TICKS(800U))
                    {
                        assisted_stick_ready = false;
                        assisted_neutral_latch = false;
                        last_auto_takeoff_tick = now;
                        (void)udp_request_poshold_cmd(DRONE_POSHOLD_CMD_TAKEOFF);
                    }
                }

                if (key_bits & SYS_KEY_CLICKED)
                {
                    yaw_locked = !yaw_locked;
                    yaw_manual_override = true;
                }

                if ((key_bits & SYS_KEY_LONG_PRESSED) && wf_is_connected && !is_airborne)
                {
                    if (is_assisted && udp_get_drone_armed_idle_ms() == 0U)
                    {
                        assisted_neutral_latch = true;
                        latch_stick_started_low = (raw_assisted_thrust < 31000U);
                        neutral_latch_tick = now;
                        update_drone_packet(&drone_packet);
                        udp_send_data(drone_packet.raw, drone_packet.size + 1);
                    }
                    else if (udp_get_drone_armed_idle_ms() > 0U)
                    {
                        assisted_neutral_latch = false;
                    }
                    (void)udp_request_poshold_cmd(DRONE_POSHOLD_CMD_ARM_IDLE);
                }

                if (key_bits & SYS_KEY_DOUBLE_CLICKED)
                {
                    if (wf_is_connected && is_assisted)
                    {
                        if (is_airborne)
                        {
                            assisted_neutral_latch = false;
                            landing = true;
                            (void)udp_request_poshold_cmd(DRONE_POSHOLD_CMD_LAND);
                            update_land_packet(&drone_packet);
                            udp_send_data(drone_packet.raw, drone_packet.size + 1);
                        }
                        else
                        {
                            landing = false;
                            assisted_neutral_latch = true;
                            latch_stick_started_low = (raw_assisted_thrust < 31000U);
                            neutral_latch_tick = now;
                            update_drone_packet(&drone_packet);
                            udp_send_data(drone_packet.raw, drone_packet.size + 1);
                            (void)udp_request_poshold_cmd(DRONE_POSHOLD_CMD_TAKEOFF);
                        }
                    }
                    else
                    {
                        landing = !landing;
                        if (landing)
                        {
                            update_land_packet(&drone_packet);
                            udp_send_data(drone_packet.raw, drone_packet.size + 1);
                        }
                    }
                }

                tick_send = now;

                if (!wf_is_connected)
                {
                    assisted_neutral_latch = false;
                    assisted_stick_ready = false;
                    manual_zero_armed = false;
                    flight_steady_since_tick = 0;
                    video_camera_error = false;
                    was_airborne = false;
                    _sys_lock(0);
                    system_state = S_DISCONNECTED;
                    _sys_unlock();
                }
                else
                { 
                    update_drone_packet(&drone_packet); 
                    udp_send_data(drone_packet.raw, drone_packet.size+1);   
                }
            }
            break;

            case S_LOCKED:
            {
                if (!wf_is_connected)
                {
                    _sys_lock(0);
                    system_state = S_DISCONNECTED;
                    _sys_unlock();
                    break;
                }

                bool toggle_lock = ((joy_control.x_raw > 4000) &&((joy_thrust.x_raw>4000) && (joy_thrust.x_raw<4096)));

                if (!unlocked)
                {
                    if (key_bits & SYS_KEY_LONG_PRESSED)
                    {
                        settings_lcd_ready = false;
                        menu_page = MENU_MAIN;
                        menu_item = 0;
                        menu_stick_ready = false;
                        menu_needs_clear = true;
                        _sys_lock(0);
                        system_state = S_CONFIG;
                        _sys_unlock();
                        break;
                    }
                    if (!lcd_ready)
                        break;
                    char show_x_raw[72]={0};

                    snprintf(show_x_raw, sizeof(show_x_raw),
                             sys_ui_is_english()
                                 ? "L:%d,%d R:%d,%d FW:%.8s"
                                 : "左:%d,%d 右:%d,%d 版本%.8s",
                             joy_thrust.x_raw, joy_thrust.y_raw,
                             joy_control.x_raw, joy_control.y_raw,
                             CONFIG_FIRMWARE_VERSION);

                    if (strcmp(last_stick_text, show_x_raw) != 0)
                    {
                        lcd_set_text_pos_color(8, LCD_JOY_STICK_RAW_TEXT_Y, show_x_raw, COLOR_GRAY);
                        snprintf(last_stick_text, sizeof(last_stick_text), "%s", show_x_raw);
                    }

                    if (!toggle_lock)
                        wait_unlock_gesture_release = false;
                    if (toggle_lock && !wait_unlock_gesture_release)
                    {
                        unlocked = true; 
                    }
                }
                else
                { 
                    manual_zero_armed = (joy_thrust.y_raw <= THROTTLE_INPUT_MIN + 35U);
                    assisted_stick_ready = (thrust_value_assisted(joy_thrust.y_raw) <= 35000U);
                    assisted_neutral_latch = false;
                    flight_steady_since_tick = 0;
                    video_camera_error = false;
                    yaw_manual_override = false;
                    yaw_last_applied_mode = 0xFFU;
                    yaw_locked = sys_compute_default_yaw_locked(udp_get_drone_flight_mode());
                    lcd_fill_screen(COLOR_BLACK);
                    _sys_lock(0);
                    system_state = S_FREE_CONTROL;
                    _sys_unlock();
                }   
            }
            break;

            default:break;
        }

        _sys_lock(0);

        if (system_state_last != system_state)
        { 
            if (S_DISCONNECTED == system_state)
            {
                unlocked = false; 
                manual_zero_armed = false;
                assisted_stick_ready = false;
                assisted_neutral_latch = false;
                flight_steady_since_tick = 0;
                yaw_manual_override = false;
                yaw_last_applied_mode = 0xFFU;
                yaw_locked = sys_compute_default_yaw_locked(DRONE_FLIGHT_MODE_STABILIZE);
            } 

            system_state_last = system_state;  

            printf("new state:%d\r\n", system_state); 
        } 

        _sys_unlock(); 
 
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void)
{   
    log_internal_heap("boot");

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
 
    err = camera_flip_init();
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Camera flip settings not loaded: %s", esp_err_to_name(err));

    key_event_group = xEventGroupCreate();   

    free_buf_queue = xQueueCreate( LCD_BUF_NUM, sizeof(uint8_t *));

    lcd_queue = xQueueCreate( LCD_BUF_NUM, sizeof(lcd_flush_msg_t));

    lcd_inflight_queue = xQueueCreate(LCD_BUF_NUM,
                                      sizeof(lcd_inflight_msg_t));

    log_internal_heap("after app queues");
 
    xTaskCreate(wifi_task, "wifi_task", 4096, NULL, 4, NULL); 
    xTaskCreate(led_task, "led_task", 2048, NULL, 3, NULL); 
    /* Key scanning and UDP video packet draining preempt the CPU-heavy
     * software JPEG decoder on this single-core ESP32-C3. */
    xTaskCreate(key_task, "key_task", 2048+1024, NULL, 5, NULL);
    xTaskCreate(joystick_task, "joystick", 2048, NULL, 6, NULL); 
    xTaskCreate(video_rx_task, "video_rx", 4096, NULL, 5, NULL);
    /* Keep software JPEG decoding at priority 1 (lowest app task, strictly above
     * IDLE0) so it never starves drone_http (prio 2), led_task, Wi-Fi, or control. */
    xTaskCreate(jpeg_decoder_task, "jpeg_dec", 4096*4, NULL, 1, NULL);
    xTaskCreate(cmd_tx_task, "cmd_tx", 4096*2, NULL, 7, NULL);  

    log_internal_heap("after task creation");
}
