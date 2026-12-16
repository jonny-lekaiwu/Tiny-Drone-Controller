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
/* Keep diagnostics enabled even when the firmware default suppresses logs. */
#define LOG_LOCAL_LEVEL ESP_LOG_INFO
#include "esp_log.h"

#include <string.h>
#include <math.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
 
#include "esp_wifi.h"  
#include "lwip/apps/netbiosns.h"
 
#include "wifi_task.h" 
#include "app_common.h" 
  
#define WIFI_DIAG_TAG "WIFI_DIAG"

#define WIFI_STA_DISCONNECTED      BIT1 
#define WIFI_GOT_IP                BIT2  
#define WIFI_SCAN_START            BIT3
#define WIFI_SCAN_DONE             BIT4 
#define WIFI_CONFIG_STA            BIT5 
#define WIFI_CONFIG_DISCONNECT     BIT6     

static void wifi_start_scan_and_connect(void);

static EventGroupHandle_t event_group; 

static wifi_data_t wifi = 
{
    0
};   

const char *esp_dorne_wifi_ssid="ESP-DRONE_XXXXXXXXXXXX";
const char *drone_wifi_ssid="TINY-DRONE_XXXXXXXXXXXX";
const char *drone_wifi_pwd="87654321";

#define MAX_LEN_SSID     33
#define MAX_LEN_PASSWORD 64

char *wifi_get_ip_address(void)
{
    return wifi.ip;
}

static bool string_has_content(const char *text)
{
    return text != NULL && text[0] != '\0';
} 

static bool wifi_is_valid_ssid(const char *ssid)
{
    if (!string_has_content(ssid))
    {
        return false;
    }

    if (strlen(ssid) >= MAX_LEN_SSID)
    {
        return false;
    }

    return true;
} 

bool wifi_is_valid_ipv4_address(const char *ip_address)
{
    struct in_addr ipv4_address;
    
    if (!string_has_content(ip_address))
    {
        return false;
    }
    
    size_t address_length = strlen(ip_address);

    if (address_length == strlen("0.0.0.0"))
    {
        if (strncmp("0.0.0.0", ip_address, address_length) == 0)
        {
            return false;
        }
    } 
 
    return inet_pton(AF_INET, ip_address, &ipv4_address) == 1;
} 

static void wifi_set_event_bits(EventBits_t bits)
{
    if (event_group) 
    {
        xEventGroupSetBits(event_group, bits);
    }
} 
 
/* Diagnostic state only. Connection policy is owned by wifi_task. */
static volatile uint32_t wifi_diag_attempt;
static volatile TickType_t wifi_diag_connect_tick;
static volatile bool wifi_diag_associated;

static unsigned long wifi_diag_elapsed_ms(TickType_t start)
{
    return (unsigned long)((xTaskGetTickCount() - start) * portTICK_PERIOD_MS);
}

static void wifi_diag_api(const char *operation, esp_err_t result)
{
    if (result != ESP_OK)
        ESP_LOGW(WIFI_DIAG_TAG, "%s -> %s (0x%x)", operation, esp_err_to_name(result), (unsigned)result);
}

static const char *wifi_diag_reason(uint8_t reason)
{
    switch (reason)
    {
        case WIFI_REASON_AUTH_EXPIRE: return "AUTH_EXPIRE";
        case WIFI_REASON_ASSOC_LEAVE: return "ASSOC_LEAVE";
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT: return "4WAY_HANDSHAKE_TIMEOUT";
        case WIFI_REASON_BEACON_TIMEOUT: return "BEACON_TIMEOUT";
        case WIFI_REASON_NO_AP_FOUND: return "NO_AP_FOUND";
        case WIFI_REASON_AUTH_FAIL: return "AUTH_FAIL";
        case WIFI_REASON_ASSOC_FAIL: return "ASSOC_FAIL";
        case WIFI_REASON_HANDSHAKE_TIMEOUT: return "HANDSHAKE_TIMEOUT";
        case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY: return "NO_COMPATIBLE_SECURITY";
        case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD: return "AUTHMODE_THRESHOLD";
        case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD: return "RSSI_THRESHOLD";
        default: return "OTHER";
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{ 
    switch (event_id) 
    {          
        case WIFI_EVENT_SCAN_DONE:
        {
            const wifi_event_sta_scan_done_t *event = event_data;
            ESP_LOGI(WIFI_DIAG_TAG, "scan event: id=%u status=%lu found=%u",
                     (unsigned)event->scan_id, (unsigned long)event->status, (unsigned)event->number);
            wifi_set_event_bits(WIFI_SCAN_DONE);
            break;
        }

        case WIFI_EVENT_STA_CONNECTED:
        {
            const wifi_event_sta_connected_t *event = event_data;
            wifi_diag_associated = true;
            ESP_LOGI(WIFI_DIAG_TAG, "attempt=%lu associated: channel=%u auth=%u elapsed=%lu ms, waiting for IP",
                     (unsigned long)wifi_diag_attempt, (unsigned)event->channel,
                     (unsigned)event->authmode, wifi_diag_elapsed_ms(wifi_diag_connect_tick));
            break;
        }

        case WIFI_EVENT_STA_DISCONNECTED:
        {
            const wifi_event_sta_disconnected_t *event = event_data;
            ESP_LOGW(WIFI_DIAG_TAG, "attempt=%lu disconnected: reason=%u (%s) rssi=%d associated=%u elapsed=%lu ms",
                     (unsigned long)wifi_diag_attempt, (unsigned)event->reason,
                     wifi_diag_reason(event->reason), (int)event->rssi,
                     (unsigned)wifi_diag_associated, wifi_diag_elapsed_ms(wifi_diag_connect_tick));
            wifi_diag_associated = false;
            wifi_set_event_bits(WIFI_STA_DISCONNECTED);
            break;
        }
        default:
            break;
    }
    return;
}

static void ip_event_handler(void *arg, esp_event_base_t event_base,
                             int32_t event_id, void *event_data)
{ 
    if (event_id == IP_EVENT_STA_LOST_IP)
    {
        ESP_LOGW(WIFI_DIAG_TAG, "attempt=%lu lost IP, associated=%u",
                 (unsigned long)wifi_diag_attempt, (unsigned)wifi_diag_associated);
        return;
    }

    ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data; 
    esp_ip4addr_ntoa(&event->ip_info.ip, wifi.ip, sizeof(wifi.ip));  
    ESP_LOGI(WIFI_DIAG_TAG, "attempt=%lu got IP: %s elapsed=%lu ms",
             (unsigned long)wifi_diag_attempt, wifi.ip, wifi_diag_elapsed_ms(wifi_diag_connect_tick));
    wifi_set_event_bits(WIFI_GOT_IP);  
}  

int8_t wifi_connect(const char *ssid, const char *password)
{ 
    if (!wifi_is_valid_ssid(ssid))
    { 
        return -1;
    } 

    if (!password)
    { 
        return -1;
    } 

  
    strlcpy(wifi.sta_config.ssid, ssid, sizeof(wifi.sta_config.ssid));
 
    strlcpy(wifi.sta_config.password, password, sizeof(wifi.sta_config.password));
 
    wifi_set_event_bits(WIFI_CONFIG_STA);  
    
    return 0;
}

static int8_t wifi_sta_connect(wifi_sta_t *sta_config) 
{ 
    if (!wifi_is_valid_ssid(sta_config->ssid))
    { 
        return -1;    
    }   

    wifi_config_t config = {
        .sta.scan_method = WIFI_FAST_SCAN,
        .sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL,
        .sta.threshold.authmode = WIFI_AUTH_WPA_WPA2_PSK
    };
      
    strlcpy((char *)config.sta.ssid, sta_config->ssid, sizeof(config.sta.ssid)); 
    strlcpy((char *)config.sta.password, sta_config->password, sizeof(config.sta.password));
       
    ESP_LOGI(WIFI_DIAG_TAG, "request disconnect before applying station configuration");
    wifi_diag_api("disconnect before connect", esp_wifi_disconnect());
 
    wifi_set_event_bits(WIFI_CONFIG_DISCONNECT);  

    int res_config = esp_wifi_set_config(WIFI_IF_STA, &config);

    if (ESP_OK != res_config)
    {
        wifi_diag_api("esp_wifi_set_config", res_config);
        return -1;
    }
 
    wifi_diag_attempt++;
    wifi_diag_connect_tick = xTaskGetTickCount();
    ESP_LOGI(WIFI_DIAG_TAG, "attempt=%lu calling esp_wifi_connect", (unsigned long)wifi_diag_attempt);
    wifi_diag_api("esp_wifi_connect", esp_wifi_connect());

    return 0; 
}

static void wifi_connect_sta(wifi_data_t *ctx, uint32_t event_bits)
{ 
    if (event_bits & WIFI_CONFIG_STA)  
    {   
        wifi_sta_t sta_config;  
 
        memcpy(&sta_config, &ctx->sta_config, sizeof(wifi_sta_t));  
         
        uint32_t tick_connect_took = (xTaskGetTickCount() - ctx->last_connect_time);
 
        int8_t res_connect = wifi_sta_connect(&sta_config); 

        printf("res_connect [%d]\r\n", res_connect);

        if (-1 != res_connect)
        { 
            ctx->sta_status = WF_CONNECTING;
            ctx->last_connect_time = xTaskGetTickCount();
        }
        else
        {
            ctx->sta_status = WF_DISCONNECTED;
        }
 
        return;
    }  

    if (event_bits & WIFI_GOT_IP)  
    {    
        ctx->sta_status = WF_CONNECTED; 
        ctx->reconnect_count = 0;  

        printf("connected\r\n");

        return;
    }

    if (event_bits & WIFI_STA_DISCONNECTED) 
    { 
        if (event_bits & WIFI_CONFIG_DISCONNECT) 
        {  
            return;
        }   
        
        ctx->sta_status = WF_DISCONNECTED;
    }  
}
  
static void sort_ap_by_rssi(wifi_scan_done_ap_t *list, int count) 
{
    if (count < 2)
    {
        return;
    }

    for (int i = 0; i < count - 1; i++) 
    {
        for (int j = 0; j < count - 1 - i; j++) 
        {
            if (list[j].rssi < list[j + 1].rssi) 
            {
                wifi_scan_done_ap_t tmp = list[j];

                list[j] = list[j + 1];
                list[j + 1] = tmp;
            }
        }
    }
}

static int ssid_exists(wifi_scan_done_ap_t *list, int count, const char *ssid) 
{
    for (int i = 0; i < count; i++) 
    {
        if (strcmp((const char *)list[i].ssid, (const char *)ssid) == 0) 
        {
            return 1;
        }
    }
    return 0;
}

static bool string_is_valid_utf8(const char *str, size_t len)
{
    size_t i = 0;
    while (i < len) {
        uint8_t c = (uint8_t)str[i];
        if (c < 0x80) i++;
        else if ((c >> 5) == 0x6 && i + 1 < len &&
                 (str[i+1] & 0xC0) == 0x80) i += 2;
        else if ((c >> 4) == 0xE && i + 2 < len &&
                 (str[i+1] & 0xC0) == 0x80 &&
                 (str[i+2] & 0xC0) == 0x80) i += 3;
        else if ((c >> 3) == 0x1E && i + 3 < len &&
                 (str[i+1] & 0xC0) == 0x80 &&
                 (str[i+2] & 0xC0) == 0x80 &&
                 (str[i+3] & 0xC0) == 0x80) i += 4;
        else return false;
    }
    return true;
} 
 
#include "lwip/sockets.h"
#include "lwip/inet.h"
extern bool sys_yaw_is_locked(void);

static int udp_sock = -1; 
static QueueHandle_t udp_data_tx;
static QueueHandle_t drone_cmd_queue;
static volatile uint32_t battery_voltage_mv;
static volatile int32_t alt_hold_relative_height_mm;
static volatile uint8_t drone_flight_mode;
static volatile bool drone_altitude_holding;
static volatile uint8_t drone_poshold_phase;
static volatile uint8_t drone_poshold_reason;
static volatile uint32_t drone_armed_idle_ms;
static volatile bool drone_http_telem_seen;

static portMUX_TYPE status_hint_mux = portMUX_INITIALIZER_UNLOCKED;
static char status_hint_text[44];
static TickType_t status_hint_expire_tick;
static bool status_hint_live;

#define CRTP_INFO_PORT             8
#define CRTP_INFO_BATTERY_CHANNEL  1
#define CRTP_BATTERY_VOLTAGE_ID    0
#define DRONE_HTTP_HINT_DURATION_MS      6000U
#define DRONE_HTTP_SHORT_HINT_MS         4000U

static void set_status_hint(const char *text, uint32_t duration_ms, bool live_hold)
{
    portENTER_CRITICAL(&status_hint_mux);
    if (text == NULL || text[0] == '\0') {
        status_hint_text[0] = '\0';
        status_hint_expire_tick = 0;
        status_hint_live = false;
    } else {
        strlcpy(status_hint_text, text, sizeof(status_hint_text));
        status_hint_live = live_hold;
        status_hint_expire_tick = live_hold ? 0 :
            (xTaskGetTickCount() + pdMS_TO_TICKS(duration_ms));
    }
    portEXIT_CRITICAL(&status_hint_mux);
}

static void clear_live_status_hint(void)
{
    portENTER_CRITICAL(&status_hint_mux);
    if (status_hint_live) {
        status_hint_text[0] = '\0';
        status_hint_expire_tick = 0;
        status_hint_live = false;
    }
    portEXIT_CRITICAL(&status_hint_mux);
}

bool udp_get_status_hint(char *out_buf, size_t out_size)
{
    if (out_buf == NULL || out_size == 0) {
        return false;
    }
    out_buf[0] = '\0';
    bool has_hint = false;
    const TickType_t now = xTaskGetTickCount();

    portENTER_CRITICAL(&status_hint_mux);
    if (status_hint_text[0] != '\0') {
        if (!status_hint_live &&
            (int32_t)(now - status_hint_expire_tick) >= 0) {
            status_hint_text[0] = '\0';
            status_hint_expire_tick = 0;
        } else {
            strlcpy(out_buf, status_hint_text, out_size);
            has_hint = true;
        }
    }
    portEXIT_CRITICAL(&status_hint_mux);
    return has_hint;
}

uint32_t udp_get_battery_voltage_mv(void)
{
    return battery_voltage_mv;
}

uint8_t udp_get_drone_flight_mode(void)
{
    return drone_flight_mode;
}

uint8_t udp_get_drone_poshold_phase(void)
{
    return drone_poshold_phase;
}

uint32_t udp_get_drone_armed_idle_ms(void)
{
    return drone_armed_idle_ms;
}

bool udp_is_drone_assisted_mode(void)
{
    const uint8_t mode = drone_flight_mode;
    return mode == DRONE_FLIGHT_MODE_ALTHOLD ||
           mode == DRONE_FLIGHT_MODE_POSHOLD;
}

bool udp_is_drone_altitude_holding(void)
{
    return udp_is_drone_assisted_mode() &&
           drone_altitude_holding;
}

bool udp_is_drone_airborne(void)
{
    if (drone_http_telem_seen) {
        const uint8_t phase = drone_poshold_phase;
        return phase == DRONE_POSHOLD_PHASE_SPINUP ||
               phase == DRONE_POSHOLD_PHASE_TAKEOFF ||
               phase == DRONE_POSHOLD_PHASE_HOVER ||
               phase == DRONE_POSHOLD_PHASE_LANDING;
    }
    return udp_is_drone_altitude_holding();
}

bool udp_request_poshold_cmd(uint8_t cmd)
{
    if (drone_cmd_queue == NULL || !wifi_is_connected()) {
        return false;
    }
    if (xQueueSend(drone_cmd_queue, &cmd, 0) != pdTRUE) {
        uint8_t dropped = 0;
        (void)xQueueReceive(drone_cmd_queue, &dropped, 0);
        return xQueueSend(drone_cmd_queue, &cmd, 0) == pdTRUE;
    }
    return true;
}

bool udp_get_alt_hold_relative_height_mm(int32_t *height_mm)
{
    const bool show_height = udp_is_drone_assisted_mode();
    if (height_mm == NULL || !show_height) {
        if (height_mm != NULL) {
            *height_mm = 0;
        }
        return false;
    }

    *height_mm = alt_hold_relative_height_mm;
    return true;
}

static uint8_t udp_compute_checksum(const void *data, size_t len)
{
    const uint8_t *bytes = data;
    int i;
    unsigned char cksum = 0;

    for (i = 0; i < len; i++) {
        cksum += *(bytes++);
    }

    return cksum;
}

bool udp_send_data(uint8_t *data, uint8_t size)
{
    udp_packet_t outStage = {0};
    outStage.size = size;
    memcpy(outStage.data, data, size);

    #if 0
    printf("\npack size = %d\n", size);
    for (size_t i = 0; i < size; i++) {
        printf("%02X ", data[i]);
    }
    printf("\n");
    #endif
 
    return (xQueueSend(udp_data_tx, &outStage, portMAX_DELAY) == pdTRUE);
};

static void udp_close(void)
{
    battery_voltage_mv = 0;
    alt_hold_relative_height_mm = 0;
    drone_flight_mode = 0;
    drone_altitude_holding = false;
    drone_poshold_phase = 0;
    drone_poshold_reason = 0;
    drone_armed_idle_ms = 0;
    drone_http_telem_seen = false;
    set_status_hint(NULL, 0, false);

    if (udp_sock >= 0) 
    {
        shutdown(udp_sock, 0);
        close(udp_sock);
        udp_sock = -1;   
    }
} 

static void udp_receive_crtp_packets(void)
{
    uint8_t rx_data[WIFI_RX_TX_PACKET_SIZE];
    struct sockaddr_in source_addr = {0};
    socklen_t source_addr_len = sizeof(source_addr);
    int len;

    while ((len = recvfrom(udp_sock,
                           rx_data,
                           sizeof(rx_data),
                           MSG_DONTWAIT,
                           (struct sockaddr *)&source_addr,
                           &source_addr_len)) > 0)
    {
        /* One header byte, five battery payload bytes and one checksum. */
        if (len < 7)
        { 
            continue;
        }

        uint8_t received_cksum = rx_data[len - 1];
        if (received_cksum != udp_compute_checksum(rx_data, len - 1))
        { 
            continue;
        }

        uint8_t header = rx_data[0];
        uint8_t port = (header >> 4) & 0x0F;
        uint8_t channel = header & 0x03;
 
        if (port == CRTP_INFO_PORT &&
            channel == CRTP_INFO_BATTERY_CHANNEL &&
            rx_data[1] == CRTP_BATTERY_VOLTAGE_ID)
        {
            float battery_voltage;
            memcpy(&battery_voltage, &rx_data[2], sizeof(battery_voltage));

            if (battery_voltage >= 0.0f && battery_voltage <= 10.0f)
            {
                uint32_t battery_mv = (uint32_t)(battery_voltage * 1000.0f + 0.5f);
                battery_voltage_mv = battery_mv;
                //printf("battery voltage: %lu mV\r\n", (unsigned long)battery_mv);
            }

            /* Optional extension: float relative height in metres followed
             * by the public FlightMode value. Internal takeoff/landing state
             * is deliberately not exposed over this compatibility packet. */
            if (len >= 12) {
                float relative_height_m;
                memcpy(&relative_height_m, &rx_data[6], sizeof(relative_height_m));
                const uint8_t flight_mode = rx_data[10];
                if (flight_mode <= 3U && isfinite(relative_height_m) &&
                    relative_height_m >= -10.0f && relative_height_m <= 100.0f) {
                    alt_hold_relative_height_mm =
                        (int32_t)(relative_height_m * 1000.0f);
                    drone_flight_mode = flight_mode;
                    if (len >= 13) {
                        const uint8_t hold_byte = rx_data[11];
                        drone_altitude_holding = (hold_byte == 1U);
                        if (hold_byte >= 101U) {
                            drone_armed_idle_ms = (uint32_t)(hold_byte - 100U) * 100U;
                        }
                    } else {
                        drone_altitude_holding = false;
                    }
                } else {
                    alt_hold_relative_height_mm = 0;
                    drone_flight_mode = 0;
                    drone_altitude_holding = false;
                }
            }
        }
    } 
}

static void udp_server_tx_task(void *pvParameters)
{
    udp_packet_t out_packet = {0};

    static uint8_t wifi_is_connected_last = 0;
    static uint8_t err_cnt = 0;  
    
    struct sockaddr_in dest_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(2390),
        .sin_addr.s_addr = inet_addr(CONFIG_UDP_SERVER_ADDRESS),
    };

    while (1) 
    {
        vTaskDelay(pdMS_TO_TICKS(10));

        uint8_t wf_is_connected = wifi_is_connected();

        if (wf_is_connected == false) 
        { 
            if (udp_sock >= 0)
            {
                udp_close();
            }
            
            continue;
        }

        if (wf_is_connected)
        {
            if (udp_sock<0)
            {
                udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP); 
            } 
        }

        if ((xQueueReceive(udp_data_tx, &out_packet, pdMS_TO_TICKS(20)) == pdTRUE))
        { 
            wifi_ap_record_t connected_ap = {0};
            if (esp_wifi_sta_get_ap_info(&connected_ap) != ESP_OK)
            {
                continue;
            }

            /* Select from the actual AP so reconnects and network changes
             * cannot leave packets targeting the previous drone. */
            const char *server_address = CONFIG_UDP_SERVER_ADDRESS;
            if (strlen((const char *)connected_ap.ssid) == strlen(esp_dorne_wifi_ssid) &&
                strncmp((const char *)connected_ap.ssid, esp_dorne_wifi_ssid,
                        strlen("ESP-DRONE_")) == 0)
            {
                server_address = CONFIG_ESP_DRONE_UDP_SERVER_ADDRESS;
            }
            dest_addr.sin_addr.s_addr = inet_addr(server_address);

            out_packet.data[out_packet.size] = udp_compute_checksum(out_packet.data, out_packet.size);
            out_packet.size += 1;

            int err = sendto(udp_sock, out_packet.data, out_packet.size, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
            if (err < 0) 
            {
                vTaskDelay(pdMS_TO_TICKS(10));
                 
                continue;
            }
            
            #if 0
            printf("\nSend size = %d checksum = %02X\n", out_packet.size, out_packet.data[out_packet.size - 1]);
            for (size_t i = 0; i < out_packet.size; i++) {
                printf("%02X ", out_packet.data[i]);
            }
            printf("\n");
            #endif
        }

        udp_receive_crtp_packets();
    }
}

static bool is_tiny_drone_ap_connected(void)
{
    if (!wifi_is_connected()) {
        return false;
    }
    wifi_ap_record_t connected_ap = {0};
    if (esp_wifi_sta_get_ap_info(&connected_ap) != ESP_OK) {
        return false;
    }
    return strlen((const char *)connected_ap.ssid) == strlen(drone_wifi_ssid) &&
           strncmp((const char *)connected_ap.ssid, drone_wifi_ssid, 10) == 0;
}

static int open_drone_http_socket(uint32_t timeout_ms)
{
    int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (sock < 0) {
        return -1;
    }

    int flags = fcntl(sock, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    }

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(80),
        .sin_addr.s_addr = inet_addr(CONFIG_UDP_SERVER_ADDRESS),
    };

    int res = connect(sock, (struct sockaddr *)&addr, sizeof(addr));
    if (res < 0) {
        if (errno != EINPROGRESS) {
            close(sock);
            return -1;
        }
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(sock, &wfds);
        struct timeval tv = {
            .tv_sec = (long)(timeout_ms / 1000U),
            .tv_usec = (long)((timeout_ms % 1000U) * 1000U),
        };
        res = select(sock + 1, NULL, &wfds, NULL, &tv);
        if (res <= 0) {
            close(sock);
            return -1;
        }
        int so_err = 0;
        socklen_t err_len = sizeof(so_err);
        if (getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &err_len) < 0 || so_err != 0) {
            close(sock);
            return -1;
        }
    }

    if (flags >= 0) {
        (void)fcntl(sock, F_SETFL, flags & ~O_NONBLOCK);
    }
    struct timeval io_tv = {
        .tv_sec = (long)(timeout_ms / 1000U),
        .tv_usec = (long)((timeout_ms % 1000U) * 1000U),
    };
    (void)setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &io_tv, sizeof(io_tv));
    (void)setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &io_tv, sizeof(io_tv));
    return sock;
}

static bool drone_http_post_cmd(uint8_t cmd)
{
    int sock = open_drone_http_socket(400U);
    if (sock < 0) {
        return false;
    }

    static const char hdr[] =
        "POST /api/control HTTP/1.1\r\n"
        "Host: " CONFIG_UDP_SERVER_ADDRESS "\r\n"
        "Content-Type: application/octet-stream\r\n"
        "Content-Length: 4\r\n"
        "Connection: close\r\n\r\n";
    uint8_t req_buf[sizeof(hdr) - 1U + 4U];
    memcpy(req_buf, hdr, sizeof(hdr) - 1U);
    req_buf[sizeof(hdr) - 1U + 0U] = (uint8_t)'P';
    req_buf[sizeof(hdr) - 1U + 1U] = (uint8_t)'H';
    req_buf[sizeof(hdr) - 1U + 2U] = 1U;
    req_buf[sizeof(hdr) - 1U + 3U] = cmd;

    const int sent = send(sock, req_buf, sizeof(req_buf), 0);
    bool ok = false;
    if (sent == (int)sizeof(req_buf)) {
        char resp[128] = {0};
        const int r = recv(sock, resp, sizeof(resp) - 1, 0);
        if (r > 12) {
            resp[r] = '\0';
            ok = (strstr(resp, " 200 ") != NULL);
        }
    }
    close(sock);
    return ok;
}

static const char *json_find_value(const char *json, const char *key)
{
    char pattern[32];
    snprintf(pattern, sizeof(pattern), "\"%s\":", key);
    const char *p = strstr(json, pattern);
    if (p == NULL) {
        return NULL;
    }
    p += strlen(pattern);
    while (*p == ' ' || *p == '\t') {
        ++p;
    }
    return p;
}

static bool json_parse_int(const char *json, const char *key, long *out_val)
{
    const char *p = json_find_value(json, key);
    if (p == NULL) {
        return false;
    }
    char *end = NULL;
    long v = strtol(p, &end, 10);
    if (end == p) {
        return false;
    }
    *out_val = v;
    return true;
}

static bool json_parse_float(const char *json, const char *key, float *out_val)
{
    const char *p = json_find_value(json, key);
    if (p == NULL) {
        return false;
    }
    char *end = NULL;
    float v = strtof(p, &end);
    if (end == p || !isfinite(v)) {
        return false;
    }
    *out_val = v;
    return true;
}

static bool json_parse_bool(const char *json, const char *key, bool *out_val)
{
    const char *p = json_find_value(json, key);
    if (p == NULL) {
        return false;
    }
    if (strncmp(p, "true", 4) == 0 || *p == '1') {
        *out_val = true;
        return true;
    }
    if (strncmp(p, "false", 5) == 0 || *p == '0') {
        *out_val = false;
        return true;
    }
    return false;
}

static bool json_parse_u16_array4(const char *json, const char *key, uint16_t out_arr[4])
{
    const char *p = json_find_value(json, key);
    if (p == NULL || *p != '[') {
        return false;
    }
    ++p;
    for (int i = 0; i < 4; ++i) {
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end == p) {
            return false;
        }
        out_arr[i] = (v < 0) ? 0U : ((v > 65535L) ? 65535U : (uint16_t)v);
        p = end;
        while (*p == ' ' || *p == ',') {
            ++p;
        }
    }
    return true;
}

static void format_motor_check_hint(uint8_t mc_flags,
                                    const uint16_t mc_vib[4],
                                    char *out,
                                    size_t out_size)
{
    static const char *const motor_pos[4] = {
        "M1(RF)", "M2(RR)", "M3(LR)", "M4(LF)"
    };
    int bad_count = 0;
    int first_idx = -1;
    uint8_t first_flag = 0;

    for (int i = 0; i < 4; ++i) {
        const uint8_t flag = (uint8_t)((mc_flags >> (2 * i)) & 0x03U);
        if (flag != 0U) {
            if (bad_count == 0) {
                first_idx = i;
                first_flag = flag;
            }
            ++bad_count;
        }
    }

    if (bad_count == 0) {
        snprintf(out, out_size, "CHK OK: M1-M4 normal");
        return;
    }

    if (bad_count == 1 && first_idx >= 0) {
        if (first_flag == 3U) {
            snprintf(out, out_size, "CHK %s no-spin! chk plug/prop", motor_pos[first_idx]);
        } else if (first_flag == 2U) {
            snprintf(out, out_size, "CHK %s load high! chk 2mm gap", motor_pos[first_idx]);
        } else {
            snprintf(out, out_size, "CHK %s vib %umg! chk mount",
                     motor_pos[first_idx], (unsigned)mc_vib[first_idx]);
        }
        return;
    }

    char list[32] = {0};
    size_t used = 0;
    for (int i = 0; i < 4; ++i) {
        const uint8_t flag = (uint8_t)((mc_flags >> (2 * i)) & 0x03U);
        if (flag == 0U) {
            continue;
        }
        const char *tag = (flag == 3U) ? "stop" : ((flag == 2U) ? "load" : "vib");
        int n = snprintf(list + used, sizeof(list) - used,
                         "%sM%d %s", used ? "," : "", i + 1, tag);
        if (n <= 0 || used + (size_t)n >= sizeof(list)) {
            break;
        }
        used += (size_t)n;
    }
    snprintf(out, out_size, "CHK WARN: %s", list);
}

static void format_yaw_advice_hint(float cmd_yaw,
                                   float cmd_roll,
                                   float cmd_pitch,
                                   uint8_t mc_flags,
                                   char *out,
                                   size_t out_size)
{
    const uint8_t m1_flag = mc_flags & 0x03U;
    const uint8_t m2_flag = (mc_flags >> 2) & 0x03U;
    const uint8_t m3_flag = (mc_flags >> 4) & 0x03U;
    const uint8_t m4_flag = (mc_flags >> 6) & 0x03U;

    if (cmd_yaw > 0.0f) {
        const bool m3_weak = (cmd_roll > 6500.0f && cmd_pitch < -11500.0f) || (m3_flag != 0U);
        const bool m1_weak = (cmd_roll < -1500.0f && cmd_pitch > -3500.0f) || (m1_flag != 0U);
        if (m3_weak) {
            snprintf(out, out_size, "YAW CCW: chk M3(LR-B) 2mm/straight");
        } else if (m1_weak) {
            snprintf(out, out_size, "YAW CCW: chk M1(RF-B) 2mm/straight");
        } else {
            snprintf(out, out_size, "YAW CCW: chk M1/M3(B) gap/straight");
        }
    } else {
        const bool m2_weak = (cmd_roll < -1500.0f && cmd_pitch < -11500.0f) || (m2_flag != 0U);
        const bool m4_weak = (cmd_roll > 6500.0f && cmd_pitch > -3500.0f) || (m4_flag != 0U);
        if (m2_weak) {
            snprintf(out, out_size, "YAW CW: chk M2(RR-A) 2mm/straight");
        } else if (m4_weak) {
            snprintf(out, out_size, "YAW CW: chk M4(LF-A) 2mm/straight");
        } else {
            snprintf(out, out_size, "YAW CW: chk M2/M4(A) gap/straight");
        }
    }
}

static bool drone_http_poll_telemetry(uint8_t *last_mc_seq,
                                      uint8_t *last_reason,
                                      uint8_t *yaw_asym_streak,
                                      bool *flight_yaw_warned,
                                      bool check_cmd_recent,
                                      bool suppress_stale_done)
{
    static char http_buf[1280];
    int sock = open_drone_http_socket(380U);
    if (sock < 0) {
        return false;
    }

    static const char req[] =
        "GET /api/telemetry HTTP/1.1\r\n"
        "Host: " CONFIG_UDP_SERVER_ADDRESS "\r\n"
        "Connection: close\r\n\r\n";
    if (send(sock, req, sizeof(req) - 1U, 0) < 0) {
        close(sock);
        return false;
    }

    size_t total = 0;
    while (total + 1U < sizeof(http_buf)) {
        int r = recv(sock, http_buf + total, sizeof(http_buf) - 1U - total, 0);
        if (r <= 0) {
            break;
        }
        total += (size_t)r;
    }
    close(sock);
    http_buf[total] = '\0';

    const char *body = strstr(http_buf, "\r\n\r\n");
    if (body == NULL) {
        return false;
    }
    body += 4;
    if (strchr(body, '{') == NULL) {
        return false;
    }

    float bat_v = 0.0f;
    if (json_parse_float(body, "battery", &bat_v) && bat_v >= 0.0f && bat_v <= 10.0f) {
        battery_voltage_mv = (uint32_t)(bat_v * 1000.0f + 0.5f);
    }

    float rel_h = 0.0f;
    long f_mode = 0;
    bool alt_holding = false;
    if (json_parse_int(body, "flightMode", &f_mode) && f_mode >= 0 && f_mode <= 3) {
        drone_flight_mode = (uint8_t)f_mode;
    }
    if (json_parse_float(body, "relativeHeight", &rel_h) &&
        rel_h >= -10.0f && rel_h <= 100.0f) {
        alt_hold_relative_height_mm = (int32_t)(rel_h * 1000.0f);
    }
    if (json_parse_bool(body, "altitudeHolding", &alt_holding)) {
        drone_altitude_holding = alt_holding;
    }

    long phase = 0, reason = 0, idle_ms = 0;
    if (json_parse_int(body, "posholdPhase", &phase) && phase >= 0 && phase <= 5) {
        drone_poshold_phase = (uint8_t)phase;
    }
    if (json_parse_int(body, "posholdReason", &reason) && reason >= 0 && reason <= 30) {
        drone_poshold_reason = (uint8_t)reason;
    }
    if (json_parse_int(body, "armedIdleMs", &idle_ms) && idle_ms >= 0) {
        drone_armed_idle_ms = (uint32_t)idle_ms;
    }
    drone_http_telem_seen = true;

    long mc_seq = 0, mc_state = 0, mc_active = 0, mc_flags = 0;
    uint16_t mc_vib[4] = {0};
    (void)json_parse_int(body, "mcSeq", &mc_seq);
    (void)json_parse_int(body, "mcState", &mc_state);
    (void)json_parse_int(body, "mcActive", &mc_active);
    (void)json_parse_int(body, "mcFlags", &mc_flags);
    (void)json_parse_u16_array4(body, "mcVib", mc_vib);

    char hint[44] = {0};
    if (mc_state == 1 || (drone_armed_idle_ms > 4900U && mc_state != 2)) {
        if (mc_active >= 1 && mc_active <= 4) {
            snprintf(hint, sizeof(hint), "CHECK M%ld/4...", mc_active);
        } else {
            snprintf(hint, sizeof(hint), "CHECK M1..M4...");
        }
        set_status_hint(hint, 0, true);
    } else {
        clear_live_status_hint();
    }

    if (mc_state == 2 && mc_seq > 0 && (uint8_t)mc_seq != *last_mc_seq) {
        *last_mc_seq = (uint8_t)mc_seq;
        if (!suppress_stale_done) {
            format_motor_check_hint((uint8_t)mc_flags, mc_vib, hint, sizeof(hint));
            set_status_hint(hint, DRONE_HTTP_HINT_DURATION_MS, false);
        }
    }

    const uint8_t cur_reason = drone_poshold_reason;
    if (cur_reason != *last_reason) {
        *last_reason = cur_reason;
        if (cur_reason == 15U) {
            set_status_hint("WARN: motor/prop fault! chk A/B prop",
                            DRONE_HTTP_HINT_DURATION_MS, false);
        } else if (check_cmd_recent && drone_poshold_phase == DRONE_POSHOLD_PHASE_GROUND) {
            if (cur_reason == 5U) {
                set_status_hint("WARN: low battery", DRONE_HTTP_SHORT_HINT_MS, false);
            } else if (cur_reason == 6U) {
                set_status_hint("WARN: tilt high, level drone", DRONE_HTTP_SHORT_HINT_MS, false);
            } else if (cur_reason == 7U || cur_reason == 13U) {
                set_status_hint("WARN: ToF sensor error", DRONE_HTTP_SHORT_HINT_MS, false);
            } else if (cur_reason == 8U) {
                set_status_hint("WARN: Flow sensor error", DRONE_HTTP_SHORT_HINT_MS, false);
            } else if (cur_reason == 14U) {
                set_status_hint("WARN: height >0.45m, put on floor", DRONE_HTTP_SHORT_HINT_MS, false);
            } else if (cur_reason == 16U) {
                set_status_hint("WARN: baro init, wait 1s", DRONE_HTTP_SHORT_HINT_MS, false);
            }
        }
    }

    if (drone_poshold_phase == DRONE_POSHOLD_PHASE_GROUND ||
        drone_poshold_phase == DRONE_POSHOLD_PHASE_SPINUP) {
        *yaw_asym_streak = 0;
        *flight_yaw_warned = false;
    } else if (drone_poshold_phase == DRONE_POSHOLD_PHASE_HOVER && !(*flight_yaw_warned)) {
        float cmd_roll = 0.0f, cmd_pitch = 0.0f, cmd_yaw = 0.0f;
        if (sys_yaw_is_locked() &&
            json_parse_float(body, "cmdYaw", &cmd_yaw) &&
            fabsf(cmd_yaw) >= 18500.0f) {
            (void)json_parse_float(body, "cmdRoll", &cmd_roll);
            (void)json_parse_float(body, "cmdPitch", &cmd_pitch);
            if (*yaw_asym_streak < 10U) {
                (*yaw_asym_streak)++;
            }
            if (*yaw_asym_streak >= 2U) {
                *flight_yaw_warned = true;
                format_yaw_advice_hint(cmd_yaw, cmd_roll, cmd_pitch,
                                       (uint8_t)mc_flags, hint, sizeof(hint));
                set_status_hint(hint, DRONE_HTTP_HINT_DURATION_MS, false);
            }
        } else {
            *yaw_asym_streak = 0;
        }
    }

    return true;
}

static void drone_http_task(void *pvParameters)
{
    bool was_connected = false;
    bool initial_synced = false;
    uint8_t last_mc_seq = 0;
    uint8_t last_reason = 0;
    uint8_t yaw_asym_streak = 0;
    bool flight_yaw_warned = false;
    TickType_t last_poll_tick = 0;
    TickType_t fast_poll_until_tick = 0;

    while (1) {
        if (!is_tiny_drone_ap_connected()) {
            was_connected = false;
            initial_synced = false;
            last_mc_seq = 0;
            last_reason = 0;
            yaw_asym_streak = 0;
            flight_yaw_warned = false;
            fast_poll_until_tick = 0;
            if (drone_cmd_queue != NULL) {
                xQueueReset(drone_cmd_queue);
            }
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }

        if (!was_connected) {
            was_connected = true;
            initial_synced = false;
            last_poll_tick = 0;
        }

        uint8_t cmd = 0;
        if (xQueueReceive(drone_cmd_queue, &cmd, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (cmd == DRONE_POSHOLD_CMD_ARM_IDLE && drone_armed_idle_ms == 0U) {
                set_status_hint("CHECK starting...", 2500U, false);
            }
            const bool posted = drone_http_post_cmd(cmd);
            if (!posted && cmd == DRONE_POSHOLD_CMD_ARM_IDLE) {
                set_status_hint("WARN: check unsupported on fw", 3000U, false);
            }
            fast_poll_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(7500U);
            (void)drone_http_poll_telemetry(&last_mc_seq, &last_reason,
                                            &yaw_asym_streak, &flight_yaw_warned,
                                            true, false);
            initial_synced = true;
            last_poll_tick = xTaskGetTickCount();
            continue;
        }

        const TickType_t now = xTaskGetTickCount();
        const bool fast_poll =
            !initial_synced ||
            drone_armed_idle_ms > 0U ||
            drone_poshold_phase == DRONE_POSHOLD_PHASE_SPINUP ||
            drone_poshold_phase == DRONE_POSHOLD_PHASE_TAKEOFF ||
            drone_poshold_phase == DRONE_POSHOLD_PHASE_LANDING ||
            ((int32_t)(fast_poll_until_tick - now) > 0);
        const uint32_t poll_interval_ms = fast_poll ? 350U : 1500U;

        if (!initial_synced || (now - last_poll_tick) >= pdMS_TO_TICKS(poll_interval_ms)) {
            const bool recent_cmd = ((int32_t)(fast_poll_until_tick - now) > 0);
            if (drone_http_poll_telemetry(&last_mc_seq, &last_reason,
                                          &yaw_asym_streak, &flight_yaw_warned,
                                          recent_cmd, !initial_synced)) {
                initial_synced = true;
            }
            last_poll_tick = xTaskGetTickCount();
        }
    }
}

#include "web_ota.h"

static httpd_handle_t ota_server = NULL;

void wifi_task(void *pvParameter) 
{  
    esp_log_level_set(WIFI_DIAG_TAG, ESP_LOG_INFO);
    event_group = xEventGroupCreate();     
  
    memset(&wifi.sta_config, 0, sizeof(wifi_sta_t));  
    wifi.reconnect_count = 0; 
    wifi.scan_status = WF_SCAN_MAX;

    wifi_diag_api("esp_netif_init", esp_netif_init());
    wifi_diag_api("esp_event_loop_create_default", esp_event_loop_create_default());
 
    wifi.netif_sta = esp_netif_create_default_wifi_sta();
    if (!wifi.netif_sta)
        ESP_LOGE(WIFI_DIAG_TAG, "esp_netif_create_default_wifi_sta failed");

    wifi_diag_api("register WIFI_EVENT", esp_event_handler_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    wifi_diag_api("register STA_GOT_IP", esp_event_handler_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &ip_event_handler, NULL));
    wifi_diag_api("register STA_LOST_IP", esp_event_handler_register(
        IP_EVENT, IP_EVENT_STA_LOST_IP, &ip_event_handler, NULL));

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = 1;  
    wifi_diag_api("esp_wifi_init", esp_wifi_init(&cfg));
    wifi_diag_api("esp_wifi_set_ps", esp_wifi_set_ps(WIFI_PS_NONE));
    wifi_diag_api("esp_wifi_set_storage", esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_diag_api("esp_wifi_set_mode", esp_wifi_set_mode(WIFI_MODE_STA));
    wifi_diag_api("esp_wifi_start", esp_wifi_start());
      
    udp_data_tx = xQueueCreate(16, sizeof(udp_packet_t));
    drone_cmd_queue = xQueueCreate(8, sizeof(uint8_t));
   
    xTaskCreate(udp_server_tx_task, "udp_tx", 2048, NULL, 8, NULL);
    xTaskCreate(drone_http_task, "drone_http", 3072, NULL, 4, NULL);

    wifi_start_scan_and_connect();  
    
    while (1)
    {  
        uint32_t now = xTaskGetTickCount();

        EventBits_t _bits = xEventGroupWaitBits(event_group, ( WIFI_STA_DISCONNECTED | WIFI_GOT_IP | WIFI_CONFIG_DISCONNECT | 
                           WIFI_SCAN_START | WIFI_SCAN_DONE |
                           WIFI_CONFIG_STA  ), 
                                                     pdTRUE,   
                                                     pdFALSE,  
                                                     pdMS_TO_TICKS(10));
          
        if (_bits && (_bits & (_bits - 1U)))
            ESP_LOGW(WIFI_DIAG_TAG, "multiple events pending: mask=0x%lx", (unsigned long)_bits);

        if (_bits & WIFI_SCAN_START)
        {  
            const TickType_t scan_started = xTaskGetTickCount();
            const esp_err_t res_scan = esp_wifi_scan_start(NULL, true);
            if (res_scan == ESP_OK)
                ESP_LOGI(WIFI_DIAG_TAG, "scan returned after %lu ms", wifi_diag_elapsed_ms(scan_started));
            else
                wifi_diag_api("esp_wifi_scan_start", res_scan);
    
            if (0 != res_scan)
            {  
                wifi.scan_status = WF_SCAN_ERROR;  
            } 
            else
            {
                wifi.scan_status = WF_SCAN_ING; 
                wifi.last_scan_time = xTaskGetTickCount(); 
            }  
        }   
        else if (_bits & WIFI_SCAN_DONE)
        {  
            uint16_t sta_number = 0;
            wifi_ap_record_t *ap_list_buffer = NULL;

            wifi_scan_done_ap_t ap_temp[WIFI_STA_SCAN_MAX_CNT]={0};

            wifi_diag_api("esp_wifi_scan_get_ap_num", esp_wifi_scan_get_ap_num(&sta_number));
            const unsigned found_count = sta_number;

            if (sta_number > WIFI_STA_SCAN_MAX_CNT)
                sta_number = WIFI_STA_SCAN_MAX_CNT;
    
            ap_list_buffer = malloc(sta_number * sizeof(wifi_ap_record_t));
            const bool records_allocated = ap_list_buffer != NULL;
            
            if (ap_list_buffer != NULL) 
            { 
                memset(ap_list_buffer, 0, sta_number * sizeof(wifi_ap_record_t));
                memset(ap_temp, 0, sizeof(wifi_scan_done_ap_t)*sta_number);

                const esp_err_t records_result = esp_wifi_scan_get_ap_records(&sta_number, ap_list_buffer);
                wifi_diag_api("esp_wifi_scan_get_ap_records", records_result);
                if (records_result == ESP_OK)
                {        
                    uint16_t valid_cnt = 0;

                    for (uint16_t i=0; i<sta_number; i++) 
                    {
                        wifi_scan_done_ap_t *p_ap = &ap_temp[i];
                        wifi_ap_record_t *p_record = &ap_list_buffer[i];
    
                        if (!string_has_content((const char *)p_record->ssid))
                        { 
                            continue;
                        } 

                        if (!string_is_valid_utf8((const char *)p_record->ssid, strlen((const char *)p_record->ssid)))
                        {  
                            continue;
                        } 

                        #if 0
                        if (strlen((char *)p_record->ssid) != strlen(drone_wifi_ssid))
                        { 
                            continue;
                        } 

                        if (strncmp(drone_wifi_ssid, (char *)p_record->ssid, 10))
                        { 
                            continue;
                        } 
                        #else
                        if ((strlen((char *)p_record->ssid) != strlen(drone_wifi_ssid)) 
                            && (strlen((char *)p_record->ssid) != strlen(esp_dorne_wifi_ssid)))
                        { 
                            continue;
                        } 

                        if ((strncmp(drone_wifi_ssid, (char *)p_record->ssid, 10))
                            && (strncmp(esp_dorne_wifi_ssid, (char *)p_record->ssid, 10)))
                        { 
                            continue;
                        } 
                        #endif

                        strlcpy(p_ap->ssid, (char *)p_record->ssid, sizeof(p_record->ssid)); 
                        p_ap->rssi = p_record->rssi; 
    
                        valid_cnt++;
    
                        if (valid_cnt)
                        { 
                            ESP_LOGI(WIFI_DIAG_TAG, "scan candidate: channel=%u rssi=%d auth=%u",
                                     (unsigned)p_record->primary, (int)p_record->rssi,
                                     (unsigned)p_record->authmode);
                            if (!strncmp(drone_wifi_ssid, (char *)p_record->ssid, 10))
                            {
                                wifi_connect(p_ap->ssid, drone_wifi_pwd); 
                            }
                            else
                            {
                                wifi_connect(p_ap->ssid, "12345678"); 
                            } 

                            wifi.last_connect_time = xTaskGetTickCount(); 

                            break;
                        }
                    }  

                    wifi.scan_list.num = valid_cnt;
                    if (valid_cnt == 0)
                        ESP_LOGW(WIFI_DIAG_TAG, "no compatible drone SSID: found=%u inspected=%u",
                                 found_count, (unsigned)sta_number);
                }

                free(ap_list_buffer); 
            }    

            if (found_count == 0)
                ESP_LOGW(WIFI_DIAG_TAG, "scan found no access points");
            else if (!records_allocated)
                ESP_LOGW(WIFI_DIAG_TAG, "cannot allocate scan records: found=%u", found_count);

            esp_wifi_clear_ap_list();  
    
            wifi.scan_status = WF_SCAN_COMPLETED; 
        }    
        else if (_bits & WIFI_STA_DISCONNECTED) 
        {   
            wifi.sta_status = WF_DISCONNECTED;
            if (ota_server)
            {
                stop_web_ota_server(ota_server);

                ota_server = NULL;
            }
        }  
        else if (_bits & WIFI_CONFIG_DISCONNECT) 
        {   
            
        }  
        else if (_bits & WIFI_GOT_IP) 
        {   
            wifi.sta_status = WF_CONNECTED; 
            wifi.reconnect_count = 0;  

            if (NULL == ota_server)
            {
                ota_server = start_web_ota_server();
            }
        }  
        else if (_bits & WIFI_CONFIG_STA)  
        {   
            wifi_sta_t sta_config;  
    
            memcpy(&sta_config, &wifi.sta_config, sizeof(wifi_sta_t));  
            
    
            int8_t res_connect = wifi_sta_connect(&sta_config); 

            ESP_LOGI(WIFI_DIAG_TAG, "connect request handler result=%d", (int)res_connect);

            if (-1 != res_connect)
            { 
                wifi.sta_status = WF_CONNECTING;
                wifi.last_connect_time = xTaskGetTickCount();
            }
            else
            {
                wifi.sta_status = WF_DISCONNECTED;
            } 
        }  

        uint32_t tick_now = xTaskGetTickCount(); 
    
        if (wifi.scan_status == WF_SCAN_ING 
            && (tick_now - wifi.last_scan_time) > pdMS_TO_TICKS(30000)) 
        { 
            ESP_LOGW(WIFI_DIAG_TAG, "scan completion event timed out after 30 s");
            wifi.scan_status = WF_SCAN_ERROR;
        }
        
        uint32_t tick_connect_took = (tick_now - wifi.last_connect_time);

        if (tick_connect_took > pdMS_TO_TICKS(10000)) 
        {
            wifi.last_connect_time = tick_now; 
    
            bool can_reconnect = (wifi.sta_status != WF_CONNECTED); 

            if (can_reconnect) 
            {  
                if (wifi.scan_status != WF_SCAN_ING)
                { 
                    ESP_LOGW(WIFI_DIAG_TAG, "retry: attempt=%lu state=%d scan_state=%d associated=%u elapsed=%lu ms",
                             (unsigned long)wifi_diag_attempt, (int)wifi.sta_status,
                             (int)wifi.scan_status, (unsigned)wifi_diag_associated,
                             (unsigned long)(tick_connect_took * portTICK_PERIOD_MS));
                    wifi_start_scan_and_connect();
                }  
            }  
        } 
    } 
}

bool wifi_is_connected(void)
{ 
    if (WF_CONNECTED == wifi.sta_status)
    {
        return true;
    }

    return false; 
} 

bool udp_is_connected(void)
{
    if (udp_sock>=0)
    {
        return true;
    }

    return false;
}  

static void wifi_start_scan_and_connect(void)
{
    /*扫描连接 ESP-DRONE_XXXXXXXXXXXX*/ 
     
    if (wifi.scan_status == WF_SCAN_ING)
    {
        return;
    }  

    wifi_diag_api("disconnect before scan", esp_wifi_disconnect());
    vTaskDelay(pdMS_TO_TICKS(100));
    wifi_set_event_bits(WIFI_SCAN_START);

    ESP_LOGI(WIFI_DIAG_TAG, "scan requested");
}  
