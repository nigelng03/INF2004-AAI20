#include "telemetry.h"
#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "config.h"
#include "controller.h"
#include "faults.h"
#include "frame.h"
#include "imu.h"
#include "line.h"
#include "motion.h"
#include "scanner.h"

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#define TELEMETRY_ENABLED 1
#else
#define TELEMETRY_ENABLED 0
#endif

static QueueHandle_t g_events;          /* controller_event_t.raw to publish */
static volatile bool g_state_changed;

void telemetry_notify_state(void) {
    g_state_changed = true;
}

void telemetry_forward_event(controller_event_t e) {
    if (g_events) xQueueSend(g_events, &e.raw, 0);
}

#if TELEMETRY_ENABLED
#include "pico/cyw43_arch.h"
#include "lwip/apps/mqtt.h"
#include "lwip/ip_addr.h"

#ifndef MQTT_PORT
#define MQTT_PORT 1883
#endif
#ifndef MQTT_USER
#define MQTT_USER NULL
#endif
#ifndef MQTT_PASSWORD
#define MQTT_PASSWORD NULL
#endif

static mqtt_client_t *g_client;
static volatile bool g_mqtt_up;
static uint8_t g_seq;
static const uint8_t ONLINE = 1, OFFLINE = 0;

static void incoming_publish(void *arg, const char *topic, u32_t tot_len) {
    (void)arg; (void)topic; (void)tot_len;
}

static void incoming_data(void *arg, const u8_t *data, u16_t len, u8_t flags) {
    (void)arg;
    command_t cmd;
    if ((flags & MQTT_DATA_FLAG_LAST) && frame_unpack_command(data, len, &cmd)) {
        controller_event_t e = { .raw = 0 };
        e.f.type = EVT_REMOTE_CMD;
        e.f.payload = cmd.raw;
        controller_post_event(e);
    }
}

static void connection_cb(mqtt_client_t *client, void *arg, mqtt_connection_status_t status) {
    (void)arg;
    g_mqtt_up = status == MQTT_CONNECT_ACCEPTED;
    if (g_mqtt_up) {
        mqtt_set_inpub_callback(client, incoming_publish, incoming_data, NULL);
        mqtt_subscribe(client, TOPIC_BASE "/c", 1, NULL, NULL);
        mqtt_publish(client, TOPIC_BASE "/s", &ONLINE, 1, 1, 1, NULL, NULL);
    }
}

static void mqtt_connect_now(void) {
    static struct mqtt_connect_client_info_t ci;
    ci.client_id = DEVICE_ID;
    ci.client_user = MQTT_USER;
    ci.client_pass = MQTT_PASSWORD;
    ci.keep_alive = 30;
    ci.will_topic = TOPIC_BASE "/s";
    ci.will_msg = (const char *)&OFFLINE;
    ci.will_msg_len = 1;
    ci.will_qos = 1;
    ci.will_retain = 1;
    ip_addr_t ip;
    if (!ipaddr_aton(MQTT_BROKER_IP, &ip)) return;
    cyw43_arch_lwip_begin();
    if (!g_client) g_client = mqtt_client_new();
    if (g_client) mqtt_client_connect(g_client, &ip, MQTT_PORT, connection_cb, NULL, &ci);
    cyw43_arch_lwip_end();
}

static void publish(const char *topic, const uint8_t *buf, uint16_t len) {
    cyw43_arch_lwip_begin();
    if (g_client && mqtt_client_is_connected(g_client)) {
        mqtt_publish(g_client, topic, buf, len, 0, 0, NULL, NULL);
    }
    cyw43_arch_lwip_end();
}

static void publish_telemetry(void) {
    motion_status_t ms = motion_get_status();
    line_status_t ls = line_get_status();
    obstacle_status_t os = scanner_get_status();
    imu_status_t is = imu_get_status();
    controller_status_t cs = controller_get_status();
    float dist_cm = motion_distance_mm() / 10.0f;
    telemetry_t t = {
        .seq = g_seq++,
        .state = (vehicle_state_t)cs.f.state,
        .stop_reason = (stop_reason_t)cs.f.stop_reason,
        .pending_nav = (nav_cmd_t)cs.f.pending_nav,
        .faults = faults_get(),
        .speed_left = (int16_t)ms.f.left_mm_s,
        .speed_right = (int16_t)ms.f.right_mm_s,
        .distance_cm = (uint16_t)clamp_i32((int32_t)(dist_cm < 0 ? -dist_cm : dist_cm), 0, 65535),
        .line_error = (int8_t)ls.f.error,
        .line_lost = ls.f.lost,
        .crossing = ls.f.crossing,
        .off_track = ls.f.off_track,
        .obstacle_cm = (uint16_t)os.f.distance_cm,
        .pitch_half_deg = (int8_t)is.f.pitch_half_deg,
        .barcode_symbol = (uint8_t)cs.f.last_barcode,
        .hump_peak_mm = (uint8_t)cs.f.last_hump_mm,
    };
    uint8_t buf[TELEMETRY_FRAME_BYTES];
    frame_pack_telemetry(&t, buf);
    publish(TOPIC_BASE "/t", buf, sizeof buf);
}

static void telemetry_task(void *arg) {
    (void)arg;
    if (cyw43_arch_init()) {
        faults_set(FAULT_WIFI_LOST | FAULT_MQTT_LOST);
        vTaskDelete(NULL);
    }
    cyw43_arch_enable_sta_mode();
    TickType_t last_try = 0, last_t = 0, last_hb = 0;
    bool first = true;
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        int link = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
        bool wifi_up = link == CYW43_LINK_UP;
        faults_assign(FAULT_WIFI_LOST, !wifi_up);
        faults_assign(FAULT_MQTT_LOST, !g_mqtt_up);
        bool retry_due = first || now - last_try >= pdMS_TO_TICKS(RECONNECT_PERIOD_MS);
        if (!wifi_up) {
            g_mqtt_up = false;
            if (retry_due && link != CYW43_LINK_JOIN) {
                first = false;
                last_try = now;
                cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
            }
        } else if (!g_mqtt_up) {
            if (retry_due) {
                first = false;
                last_try = now;
                mqtt_connect_now();
            }
        } else {
            if (g_state_changed || now - last_t >= pdMS_TO_TICKS(TELEMETRY_PERIOD_MS)) {
                g_state_changed = false;
                last_t = now;
                publish_telemetry();
            }
            if (now - last_hb >= pdMS_TO_TICKS(HEARTBEAT_PERIOD_MS)) {
                last_hb = now;
                int32_t rssi = 0;
                cyw43_wifi_get_rssi(&cyw43_state, &rssi);
                uint8_t hb[HEARTBEAT_FRAME_BYTES];
                frame_pack_heartbeat(now / configTICK_RATE_HZ, (int8_t)clamp_i32(rssi, -128, 127), hb);
                publish(TOPIC_BASE "/hb", hb, sizeof hb);
            }
            uint32_t raw;
            while (xQueueReceive(g_events, &raw, 0) == pdTRUE) {
                controller_event_t e = { .raw = raw };
                uint8_t ev[EVENT_FRAME_BYTES];
                frame_pack_event(e, ev);
                publish(TOPIC_BASE "/e", ev, sizeof ev);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
#endif /* TELEMETRY_ENABLED */

void telemetry_start_task(void) {
    g_events = xQueueCreate(8, sizeof(uint32_t));
    configASSERT(g_events);
#if TELEMETRY_ENABLED
    BaseType_t ok = xTaskCreate(telemetry_task, "telemetry", 2048, NULL, PRIO_TELEMETRY, NULL);
    configASSERT(ok == pdPASS);
#endif
}
