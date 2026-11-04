/** @file telemetry.c
 *
 * @brief Buddy 1: WiFi connection, MQTT client, connection recovery,
 * telemetry / heartbeat / event publishing and command subscription.
 */

#include <math.h>
#include <string.h>
#include "telemetry.h"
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

/* NOTE: __has_include is a GCC extension (standard from C23); see
 * docs/coding_standard.md. Without wifi_secrets.h telemetry compiles out.
 */
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#define TELEMETRY_ENABLED 1
#else
#define TELEMETRY_ENABLED 0
#endif

#if TELEMETRY_ENABLED
#include "pico/cyw43_arch.h"
#include "lwip/apps/mqtt.h"
#include "lwip/ip_addr.h"

#ifndef MQTT_PORT
#define MQTT_PORT 1883u
#endif
#ifndef MQTT_USER
#define MQTT_USER NULL
#endif
#ifndef MQTT_PASSWORD
#define MQTT_PASSWORD NULL
#endif

#define KEEP_ALIVE_S      30u
#define QOS_AT_LEAST_ONCE 1u
#define QOS_AT_MOST_ONCE  0u
#define RETAIN            1u
#define NO_RETAIN         0u
#define TASK_POLL_MS      50u
#define RSSI_MIN          (-128)
#define RSSI_MAX          127
#define DISTANCE_MAX_CM   65535
#define MM_PER_CM         10.0f
#endif /* TELEMETRY_ENABLED */

#define EVENT_QUEUE_LENGTH   8u
#define TELEMETRY_STACK_WORDS 2048u

static QueueHandle_t gh_events;            /* Events to publish (.raw).  */
static volatile bool gb_state_changed;

#if TELEMETRY_ENABLED
static mqtt_client_t * gp_client;
static volatile bool   gb_mqtt_up;
static uint8_t         g_seq;
static uint8_t const   g_online_byte  = 1u;
static uint8_t const   g_offline_byte = 0u;

static void telemetry_incoming_publish_cb(void * p_arg, char const * p_topic,
                                          u32_t total_length);
static void telemetry_incoming_data_cb(void * p_arg, u8_t const * p_data,
                                       u16_t length, u8_t flags);
static void telemetry_connection_cb(mqtt_client_t * p_client, void * p_arg,
                                    mqtt_connection_status_t status);
static void telemetry_mqtt_connect(void);
static void telemetry_publish(char const * p_topic, uint8_t const * p_buf,
                              uint16_t length);
static void telemetry_publish_frame(void);
static void telemetry_publish_heartbeat(TickType_t now);
static void telemetry_publish_events(void);
static void telemetry_run(void);
static void telemetry_task(void * p_arg);
#endif /* TELEMETRY_ENABLED */

/*!
 * @brief Ask for a telemetry frame now (the controller changed state).
 */
void
telemetry_notify_state (void)
{
    gb_state_changed = true;
}

/*!
 * @brief Queue an event for publishing (non-blocking; dropped if full).
 *
 * @param[in] event  The controller event.
 */
void
telemetry_forward_event (packed_controller_event_t event)
{
    if (NULL != gh_events)
    {
        (void) xQueueSend(gh_events, &event.raw, 0u);
    }
}


/*!
 * @brief Create the event queue and, if WiFi is configured, the task.
 */
void
telemetry_start_task (void)
{
    gh_events = xQueueCreate(EVENT_QUEUE_LENGTH, sizeof(uint32_t));
    configASSERT(NULL != gh_events);
#if TELEMETRY_ENABLED
    {
        BaseType_t result = xTaskCreate(telemetry_task, "telemetry",
                                        TELEMETRY_STACK_WORDS, NULL,
                                        PRIO_TELEMETRY, NULL);

        configASSERT(pdPASS == result);
    }
#endif
}

#if TELEMETRY_ENABLED
/*!
 * @brief lwIP: a message starts arriving (the topic is always ".../c").
 *
 * @param[in] p_arg         Unused.
 * @param[in] p_topic       Unused (only one topic is subscribed).
 * @param[in] total_length  Unused.
 */
static void
telemetry_incoming_publish_cb (void * p_arg, char const * p_topic,
                               u32_t total_length)
{
    (void) p_arg;
    (void) p_topic;
    (void) total_length;
}

/*!
 * @brief lwIP: message data arrived; a valid command becomes an event.
 *
 * @param[in] p_arg   Unused.
 * @param[in] p_data  The payload.
 * @param[in] length  Its length.
 * @param[in] flags   MQTT_DATA_FLAG_LAST on the last fragment.
 */
static void
telemetry_incoming_data_cb (void * p_arg, u8_t const * p_data, u16_t length,
                            u8_t flags)
{
    frame_command_t command;

    (void) p_arg;

    if ((0u != (flags & MQTT_DATA_FLAG_LAST))
        && (frame_unpack_command(p_data, length, &command)))
    {
        packed_controller_event_t event = { .raw = 0u };

        event.f.type    = EVT_REMOTE_CMD;
        event.f.payload = command.raw;
        (void) controller_post_event(event);
    }
}

/*!
 * @brief lwIP: connection result; on success subscribe and announce online.
 *
 * @param[in] p_client  The MQTT client.
 * @param[in] p_arg     Unused.
 * @param[in] status    The connection status.
 */
static void
telemetry_connection_cb (mqtt_client_t * p_client, void * p_arg,
                         mqtt_connection_status_t status)
{
    (void) p_arg;
    gb_mqtt_up = (MQTT_CONNECT_ACCEPTED == status);

    if (gb_mqtt_up)
    {
        mqtt_set_inpub_callback(p_client, telemetry_incoming_publish_cb,
                                telemetry_incoming_data_cb, NULL);
        (void) mqtt_subscribe(p_client, TOPIC_BASE "/c", QOS_AT_LEAST_ONCE,
                              NULL, NULL);
        (void) mqtt_publish(p_client, TOPIC_BASE "/s", &g_online_byte,
                            sizeof(g_online_byte), QOS_AT_LEAST_ONCE, RETAIN,
                            NULL, NULL);
    }
}

/*!
 * @brief Start an MQTT connection with an "offline" last will.
 */
static void
telemetry_mqtt_connect (void)
{
    static struct mqtt_connect_client_info_t g_client_info;
    ip_addr_t                                broker;

    g_client_info.client_id   = DEVICE_ID;
    g_client_info.client_user = MQTT_USER;
    g_client_info.client_pass = MQTT_PASSWORD;
    g_client_info.keep_alive  = KEEP_ALIVE_S;
    g_client_info.will_topic  = TOPIC_BASE "/s";
    /* Cast: lwIP takes the will message as a char pointer to raw bytes. */
    g_client_info.will_msg    = (char const *) &g_offline_byte;
    g_client_info.will_msg_len = sizeof(g_offline_byte);
    g_client_info.will_qos    = QOS_AT_LEAST_ONCE;
    g_client_info.will_retain = RETAIN;

    if (0 != ipaddr_aton(MQTT_BROKER_IP, &broker))
    {
        cyw43_arch_lwip_begin();

        if (NULL == gp_client)
        {
            gp_client = mqtt_client_new();
        }

        if (NULL != gp_client)
        {
            (void) mqtt_client_connect(gp_client, &broker, MQTT_PORT,
                                       telemetry_connection_cb, NULL,
                                       &g_client_info);
        }

        cyw43_arch_lwip_end();
    }
}

/*!
 * @brief Publish a binary payload (QoS 0) if the client is connected.
 *
 * @param[in] p_topic  The topic.
 * @param[in] p_buf    The payload.
 * @param[in] length   Its length.
 */
static void
telemetry_publish (char const * p_topic, uint8_t const * p_buf,
                   uint16_t length)
{
    cyw43_arch_lwip_begin();

    if ((NULL != gp_client) && (mqtt_client_is_connected(gp_client)))
    {
        (void) mqtt_publish(gp_client, p_topic, p_buf, length,
                            QOS_AT_MOST_ONCE, NO_RETAIN, NULL, NULL);
    }

    cyw43_arch_lwip_end();
}

/*!
 * @brief Collect every packed status and publish one telemetry frame.
 */
static void
telemetry_publish_frame (void)
{
    packed_motion_status_t     motion     = motion_get_status();
    packed_line_status_t       line       = line_get_status();
    packed_obstacle_status_t   obstacle   = scanner_get_status();
    packed_imu_status_t        imu        = imu_get_status();
    packed_controller_status_t controller = controller_get_status();
    float32_t                  dist_cm    = motion_distance_mm() / MM_PER_CM;
    frame_telemetry_t          frame;
    uint8_t                    buf[TELEMETRY_FRAME_BYTES];

    memset(&frame, 0, sizeof(frame));
    frame.seq            = g_seq;
    g_seq++;
    /* Casts: each enum field is at most 3 bits wide and in range. */
    frame.state          = (packed_vehicle_state_t) controller.f.state;
    frame.stop_reason    = (packed_stop_reason_t) controller.f.stop_reason;
    frame.pending_nav    = (packed_nav_cmd_t) controller.f.pending_nav;
    frame.faults         = faults_get();
    /* Casts: 11-bit signed speeds fit int16_t. */
    frame.speed_left     = (int16_t) packed_sign_extend(motion.f.left_mm_s,
                                                        SPEED_FIELD_BITS);
    frame.speed_right    = (int16_t) packed_sign_extend(motion.f.right_mm_s,
                                                        SPEED_FIELD_BITS);
    /* Cast: whole cm, clamped to 0..65535 first. */
    frame.distance_cm    = (uint16_t) packed_clamp_i32(
        (int32_t) fabsf(dist_cm), 0, DISTANCE_MAX_CM);
    /* Cast: a 5-bit signed error fits int8_t. */
    frame.line_error     = (int8_t) packed_sign_extend(line.f.error,
                                                       LINE_ERROR_BITS);
    frame.line_lost      = (0u != line.f.lost);
    frame.crossing       = (0u != line.f.crossing);
    frame.off_track      = (0u != line.f.off_track);
    /* Casts: a 9-bit distance and an 8-bit signed pitch fit. */
    frame.obstacle_cm    = (uint16_t) obstacle.f.distance_cm;
    frame.pitch_half_deg = (int8_t) packed_sign_extend(imu.f.pitch_half_deg,
                                                       IMU_PITCH_BITS);
    /* Casts: a 6-bit symbol and an 8-bit height fit uint8_t. */
    frame.barcode_symbol = (uint8_t) controller.f.last_barcode;
    frame.hump_peak_mm   = (uint8_t) controller.f.last_hump_mm;
    frame_pack_telemetry(&frame, buf);
    telemetry_publish(TOPIC_BASE "/t", buf, sizeof(buf));
}

/*!
 * @brief Publish a heartbeat: uptime and WiFi signal strength.
 *
 * @param[in] now  The tick count now.
 */
static void
telemetry_publish_heartbeat (TickType_t now)
{
    int32_t rssi = 0;
    uint8_t buf[HEARTBEAT_FRAME_BYTES];

    (void) cyw43_wifi_get_rssi(&cyw43_state, &rssi);
    /* Cast: rssi is clamped to -128..127 first. */
    frame_pack_heartbeat(now / configTICK_RATE_HZ,
                         (int8_t) packed_clamp_i32(rssi, RSSI_MIN, RSSI_MAX),
                         buf);
    telemetry_publish(TOPIC_BASE "/hb", buf, sizeof(buf));
}

/*!
 * @brief Publish every queued controller event.
 */
static void
telemetry_publish_events (void)
{
    uint32_t raw;

    while (pdTRUE == xQueueReceive(gh_events, &raw, 0u))
    {
        packed_controller_event_t event = { .raw = raw };
        uint8_t                   buf[EVENT_FRAME_BYTES];

        frame_pack_event(event, buf);
        telemetry_publish(TOPIC_BASE "/e", buf, sizeof(buf));
    }
}

/*!
 * @brief Keep WiFi and MQTT connected (retry every RECONNECT_PERIOD_MS)
 * and publish while connected. Never returns.
 */
static void
telemetry_run (void)
{
    TickType_t last_try = 0u;
    TickType_t last_frame = 0u;
    TickType_t last_heartbeat = 0u;
    bool       b_first = true;

    cyw43_arch_enable_sta_mode();

    for (;;)
    {
        TickType_t now       = xTaskGetTickCount();
        int32_t    link      = cyw43_tcpip_link_status(&cyw43_state,
                                                       CYW43_ITF_STA);
        bool       b_wifi_up = (CYW43_LINK_UP == link);
        bool       b_retry   = b_first || ((now - last_try)
                                           >= pdMS_TO_TICKS(
                                               RECONNECT_PERIOD_MS));

        faults_assign(FAULT_WIFI_LOST, !b_wifi_up);
        faults_assign(FAULT_MQTT_LOST, !gb_mqtt_up);

        if (!b_wifi_up)
        {
            gb_mqtt_up = false;

            if (b_retry && (CYW43_LINK_JOIN != link))
            {
                b_first  = false;
                last_try = now;
                (void) cyw43_arch_wifi_connect_async(
                    WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
            }
        }
        else if (!gb_mqtt_up)
        {
            if (b_retry)
            {
                b_first  = false;
                last_try = now;
                telemetry_mqtt_connect();
            }
        }
        else
        {
            if ((gb_state_changed)
                || ((now - last_frame)
                    >= pdMS_TO_TICKS(TELEMETRY_PERIOD_MS)))
            {
                gb_state_changed = false;
                last_frame       = now;
                telemetry_publish_frame();
            }

            if ((now - last_heartbeat) >= pdMS_TO_TICKS(HEARTBEAT_PERIOD_MS))
            {
                last_heartbeat = now;
                telemetry_publish_heartbeat(now);
            }

            telemetry_publish_events();
        }

        vTaskDelay(pdMS_TO_TICKS(TASK_POLL_MS));
    }
}

/*!
 * @brief The telemetry task: start the WiFi chip, then run forever.
 *
 * @param[in] p_arg  Unused.
 */
static void
telemetry_task (void * p_arg)
{
    (void) p_arg;

    if (0 != cyw43_arch_init())
    {
        faults_set(FAULT_WIFI_LOST | FAULT_MQTT_LOST);
        vTaskDelete(NULL);
    }
    else
    {
        telemetry_run();
    }
}
#endif /* TELEMETRY_ENABLED */

/*** end of file ***/
