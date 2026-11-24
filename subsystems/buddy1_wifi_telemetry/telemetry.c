/** @file telemetry.c
 *
 * @brief Buddy 1: WiFi connection, MQTT client, connection recovery,
 * telemetry / heartbeat / event publishing and command subscription.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "telemetry.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "config.h"
#include "barcode.h"
#include "code39.h"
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
#define DISTANCE_MM_MAX   2147483647.0f
#define IR_EDGE           0u
#define IR_CENTER         1u
#define IR_OUTER          2u
#define IR_SENSORS        3u
#endif /* TELEMETRY_ENABLED */

#define EVENT_QUEUE_LENGTH   8u
#define TELEMETRY_STACK_WORDS 2048u

static QueueHandle_t gh_events;            /* Events to publish (.raw).  */
static volatile bool gb_state_changed;
static volatile bool gb_in_letters;        /* Message on ".../map".      */
static volatile bool gb_letters_changed;   /* Announce the letters.      */

#if TELEMETRY_ENABLED
static mqtt_client_t * gp_client;
static volatile bool   gb_mqtt_up;
static uint8_t         g_seq;
static uint8_t const   g_online_byte  = 1u;
static uint8_t const   g_offline_byte = 0u;
static uint8_t         g_live_seq;

/* The barcode capture being sent, one part per loop (telemetry task only). */
static uint16_t               g_bc_bins[BARCODE_SCAN_MAX_BINS];
static frame_barcode_header_t g_bc_header;
static uint8_t                g_bc_sent_number;
static frame_raw_header_t     g_br_header;     /* Its raw samples. */

static void telemetry_incoming_publish_cb(void * p_arg, char const * p_topic,
                                          u32_t total_length);
static void telemetry_incoming_data_cb(void * p_arg, u8_t const * p_data,
                                       u16_t length, u8_t flags);
static void telemetry_connection_cb(mqtt_client_t * p_client, void * p_arg,
                                    mqtt_connection_status_t status);
static void telemetry_mqtt_connect(void);
static bool telemetry_publish(char const * p_topic, uint8_t const * p_buf,
                              uint16_t length);
static bool telemetry_publish_qos(char const * p_topic,
                                  uint8_t const * p_buf, uint16_t length,
                                  uint8_t qos);
static void telemetry_publish_frame(void);
static void telemetry_publish_live(void);
static void telemetry_publish_barcode(void);
static void telemetry_publish_raw(void);
static void telemetry_publish_heartbeat(TickType_t now);
static void telemetry_publish_events(void);
static void telemetry_publish_letters(void);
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
 * @brief lwIP: a message starts arriving, on ".../c" (a command) or
 * ".../map" (the barcode letters, from the dashboard).
 *
 * @param[in] p_arg         Unused.
 * @param[in] p_topic       The topic.
 * @param[in] total_length  Unused.
 */
static void
telemetry_incoming_publish_cb (void * p_arg, char const * p_topic,
                               u32_t total_length)
{
    (void) p_arg;
    (void) total_length;
    gb_in_letters = (0 == strcmp(p_topic, TOPIC_BASE "/map"));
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

    if ((0u != (flags & MQTT_DATA_FLAG_LAST)) && (gb_in_letters))
    {
        if (BARCODE_LETTER_COUNT == length)
        {
            /* Cast: the payload is one ASCII action code per letter. */
            (void) barcode_set_letters((char const *) p_data);
        }

        gb_letters_changed = true;     /* Report what is in use now. */
    }
    else if ((0u != (flags & MQTT_DATA_FLAG_LAST))
             && (frame_unpack_command(p_data, length, &command)))
    {
        packed_controller_event_t event = { .raw = 0u };

        event.f.type    = EVT_REMOTE_CMD;
        event.f.payload = command.raw;
        (void) controller_post_event(event);

        if (RCMD_STOP == command.f.cmd)
        {
            controller_request_stop();   /* Abort a move in progress. */
        }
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
        /* The dashboard keeps the chosen letters on the broker (retained),
         * so they come back after every restart of the car.
         */
        (void) mqtt_subscribe(p_client, TOPIC_BASE "/map", QOS_AT_LEAST_ONCE,
                              NULL, NULL);
        gb_letters_changed = true;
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
 *
 * @return true if lwIP took the message (false: not connected, or its
 *         output buffer is full for now).
 */
static bool
telemetry_publish (char const * p_topic, uint8_t const * p_buf,
                   uint16_t length)
{
    return (telemetry_publish_qos(p_topic, p_buf, length, QOS_AT_MOST_ONCE));
}

/*!
 * @brief Publish a binary payload at a given QoS if the client is connected.
 *
 * @param[in] p_topic  The topic.
 * @param[in] p_buf    The payload.
 * @param[in] length   Its length.
 * @param[in] qos      0 = at most once, 1 = at least once (events: a short
 *                     WiFi drop lost an OBSTACLE event on 10 Nov).
 *
 * @return true if lwIP took the message.
 */
static bool
telemetry_publish_qos (char const * p_topic, uint8_t const * p_buf,
                       uint16_t length, uint8_t qos)
{
    bool b_sent = false;

    cyw43_arch_lwip_begin();

    if ((NULL != gp_client) && (mqtt_client_is_connected(gp_client)))
    {
        b_sent = (ERR_OK == mqtt_publish(gp_client, p_topic, p_buf, length,
                                         qos, NO_RETAIN, NULL, NULL));
    }

    cyw43_arch_lwip_end();

    return (b_sent);
}

/*!
 * @brief Publish what each letter does on ".../m" (retained): one ASCII
 * byte per letter A..Z, 'L' left, 'R' right, 'S' straight, 'U' U-turn,
 * '-' nothing.
 */
static void
telemetry_publish_letters (void)
{
    static char g_out[BARCODE_LETTER_COUNT];
    bool        b_sent = false;

    if (gb_letters_changed)
    {
        barcode_get_letters(g_out);
        cyw43_arch_lwip_begin();

        if ((NULL != gp_client) && (mqtt_client_is_connected(gp_client)))
        {
            /* Cast: the letters go out as raw bytes. */
            b_sent = (ERR_OK == mqtt_publish(gp_client, TOPIC_BASE "/m",
                                             (uint8_t const *) g_out,
                                             BARCODE_LETTER_COUNT,
                                             QOS_AT_LEAST_ONCE, RETAIN,
                                             NULL, NULL));
        }

        cyw43_arch_lwip_end();

        if (b_sent)
        {
            gb_letters_changed = false;
            /* Cast: 26 fits int. */
            printf("barcode letters A-Z: %.*s\n", (int) BARCODE_LETTER_COUNT,
                   g_out);
        }
    }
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
    frame.hump_peak_mm   = (uint8_t) controller.f.max_hump_mm;
    frame_pack_telemetry(&frame, buf);
    (void) telemetry_publish(TOPIC_BASE "/t", buf, sizeof(buf));
}

/*!
 * @brief Publish one live frame: raw IR readings, line, speeds and tilt.
 */
static void
telemetry_publish_live (void)
{
    packed_motion_status_t     motion     = motion_get_status();
    packed_line_status_t       line       = line_get_status();
    packed_obstacle_status_t   obstacle   = scanner_get_status();
    packed_imu_tilt_t          tilt       = imu_get_tilt();
    packed_controller_status_t controller = controller_get_status();
    float32_t                  dist_mm    = fabsf(motion_distance_mm());
    uint16_t                   raw[IR_SENSORS];
    int16_t                    mag_mg[IR_SENSORS];   /* x, y, z. */
    frame_live_t               live;
    uint8_t                    buf[LIVE_FRAME_BYTES];

    line_read_raw(raw);
    memset(&live, 0, sizeof(live));
    live.seq           = g_live_seq;
    g_live_seq++;
    /* Cast: a 3-bit state field. */
    live.state         = (packed_vehicle_state_t) controller.f.state;
    live.ir_edge       = raw[IR_EDGE];
    live.ir_center     = raw[IR_CENTER];
    live.ir_outer      = raw[IR_OUTER];
    /* Casts: a 5-bit signed error fits int8_t. */
    live.line_error    = (int8_t) packed_sign_extend(line.f.error,
                                                     LINE_ERROR_BITS);
    live.line_lost     = (0u != line.f.lost);
    live.crossing      = (0u != line.f.crossing);
    live.barcode_busy  = barcode_busy();
    /* Casts: 11-bit signed speeds fit int16_t. */
    live.speed_left    = (int16_t) packed_sign_extend(motion.f.left_mm_s,
                                                      SPEED_FIELD_BITS);
    live.speed_right   = (int16_t) packed_sign_extend(motion.f.right_mm_s,
                                                      SPEED_FIELD_BITS);
    /* Cast: whole mm, kept below 2^31 first; the frame keeps 16 bits. */
    live.distance_mm   = (uint16_t) ((uint32_t) fminf(dist_mm,
                                                      DISTANCE_MM_MAX)
                                     & 0xFFFFu);
    /* Casts: 10-bit signed roll and 9-bit lift fit 16 bits. */
    live.roll_10th_deg = (int16_t) packed_sign_extend(tilt.f.roll_10th_deg,
                                                      IMU_TILT_BITS);
    live.lift_10th_mm  = (uint16_t) tilt.f.lift_10th_mm;
    live.steady        = (0u != tilt.f.steady);
    /* Cast: a 9-bit distance. */
    live.obstacle_cm   = (uint16_t) obstacle.f.distance_cm;

    if (imu_get_mag_mg(mag_mg))
    {
        live.mag_x = mag_mg[0];
        live.mag_y = mag_mg[1];
    }

    frame_pack_live(&live, buf);
    (void) telemetry_publish(TOPIC_BASE "/f", buf, sizeof(buf));
}

/*!
 * @brief Send each new barcode capture once, one part per call (a part
 * that lwIP could not take yet is tried again on the next call).
 */
static void
telemetry_publish_barcode (void)
{
    if (g_bc_header.part >= g_bc_header.parts)
    {
        uint8_t const number = barcode_last_number();

        if ((number == g_bc_sent_number) || (barcode_busy()))
        {
            telemetry_publish_raw();      /* Nothing new: the raw data. */
        }
        else
        {
            barcode_scan_result_t   scan;
            packed_barcode_result_t result;
            uint16_t const          count = barcode_get_last(
                g_bc_bins, BARCODE_SCAN_MAX_BINS, &scan, &result);

            g_bc_sent_number          = number;
            g_bc_header.capture       = number;
            g_bc_header.count         = count;
            /* Casts: a 6-bit symbol. */
            g_bc_header.symbol        = (0u != result.f.valid)
                                        ? (uint8_t) result.f.c0
                                        : (uint8_t) CODE39_NO_SYMBOL;
            g_bc_header.by_time       = barcode_last_by_time();
            g_bc_header.strong_peaks  = scan.strong_peaks;
            g_bc_header.part          = 0u;
            /* Cast: at most 1024 / 128 = 8 parts. */
            g_bc_header.parts         = (uint8_t) ((count
                                                    + (BARCODE_PART_SAMPLES
                                                       - 1u))
                                                   / BARCODE_PART_SAMPLES);
        }
    }
    else
    {
        /* Cast: the part number widened before the multiply. */
        uint32_t const first  = (uint32_t) g_bc_header.part
                                * BARCODE_PART_SAMPLES;
        uint32_t const left   = g_bc_header.count - first;
        /* Cast: at most BARCODE_PART_SAMPLES. */
        uint16_t const amount = (uint16_t) ((left < BARCODE_PART_SAMPLES)
                                            ? left : BARCODE_PART_SAMPLES);
        uint8_t        buf[BARCODE_PART_MAX_BYTES];
        uint16_t const length = frame_pack_barcode_part(
            &g_bc_header, &g_bc_bins[first], amount, buf);

        if (telemetry_publish(TOPIC_BASE "/bc", buf, length))
        {
            g_bc_header.part++;
        }
    }
}

/*!
 * @brief Send the raw samples of the capture just sent, one part per call,
 * then free them for the next capture.
 */
static void
telemetry_publish_raw (void)
{
    if (g_br_header.part >= g_br_header.parts)
    {
        uint8_t  number;
        uint16_t count;

        if (barcode_raw_ready(&number, &count))
        {
            if ((number != g_bc_sent_number) || (0u == count))
            {
                barcode_raw_release();   /* Not the capture just sent. */
            }
            else
            {
                g_br_header.capture = number;
                g_br_header.total   = count;
                g_br_header.part    = 0u;
                /* Cast: at most 2048 / 64 = 32 parts. */
                g_br_header.parts   = (uint8_t) ((count
                                                  + (BARCODE_RAW_PART_SAMPLES
                                                     - 1u))
                                                 / BARCODE_RAW_PART_SAMPLES);
            }
        }
    }
    else
    {
        /* Cast: the part number widened before the multiply. */
        uint32_t const first  = (uint32_t) g_br_header.part
                                * BARCODE_RAW_PART_SAMPLES;
        uint32_t const left   = g_br_header.total - first;
        /* Cast: at most BARCODE_RAW_PART_SAMPLES. */
        uint16_t const amount = (uint16_t) ((left < BARCODE_RAW_PART_SAMPLES)
                                            ? left
                                            : BARCODE_RAW_PART_SAMPLES);
        uint8_t        buf[BARCODE_RAW_PART_MAX_BYTES];
        uint16_t const length = frame_pack_barcode_raw_part(
            &g_br_header, &barcode_raw_samples()[first], amount, buf);

        if (telemetry_publish(TOPIC_BASE "/br", buf, length))
        {
            g_br_header.part++;

            if (g_br_header.part >= g_br_header.parts)
            {
                barcode_raw_release();
            }
        }
    }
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
    (void) telemetry_publish(TOPIC_BASE "/hb", buf, sizeof(buf));
}

/*!
 * @brief Publish every queued controller event.
 */
static void
telemetry_publish_events (void)
{
    uint32_t raw;
    bool     b_sent = true;

    /* Peek first and remove only once lwIP took it: when the output buffer
     * was full (a barcode capture being sent), events used to be dropped,
     * e.g. "BARCODE read 'S'" never reached the dashboard (17 Nov). A
     * failed event is retried on the next call.
     */
    while (b_sent && (pdTRUE == xQueuePeek(gh_events, &raw, 0u)))
    {
        packed_controller_event_t event = { .raw = raw };
        uint8_t                   buf[EVENT_FRAME_BYTES];

        frame_pack_event(event, buf);
        b_sent = telemetry_publish_qos(TOPIC_BASE "/e", buf, sizeof(buf),
                                       QOS_AT_LEAST_ONCE);

        if (b_sent)
        {
            (void) xQueueReceive(gh_events, &raw, 0u);
        }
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
    TickType_t last_live = 0u;
    bool       b_first = true;
    bool       b_pm_off = false;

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

        if (b_wifi_up && (!b_pm_off))
        {
            /* The chip's power saving holds messages back for seconds at a
             * time (10 Nov: live data froze while driving). Keep it awake.
             */
            (void) cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
            b_pm_off = true;
        }

        if (!gb_mqtt_up)
        {
            /* Can't send it: don't hold the raw buffer. */
            g_br_header.part  = 0u;
            g_br_header.parts = 0u;
            barcode_raw_release();
        }

        if (!b_wifi_up)
        {
            gb_mqtt_up = false;
            b_pm_off   = false;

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

            if ((now - last_live) >= pdMS_TO_TICKS(LIVE_PERIOD_MS))
            {
                last_live = now;
                telemetry_publish_live();
            }

            telemetry_publish_events();
            telemetry_publish_letters();
            telemetry_publish_barcode();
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
