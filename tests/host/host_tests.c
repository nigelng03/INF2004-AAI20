/*
 * host_tests.c - PC unit tests for the pure modules (no Pico hardware).
 * Build & run:  sh tests/host/run_host_tests.sh   (needs any gcc)
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "code39.h"
#include "faults.h"
#include "frame.h"
#include "hump.h"
#include "line_logic.h"
#include "motion_calc.h"
#include "obstacle_profile.h"
#include "packed.h"

static int failures = 0, checks = 0;
#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)

/* ------------------------------------------------------------------ code39 */
static int decode_text(const uint16_t *w, uint16_t n, char *text) {
    uint8_t idx[4];
    int k = code39_decode(w, n, 15, idx, 4);
    for (int i = 0; i < k; i++) text[i] = code39_char(idx[i]);
    text[k < 0 ? 0 : k] = 0;
    return k;
}

static void test_code39(void) {
    uint16_t w[64], r[64];
    char text[8];
    const char *samples[] = {"L", "R", "Z", "Y", "A1", "XYZ"};
    for (unsigned s = 0; s < sizeof samples / sizeof *samples; s++) {
        uint16_t n = code39_encode(samples[s], w, 64);
        CHECK(n > 0);
        CHECK(decode_text(w, n, text) == (int)strlen(samples[s]));
        CHECK(strcmp(text, samples[s]) == 0);
        for (uint16_t i = 0; i < n; i++) r[i] = w[n - 1 - i];        /* read backwards */
        CHECK(decode_text(r, n, text) >= 0 && strcmp(text, samples[s]) == 0);
    }
    /* speed jitter +-15 %, widths in microseconds */
    srand(1);
    int ok = 1;
    for (int trial = 0; trial < 200; trial++) {
        uint16_t n = code39_encode("Z", w, 64);
        for (uint16_t i = 0; i < n; i++) {
            float j = 1.0f + ((float)(rand() % 3001) / 10000.0f - 0.15f);
            w[i] = (uint16_t)(w[i] * 3000 * j);
        }
        if (decode_text(w, n, text) != 1 || text[0] != 'Z') ok = 0;
    }
    CHECK(ok);
    /* a noise pulse splitting a bar is merged back */
    uint16_t n = code39_encode("R", w, 64);
    for (uint16_t i = 0; i < n; i++) w[i] = (uint16_t)(w[i] * 3000);
    uint16_t g[64];
    memcpy(g, w, 4 * sizeof(uint16_t));
    g[4] = (uint16_t)(w[4] / 2 - 100); g[5] = 200; g[6] = (uint16_t)(w[4] / 2 - 100);
    memcpy(&g[7], &w[5], (n - 5) * sizeof(uint16_t));
    uint16_t gn = (uint16_t)(n + 2);
    CHECK(decode_text(g, gn, text) < 0);
    gn = code39_merge_glitches(g, gn, 800);
    CHECK(gn == n && decode_text(g, gn, text) == 1 && text[0] == 'R');
    /* garbage */
    uint16_t one[1] = {18000};
    CHECK(code39_decode(one, 1, 15, NULL, 0) < 0);
    for (int i = 0; i < 29; i++) w[i] = 3000;
    CHECK(code39_decode(w, 29, 15, (uint8_t[4]){0}, 4) < 0);
    CHECK(code39_index('Z') == 35 && code39_char(35) == 'Z' && code39_index('*') == 39);
}

/* ------------------------------------------------------------------ hump */
static int drive_over(float height, float length, hump_result_t *last) {
    hump_detector_t h;
    hump_init(&h, 4.0f, 2.0f, 60.0f);
    int events = 0;
    for (float x = 0; x <= 200 + length + 200; x += 2.0f) {
        float u = x - 200, slope = 0;
        if (u >= 0 && u <= length)
            slope = height / 2 * sinf(2 * 3.14159265f * u / length) * 2 * 3.14159265f / length;
        hump_result_t r = hump_update(&h, atanf(slope) * 57.29578f, x);
        if (r.f.valid) { events++; *last = r; }
    }
    return events;
}

/* What the accelerometer "sees" while the car speeds up: a nose-up tilt only. */
static int speed_up_blip(float fake_deg, float length) {
    hump_detector_t h;
    hump_init(&h, 4.0f, 2.0f, 60.0f);
    int events = 0;
    for (float x = 0; x <= 200 + length + 200; x += 2.0f) {
        float u = x - 200;
        float pitch = (u >= 0 && u <= length) ? fake_deg * sinf(3.14159265f * u / length) : 0.0f;
        events += hump_update(&h, pitch, x).f.valid;
    }
    return events;
}

static void test_hump(void) {
    hump_result_t r = {0};
    CHECK(drive_over(30, 300, &r) == 1);
    CHECK(r.f.peak_mm >= 20 && r.f.peak_mm <= 32);
    CHECK(drive_over(0, 300, &r) == 0);
    CHECK(drive_over(2, 300, &r) == 0);
    CHECK(speed_up_blip(6.0f, 150.0f) == 0);       /* accelerating is not a hump */
    CHECK(speed_up_blip(-6.0f, 150.0f) == 0);      /* nor is braking             */
}

/* ------------------------------------------------------------------ obstacle profile */
static uint8_t box_scan(scan_point_t *p, float dist, float half_w, int wall_left) {
    uint8_t n = 0;
    for (int a = -45; a <= 45; a += 5) {
        float rad = (float)a * 0.017453292f;
        float d = dist / cosf(rad), lat = d * sinf(rad);
        uint16_t cm = fabsf(lat) <= half_w ? (uint16_t)(d + 0.5f)
                    : (wall_left && a > 0 ? 45 : DISTANCE_NONE_CM);
        p[n].angle_deg = (int8_t)a;
        p[n].distance_cm = cm;
        n++;
    }
    return n;
}

static void test_obstacle(void) {
    scan_point_t p[32];
    uint8_t n = box_scan(p, 30, 10, 0);
    obstacle_profile_t o = obstacle_profile(p, n, 100, 15, 8, NULL, NULL);
    CHECK(o.f.valid && o.f.distance_cm == 30);
    CHECK(o.f.width_cm >= 15 && o.f.width_cm <= 20);
    n = box_scan(p, 30, 10, 1);                                 /* wall on the left */
    o = obstacle_profile(p, n, 100, 15, 8, NULL, NULL);
    CHECK(o.f.valid && !o.f.side_left && o.f.width_cm <= 20);  /* wall not merged */
    for (uint8_t i = 0; i < n; i++) p[i].distance_cm = DISTANCE_NONE_CM;
    CHECK(!obstacle_profile(p, n, 100, 15, 8, NULL, NULL).f.valid);
}

/* ------------------------------------------------------------------ motion calc */
static void test_motion_calc(void) {
    CHECK(fabsf(mm_per_count_from(60, 25, 700, 15) - 0.5f) < 1e-6f);
    CHECK(mm_per_count_from(60, 50, 700, 15) == 0.0f);
    float mpc = 0.4f, width = 130.0f;
    float per_deg = 3.14159265f * width / 360.0f / mpc;
    run_tracker_t t;
    run_tracker_init(&t);
    for (int i = 0; i < (int)(400 * per_deg); i++) {
        float heading = fmodf((float)i / per_deg, 360.0f);
        int black = fminf(fabsf(heading - 4.6f), fabsf(heading - 184.6f)) < 1.5f;
        run_tracker_add(&t, (float)i, black, 3);
    }
    CHECK(t.found == 2);
    CHECK(fabsf(track_width_from(t.mids[1] - t.mids[0], mpc) - width) < 1.0f);
}

/* ------------------------------------------------------------------ line logic */
static void test_line(void) {
    line_calib_t c;
    line_calib_begin(&c);
    uint16_t white[3] = {200, 200, 200}, black[3] = {3800, 3800, 3800};
    line_calib_feed(&c, white);
    line_calib_feed(&c, black);
    CHECK(line_calib_finish(&c) && c.outer_ok);
    line_logic_t l;
    line_logic_init(&l, &c, 0);
    float e;
    uint16_t centred[3] = {200, 200, 200};
    line_status_t s = line_logic_update(&l, centred, 10, 0, &e);
    CHECK(!s.f.lost && e == 0.0f);                       /* line between the sensors */
    uint16_t under_mid[3] = {200, 3800, 200};
    s = line_logic_update(&l, under_mid, 20, 1, &e);
    CHECK(e > 0.5f && s.f.error > 7);                    /* line to the left -> + */
    uint16_t under_edge[3] = {3800, 200, 200};
    s = line_logic_update(&l, under_edge, 30, 2, &e);
    CHECK(e < -0.5f && s.f.error < -7 && !s.f.last_side); /* right -> - */
    s = line_logic_update(&l, centred, 40, 3, &e);
    CHECK(!s.f.lost);
    s = line_logic_update(&l, centred, 800, 4, &e);      /* blind > 700 ms */
    CHECK(s.f.lost);
    /* crossing: both black -> crossing; junction after 12 mm, once */
    line_logic_reset(&l, 1000);
    uint16_t both[3] = {3800, 3800, 200};
    int junctions = 0;
    for (int i = 0; i < 10; i++) {
        s = line_logic_update(&l, both, 1000 + i * 10u, 100.0f + i * 2, &e);
        CHECK(s.f.crossing);
        junctions += s.f.junction;
    }
    CHECK(junctions == 1);
    /* off track: all dark for 600 ms */
    line_logic_reset(&l, 2000);
    uint16_t dark[3] = {4000, 4000, 4000};
    s = line_logic_update(&l, dark, 2000, 200, &e);
    CHECK(!s.f.off_track);
    s = line_logic_update(&l, dark, 2700, 201, &e);
    CHECK(s.f.off_track);
}

/* ------------------------------------------------------------------ frames + packing */
static void test_frames(void) {
    telemetry_t t = {
        .seq = 200, .state = STATE_FOLLOW, .stop_reason = STOP_OFF_TRACK,
        .pending_nav = NAV_RIGHT, .faults = FAULT_IMU | FAULT_WIFI_LOST,
        .speed_left = -321, .speed_right = 1023, .distance_cm = 54321,
        .line_error = -15, .line_lost = true, .crossing = false, .off_track = true,
        .obstacle_cm = 511, .pitch_half_deg = -100, .barcode_symbol = 35, .hump_peak_mm = 255,
    }, u;
    uint8_t buf[TELEMETRY_FRAME_BYTES];
    frame_pack_telemetry(&t, buf);
    memset(&u, 0, sizeof u);
    CHECK(frame_unpack_telemetry(buf, &u));
    CHECK(u.seq == 200 && u.state == STATE_FOLLOW && u.stop_reason == STOP_OFF_TRACK);
    CHECK(u.pending_nav == NAV_RIGHT && u.faults == (FAULT_IMU | FAULT_WIFI_LOST));
    CHECK(u.speed_left == -321 && u.speed_right == 1023 && u.distance_cm == 54321);
    CHECK(u.line_error == -15 && u.line_lost && !u.crossing && u.off_track);
    CHECK(u.obstacle_cm == 511 && u.pitch_half_deg == -100);
    CHECK(u.barcode_symbol == 35 && u.hump_peak_mm == 255);
    CHECK((buf[TELEMETRY_FRAME_BYTES - 1] & 0x7F) == 0);    /* 7 spare bits stay zero */
    printf("sample telemetry frame: ");                     /* checked by the PC decoder */
    for (int i = 0; i < TELEMETRY_FRAME_BYTES; i++) printf("%02x", buf[i]);
    printf("\n");

    command_t c;
    uint8_t b = frame_pack_command(RCMD_NAV, NAV_LEFT);
    CHECK(frame_unpack_command(&b, 1, &c) && c.f.cmd == RCMD_NAV && c.f.arg == NAV_LEFT);
    b = frame_pack_command(RCMD_NAV, 7);
    CHECK(!frame_unpack_command(&b, 1, &c));                /* invalid nav */
    b = 0;
    CHECK(!frame_unpack_command(&b, 1, &c));
    CHECK(c.raw == (uint8_t)((RCMD_NAV << 5) | NAV_LEFT));  /* bit-field view == shifts */

    /* bit-field records: sign and width */
    motion_cmd_t m = { .raw = 0 };
    m.f.left = -1023; m.f.right = 1023; m.f.mode = MOTION_DUTY;
    CHECK(m.f.left == -1023 && m.f.right == 1023 && m.f.mode == MOTION_DUTY);
    line_status_t ls = { .raw = 0 };
    ls.f.error = -15;
    CHECK(ls.f.error == -15);

    faults_set(FAULT_NO_ECHO | FAULT_IMU);
    faults_clear(FAULT_IMU);
    CHECK(faults_get() == FAULT_NO_ECHO && faults_any(FAULT_NO_ECHO) && !faults_any(FAULT_IMU));
}

int main(void) {
    struct { const char *name; void (*fn)(void); } tests[] = {
        {"code39", test_code39}, {"hump", test_hump}, {"obstacle profile", test_obstacle},
        {"motion calc", test_motion_calc}, {"line logic", test_line}, {"frames + packing", test_frames},
    };
    for (unsigned i = 0; i < sizeof tests / sizeof *tests; i++) {
        int before = failures;
        tests[i].fn();
        printf("%-18s %s\n", tests[i].name, failures == before ? "PASS" : "FAIL");
    }
    printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
