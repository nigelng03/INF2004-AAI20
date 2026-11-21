/** @file host_tests.c
 *
 * @brief PC unit tests for the pure modules (no Pico hardware).
 *
 * Build and run:  sh tests/host/run_host_tests.sh   (needs any gcc)
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "barcode_scan.h"
#include "code39.h"
#include "faults.h"
#include "frame.h"
#include "hump.h"
#include "line_logic.h"
#include "motion_calc.h"
#include "obstacle_profile.h"
#include "pickup.h"
#include "packed.h"

#define TEXT_MAX        8u
#define SCAN_BIN_MM     0.3177f   /* One encoder count.               */
#define SCAN_NARROW_MM  2.9f      /* Track barcodes (photo, 2026-11). */
#define SCAN_LEAD_MM    30.0f
#define SCAN_LINE_MM    18.0f     /* A black track line.              */
#define SCAN_WHITE      1150.0f   /* Recorded white and black levels. */
#define SCAN_BLACK      3300.0f
#define SCAN_NOISE      50u       /* Noise +-25 ADC counts.           */
#define SCAN_GAMMA      0.7f
#define SCAN_ELEMENTS   29u
#define SCAN_FWHM       2.3548f   /* Gaussian FWHM / sigma.           */
#define SQRT2_F         1.4142136f
#define LCG_MUL         1664525u
#define LCG_ADD         1013904223u
#define LCG_SHIFT       16u
#define WIDTH_MAX       64u
#define SYMBOLS_MAX     4u
#define RATIO_X10       15u
#define JITTER_TRIALS   200u
#define US_PER_UNIT     3000.0f
#define DEG2RAD         0.017453292f
#define RAD2DEG         57.29578f
#define PI_F            3.14159265f
#define SCAN_POINTS     32u
#define SCAN_STEP_DEG   5
#define SCAN_LIMIT_DEG  45
#define WALL_CM         45u

/* Test bookkeeping. */
typedef struct
{
    uint32_t checks;
    uint32_t failures;
} host_tally_t;

/* One test group. */
typedef struct
{
    char const * p_name;
    void (*p_run)(void);
} host_test_t;

static host_tally_t g_tally;

static void    host_check(bool b_ok, char const * p_what, uint32_t line);
static int32_t host_decode_text(uint16_t const * p_widths, uint16_t count,
                                char * p_text);
static void    host_test_code39(void);
static void    host_test_track_sheets(void);
static void    host_test_barcode_scan(void);
static uint16_t host_scan_synth(char letter, bool b_reversed,
                                float32_t ratio, float32_t blur_mm,
                                float32_t narrow_mm, uint16_t * p_bins);
static int32_t host_drive_over(float32_t height, float32_t length,
                               packed_hump_result_t * p_last);
static int32_t host_speed_up_blip(float32_t fake_deg, float32_t length);
static void    host_test_hump(void);
static void    host_test_side_ramp(void);
static void    host_test_pickup(void);
static int32_t host_replay_ramp(int16_t const * p_roll, uint32_t count,
                                float32_t level, hump_lift_t * p_lift,
                                packed_hump_result_t * p_last);
static uint8_t host_box_scan(obstacle_profile_point_t * p_points,
                             float32_t distance, float32_t half_width,
                             bool b_wall_left);
static void    host_test_obstacle(void);
static uint8_t host_load_scan(obstacle_profile_point_t * p_points,
                              int16_t const * p_pairs, uint8_t count);
static void    host_test_motion_calc(void);
static void    host_test_line(void);
static void    host_test_frames(void);
static void    host_test_live_frames(void);
static void    host_test_packing(void);

#define CHECK(COND) host_check((COND), #COND, __LINE__)

/*!
 * @brief Run every test group and print a summary.
 *
 * @return 0 if every check passed, 1 otherwise. (The int return type is
 *         fixed by the C standard.)
 */
int
main (void)
{
    static host_test_t const tests[] =
    {
        {"code39", host_test_code39},
        {"track sheets", host_test_track_sheets},
        {"barcode scan", host_test_barcode_scan},
        {"hump", host_test_hump},
        {"side ramp", host_test_side_ramp},
        {"pick-up", host_test_pickup},
        {"obstacle profile", host_test_obstacle},
        {"motion calc", host_test_motion_calc},
        {"line logic", host_test_line},
        {"frames", host_test_frames},
        {"live frames", host_test_live_frames},
        {"packing", host_test_packing}
    };

    for (uint32_t index = 0u; index < (sizeof(tests) / sizeof(tests[0]));
         index++)
    {
        uint32_t before = g_tally.failures;

        tests[index].p_run();
        printf("%-18s %s\n", tests[index].p_name,
               (before == g_tally.failures) ? "PASS" : "FAIL");
    }

    printf("%" PRIu32 " checks, %" PRIu32 " failed\n", g_tally.checks,
           g_tally.failures);

    return ((0u == g_tally.failures) ? 0 : 1);
}

/*!
 * @brief Record one check.
 *
 * @param[in] b_ok    The check's result.
 * @param[in] p_what  The checked expression, as text.
 * @param[in] line    Its line in this file.
 */
static void
host_check (bool b_ok, char const * p_what, uint32_t line)
{
    g_tally.checks++;

    if (!b_ok)
    {
        g_tally.failures++;
        printf("  FAIL %s:%" PRIu32 "  %s\n", __FILE__, line, p_what);
    }
}

/*!
 * @brief Decode widths into text.
 *
 * @param[in]  p_widths  The widths.
 * @param[in]  count     Number of widths.
 * @param[out] p_text    The decoded characters (NUL-terminated).
 *
 * @return The number of characters, or -1.
 */
static int32_t
host_decode_text (uint16_t const * p_widths, uint16_t count, char * p_text)
{
    uint8_t symbols[SYMBOLS_MAX];
    int32_t found = code39_decode(p_widths, count, RATIO_X10, symbols,
                                  SYMBOLS_MAX);

    for (int32_t index = 0; index < found; index++)
    {
        p_text[index] = code39_char(symbols[index]);
    }

    p_text[(found < 0) ? 0 : found] = '\0';

    return (found);
}

/*!
 * @brief Code 39: round trips, reverse reading, jitter, glitches, garbage.
 */
static void
host_test_code39 (void)
{
    static char const * const samples[] = {"L", "R", "Z", "Y", "A1", "XYZ"};
    uint16_t widths[WIDTH_MAX];
    uint16_t reversed[WIDTH_MAX];
    uint16_t glitched[WIDTH_MAX];
    uint16_t one[1] = {18000u};
    uint8_t  out[SYMBOLS_MAX] = {0u};
    char     text[TEXT_MAX];
    bool     b_all_ok = true;
    uint16_t count;
    uint16_t glitched_count;

    for (uint32_t sample = 0u; sample < (sizeof(samples) / sizeof(samples[0]));
         sample++)
    {
        count = code39_encode(samples[sample], widths, WIDTH_MAX);
        CHECK(count > 0u);
        /* Cast: the sample strings are a few characters long. */
        CHECK(host_decode_text(widths, count, text)
              == (int32_t) strlen(samples[sample]));
        CHECK(0 == strcmp(text, samples[sample]));

        for (uint32_t index = 0u; index < count; index++)
        {
            reversed[index] = widths[count - 1u - index];   /* Backwards. */
        }

        CHECK((host_decode_text(reversed, count, text) >= 0)
              && (0 == strcmp(text, samples[sample])));
    }

    /* Speed jitter +-15 %, widths in microseconds. */
    srand(1u);

    for (uint32_t trial = 0u; trial < JITTER_TRIALS; trial++)
    {
        count = code39_encode("Z", widths, WIDTH_MAX);

        for (uint32_t index = 0u; index < count; index++)
        {
            float32_t jitter = 1.0f + ((rand() % 3001) / 10000.0f) - 0.15f;

            /* Cast: at most 3 x 3000 x 1.15 us, far below 65536. */
            widths[index] = (uint16_t) (widths[index] * US_PER_UNIT * jitter);
        }

        if ((1 != host_decode_text(widths, count, text)) || ('Z' != text[0]))
        {
            b_all_ok = false;
        }
    }

    CHECK(b_all_ok);

    /* A noise pulse splitting a bar is merged back. */
    count = code39_encode("R", widths, WIDTH_MAX);

    for (uint32_t index = 0u; index < count; index++)
    {
        /* Cast: 3 x 3000 fits uint16_t. */
        widths[index] = (uint16_t) (widths[index] * US_PER_UNIT);
    }

    memcpy(glitched, widths, 4u * sizeof(uint16_t));
    /* Casts: half a wide bar minus 100 us is positive and fits. */
    glitched[4] = (uint16_t) ((widths[4] / 2u) - 100u);
    glitched[5] = 200u;
    glitched[6] = (uint16_t) ((widths[4] / 2u) - 100u);
    memcpy(&glitched[7], &widths[5], (count - 5u) * sizeof(uint16_t));
    /* Cast: two more elements than count. */
    glitched_count = (uint16_t) (count + 2u);
    CHECK(host_decode_text(glitched, glitched_count, text) < 0);
    glitched_count = code39_merge_glitches(glitched, glitched_count, 800u);
    CHECK((glitched_count == count)
          && (1 == host_decode_text(glitched, glitched_count, text))
          && ('R' == text[0]));

    /* Garbage. */
    CHECK(code39_decode(one, 1u, RATIO_X10, NULL, 0u) < 0);

    for (uint32_t index = 0u; index < 29u; index++)
    {
        widths[index] = 3000u;
    }

    CHECK(code39_decode(widths, 29u, RATIO_X10, out, SYMBOLS_MAX) < 0);
    CHECK((35u == code39_index('Z')) && ('Z' == code39_char(35u))
          && (39u == code39_index('*')));
}

/*!
 * @brief The two real track sheets, measured from photos (2026-11-03):
 * bar/space widths in pixels, top of the sheet first. Both must decode in
 * either reading direction and at another scale.
 */
static void
host_test_track_sheets (void)
{
    static uint16_t const sheet_y[] =
    {
        15u, 17u, 47u, 17u, 49u, 17u, 16u, 51u, 15u, 19u, 16u, 18u, 17u, 18u,
        53u, 19u, 17u, 57u, 58u, 20u, 19u, 21u, 60u, 21u, 61u, 22u, 19u, 64u,
        21u
    };
    static uint16_t const sheet_a[] =
    {
        21u, 26u, 69u, 25u, 72u, 27u, 23u, 77u, 25u, 26u, 76u, 27u, 25u, 79u,
        26u, 27u, 26u, 27u, 81u, 29u, 27u, 29u, 84u, 30u, 84u, 30u, 27u, 89u,
        29u
    };
    uint16_t const count = sizeof(sheet_y) / sizeof(sheet_y[0]);
    uint16_t       widths[WIDTH_MAX];
    char           text[TEXT_MAX];

    CHECK((1 == host_decode_text(sheet_y, count, text)) && ('Y' == text[0]));
    CHECK((1 == host_decode_text(sheet_a, count, text)) && ('A' == text[0]));

    for (uint32_t index = 0u; index < count; index++)
    {
        /* Casts: about 40 x 89 us at most, far below 65536. The car reads
         * the sheet the other way round when it drives in from the top.
         */
        widths[index] = (uint16_t) (sheet_a[count - 1u - index] * 40u);
    }

    CHECK((1 == host_decode_text(widths, count, text)) && ('A' == text[0]));

    for (uint32_t index = 0u; index < count; index++)
    {
        /* Cast: as above. */
        widths[index] = (uint16_t) (sheet_y[count - 1u - index] * 40u);
    }

    CHECK((1 == host_decode_text(widths, count, text)) && ('Y' == text[0]));
}

/* Two real passes of the barcode sensor over the track sheets (pushed by
 * hand, 2026-11-04), every 4th sample of a 4 ms recording. The "A" pass was
 * pushed at a very uneven speed, so in time it does not fit; the decoder
 * must then report nothing rather than a wrong letter. On the car the bins
 * are encoder counts, so speed does not matter.
 */
static uint16_t const g_real_y[] =
{
    1143u, 1171u, 1174u, 1148u, 1170u, 1148u, 1146u, 1163u, 1169u, 1146u, 1151u,
    1157u, 1167u, 1169u, 1156u, 1141u, 1145u, 1162u, 1165u, 1143u, 1156u, 1154u,
    1140u, 1143u, 1161u, 1152u, 1144u, 1140u, 1157u, 1163u, 1149u, 1184u, 1170u,
    1153u, 1178u, 1152u, 1160u, 1162u, 1152u, 1154u, 1157u, 1178u, 1173u, 1132u,
    1181u, 1147u, 1161u, 1189u, 1161u, 1175u, 1160u, 1153u, 1145u, 1157u, 1141u,
    1169u, 1162u, 1162u, 1148u, 1185u, 1164u, 1195u, 1160u, 1197u, 1181u, 1187u,
    1190u, 1210u, 1187u, 1237u, 1238u, 1241u, 1234u, 1279u, 1285u, 1287u, 1317u,
    1342u, 1345u, 1382u, 1379u, 1415u, 1447u, 1468u, 1494u, 1548u, 1563u, 1618u,
    1670u, 1702u, 1757u, 1774u, 1825u, 1872u, 1949u, 2034u, 2077u, 2126u, 2186u,
    2261u, 2313u, 2362u, 2463u, 2528u, 2623u, 2701u, 2813u, 2879u, 2943u, 2970u,
    2985u, 3017u, 3014u, 3020u, 3015u, 2994u, 2950u, 2910u, 2806u, 2697u, 2633u,
    2554u, 2473u, 2430u, 2388u, 2393u, 2378u, 2347u, 2365u, 2390u, 2422u, 2480u,
    2511u, 2568u, 2642u, 2716u, 2793u, 2854u, 2880u, 2922u, 2968u, 2976u, 2990u,
    2972u, 2952u, 2917u, 2863u, 2782u, 2712u, 2598u, 2517u, 2389u, 2302u, 2186u,
    2113u, 2038u, 1950u, 1868u, 1793u, 1678u, 1571u, 1520u, 1469u, 1410u, 1370u,
    1312u, 1259u, 1229u, 1210u, 1201u, 1194u, 1157u, 1180u, 1168u, 1173u, 1181u,
    1190u, 1215u, 1222u, 1254u, 1279u, 1335u, 1339u, 1370u, 1417u, 1457u, 1457u,
    1492u, 1480u, 1485u, 1476u, 1504u, 1494u, 1512u, 1497u, 1514u, 1502u, 1521u,
    1519u, 1535u, 1555u, 1562u, 1560u, 1542u, 1525u, 1529u, 1502u, 1488u, 1487u,
    1462u, 1462u, 1471u, 1501u, 1516u, 1487u, 1516u, 1514u, 1484u, 1474u, 1500u,
    1501u, 1530u, 1544u, 1585u, 1689u, 1783u, 1918u, 2020u, 2200u, 2361u, 2504u,
    2623u, 2740u, 2792u, 2852u, 2868u, 2884u, 2844u, 2805u, 2711u, 2610u, 2447u,
    2303u, 2068u, 1855u, 1635u, 1531u, 1444u, 1410u, 1384u, 1374u, 1371u, 1346u,
    1346u, 1345u, 1325u, 1322u, 1278u, 1262u, 1204u, 1188u, 1142u, 1115u, 1054u,
    1019u, 1003u, 975u, 934u, 926u, 895u, 881u, 893u, 890u, 885u, 866u,
    872u, 867u, 894u, 908u, 905u, 961u, 979u, 1041u, 1096u, 1184u, 1261u,
    1329u, 1421u, 1605u, 1934u, 2231u, 2445u, 2599u, 2741u, 2800u, 2820u, 2821u,
    2780u, 2703u, 2634u, 2545u, 2413u, 2231u, 1992u, 1737u, 1529u, 1416u, 1338u,
    1263u, 1214u, 1198u, 1172u, 1150u, 1179u, 1192u, 1194u, 1207u, 1225u, 1236u,
    1264u, 1248u, 1213u, 1169u, 1151u, 1114u, 1122u, 1124u, 1195u, 1253u, 1313u,
    1410u, 1601u, 1935u, 2209u, 2429u, 2583u, 2693u, 2733u, 2771u, 2777u, 2785u,
    2737u, 2644u, 2576u, 2483u, 2393u, 2279u, 2134u, 1948u, 1811u, 1718u, 1624u,
    1536u, 1412u, 1394u, 1308u, 1248u, 1216u, 1162u, 1093u, 1047u, 1071u, 1130u,
    1182u, 1329u, 1377u, 1656u, 2038u, 2374u, 2547u, 2704u, 2806u, 2796u, 2809u,
    2749u, 2610u, 2451u, 2261u, 1983u, 1646u, 1402u, 1272u, 1170u, 1045u, 1011u,
    982u, 1005u, 1078u, 1131u, 1195u, 1220u, 1185u, 1114u, 1033u, 954u, 860u,
    783u, 700u, 656u, 596u, 563u, 553u, 522u, 519u, 512u, 496u, 502u,
    511u, 535u, 538u, 581u, 627u, 667u, 748u, 840u, 889u, 986u, 1052u,
    1099u, 1157u, 1178u, 1213u, 1199u, 1187u, 1118u, 1064u, 1008u, 941u, 846u,
    770u, 720u, 654u, 603u, 572u, 558u, 579u, 550u, 557u, 550u, 579u,
    588u, 621u, 612u, 646u, 678u, 690u, 734u, 781u, 813u, 876u, 938u,
    997u, 1089u, 1207u, 1332u, 1475u, 1810u
};

static uint16_t const g_real_a[] =
{
    1142u, 1152u, 1151u, 1163u, 1131u, 1159u, 1129u, 1156u, 1155u, 1155u, 1127u,
    1123u, 1126u, 1159u, 1125u, 1159u, 1158u, 1153u, 1135u, 1125u, 1141u, 1127u,
    1155u, 1128u, 1133u, 1154u, 1141u, 1136u, 1125u, 1151u, 1124u, 1136u, 1160u,
    1128u, 1159u, 1151u, 1139u, 1125u, 1126u, 1130u, 1156u, 1142u, 1139u, 1140u,
    1157u, 1131u, 1157u, 1147u, 1160u, 1162u, 1140u, 1148u, 1150u, 1165u, 1165u,
    1169u, 1170u, 1169u, 1170u, 1170u, 1155u, 1174u, 1150u, 1165u, 1176u, 1150u,
    1180u, 1169u, 1159u, 1159u, 1181u, 1177u, 1187u, 1211u, 1215u, 1217u, 1208u,
    1206u, 1240u, 1220u, 1226u, 1235u, 1242u, 1255u, 1264u, 1300u, 1287u, 1322u,
    1338u, 1360u, 1374u, 1371u, 1413u, 1434u, 1484u, 1537u, 1579u, 1633u, 1717u,
    1773u, 1823u, 1880u, 1922u, 1976u, 2000u, 2026u, 2002u, 1997u, 1957u, 1952u,
    1913u, 1906u, 1910u, 1886u, 1878u, 1904u, 1931u, 1961u, 2013u, 2056u, 2076u,
    2127u, 2180u, 2240u, 2283u, 2367u, 2418u, 2475u, 2599u, 2695u, 2775u, 2880u,
    2965u, 3045u, 3127u, 3189u, 3238u, 3260u, 3289u, 3338u, 3346u, 3380u, 3384u,
    3409u, 3388u, 3405u, 3388u, 3410u, 3377u, 3375u, 3363u, 3363u, 3361u, 3325u,
    3283u, 3241u, 3190u, 3137u, 3061u, 2980u, 2872u, 2782u, 2632u, 2506u, 2371u,
    2244u, 2131u, 2062u, 1966u, 1939u, 1922u, 1940u, 1961u, 2013u, 2090u, 2134u,
    2216u, 2278u, 2366u, 2454u, 2557u, 2693u, 2824u, 2964u, 3029u, 3138u, 3214u,
    3285u, 3348u, 3381u, 3407u, 3399u, 3375u, 3333u, 3313u, 3270u, 3180u, 3078u,
    2955u, 2852u, 2679u, 2499u, 2305u, 2083u, 1977u, 1834u, 1704u, 1589u, 1547u,
    1557u, 1584u, 1623u, 1709u, 1780u, 1797u, 1710u, 1579u, 1462u, 1373u, 1342u,
    1280u, 1195u, 1171u, 1115u, 1093u, 1050u, 1022u, 1015u, 1004u, 1009u, 971u,
    992u, 976u, 968u, 981u, 1007u, 1010u, 1023u, 1064u, 1108u, 1183u, 1259u,
    1302u, 1363u, 1456u, 1505u, 1552u, 1522u, 1421u, 1369u, 1326u, 1271u, 1260u,
    1241u, 1257u, 1312u, 1378u, 1483u, 1773u, 2088u, 2422u, 2661u, 2844u, 3015u,
    3090u, 3154u, 3160u, 3162u, 3138u, 3097u, 2980u, 2831u, 2643u, 2329u, 1934u,
    1461u, 1291u, 1158u, 1055u, 1016u, 1024u, 1081u, 1156u, 1228u, 1349u, 1412u,
    1518u, 1511u, 1401u, 1278u, 1175u, 1069u, 1004u, 900u, 805u, 784u, 729u,
    719u, 690u, 715u, 722u, 726u, 720u, 767u, 788u, 783u, 802u, 864u,
    938u, 1029u, 1093u, 1217u, 1303u, 1442u, 1509u, 1469u, 1420u, 1299u, 1227u,
    1192u, 1210u, 1250u, 1321u, 1452u, 1535u, 1577u, 1530u, 1399u, 1337u, 1275u,
    1260u, 1255u, 1255u, 1350u, 1432u, 1579u, 1940u, 2353u, 2689u, 2901u, 3071u,
    3177u, 3252u, 3290u, 3289u, 3260u, 3192u, 3081u, 2915u, 2768u, 2481u, 2131u,
    1710u, 1423u, 1353u, 1290u, 1265u, 1297u, 1315u, 1399u, 1467u, 1515u, 1603u,
    1610u, 1581u, 1499u, 1406u, 1356u, 1288u, 1283u, 1264u, 1319u, 1388u, 1510u,
    1675u, 1990u, 2337u, 2562u, 2799u, 2971u, 3078u, 3138u, 3205u, 3267u, 3291u,
    3305u, 3285u, 3275u, 3239u, 3232u, 3167u, 3072u, 3005u, 2837u, 2710u, 2556u,
    2319u, 2016u, 1635u, 1479u, 1403u, 1325u, 1262u, 1221u, 1254u, 1311u, 1403u,
    1505u, 1800u, 2079u, 2375u, 2632u, 2854u, 3023u, 3121u, 3174u, 3206u, 3228u,
    3193u, 3160u, 3095u, 3021u, 2942u, 2809u, 2728u, 2584u, 2456u, 2262u, 2033u,
    1855u, 1661u, 1490u, 1414u, 1337u, 1294u, 1243u, 1222u, 1270u, 1334u, 1413u,
    1480u, 1532u, 1539u, 1437u, 1352u, 1298u, 1221u, 1134u, 1058u, 1095u, 1037u,
    1014u, 985u, 959u, 946u, 903u, 919u, 895u, 913u, 906u, 918u, 930u,
    929u, 965u, 989u, 1071u, 1150u, 1231u, 1308u, 1393u, 1498u, 1549u, 1489u,
    1366u, 1274u, 1226u, 1168u, 1096u, 1019u, 965u, 944u, 891u, 904u, 887u,
    915u, 915u, 951u, 996u, 1032u, 1100u, 1139u, 1181u, 1257u, 1362u, 1451u,
    1558u, 1780u
};

/* The car's own capture of the "Y" sheet in a barcode test drive
 * (2026-11-04): one reading per wheel-encoder count. The car read 'Y'.
 */
static uint16_t const g_drive_y[] =
{
    763u, 759u, 763u, 761u, 761u, 788u, 773u, 775u, 772u, 738u, 756u,
    759u, 781u, 756u, 756u, 759u, 742u, 754u, 776u, 729u, 757u, 733u,
    772u, 774u, 766u, 775u, 760u, 746u, 742u, 758u, 778u, 766u, 748u,
    751u, 769u, 770u, 743u, 764u, 766u, 745u, 758u, 743u, 744u, 744u,
    741u, 771u, 758u, 739u, 743u, 736u, 759u, 769u, 762u, 729u, 757u,
    756u, 745u, 760u, 771u, 759u, 733u, 742u, 751u, 738u, 760u, 779u,
    759u, 766u, 781u, 733u, 776u, 763u, 737u, 768u, 750u, 757u, 767u,
    756u, 775u, 766u, 742u, 769u, 765u, 772u, 757u, 769u, 760u, 780u,
    780u, 810u, 805u, 826u, 797u, 825u, 851u, 849u, 856u, 898u, 878u,
    875u, 934u, 933u, 970u, 963u, 1032u, 1026u, 1089u, 1154u, 1146u, 1188u,
    1215u, 1259u, 1248u, 1261u, 1294u, 1310u, 1306u, 1309u, 1288u, 1313u, 1284u,
    1311u, 1317u, 1305u, 1361u, 1391u, 1465u, 1506u, 1559u, 1650u, 1811u, 1906u,
    2061u, 2234u, 2361u, 2472u, 2609u, 2610u, 2717u, 2738u, 2745u, 2775u, 2802u,
    2787u, 2743u, 2704u, 2643u, 2554u, 2398u, 2302u, 2134u, 1926u, 1749u, 1585u,
    1473u, 1389u, 1348u, 1334u, 1338u, 1299u, 1350u, 1318u, 1345u, 1380u, 1426u,
    1497u, 1594u, 1692u, 1853u, 2031u, 2192u, 2334u, 2448u, 2518u, 2599u, 2656u,
    2681u, 2709u, 2710u, 2702u, 2729u, 2661u, 2645u, 2544u, 2471u, 2392u, 2232u,
    2038u, 1751u, 1534u, 1444u, 1350u, 1353u, 1290u, 1263u, 1234u, 1202u, 1217u,
    1181u, 1204u, 1195u, 1238u, 1236u, 1214u, 1238u, 1222u, 1232u, 1188u, 1129u,
    1127u, 1098u, 1058u, 1012u, 953u, 929u, 915u, 851u, 828u, 809u, 803u,
    734u, 768u, 725u, 707u, 736u, 727u, 714u, 730u, 740u, 756u, 784u,
    806u, 850u, 861u, 884u, 947u, 987u, 1033u, 1065u, 1082u, 1131u, 1196u,
    1181u, 1198u, 1250u, 1244u, 1229u, 1214u, 1219u, 1188u, 1155u, 1174u, 1148u,
    1130u, 1179u, 1181u, 1188u, 1213u, 1227u, 1231u, 1262u, 1271u, 1252u, 1271u,
    1228u, 1240u, 1201u, 1213u, 1175u, 1166u, 1175u, 1181u, 1142u, 1128u, 1161u,
    1202u, 1199u, 1215u, 1225u, 1252u, 1275u, 1278u, 1263u, 1253u, 1252u, 1212u,
    1224u, 1227u, 1187u, 1191u, 1193u, 1223u, 1235u, 1242u, 1305u, 1337u, 1377u,
    1480u, 1530u, 1643u, 1793u, 2062u, 2157u, 2334u, 2416u, 2522u, 2604u, 2657u,
    2669u, 2732u, 2721u, 2755u, 2699u, 2657u, 2601u, 2519u, 2429u, 2296u, 2096u,
    1902u, 1735u, 1608u, 1475u, 1390u, 1357u, 1297u, 1266u, 1261u, 1267u, 1218u,
    1252u, 1242u, 1259u, 1264u, 1251u, 1274u, 1229u, 1235u, 1217u, 1233u, 1194u,
    1169u, 1162u, 1144u, 1074u, 1056u, 996u, 954u, 949u, 892u, 897u, 890u,
    857u, 837u, 810u, 825u, 817u, 840u, 847u, 821u, 856u, 873u, 897u,
    936u, 976u, 1023u, 1066u, 1102u, 1144u, 1184u, 1248u, 1291u, 1386u, 1491u,
    1669u, 1858u, 2066u, 2253u, 2342u, 2477u, 2559u, 2618u, 2662u, 2718u, 2745u,
    2730u, 2736u, 2691u, 2666u, 2625u, 2539u, 2459u, 2344u, 2166u, 1994u, 1846u,
    1711u, 1575u, 1465u, 1435u, 1391u, 1354u, 1345u, 1302u, 1297u, 1328u, 1299u,
    1318u, 1308u, 1317u, 1348u, 1340u, 1342u, 1318u, 1345u, 1302u, 1294u, 1298u,
    1308u, 1311u, 1298u, 1323u, 1349u, 1356u, 1364u, 1418u, 1441u, 1509u, 1589u,
    1729u, 1904u, 2032u, 2170u, 2293u, 2425u, 2583u, 2646u, 2703u, 2752u, 2760u,
    2766u, 2794u, 2763u, 2734u, 2659u, 2601u, 2557u, 2452u, 2332u, 2179u, 2045u,
    1889u, 1731u, 1612u, 1494u, 1449u, 1429u, 1402u, 1416u, 1391u, 1426u, 1394u,
    1426u, 1491u, 1535u, 1582u, 1675u, 1788u, 1924u, 2069u, 2225u, 2373u, 2473u,
    2590u, 2637u, 2668u, 2747u, 2762u, 2809u, 2809u, 2813u, 2773u, 2716u, 2658u,
    2570u, 2458u, 2340u, 2236u, 2056u, 1855u, 1685u, 1562u, 1501u, 1447u, 1406u,
    1405u, 1358u, 1357u, 1371u, 1355u, 1341u, 1335u, 1348u, 1312u, 1322u, 1326u,
    1302u, 1266u, 1263u, 1249u, 1233u, 1182u, 1153u, 1130u, 1074u, 1041u, 1014u,
    976u, 975u, 931u, 926u, 928u, 922u, 903u, 885u, 880u, 887u, 879u,
    902u, 902u, 941u, 949u, 962u, 978u, 1004u, 1064u, 1073u, 1145u, 1163u,
    1158u, 1213u, 1194u, 1224u, 1229u, 1214u, 1174u, 1166u, 1112u, 1088u, 1070u,
    1052u, 1029u, 997u, 961u, 932u, 872u, 887u, 838u, 846u, 793u, 799u,
    773u, 766u, 763u, 774u, 743u, 749u, 749u, 766u, 730u, 755u, 751u,
    756u, 785u, 793u, 821u, 803u, 829u, 847u, 832u, 843u, 877u, 891u,
    877u, 883u, 907u, 906u, 909u, 913u, 917u, 910u, 937u, 914u, 934u,
    961u, 966u, 942u, 982u, 961u, 983u, 987u, 980u, 981u, 964u, 998u,
    996u, 969u, 991u, 1001u, 977u, 975u, 977u, 1013u, 1014u, 1017u, 1012u,
    989u, 986u, 1005u, 1002u, 1002u, 1005u, 1003u, 993u, 986u, 1028u, 1012u,
    1032u, 1009u, 1026u, 1008u, 995u, 1018u, 992u, 986u, 992u, 1028u, 985u,
    1019u, 1005u, 992u, 1017u, 995u, 1012u, 998u, 995u, 981u, 1000u, 993u,
    985u, 984u, 967u, 989u, 992u, 1008u, 981u, 989u, 984u, 1002u, 972u,
    991u, 974u, 957u, 966u, 940u, 947u, 986u, 955u, 947u, 936u, 923u,
    915u, 933u, 949u, 924u, 932u, 928u, 899u, 918u, 901u, 905u, 882u,
    870u, 862u, 863u
};

/* A GP20 run over the track's "F" barcode at 80 mm/s (2026-11-10, sent
 * over WiFi): the thin bars read nearly as dark as the thick ones, so only
 * the bar-position fallback decodes it.
 */
static uint16_t const g_track_f[] =
{
    431u, 421u, 444u, 448u, 415u, 425u, 442u, 402u, 436u, 425u, 410u,
    415u, 409u, 428u, 398u, 401u, 400u, 406u, 446u, 443u, 451u, 445u,
    424u, 453u, 424u, 412u, 435u, 440u, 441u, 450u, 455u, 435u, 456u,
    424u, 449u, 461u, 428u, 464u, 458u, 432u, 457u, 462u, 442u, 445u,
    464u, 420u, 483u, 491u, 518u, 523u, 530u, 501u, 507u, 488u, 478u,
    498u, 460u, 469u, 475u, 451u, 480u, 458u, 451u, 428u, 434u, 472u,
    434u, 454u, 418u, 454u, 444u, 465u, 414u, 458u, 430u, 436u, 443u,
    431u, 429u, 459u, 456u, 463u, 442u, 456u, 466u, 419u, 455u, 463u,
    449u, 478u, 491u, 520u, 512u, 538u, 536u, 537u, 547u, 590u, 621u,
    617u, 664u, 724u, 771u, 808u, 793u, 828u, 798u, 834u, 798u, 806u,
    765u, 795u, 761u, 772u, 768u, 773u, 761u, 797u, 808u, 803u, 828u,
    830u, 828u, 819u, 849u, 853u, 854u, 811u, 896u, 668u, 634u, 577u,
    529u, 924u, 1829u, 2641u, 2248u, 2136u, 2190u, 2334u, 2500u, 2559u, 2585u,
    2628u, 2658u, 2724u, 2803u, 2866u, 3008u, 3161u, 3233u, 3308u, 3377u, 3433u,
    3553u, 3656u, 3740u, 3764u, 3790u, 3752u, 3662u, 3564u, 3455u, 3492u, 3602u,
    3632u, 3642u, 3635u, 3487u, 3435u, 3218u, 2872u, 2044u, 1011u, 889u, 719u,
    645u, 628u, 540u, 520u, 494u, 511u, 487u, 455u, 475u, 448u, 431u,
    453u, 436u, 440u, 439u, 419u, 414u, 445u, 424u, 430u, 451u, 451u,
    437u, 440u, 443u, 418u, 439u, 457u, 453u, 476u, 471u, 442u, 469u,
    494u, 469u, 502u, 524u, 546u, 600u, 634u, 696u, 778u, 856u, 959u,
    1071u, 1192u, 1300u, 1425u, 1644u, 1917u, 2135u, 2285u, 2296u, 2306u, 2275u,
    2277u, 2139u, 1878u, 1598u, 1463u, 1349u, 1219u, 1104u, 977u, 932u, 869u,
    825u, 773u, 757u, 780u, 810u, 771u, 791u, 835u, 823u, 922u, 963u,
    1014u, 1085u, 1158u, 1265u, 1420u, 1620u, 1964u, 2222u, 2381u, 2538u, 2751u,
    2908u, 2977u, 3047u, 3091u, 3184u, 3213u, 3201u, 3181u, 3217u, 3229u, 3267u,
    3232u, 3238u, 3271u, 3337u, 3360u, 3325u, 3289u, 3279u, 3320u, 3337u, 3309u,
    3287u, 3321u, 3360u, 3366u, 3377u, 3400u, 3425u, 3456u, 3480u, 3488u, 3518u,
    3524u, 3495u, 3535u, 3554u, 3542u, 3493u, 3284u, 3052u, 3003u, 2958u, 2733u,
    2535u, 2420u, 2412u, 2396u, 2250u, 2014u, 1913u, 2082u, 2210u, 1874u, 1701u,
    1902u, 2228u, 2347u, 2256u, 2155u, 2274u, 2603u, 2753u, 2791u, 2888u, 3047u,
    3242u, 3292u, 3377u, 3524u, 3671u, 3762u, 3838u, 3862u, 3886u, 3951u, 3954u,
    3970u, 4013u, 3999u, 4008u, 4012u, 4008u, 4004u, 4011u, 4018u, 4012u, 4023u,
    3995u, 4041u, 4007u, 4007u, 4001u, 4006u, 4044u, 4012u, 4012u, 4035u, 4001u,
    4015u, 4023u, 4030u, 3986u, 4011u, 4013u, 3982u, 3976u, 3976u, 4003u, 3965u,
    3978u, 3968u, 3933u, 3903u, 3792u, 3713u, 3696u, 3683u, 3675u, 3650u, 3662u,
    3661u, 3649u, 3614u, 3535u, 3541u, 3475u, 3390u, 3301u, 3282u, 3253u, 3238u,
    3288u, 3355u, 3418u, 3441u, 3477u, 3470u, 3475u, 3511u, 3553u, 3584u, 3594u,
    3614u, 3704u, 3783u, 3841u, 3880u, 3901u, 3911u, 3867u, 3826u, 3760u, 3714u,
    3715u, 3686u, 3685u, 3529u, 2981u, 2225u, 1423u, 1153u, 1041u, 1028u, 1010u,
    932u, 896u, 926u, 998u, 1017u, 990u, 1022u, 1095u, 1174u, 1270u, 1312u,
    1483u, 1867u, 2296u, 2506u, 2646u, 2838u, 2991u, 3084u, 3102u, 2966u, 2791u,
    2650u, 2618u, 2503u, 2338u, 2092u, 1874u, 1684u, 1551u, 1384u, 1280u, 1240u,
    1207u, 1172u, 1136u, 1104u, 1094u, 1083u, 1142u, 1259u, 1342u, 1365u, 1385u,
    1484u, 1750u, 2064u, 2231u, 2357u, 2483u, 2755u, 2931u, 3158u, 3293u, 3449u,
    3630u, 3694u, 3778u, 3732u, 3759u, 3822u, 3914u, 3889u, 3870u, 3886u, 3954u,
    3981u, 3983u, 3978u, 3986u, 4017u, 4027u, 4018u, 4017u, 4034u, 4043u, 4047u,
    4049u, 4062u, 4045u, 4024u, 4018u, 4048u, 4049u, 4037u, 4042u, 4035u, 4040u,
    4049u, 4043u, 4029u, 4013u, 4029u, 4023u, 3974u, 3929u, 3837u, 3757u, 3768u,
    3753u, 3743u, 3728u, 3698u, 3682u, 3669u, 3626u, 3568u, 3511u, 3372u, 3275u,
    3198u, 3172u, 3208u, 3254u, 3352u, 3420u, 3437u, 3445u, 3478u, 3497u, 3524u,
    3526u, 3522u, 3569u, 3571u, 3620u, 3692u, 3776u, 3828u, 3896u, 3898u, 3940u,
    3965u, 3993u, 4008u, 4008u, 4005u, 4010u, 4019u, 4022u, 4027u, 4012u, 4037u,
    4021u, 4015u, 4038u, 4043u, 4058u, 4036u, 4030u, 4061u, 4050u, 4066u, 4050u,
    4058u, 4049u, 4048u, 4053u, 4061u, 4042u, 4043u, 4043u, 4040u, 4038u, 4033u,
    4046u, 4030u, 4036u, 4021u, 3979u, 3993u, 3922u, 3857u, 3783u, 3764u, 3735u,
    3731u, 3737u, 3723u, 3702u, 3667u, 3642u, 3647u, 3576u, 3483u, 3396u, 3316u,
    3242u, 3219u, 3181u, 3150u, 3165u, 3133u, 3110u, 3099u, 3084u, 3031u, 3018u,
    2951u, 2899u, 2865u, 2804u, 2767u, 2762u, 2724u, 2704u, 2695u, 2677u, 2638u,
    2644u, 2647u, 2603u, 2607u, 2610u, 2611u, 2607u, 2603u, 2592u, 2605u, 2569u,
    2589u, 2587u, 2570u, 2607u, 2666u, 2728u, 2830u, 2932u, 3042u, 3081u, 3140u,
    3250u, 3287u, 3357u, 3434u, 3479u, 3525u, 3584u, 3643u, 3745u, 3838u, 3856u,
    3874u, 3889u, 3853u, 3775u, 3717u, 3678u, 3670u, 3661u, 3638u, 3585u, 3573u,
    3541u, 3568u, 3513u, 3450u, 3360u, 3303u, 3262u, 3282u, 3281u, 3352u, 3415u,
    3479u, 3509u, 3514u, 3542u, 3538u, 3563u, 3564u, 3585u, 3586u, 3627u, 3693u,
    3782u, 3861u, 3878u, 3898u, 3893u, 3850u, 3777u, 3686u, 3699u, 3678u, 3638u,
    3584u, 3529u, 3498u, 3421u, 3405u, 3379u, 3314u, 3241u, 3164u, 3102u, 3116u,
    3112u, 3158u, 3249u, 3348u, 3409u, 3432u, 3460u, 3474u, 3512u, 3517u, 3553u,
    3566u, 3587u, 3644u, 3680u, 3784u, 3840u, 3875u, 3883u, 3903u, 3881u, 3833u,
    3753u, 3707u, 3692u, 3672u, 3649u, 3603u, 3603u, 3565u, 3510u, 3474u, 3391u,
    3270u, 3181u, 3122u, 3110u, 3064u, 3090u, 3091u, 3088u, 3109u, 3098u, 3124u,
    3133u, 3133u, 3109u, 3130u, 3131u, 3147u, 3133u, 3134u, 3135u, 3125u, 3127u,
    3128u, 3140u, 3134u, 3168u, 3123u, 3165u, 3171u, 3151u, 3157u, 3148u, 3136u,
    3160u, 3149u, 3135u, 3154u, 3176u, 3176u, 3176u, 3213u, 3243u, 3347u, 3416u,
    3465u, 3473u, 3472u, 3490u, 3513u, 3529u, 3556u, 3561u, 3606u, 3685u, 3811u,
    3866u, 3913u, 3921u, 3921u, 3892u, 3834u, 3759u, 3735u, 3691u, 3680u, 3622u,
    3591u, 3528u, 3485u, 3427u, 3342u, 3293u, 3200u, 3132u, 3108u, 3100u, 3150u,
    3258u, 3359u, 3428u, 3463u, 3495u, 3525u, 3547u, 3583u, 3615u, 3637u, 3673u,
    3768u, 3834u, 3879u, 3959u, 3970u, 3998u, 4010u, 4040u, 4032u, 4054u, 4062u,
    4053u, 4053u, 4050u, 4040u, 4045u, 4045u, 4050u, 4032u, 4063u, 4042u, 4051u,
    4051u, 4061u, 4052u, 4064u, 4029u, 4033u, 4039u, 4052u, 4051u, 4059u, 4024u,
    4062u, 4055u, 4061u, 4049u, 4014u, 4041u, 4011u, 3998u, 3971u, 3950u, 3886u,
    3825u, 3764u, 3728u, 3700u, 3661u, 3639u, 3591u, 3551u, 3490u, 3463u, 3383u,
    3274u, 3177u, 3106u, 3046u, 3057u, 3061u, 3131u, 3237u, 3278u, 3304u, 3364u,
    3399u, 3450u, 3510u, 3523u, 3550u, 3591u, 3682u, 3761u, 3865u, 3904u, 3963u,
    3982u, 4012u, 4009u, 4044u, 4046u, 4024u, 4038u, 4025u, 4014u, 4025u, 4006u,
    4021u, 4018u, 4027u, 4030u, 4021u, 4027u, 4028u, 4036u, 4043u, 4035u, 4036u,
    4018u, 4019u, 4002u, 4016u, 4007u, 4025u, 4008u, 4026u, 4028u, 3998u, 4003u,
    4014u, 4012u, 3999u, 3988u, 3960u, 3904u, 3847u, 3757u, 3712u, 3710u, 3663u,
    3642u, 3602u, 3559u, 3509u, 3462u, 3438u, 3352u, 3217u, 3146u, 3084u, 3021u,
    3032u, 3085u, 3154u, 3237u, 3314u, 3346u, 3366u, 3399u, 3446u, 3493u, 3533u,
    3555u, 3580u, 3644u, 3714u, 3810u, 3862u, 3922u, 3940u, 3902u, 3855u, 3784u,
    3748u, 3738u, 3704u, 3636u, 3573u, 3530u, 3458u, 3412u, 3316u, 3204u, 3128u,
    3005u, 2915u, 2834u, 2801u, 2806u, 2844u, 2839u, 2850u, 2857u, 2885u, 2887u,
    2913u
};

/* A straight test drive (GP20 + GP21) over the track's large "A" sheet
 * (2026-11-17): a dark mark before the sheet and a thin bar read as two
 * peaks; only the grouped, one-peak-skipping fallback decodes it.
 */
static uint16_t const g_track_a[] =
{
    434u, 439u, 454u, 437u, 412u, 434u, 475u, 490u, 549u, 608u, 634u,
    612u, 593u, 546u, 511u, 477u, 437u, 428u, 449u, 438u, 428u, 471u,
    519u, 567u, 584u, 634u, 603u, 574u, 554u, 550u, 529u, 493u, 451u,
    417u, 413u, 397u, 427u, 469u, 467u, 492u, 515u, 515u, 501u, 457u,
    459u, 441u, 427u, 429u, 474u, 497u, 584u, 687u, 842u, 1035u, 1395u,
    1882u, 2346u, 2674u, 2810u, 2859u, 2860u, 2844u, 2771u, 2756u, 2774u, 2769u,
    2785u, 2814u, 2854u, 2899u, 2915u, 2905u, 2934u, 2912u, 2969u, 3007u, 2471u,
    1545u, 1696u, 2550u, 2972u, 2977u, 2985u, 2966u, 2984u, 2998u, 3009u, 3021u,
    3042u, 3014u, 3043u, 2957u, 2299u, 1957u, 1535u, 1471u, 1586u, 2182u, 2860u,
    2878u, 2852u, 2785u, 2777u, 2723u, 2704u, 2685u, 2642u, 2573u, 2476u, 2409u,
    2383u, 2357u, 2442u, 2448u, 2478u, 2490u, 2552u, 2527u, 2501u, 2514u, 2486u,
    2494u, 2462u, 2397u, 2252u, 2064u, 1776u, 1466u, 1356u, 1235u, 1245u, 1207u,
    1257u, 1269u, 1322u, 1414u, 1410u, 1467u, 1437u, 1441u, 1432u, 1372u, 1311u,
    1242u, 1213u, 1151u, 1103u, 1071u, 1038u, 979u, 940u, 928u, 939u, 963u,
    988u, 1004u, 1043u, 1033u, 1049u, 1049u, 1050u, 1045u, 1017u, 1022u, 1002u,
    1014u, 949u, 930u, 942u, 946u, 972u, 986u, 1007u, 1043u, 1123u, 1098u,
    1139u, 1079u, 1030u, 981u, 880u, 830u, 865u, 841u, 850u, 860u, 885u,
    925u, 946u, 967u, 979u, 992u, 989u, 955u, 934u, 962u, 960u, 958u,
    955u, 971u, 989u, 1000u, 995u, 989u, 985u, 984u, 1009u, 995u, 1031u,
    998u, 986u, 1002u, 994u, 986u, 941u, 936u, 923u, 925u, 908u, 897u,
    840u, 825u, 809u, 756u, 754u, 755u, 749u, 720u, 748u, 778u, 764u,
    762u, 759u, 773u, 830u, 799u, 843u, 859u, 873u, 910u, 944u, 979u,
    980u, 1000u, 976u, 978u, 945u, 885u, 885u, 847u, 835u, 836u, 843u,
    865u, 850u, 822u, 796u, 803u, 801u, 790u, 771u, 736u, 690u, 688u,
    651u, 625u, 599u, 580u, 564u, 559u, 576u, 573u, 605u, 617u, 626u,
    633u, 695u, 697u, 732u, 791u, 776u, 757u, 757u, 700u, 691u, 678u,
    624u, 609u, 582u, 585u, 580u, 585u, 602u, 614u, 611u, 635u, 680u,
    670u, 632u, 637u, 670u, 685u, 678u, 706u, 743u, 747u, 817u, 879u,
    953u, 1048u, 1147u, 1246u, 1381u, 1476u, 1610u, 1767u, 1886u, 1959u, 1939u,
    1858u, 1649u, 1488u, 1337u, 1271u, 1204u, 1095u, 1009u, 960u, 961u, 950u,
    884u, 912u, 865u, 906u, 922u, 998u, 1046u, 1123u, 1197u, 1275u, 1412u,
    1642u, 1935u, 2228u, 2515u, 2673u, 2845u, 2974u, 2999u, 3025u, 3070u, 3040u,
    3081u, 3070u, 3044u, 3056u, 3069u, 3058u, 3019u, 3037u, 2969u, 2953u, 2937u,
    2947u, 2941u, 2971u, 2955u, 2945u, 2829u, 2769u, 2634u, 2524u, 2341u, 2071u,
    1784u, 1497u, 1322u, 1202u, 1113u, 1069u, 1006u, 905u, 838u, 779u, 726u,
    697u, 701u, 771u, 822u, 889u, 925u, 1021u, 1091u, 1200u, 1282u, 1444u,
    1649u, 1925u, 2201u, 2359u, 2518u, 2635u, 2747u, 2788u, 2862u, 2895u, 2928u,
    2920u, 2967u, 2981u, 3020u, 3029u, 3018u, 3059u, 3070u, 3022u, 3077u, 3057u,
    3039u, 3020u, 2987u, 2916u, 2849u, 2778u, 2688u, 2471u, 2271u, 1863u, 1535u,
    1377u, 1231u, 1155u, 1080u, 1014u, 906u, 874u, 826u, 809u, 791u, 776u,
    786u, 834u, 866u, 940u, 1067u, 1152u, 1225u, 1315u, 1455u, 1535u, 1717u,
    1775u, 1733u, 1626u, 1477u, 1341u, 1247u, 1152u, 1080u, 977u, 861u, 788u,
    739u, 606u, 552u, 488u, 479u, 459u, 422u, 430u, 438u, 441u, 429u,
    446u, 442u, 436u, 443u, 463u, 490u, 501u, 512u, 532u, 541u, 543u,
    518u, 528u, 563u, 590u, 655u, 645u, 702u, 777u, 845u, 900u, 975u,
    1050u, 1114u, 1192u, 1259u, 1384u, 1502u, 1712u, 1817u, 1926u, 1983u, 1954u,
    1832u, 1657u, 1482u, 1359u, 1294u, 1236u, 1117u, 1107u, 976u, 968u, 964u,
    940u, 979u, 994u, 1013u, 1033u, 1134u, 1160u, 1269u, 1358u, 1375u, 1705u,
    2006u, 2282u, 2460u, 2574u, 2754u, 2957u, 3035u, 3086u, 3121u, 3159u, 3192u,
    3234u, 3250u, 3248u, 3248u, 3289u, 3331u, 3315u, 3310u, 3304u, 3292u, 3226u,
    3199u, 3155u, 3150u, 3180u, 3201u, 3144u, 3098u, 3010u, 2864u, 2696u, 2609u,
    2459u, 2281u, 2054u, 1637u, 1465u, 1293u, 1196u, 1106u, 1024u, 1018u, 1024u,
    974u, 983u, 998u, 1020u, 1066u, 1115u, 1213u, 1312u, 1440u, 1789u, 2147u,
    2342u, 2506u, 2548u, 2590u, 2605u, 2532u, 2474u, 2395u, 2254u, 1843u, 1556u,
    1378u, 1287u, 1214u, 1212u, 1198u, 1183u, 1134u, 1117u, 1070u, 1089u, 1082u,
    1027u, 1016u, 1001u, 943u, 869u, 798u, 698u, 666u, 655u, 657u, 676u,
    703u, 750u, 797u, 821u, 876u, 892u, 965u, 980u, 1011u, 1028u, 1123u,
    1182u, 1219u, 1230u, 1253u, 1277u, 1344u, 1419u, 1522u, 1626u, 1726u, 1855u,
    1896u, 1889u, 1873u, 1813u, 1669u, 1548u, 1426u, 1279u, 1186u, 1074u, 1008u,
    991u, 903u, 848u, 852u, 782u, 796u, 801u, 772u, 817u, 863u, 947u,
    1046u, 1116u, 1291u, 1392u, 1535u, 1661u, 1782u, 1867u, 1914u, 1961u, 1924u,
    1832u, 1529u, 1376u, 1261u, 1088u, 985u, 939u, 885u, 818u, 834u, 843u,
    845u, 919u, 987u, 1030u, 1129u, 1170u, 1329u, 1448u, 1622u, 1889u, 2082u,
    2260u, 2401u, 2543u, 2711u, 2840u, 2888u, 2985u, 3022u, 3153u, 3191u, 3242u,
    3234u, 3198u, 3213u, 3200u, 3187u, 3202u, 3241u, 3249u, 3228u, 3232u, 3237u,
    3226u, 3196u, 3233u, 3159u, 3000u, 2881u, 2756u, 2621u, 2381u, 2131u, 1822u,
    1532u, 1308u, 1148u, 1083u, 945u, 867u, 848u, 791u, 756u, 717u, 717u,
    775u, 861u, 916u, 1048u, 1156u, 1156u, 1296u, 1344u, 1444u, 1529u, 1547u,
    1608u, 1522u, 1441u, 1250u, 1157u, 1044u, 961u, 896u, 830u, 763u, 738u,
    677u, 678u, 651u, 661u, 671u, 809u, 997u, 1124u, 1298u, 1421u, 1544u,
    1734u, 1918u, 2075u, 2259u, 2438u, 2664u, 2712u, 2812u, 2884u, 2984u, 2996u,
    3043u, 3018u, 3029u, 3015u, 2986u, 3025u, 3032u, 3022u, 3033u, 3028u, 3062u,
    3056u, 2961u, 2925u, 2870u, 2726u, 2609u, 2504u, 2333u, 2108u, 1953u, 1862u,
    1437u, 1322u, 1174u, 1068u, 992u, 856u, 811u, 766u, 737u, 749u, 762u,
    749u, 797u, 883u, 922u, 1026u, 1088u, 1230u, 1351u, 1434u, 1757u, 2015u,
    2285u, 2432u, 2570u, 2678u, 2753u, 2774u, 2792u, 2848u, 2886u, 2929u, 2950u,
    2971u, 3005u, 3031u, 3006u, 2996u, 3030u, 3001u, 2964u, 3009u, 2962u, 2954u,
    2887u, 2814u, 2741u, 2601u, 2486u, 2349u, 2162u, 2090u, 1729u, 1523u, 1402u,
    1302u, 1227u, 1159u, 977u, 977u, 907u, 886u, 860u, 876u, 874u, 904u,
    1002u, 1060u, 1170u, 1251u, 1383u, 1567u, 1751u, 1933u, 1976u, 2019u, 2062u,
    2081u, 2017u, 2009u, 1936u, 1685u, 1466u, 1319u, 1155u, 1093u, 1031u, 1004u,
    1019u, 1033u, 1053u, 1074u, 1116u, 1172u, 1275u, 1473u, 1663u, 1853u, 1972u,
    1927u, 1796u, 1584u, 1441u, 1137u, 1110u, 1076u, 1024u, 1026u, 1013u, 977u,
    964u, 1013u, 1109u, 1171u, 1284u, 1472u, 1912u, 2353u, 2716u, 2861u, 2980u,
    3008u, 2989u, 2910u, 2831u, 2806u, 2867u, 2909u, 2883u, 2912u, 2904u, 2900u,
    2957u, 2985u, 2987u, 2955u, 2915u, 2874u, 2868u, 2792u, 2662u, 2395u, 2035u,
    1742u, 1448u, 1312u, 1299u
};

/* The same for the "A" sheet (larger print, narrow 4.4 mm). */
static uint16_t const g_drive_a[] =
{
    740u, 730u, 737u, 740u, 754u, 727u, 754u, 747u, 805u, 884u, 923u,
    903u, 877u, 804u, 791u, 703u, 697u, 620u, 643u, 699u, 701u, 700u,
    699u, 674u, 677u, 642u, 636u, 629u, 641u, 655u, 644u, 652u, 643u,
    602u, 612u, 609u, 618u, 604u, 636u, 623u, 580u, 598u, 569u, 602u,
    574u, 587u, 605u, 594u, 562u, 571u, 548u, 569u, 565u, 557u, 575u,
    576u, 588u, 564u, 567u, 573u, 578u, 604u, 599u, 600u, 617u, 627u,
    617u, 620u, 621u, 627u, 602u, 630u, 631u, 624u, 626u, 650u, 641u,
    640u, 670u, 644u, 650u, 659u, 685u, 683u, 685u, 713u, 712u, 689u,
    691u, 702u, 701u, 714u, 727u, 733u, 743u, 715u, 750u, 755u, 737u,
    731u, 751u, 767u, 744u, 788u, 792u, 812u, 808u, 822u, 822u, 837u,
    845u, 887u, 906u, 925u, 931u, 969u, 1038u, 1043u, 1109u, 1160u, 1202u,
    1237u, 1299u, 1304u, 1361u, 1399u, 1423u, 1491u, 1525u, 1502u, 1494u, 1456u,
    1427u, 1411u, 1360u, 1378u, 1338u, 1326u, 1270u, 1269u, 1281u, 1274u, 1276u,
    1284u, 1332u, 1350u, 1388u, 1440u, 1513u, 1641u, 1766u, 1911u, 2113u, 2252u,
    2414u, 2566u, 2705u, 2784u, 2910u, 2968u, 3073u, 3125u, 3177u, 3226u, 3244u,
    3269u, 3316u, 3299u, 3304u, 3289u, 3266u, 3270u, 3213u, 3179u, 3129u, 3091u,
    3017u, 2958u, 2915u, 2836u, 2748u, 2610u, 2498u, 2316u, 2147u, 1990u, 1867u,
    1695u, 1564u, 1504u, 1431u, 1414u, 1375u, 1344u, 1349u, 1309u, 1348u, 1364u,
    1387u, 1413u, 1470u, 1515u, 1592u, 1673u, 1842u, 1994u, 2142u, 2278u, 2437u,
    2552u, 2692u, 2797u, 2897u, 3003u, 3083u, 3146u, 3174u, 3175u, 3226u, 3253u,
    3283u, 3316u, 3300u, 3302u, 3285u, 3252u, 3243u, 3220u, 3175u, 3124u, 3080u,
    3014u, 2978u, 2896u, 2811u, 2683u, 2595u, 2477u, 2282u, 2091u, 1928u, 1821u,
    1650u, 1570u, 1503u, 1434u, 1426u, 1385u, 1387u, 1368u, 1344u, 1373u, 1368u,
    1400u, 1433u, 1427u, 1452u, 1515u, 1524u, 1520u, 1564u, 1603u, 1602u, 1603u,
    1595u, 1561u, 1501u, 1444u, 1427u, 1377u, 1317u, 1306u, 1262u, 1273u, 1212u,
    1174u, 1155u, 1155u, 1094u, 1099u, 1068u, 1059u, 1009u, 1001u, 1014u, 997u,
    1005u, 1015u, 1003u, 974u, 1010u, 1011u, 990u, 1007u, 1028u, 1025u, 1020u,
    1013u, 1059u, 1042u, 1078u, 1068u, 1113u, 1120u, 1165u, 1184u, 1214u, 1228u,
    1265u, 1336u, 1374u, 1391u, 1420u, 1480u, 1498u, 1569u, 1622u, 1653u, 1672u,
    1650u, 1621u, 1566u, 1504u, 1471u, 1466u, 1440u, 1439u, 1396u, 1408u, 1377u,
    1361u, 1388u, 1439u, 1442u, 1473u, 1515u, 1574u, 1634u, 1731u, 1849u, 1982u,
    2139u, 2251u, 2364u, 2493u, 2651u, 2704u, 2802u, 2862u, 2965u, 3004u, 3035u,
    3121u, 3141u, 3168u, 3212u, 3214u, 3242u, 3242u, 3208u, 3222u, 3190u, 3164u,
    3149u, 3130u, 3073u, 3036u, 2980u, 2891u, 2792u, 2649u, 2560u, 2373u, 2230u,
    2086u, 1913u, 1737u, 1566u, 1497u, 1418u, 1383u, 1356u, 1345u, 1297u, 1270u,
    1250u, 1257u, 1310u, 1288u, 1334u, 1354u, 1381u, 1385u, 1456u, 1499u, 1545u,
    1565u, 1624u, 1625u, 1567u, 1561u, 1513u, 1490u, 1410u, 1390u, 1318u, 1277u,
    1290u, 1213u, 1198u, 1142u, 1110u, 1078u, 1049u, 1051u, 1022u, 1011u, 985u,
    988u, 976u, 972u, 967u, 973u, 981u, 976u, 978u, 985u, 975u, 987u,
    995u, 1013u, 1022u, 1024u, 1007u, 1028u, 1053u, 1076u, 1112u, 1106u, 1153u,
    1174u, 1185u, 1240u, 1277u, 1320u, 1359u, 1395u, 1431u, 1466u, 1485u, 1563u,
    1595u, 1614u, 1657u, 1640u, 1625u, 1584u, 1564u, 1564u, 1595u, 1587u, 1542u,
    1508u, 1492u, 1479u, 1474u, 1506u, 1520u, 1504u, 1508u, 1527u, 1585u, 1628u,
    1716u, 1753u, 1790u, 1821u, 1818u, 1869u, 1884u, 1910u, 1909u, 1882u, 1830u,
    1800u, 1769u, 1751u, 1715u, 1739u, 1726u, 1698u, 1668u, 1656u, 1655u, 1700u,
    1752u, 1813u, 1872u, 1978u, 2054u, 2102u, 2168u, 2230u, 2340u, 2509u, 2563u,
    2691u, 2794u, 2856u, 2935u, 2988u, 3092u, 3131u, 3220u, 3252u, 3271u, 3292u,
    3342u, 3332u, 3357u, 3372u, 3362u, 3338u, 3322u, 3286u, 3292u, 3260u, 3232u,
    3171u, 3099u, 3036u, 2977u, 2897u, 2808u, 2661u, 2581u, 2452u, 2366u, 2297u,
    2182u, 2083u, 2037u, 1913u, 1855u, 1796u, 1755u, 1717u, 1715u, 1721u, 1734u,
    1735u, 1736u, 1781u, 1807u, 1818u, 1863u, 1887u, 1904u, 1907u, 1945u, 1929u,
    1963u, 1953u, 1908u, 1870u, 1834u, 1804u, 1764u, 1719u, 1704u, 1692u, 1708u,
    1684u, 1653u, 1656u, 1695u, 1745u, 1820u, 1882u, 1976u, 2031u, 2103u, 2205u,
    2272u, 2348u, 2458u, 2584u, 2692u, 2768u, 2820u, 2900u, 2991u, 3051u, 3101u,
    3164u, 3215u, 3260u, 3297u, 3311u, 3348u, 3327u, 3314u, 3315u, 3310u, 3306u,
    3288u, 3225u, 3206u, 3156u, 3139u, 3038u, 2987u, 2913u, 2820u, 2710u, 2620u,
    2503u, 2346u, 2242u, 2089u, 1965u, 1878u, 1818u, 1773u, 1709u, 1612u, 1601u,
    1561u, 1579u, 1619u, 1660u, 1707u, 1778u, 1810u, 1904u, 2002u, 2080u, 2168u,
    2339u, 2404u, 2532u, 2617u, 2755u, 2854u, 2907u, 2983u, 3044u, 3121u, 3173u,
    3180u, 3233u, 3255u, 3284u, 3257u, 3262u, 3272u, 3241u, 3213u, 3180u, 3142u,
    3113u, 3050u, 2954u, 2819u, 2786u, 2696u, 2582u, 2446u, 2293u, 2220u, 1991u,
    1801u, 1649u, 1552u, 1494u, 1418u, 1403u, 1345u, 1317u, 1298u, 1303u, 1302u,
    1277u, 1324u, 1339u, 1333u, 1364u, 1400u, 1420u, 1417u, 1456u, 1476u, 1465u,
    1466u, 1414u, 1395u, 1388u, 1324u, 1274u, 1255u, 1208u, 1158u, 1109u, 1071u,
    1032u, 953u, 936u, 900u, 890u, 846u, 839u, 823u, 782u, 797u, 748u,
    765u, 744u, 708u, 739u, 741u, 728u, 716u, 718u, 725u, 705u, 725u,
    709u, 720u, 718u, 729u, 776u, 775u, 796u, 834u, 846u, 893u, 917u,
    961u, 1053u, 1070u, 1087u, 1131u, 1208u, 1229u, 1287u, 1341u, 1386u, 1401u,
    1370u, 1356u, 1353u, 1293u, 1247u, 1201u, 1167u, 1112u, 1042u, 1024u, 965u,
    934u, 864u, 834u, 776u, 731u, 739u, 712u, 660u, 645u, 623u, 615u,
    637u, 641u, 644u, 645u, 638u, 624u, 641u, 663u, 646u, 686u, 699u,
    716u, 727u, 738u, 730u, 741u, 763u, 766u, 792u, 767u, 773u, 808u,
    790u, 832u, 834u, 815u, 864u, 846u, 864u, 851u, 866u, 855u, 858u,
    878u, 873u, 891u, 881u, 883u, 889u, 894u, 876u, 886u, 908u, 905u,
    875u, 897u, 885u, 859u, 885u, 873u, 873u, 864u, 875u, 879u, 865u,
    865u, 875u, 885u, 879u, 854u, 869u, 858u, 868u, 854u, 872u, 850u,
    884u, 854u, 872u, 852u, 868u, 860u, 865u, 833u, 866u, 836u, 860u,
    866u, 868u, 834u, 862u, 846u, 858u, 819u, 815u, 847u, 835u, 844u,
    848u, 818u, 810u, 830u, 840u, 825u, 818u, 844u, 819u, 805u, 826u,
    827u, 795u, 823u, 820u, 817u, 807u, 784u, 806u, 789u, 803u, 789u,
    783u, 785u, 772u, 795u, 764u, 792u, 786u, 781u, 790u, 765u, 778u,
    791u, 788u, 759u, 774u, 747u, 757u, 754u, 746u, 761u, 778u, 743u,
    747u, 750u, 766u, 774u, 765u, 776u, 751u, 766u, 759u, 783u, 781u,
    773u, 781u, 766u
};

static uint32_t g_lcg = 1u;

/*!
 * @brief The analog decoder: every letter A-Z in both directions under
 * blur like the real sensor's, a plain track line, and the real passes.
 */
static void
host_test_barcode_scan (void)
{
    static float32_t const blurs[]  = {4.5f, 6.5f};
    static float32_t const ratios[] = {2.8f, 3.2f};
    static uint16_t        bins[BARCODE_SCAN_MAX_BINS];
    barcode_scan_result_t  result;
    uint16_t               count;

    for (uint32_t blur = 0u; blur < 2u; blur++)
    {
        for (uint32_t ratio = 0u; ratio < 2u; ratio++)
        {
            uint32_t good = 0u;

            for (uint32_t index = 0u; index < 52u; index++)
            {
                /* Cast: index / 2 is 0..25. */
                char letter = (char) ('A' + (char) (index / 2u));
                bool b_rev  = (1u == (index % 2u));

                count = host_scan_synth(letter, b_rev, ratios[ratio],
                                        blurs[blur], SCAN_NARROW_MM, bins);

                if (barcode_scan_decode(bins, count, &result)
                    && (letter == result.letter))
                {
                    good++;
                }
                else
                {
                    printf("  scan miss '%c' rev %d blur %" PRIu32
                           " ratio %" PRIu32 "\n", letter, b_rev ? 1 : 0,
                           blur, ratio);
                }
            }

            CHECK(52u == good);
        }
    }

    /* The course's sample sheet (Barcode_Sample.pdf): "*A*" and "*Z*",
     * wide = 3.0 x narrow, printed large (narrow 6.2 mm on A4) or small
     * (3.1 mm). Both sizes, both directions.
     */
    for (uint32_t index = 0u; index < 8u; index++)
    {
        char      letter = (index < 4u) ? 'A' : 'Z';
        bool      b_rev  = (1u == (index % 2u));
        float32_t narrow = (0u == ((index / 2u) % 2u)) ? 3.1f : 6.2f;

        count = host_scan_synth(letter, b_rev, 3.0f, blurs[1], narrow, bins);
        CHECK(barcode_scan_decode(bins, count, &result)
              && (letter == result.letter));
    }

    /* A black line (no barcode): nothing decoded. */
    count = 0u;

    for (float32_t along_mm = 0.0f;
         along_mm < ((2.0f * SCAN_LEAD_MM) + SCAN_LINE_MM);
         along_mm += SCAN_BIN_MM)
    {
        bool b_black = (along_mm >= SCAN_LEAD_MM)
                       && (along_mm < (SCAN_LEAD_MM + SCAN_LINE_MM));

        /* Cast: a 12-bit level. */
        bins[count] = (uint16_t) (b_black ? SCAN_BLACK : SCAN_WHITE);
        count++;
    }

    CHECK(!barcode_scan_decode(bins, count, &result));

    CHECK(barcode_scan_decode(g_real_y, sizeof(g_real_y) / sizeof(g_real_y[0]),
                              &result) && ('Y' == result.letter));
    CHECK(barcode_scan_decode(g_drive_y,
                              sizeof(g_drive_y) / sizeof(g_drive_y[0]),
                              &result) && ('Y' == result.letter));
    CHECK(barcode_scan_decode(g_drive_a,
                              sizeof(g_drive_a) / sizeof(g_drive_a[0]),
                              &result) && ('A' == result.letter));
    CHECK(barcode_scan_decode(g_track_f,
                              sizeof(g_track_f) / sizeof(g_track_f[0]),
                              &result) && ('F' == result.letter));
    CHECK(barcode_scan_decode(g_track_a,
                              sizeof(g_track_a) / sizeof(g_track_a[0]),
                              &result) && ('A' == result.letter));
    CHECK((!barcode_scan_decode(g_real_a,
                                sizeof(g_real_a) / sizeof(g_real_a[0]),
                                &result))
          || ('A' == result.letter));
}

/*!
 * @brief Simulated barcode sensor readings of "*letter*", one per encoder
 * count: Gaussian blur, a compressive response like the sensor's, noise.
 *
 * @param[in]  letter      'A'..'Z'.
 * @param[in]  b_reversed  Read from the end.
 * @param[in]  ratio       Wide/narrow ratio.
 * @param[in]  blur_mm     Blur (full width at half maximum).
 * @param[in]  narrow_mm   Narrow element width.
 * @param[out] p_bins      The readings (BARCODE_SCAN_MAX_BINS room).
 *
 * @return The number of readings.
 */
static uint16_t
host_scan_synth (char letter, bool b_reversed, float32_t ratio,
                 float32_t blur_mm, float32_t narrow_mm, uint16_t * p_bins)
{
    uint8_t const symbols[3] =
    {
        code39_index('*'), code39_index(letter), code39_index('*')
    };
    float32_t widths[SCAN_ELEMENTS];
    float32_t starts[SCAN_ELEMENTS];
    float32_t position = SCAN_LEAD_MM;
    float32_t sigma    = (blur_mm / SCAN_FWHM) * SQRT2_F;
    uint32_t  element  = 0u;
    uint32_t  count    = 0u;

    for (uint32_t char_no = 0u; char_no < 3u; char_no++)
    {
        uint16_t pattern = code39_pattern(symbols[char_no]);

        if (char_no > 0u)
        {
            widths[element] = narrow_mm;
            element++;
        }

        for (uint32_t step = 0u; step < 9u; step++)
        {
            widths[element] = (0u != ((pattern >> (8u - step)) & 1u))
                              ? (narrow_mm * ratio) : narrow_mm;
            element++;
        }
    }

    for (uint32_t index = 0u; index < SCAN_ELEMENTS; index++)
    {
        uint32_t from = b_reversed ? (SCAN_ELEMENTS - 1u - index) : index;

        starts[index] = position;
        position     += widths[from];
    }

    for (float32_t along_mm = 0.0f; (along_mm < (position + SCAN_LEAD_MM))
         && (count < BARCODE_SCAN_MAX_BINS); along_mm += SCAN_BIN_MM)
    {
        float32_t cover = 0.0f;
        int32_t   noise;

        for (uint32_t index = 0u; index < SCAN_ELEMENTS; index += 2u)
        {
            float32_t end = (index + 1u < SCAN_ELEMENTS)
                            ? starts[index + 1u] : position;

            cover += 0.5f * (erff((end - along_mm) / sigma)
                             - erff((starts[index] - along_mm) / sigma));
        }

        g_lcg = (g_lcg * LCG_MUL) + LCG_ADD;
        /* Cast: noise 0..49 made signed, then centred on 0. */
        noise = (int32_t) ((g_lcg >> LCG_SHIFT) % SCAN_NOISE)
                - (int32_t) (SCAN_NOISE / 2u);
        /* Cast: a 12-bit level plus a little noise. */
        p_bins[count] = (uint16_t) (SCAN_WHITE
                                    + ((SCAN_BLACK - SCAN_WHITE)
                                       * powf(fmaxf(cover, 0.0f), SCAN_GAMMA))
                                    + noise);
        count++;
    }

    /* Cast: at most BARCODE_SCAN_MAX_BINS. */
    return ((uint16_t) count);
}

/*!
 * @brief Drive over a sine-shaped hump.
 *
 * @param[in]  height  Hump height in along_mm.
 * @param[in]  length  Hump length in along_mm.
 * @param[out] p_last  The last hump result.
 *
 * @return The number of humps reported.
 */
static int32_t
host_drive_over (float32_t height, float32_t length,
                 packed_hump_result_t * p_last)
{
    hump_detector_t hump;
    int32_t         events = 0;

    hump_init(&hump, 4.0f, 2.0f, 60.0f);

    for (float32_t x_mm = 0.0f; x_mm <= (400.0f + length); x_mm += 2.0f)
    {
        float32_t            along = x_mm - 200.0f;
        float32_t            slope = 0.0f;
        packed_hump_result_t result;

        if ((along >= 0.0f) && (along <= length))
        {
            slope = (((height / 2.0f)
                      * sinf((2.0f * PI_F * along) / length)) * 2.0f * PI_F)
                    / length;
        }

        result = hump_update(&hump, atanf(slope) * RAD2DEG, x_mm);

        if (0u != result.f.valid)
        {
            events++;
            *p_last = result;
        }
    }

    return (events);
}

/*!
 * @brief What the accelerometer "sees" while the car speeds up: a nose-up
 * tilt only.
 *
 * @param[in] fake_deg  Peak fake tilt.
 * @param[in] length    Distance over which it happens.
 *
 * @return The number of humps reported (should be 0).
 */
static int32_t
host_speed_up_blip (float32_t fake_deg, float32_t length)
{
    hump_detector_t hump;
    int32_t         events = 0;

    hump_init(&hump, 4.0f, 2.0f, 60.0f);

    for (float32_t x_mm = 0.0f; x_mm <= (400.0f + length); x_mm += 2.0f)
    {
        float32_t along = x_mm - 200.0f;
        float32_t pitch = 0.0f;

        if ((along >= 0.0f) && (along <= length))
        {
            pitch = fake_deg * sinf((PI_F * along) / length);
        }

        if (0u != hump_update(&hump, pitch, x_mm).f.valid)
        {
            events++;
        }
    }

    return (events);
}

/*!
 * @brief Hump detector: real humps reported, flat and blips rejected.
 */
static void
host_test_hump (void)
{
    packed_hump_result_t result = { .raw = 0u };

    CHECK(1 == host_drive_over(30.0f, 300.0f, &result));
    CHECK((result.f.peak_mm >= 20u) && (result.f.peak_mm <= 32u));
    CHECK(0 == host_drive_over(0.0f, 300.0f, &result));
    CHECK(0 == host_drive_over(2.0f, 300.0f, &result));
    CHECK(0 == host_speed_up_blip(6.0f, 150.0f));  /* Speeding up.  */
    CHECK(0 == host_speed_up_blip(-6.0f, 150.0f)); /* Braking.      */
}

/* Roll (0.1 deg) every 20 ms from imu_223724.txt (2026-11-04): pushed by
 * hand, about 4 s of rocking (up to 6 deg, which read as a 13 mm ramp before
 * the steadiness gate), then one wheel slowly up the ~9 mm ramp, still on top
 * at the end.
 */
static int16_t const g_real_ramp_roll[] =
{
    5, 4, 4, 1, 1, 2, 2, 3, 1, 2, 8, 3,
    6, 7, -6, 7, -8, -2, 2, -1, 1, 5, -2, 4,
    3, 9, 21, 14, 25, 5, 14, 5, 18, 33, 42, 44,
    50, 57, 42, 41, 11, 15, -18, -7, -34, -15, -6, 8,
    7, 1, 0, -4, 0, 11, 10, 7, 4, -25, -48, -32,
    -36, -18, -10, 11, 29, 19, 17, -1, 4, -23, -16, -29,
    -22, -33, -28, -44, -29, -39, -25, -14, 8, 14, 32, 44,
    37, 30, 36, 40, 49, 36, 31, 30, 36, 29, 26, 20,
    15, 9, -47, -11, 11, 38, 41, 63, 51, 22, 13, 3,
    2, -43, -33, -55, -52, -54, -36, -23, 21, 16, -5, 0,
    -11, -23, -22, -20, -13, -21, -10, -31, -11, -20, -10, 2,
    7, -1, -29, -25, -54, -45, -42, -25, -15, -27, -13, -36,
    -17, -13, -4, 4, 7, 8, 3, 14, -4, 0, -26, -12,
    -8, 2, 5, -4, -9, -25, -8, -23, -18, -13, -34, -25,
    -21, 2, 1, -14, 0, 18, 19, -17, -14, -17, -10, -15,
    -13, -4, -16, -2, 7, 11, -23, -10, -16, -10, -14, -7,
    -8, -10, -1, 4, 7, 4, 1, 7, 5, 4, 7, -1,
    -2, -5, 4, -2, -3, -1, -1, 1, -1, 2, 2, -2,
    -7, -8, -8, -6, -7, -4, -3, -1, -2, -2, -3, -1,
    -3, -2, -2, -4, -4, -6, -4, -6, -9, -8, -9, -5,
    -7, -6, -3, -5, -5, -10, -10, -10, -9, -9, -9, -9,
    -9, -8, -9, -10, -10, -7, -9, -10, -7, -10, -6, -9,
    -9, -8, -13, -12, -12, -15, -13, -12, -14, -13, -14, -14,
    -17, -15, -16, -18, -15, -12, -14, -11, -12, -17, -14, -15,
    -16, -14, -15, -15, -17, -15, -18, -15, -18, -17, -16, -14,
    -20, -16, -21, -16, -21, -20, -22, -21, -22, -21, -21, -21,
    -22, -21, -26, -24, -26, -22, -20, -26, -22, -17, -17, -20,
    -19, -17, -19, -21, -28, -26, -29, -29, -29, -31, -28, -31,
    -29, -28, -29, -30, -29, -28, -31, -26, -27, -36, -34, -28,
    -30, -29, -30, -29, -30, -30, -30, -29, -28, -29, -29, -29,
    -29, -31, -31, -31, -31, -32, -38, -36, -36, -33, -28, -24,
    -22, -22, -25, -26, -27, -27, -27, -28, -28, -28, -29, -29,
    -28, -28, -30, -30, -30, -31, -30, -30, -30, -31, -31, -30,
    -30, -31, -31, -31, -30, -29, -28, -28, -29, -30, -30, -30,
    -31, -31, -31, -31, -30, -31, -27, -28, -27, -27, -26, -26,
    -29, -29, -29, -29, -28, -29, -29, -29, -29, -32, -33, -29,
    -26, -27, -27, -28, -29, -29, -29, -29, -29, -31, -31, -32,
    -31, -32, -33, -34, -32, -33, -33, -31, -32, -30, -31, -32,
    -32, -36, -38, -38, -40, -38, -39, -36, -37, -36, -36, -36,
    -35, -34, -38, -38, -38, -38, -38, -37, -42, -42, -42, -43,
    -42, -42, -40, -38, -39, -41, -39, -40, -41, -40, -39, -38,
    -36, -39, -39, -39, -40, -42, -43, -41
};

/* Roll (0.1 deg) every 20 ms from imu_223746.txt (2026-11-04), confirmed
 * by the tester: pushed, one wheel slowly up the ramp and slowly back down.
 * It ends about 1 deg off the starting level.
 */
static int16_t const g_real_ramp2_roll[] =
{
    3, 3, 4, 4, 3, 3, 3, 2, 2, 3, 3, 3,
    5, 5, 5, 4, 4, 4, 5, 5, 4, 4, 4, 3,
    3, 4, 4, 4, 4, 4, 7, 4, 3, 4, 0, 2,
    -3, -2, -2, -1, 2, 2, 4, 5, 7, 11, 10, 8,
    13, -12, -15, -11, -3, -18, -15, -28, -26, -22, -8, -7,
    14, -8, 4, 14, 22, 27, 19, 25, -2, 0, -16, -7,
    -17, -3, -12, -6, -7, -1, -8, -5, -16, -10, -15, -9,
    -30, -22, -32, -22, -27, -14, -11, 0, 4, 9, 10, 22,
    29, 29, 25, 27, 19, 20, 13, 7, 7, 6, 6, 6,
    6, 3, 4, 3, 4, 2, 2, -2, -3, -3, -7, -2,
    -2, 11, 7, 9, 3, -4, -6, -10, -7, -12, -5, -7,
    -3, -9, -8, -7, -8, -5, -8, -4, -6, -3, -5, -3,
    -6, -6, -5, -7, -4, -6, -4, -7, -6, -9, -10, -11,
    -13, -9, -11, -9, -11, -11, -11, -12, -9, -14, -6, -12,
    -6, -10, -13, -8, -10, -7, -11, -10, -8, -7, 0, -5,
    -6, -7, -11, -6, -10, -9, -9, -15, -6, -10, -10, -10,
    -16, -10, -13, -16, -15, -19, -15, -16, -19, -8, -13, -20,
    -8, -5, -12, -12, -12, -16, -10, -16, -21, -16, -20, -15,
    -18, -21, -24, -26, -22, -23, -26, -27, -29, -27, -28, -19,
    -22, -24, -22, -26, -21, -25, -31, -24, -28, -29, -25, -31,
    -22, -24, -25, -21, -29, -26, -26, -26, -27, -31, -27, -27,
    -29, -27, -30, -25, -32, -24, -29, -25, -29, -34, -27, -32,
    -29, -33, -39, -31, -36, -27, -31, -26, -31, -28, -32, -32,
    -37, -38, -39, -39, -41, -41, -44, -48, -44, -44, -41, -42,
    -42, -41, -41, -39, -40, -39, -38, -38, -45, -35, -37, -37,
    -38, -37, -38, -38, -38, -38, -38, -38, -38, -37, -37, -38,
    -37, -37, -37, -37, -37, -36, -36, -36, -35, -36, -36, -36,
    -36, -36, -37, -37, -37, -37, -36, -36, -37, -39, -41, -39,
    -38, -37, -36, -35, -37, -44, -39, -44, -46, -45, -44, -37,
    -44, -35, -37, -43, -35, -33, -17, -25, -19, -32, -31, -47,
    -47, -33, -40, -33, -41, -44, -40, -44, -45, -45, -35, -38,
    -27, -34, -19, -31, -31, -35, -27, -33, -42, -50, -55, -49,
    -45, -37, -38, -28, -32, -26, -27, -29, -30, -32, -28, -28,
    -28, -29, -29, -27, -27, -25, -25, -27, -26, -25, -26, -25,
    -23, -30, -19, -17, -21, -19, -25, -27, -24, -28, -22, -25,
    -19, -25, -29, -28, -31, -33, -32, -27, -27, -19, -22, -17,
    -18, -16, -18, -18, -22, -22, -21, -21, -17, -18, -16, -17,
    -14, -18, -16, -23, -19, -21, -16, -14, -14, -13, -15, -14,
    -15, -15, -16, -16, -20, -19, -21, -19, -19, -19, -19, -18,
    -18, -15, -15, -12, -13, -10, -11, -10, -11, -9, -15, -10,
    -9, -1, -8, -18, -5, -12, -18, -14, -16, 1, -6, -12,
    -13, -18, -5, -11, -6, -5, -8, 1
};

/* Roll (0.1 deg) every 20 ms from imu_225805.txt (2026-11-04): the car's
 * own test drive (100 mm/s, 354 mm) with the right wheel over the ramp. The
 * car reported 11 mm and beeped after the wheel came down.
 */
static int16_t const g_drive_ramp_roll[] =
{
    -5, -5, -9, -24, -12, -7, -2, 1, -1, -1, -6, -6,
    -7, -7, -4, -13, -13, -18, -10, -4, -5, 0, -1, 3,
    3, 1, -6, 3, 5, 5, 0, -2, -12, -9, 1, 7,
    12, 11, 13, 7, 4, 12, 5, 10, 12, 10, 7, 3,
    0, 1, -2, -8, -13, -14, -9, -10, 0, 5, -4, -10,
    -9, -6, 9, 11, 12, 7, 7, 5, 2, 3, 9, 4,
    22, 3, -3, -8, -20, -26, -24, -16, -16, -7, -8, -5,
    -13, -21, -27, -27, -22, -25, -15, -14, -19, -18, -22, -34,
    -44, -38, -35, -36, -28, -30, -38, -37, -40, -44, -45, -33,
    -32, -35, -43, -42, -41, -45, -42, -45, -46, -55, -55, -55,
    -51, -52, -52, -48, -47, -50, -52, -55, -55, -44, -35, -31,
    -33, -36, -31, -23, -20, -21, -22, -26, -31, -30, -20, -14,
    -13, -12, -11, -5, -3, -3, -5, -12, -5, -5, -3, -8,
    -12, -4, -1, -6, 14, 5, -10, -5, -1, 3, 12, 8,
    5, -1, 1, 5, 10, 22, 27, 28, 21, 14, 12, 12,
    4, -2, -5, -3, 2, 2, 1, 0, 1, 1, 1, 0,
    0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2,
    2, 2, 2, 1, 2, 2, 2, 2, 2, 3, 3, 2,
    2, 2, 2, 1, 1, 2, 2, 2, 2, 1, 2, 2,
    2, 2, 2, 2, 1, 2, 2, 2, 2, 1, 1, 1,
    1, 2, 2, 2, 2, 2, 2, 3, 3, 3, 2, 2,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    2, 2, 2, 2, 1, 1, 0, 0, 0, 0, 1, 1,
    1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3,
    2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3
};

/*!
 * @brief One wheel over a side ramp (slope up, flat top, slope down), with
 * a filtered roll like imu.c, sampled every 20 ms.
 *
 * @param[in]  height     Ramp height in mm.
 * @param[in]  speed      mm/s (0 = pushed by hand, wheels not turning).
 * @param[in]  noise_deg  Peak alternating roll noise (vibration).
 * @param[in]  b_spin     true: the car is spinning (yaw gate closed).
 * @param[out] p_last     The last result.
 *
 * @return The number of ramps reported.
 */
static int32_t
host_side_ramp (float32_t height, float32_t speed, float32_t noise_deg,
                bool b_spin, packed_hump_result_t * p_last)
{
    float32_t const track = 120.0f;
    hump_lift_t     lift;
    hump_steady_t   steady;
    float32_t       roll   = 0.0f;
    int32_t         events = 0;

    hump_lift_init(&lift, 3.0f, 1.5f, 300u, 200u, 3.0f, 0.4f);
    hump_steady_init(&steady, 15u, 10u);

    for (uint32_t time_ms = 0u; time_ms <= 6000u; time_ms += 20u)
    {
        /* Ramp profile over time: 1 s flat, 0.5 s up, 0.5 s top, 0.5 s
         * down, then flat.
         */
        float32_t secs    = time_ms / 1000.0f;
        float32_t lift_mm = 0.0f;
        float32_t raw;
        float32_t mean;
        float32_t shake;
        packed_hump_result_t result;

        if ((secs >= 1.0f) && (secs < 1.5f))
        {
            lift_mm = height * ((secs - 1.0f) / 0.5f);
        }
        else if ((secs >= 1.5f) && (secs < 2.0f))
        {
            lift_mm = height;
        }
        else if ((secs >= 2.0f) && (secs < 2.5f))
        {
            lift_mm = height * (1.0f - ((secs - 2.0f) / 0.5f));
        }
        else
        {
            /* Flat. */
        }

        raw   = (atanf(lift_mm / track) * RAD2DEG)
                + ((0u == ((time_ms / 20u) % 2u)) ? noise_deg : -noise_deg);
        roll  += 0.2f * (raw - roll);
        mean   = hump_steady_update(&steady, roll, &shake);
        result = hump_lift_update(&lift, hump_lift_mm(mean, track), roll,
                                  (speed * time_ms) / 1000.0f, time_ms,
                                  !b_spin, shake < 0.5f);

        if (0u != result.f.valid)
        {
            events++;
            *p_last = result;
        }
    }

    return (events);
}

/*!
 * @brief Replay a real roll recording (0.1 deg every 20 ms) through the
 * one-wheel detector, as imu.c runs it.
 *
 * @param[in]  p_roll    The recording.
 * @param[in]  count     Its length.
 * @param[in]  level     Its roll on level ground (deg).
 * @param[out] p_lift    The detector afterwards.
 * @param[out] p_last    The last result.
 *
 * @return The number of ramps reported.
 */
static int32_t
host_replay_ramp (int16_t const * p_roll, uint32_t count, float32_t level,
                  hump_lift_t * p_lift, packed_hump_result_t * p_last)
{
    hump_steady_t steady;
    int32_t       events = 0;

    hump_lift_init(p_lift, 3.0f, 1.5f, 300u, 200u, 3.0f, 0.4f);
    hump_steady_init(&steady, 15u, 10u);

    for (uint32_t index = 0u; index < count; index++)
    {
        float32_t            shake;
        float32_t            roll = (p_roll[index] / 10.0f) - level;
        float32_t            mean = hump_steady_update(&steady, roll, &shake);
        packed_hump_result_t result;

        result = hump_lift_update(p_lift, hump_lift_mm(mean, 120.0f), roll,
                                  0.0f, index * 20u, true, shake < 0.5f);

        if (0u != result.f.valid)
        {
            events++;
            *p_last = result;
        }
    }

    return (events);
}

/*!
 * @brief Feed the pick-up detector a constant input from from_ms to to_ms
 * (10 ms steps, like the controller).
 *
 * @param[in,out] p_pickup   The detector.
 * @param[in]     b_dark     Every IR sensor dark.
 * @param[in]     b_on_ramp  IMU "on a ramp".
 * @param[in]     tilt_deg   Tilt.
 * @param[in]     from_ms    First sample time.
 * @param[in]     to_ms      Last sample time.
 *
 * @return The time of the first "picked up", or 0 if none.
 */
static uint32_t
host_pickup_run (pickup_t * p_pickup, bool b_dark, bool b_on_ramp,
                 float32_t tilt_deg, uint32_t from_ms, uint32_t to_ms)
{
    uint32_t first = 0u;

    for (uint32_t time_ms = from_ms; time_ms <= to_ms; time_ms += 10u)
    {
        if ((pickup_update(p_pickup, b_dark, b_on_ramp, tilt_deg, time_ms))
            && (0u == first))
        {
            first = time_ms;
        }
    }

    return (first);
}

/*!
 * @brief Pick-up stop: level lift, tilted lift (the 17 Nov bug), hump.
 */
static void
host_test_pickup (void)
{
    pickup_t pickup;
    uint32_t first;

    /* Lifted level: stops 400 ms after the sensors go dark. */
    pickup_init(&pickup, 400u, 1200u, 12.0f);
    CHECK(0u == host_pickup_run(&pickup, false, false, 0.0f, 0u, 1000u));
    first = host_pickup_run(&pickup, true, false, 0.0f, 1010u, 3000u);
    CHECK((first >= 1410u) && (first <= 1420u));

    /* Lifted and tilted 20 deg (the IMU calls that "on a ramp"): the old
     * check never stopped; now 400 ms.
     */
    pickup_init(&pickup, 400u, 1200u, 12.0f);
    first = host_pickup_run(&pickup, true, true, 20.0f, 0u, 3000u);
    CHECK((first >= 400u) && (first <= 410u));

    /* Lifted, tilted only a little (hump-like): 1.2 s at the latest. */
    pickup_init(&pickup, 400u, 1200u, 12.0f);
    first = host_pickup_run(&pickup, true, true, 6.0f, 0u, 3000u);
    CHECK((first >= 1200u) && (first <= 1210u));

    /* A hump: dark for 0.8 s at 6 deg, then the track again: no stop. */
    pickup_init(&pickup, 400u, 1200u, 12.0f);
    CHECK(0u == host_pickup_run(&pickup, true, true, 6.0f, 0u, 800u));
    CHECK(0u == host_pickup_run(&pickup, false, false, 0.0f, 810u, 2000u));

    /* A crossing line (all dark for 150 ms) or flickering darkness: no
     * stop; the time restarts whenever any sensor sees the surface.
     */
    pickup_init(&pickup, 400u, 1200u, 12.0f);
    CHECK(0u == host_pickup_run(&pickup, true, false, 0.0f, 0u, 150u));

    for (uint32_t step = 0u; step < 10u; step++)
    {
        uint32_t start = 200u + (step * 400u);

        CHECK(0u == host_pickup_run(&pickup, false, false, 0.0f, start,
                                    start + 50u));
        CHECK(0u == host_pickup_run(&pickup, true, false, 0.0f,
                                    start + 60u, start + 390u));
    }
}

/*!
 * @brief Side ramp under one wheel: lift = track x tan|roll|.
 */
static void
host_test_side_ramp (void)
{
    packed_hump_result_t result = { .raw = 0u };
    hump_lift_t          lift;
    int32_t              events = 0;

    /* The geometry: 10 mm under one wheel of a 120 mm track. */
    CHECK(fabsf(hump_lift_mm(atanf(10.0f / 120.0f) * RAD2DEG, 120.0f)
                - 10.0f) < 0.01f);
    CHECK(fabsf(hump_lift_mm(-atanf(10.0f / 120.0f) * RAD2DEG, 120.0f)
                - 10.0f) < 0.01f);   /* Either wheel. */

    CHECK(1 == host_side_ramp(10.0f, 100.0f, 0.0f, false, &result));
    CHECK((1u == result.f.one_wheel) && (10u == result.f.peak_mm));
    CHECK((result.f.length_4mm * 4u) >= 100u);
    CHECK(1 == host_side_ramp(6.0f, 0.0f, 0.0f, false, &result));
    CHECK(6u == result.f.peak_mm);        /* Pushed by hand: still read. */
    CHECK(1 == host_side_ramp(8.0f, 100.0f, 0.3f, false, &result));
    CHECK((result.f.peak_mm >= 8u) && (result.f.peak_mm <= 9u));
    CHECK(0 == host_side_ramp(0.0f, 100.0f, 0.3f, false, &result));
    CHECK(0 == host_side_ramp(2.0f, 100.0f, 0.0f, false, &result));
    CHECK(0 == host_side_ramp(10.0f, 100.0f, 0.0f, true, &result));

    /* A 60 ms jolt to 8 mm is not a ramp. */
    hump_lift_init(&lift, 3.0f, 1.5f, 300u, 200u, 3.0f, 0.4f);

    for (uint32_t time_ms = 0u; time_ms <= 2000u; time_ms += 20u)
    {
        float32_t jolt = ((time_ms >= 500u) && (time_ms < 560u)) ? 8.0f
                                                                 : 0.0f;

        if (0u != hump_lift_update(&lift, jolt, 0.0f, 0.0f, time_ms,
                                   true, true).f.valid)
        {
            events++;
        }
    }

    CHECK(0 == events);

    /* Rocking by +-3 deg every sample is never steady: no ramp. */
    CHECK(0 == host_side_ramp(0.0f, 100.0f, 3.0f, false, &result));
    CHECK(0 == host_side_ramp(4.0f, 100.0f, 3.0f, false, &result));

    /* The real hand-push recordings: no false ramp from the rocking, and
     * the ramp itself reads about 9 mm (track 120 mm).
     */
    CHECK(0 == host_replay_ramp(g_real_ramp_roll,
                                sizeof(g_real_ramp_roll)
                                / sizeof(g_real_ramp_roll[0]), 0.3f, &lift,
                                &result));
    CHECK((lift.active) && (lift.peak_mm > 8.5f) && (lift.peak_mm < 10.5f));
    CHECK(1 == host_replay_ramp(g_real_ramp2_roll,
                                sizeof(g_real_ramp2_roll)
                                / sizeof(g_real_ramp2_roll[0]), 0.3f, &lift,
                                &result));
    CHECK((result.f.peak_mm >= 9u) && (result.f.peak_mm <= 10u));
    CHECK(1 == host_replay_ramp(g_drive_ramp_roll,
                                sizeof(g_drive_ramp_roll)
                                / sizeof(g_drive_ramp_roll[0]), 0.0f, &lift,
                                &result));
    CHECK((result.f.peak_mm >= 10u) && (result.f.peak_mm <= 12u));
}

/*!
 * @brief A simulated scan of a box, optionally with a wall on the left.
 *
 * @param[out] p_points     The scan.
 * @param[in]  distance     Box distance in cm.
 * @param[in]  half_width   Box half width in cm.
 * @param[in]  b_wall_left  Add a wall at 45 cm on the left.
 *
 * @return The number of points.
 */
static uint8_t
host_box_scan (obstacle_profile_point_t * p_points, float32_t distance,
               float32_t half_width, bool b_wall_left)
{
    uint8_t count = 0u;

    for (int32_t angle = -SCAN_LIMIT_DEG; angle <= SCAN_LIMIT_DEG;
         angle += SCAN_STEP_DEG)
    {
        float32_t radians = angle * DEG2RAD;
        float32_t range   = distance / cosf(radians);
        float32_t lateral = range * sinf(radians);
        uint16_t  reading = DISTANCE_NONE_CM;

        if (fabsf(lateral) <= half_width)
        {
            /* Cast: a range below 100 cm fits uint16_t. */
            reading = (uint16_t) (range + 0.5f);
        }
        else if (b_wall_left && (angle > 0))
        {
            reading = WALL_CM;
        }
        else
        {
            /* Nothing there. */
        }

        /* Cast: angle is -45..45. */
        p_points[count].angle_deg   = (int8_t) angle;
        p_points[count].distance_cm = reading;
        count++;
    }

    return (count);
}

/*!
 * @brief Load a recorded scan (pairs of angle, cm) into points.
 *
 * @param[out] p_points  The scan.
 * @param[in]  p_pairs   angle, distance, angle, distance, ...
 * @param[in]  count     Number of readings.
 *
 * @return count.
 */
static uint8_t
host_load_scan (obstacle_profile_point_t * p_points, int16_t const * p_pairs,
                uint8_t count)
{
    for (uint32_t index = 0u; index < count; index++)
    {
        /* Casts: recorded angles are -45..45 and distances 0..511. */
        p_points[index].angle_deg   = (int8_t) p_pairs[2u * index];
        p_points[index].distance_cm = (uint16_t) p_pairs[(2u * index) + 1u];
    }

    return (count);
}

/*!
 * @brief Obstacle profile: width, distance, wall not merged, empty scan,
 * and three scans recorded on the car (2026-11-05).
 */
static void
host_test_obstacle (void)
{
    /* Geometry only (no beam spread), as the first version was tested. */
    static obstacle_profile_config_t const ideal =
    {
        .max_range_cm = 100u, .depth_tol_cm = 15u, .jump_cm = 8u,
        .path_deg = 15, .beam_half_deg = 0, .zone_cm = 30u, .need_cm = 26u
    };
    /* As on the car (config.h). */
    static obstacle_profile_config_t const car =
    {
        .max_range_cm = 100u, .depth_tol_cm = 15u, .jump_cm = 5u,
        .path_deg = 15, .beam_half_deg = 0, .zone_cm = 30u, .need_cm = 26u
    };
    /* The bottle at ~28 cm and the box standing 10-15 cm to its right
     * (laptop behind the car).
     */
    static int16_t const box_right[] =
    {
        -45, 30, -30, 35, -15, 28, 0, 29, 5, 29, 10, 511, 15, 511, 30, 511,
        45, 511
    };
    /* On the car with the new firmware: box 10-15 cm to the right of the
     * bottle, level with it (one wall of echoes: too narrow a gap for the
     * car anyway), and box to the left (a 45 cm reading shows the gap).
     */
    static int16_t const box_right2[] =
    {
        -45, 24, -30, 25, -15, 23, 0, 23, 5, 23, 10, 511, 15, 511, 30, 511,
        45, 511
    };
    static int16_t const box_left[] =
    {
        -45, 97, -30, 98, -25, 26, -20, 23, -15, 22, 0, 22, 5, 23, 10, 45,
        15, 29, 20, 27, 25, 25, 30, 25, 45, 27
    };
    /* The ~8 cm bottle at ~25 cm (2nd scan). */
    static int16_t const bottle2[] =
    {
        -45, 86, -30, 511, -25, 29, -20, 27, -15, 25, 0, 27, 5, 28, 10, 90,
        15, 89, 30, 31, 45, 29
    };
    /* The ~28 cm flat box at ~33 cm. */
    static int16_t const box[] =
    {
        -45, 85, -40, 72, -35, 68, -30, 34, -15, 33, 0, 33, 5, 33, 10, 34,
        15, 43, 30, 76, 45, 30
    };
    /* Obstacle ahead at 23-31 cm, the car's own wires at 12-14 cm left. */
    static int16_t const wires[] =
    {
        -45, 511, -30, 511, -15, 23, 0, 23, 15, 25, 20, 28, 25, 31, 30, 14,
        35, 511, 40, 12, 45, 511
    };
    /* The bottle at about 23 cm, merged with something on the left at
     * +30 deg; a wall 80+ cm to the right.
     */
    static int16_t const bottle[] =
    {
        -45, 100, -30, 83, -25, 82, -20, 83, -15, 25, 0, 23, 15, 24, 30, 26,
        35, 511, 40, 511, 45, 511
    };
    obstacle_profile_point_t  points[SCAN_POINTS];
    obstacle_profile_detail_t detail;
    packed_obstacle_profile_t profile;
    uint8_t                   count = host_box_scan(points, 30.0f, 10.0f,
                                                    false);

    profile = obstacle_profile_build(points, count, &ideal, &detail);
    CHECK((0u != profile.f.valid) && (30u == profile.f.distance_cm));
    CHECK((profile.f.width_cm >= 15u) && (profile.f.width_cm <= 20u));
    CHECK((0u == profile.f.left_blocked) && (0u == profile.f.right_blocked));
    count   = host_box_scan(points, 30.0f, 10.0f, true);
    profile = obstacle_profile_build(points, count, &ideal, &detail);
    CHECK((0u != profile.f.valid) && (0u == profile.f.side_left)
          && (profile.f.width_cm <= 20u));            /* Wall not merged. */
    CHECK((0u != profile.f.left_blocked) && (0u == profile.f.right_blocked));

    for (uint32_t index = 0u; index < count; index++)
    {
        points[index].distance_cm = DISTANCE_NONE_CM;
    }

    CHECK(0u == obstacle_profile_build(points, count, &ideal,
                                       &detail).f.valid);

    /* Wires on the left: the obstacle is the thing ahead, go RIGHT. */
    count   = host_load_scan(points, wires, 11u);
    profile = obstacle_profile_build(points, count, &car, &detail);
    CHECK((0u != profile.f.valid) && (23u == profile.f.distance_cm));
    CHECK((0u != profile.f.left_blocked) && (0u == profile.f.side_left));

    /* The bottle: found, both sides free (the wall is far beyond it). */
    count   = host_load_scan(points, bottle, 11u);
    profile = obstacle_profile_build(points, count, &car, &detail);
    CHECK((0u != profile.f.valid) && (23u == profile.f.distance_cm));
    CHECK((0u == profile.f.left_blocked) && (0u == profile.f.right_blocked));

    /* The box reads about its real width (~28 cm); the round bottle reads
     * wider than its ~8 cm (never narrower: the bypass errs wide).
     */
    count   = host_load_scan(points, box, 11u);
    profile = obstacle_profile_build(points, count, &car, &detail);
    CHECK((0u != profile.f.valid) && (33u == profile.f.distance_cm));
    CHECK((profile.f.width_cm >= 23u) && (profile.f.width_cm <= 31u));
    count   = host_load_scan(points, bottle2, 11u);
    profile = obstacle_profile_build(points, count, &car, &detail);
    CHECK((0u != profile.f.valid) && (25u == profile.f.distance_cm));
    CHECK((profile.f.width_cm >= 8u) && (profile.f.width_cm <= 22u));

    /* Box beside the bottle on the right: not merged into it, right side
     * blocked, go LEFT.
     */
    count   = host_load_scan(points, box_right, 9u);
    profile = obstacle_profile_build(points, count, &car, &detail);
    CHECK((0u != profile.f.valid) && (28u == profile.f.distance_cm));
    CHECK((profile.f.width_cm <= 22u) && (0u != profile.f.right_blocked));
    CHECK((0u == profile.f.left_blocked) && (0u != profile.f.side_left));
    count   = host_load_scan(points, box_right2, 9u);
    profile = obstacle_profile_build(points, count, &car, &detail);
    CHECK((0u != profile.f.valid) && (0u != profile.f.side_left));
    CHECK((0u != profile.f.right_blocked) && (detail.b_right_unseen));
    CHECK((0u == profile.f.left_blocked) && (!detail.b_left_unseen));
    count   = host_load_scan(points, box_left, 13u);
    profile = obstacle_profile_build(points, count, &car, &detail);
    CHECK((0u != profile.f.left_blocked) && (0u == profile.f.right_blocked));
    CHECK(0u == profile.f.side_left);
}

/*!
 * @brief Motion calibration maths: along_mm per count and track width.
 */
static void
host_test_motion_calc (void)
{
    float32_t const       mm_per_count = 0.4f;
    float32_t const       width        = 130.0f;
    float32_t const       per_degree   = ((PI_F * width) / 360.0f)
                                         / mm_per_count;
    /* Cast: 400 degrees of counts, a few hundred, fits int32_t. */
    int32_t const         total        = (int32_t) (400.0f * per_degree);
    motion_calc_tracker_t tracker;

    CHECK(fabsf(motion_calc_mm_per_count(60.0f, 25.0f, 700.0f, 15.0f)
                - 0.5f) < 1e-6f);
    CHECK(motion_calc_mm_per_count(60.0f, 50.0f, 700.0f, 15.0f) <= 0.0f);
    motion_calc_tracker_init(&tracker);

    for (int32_t count = 0; count < total; count++)
    {
        float32_t heading = fmodf(count / per_degree, 360.0f);
        bool      b_black = fminf(fabsf(heading - 4.6f),
                                  fabsf(heading - 184.6f)) < 1.5f;

        (void) motion_calc_tracker_add(&tracker, count, b_black, 3u);
    }

    CHECK(2u == tracker.found);
    CHECK(fabsf(motion_calc_track_width(tracker.mids[1] - tracker.mids[0],
                                        mm_per_count) - width) < 1.0f);
}

/*!
 * @brief Line logic: steering sign, lost, crossing/junction, off track.
 */
static void
host_test_line (void)
{
    uint16_t const       white[LINE_LOGIC_SENSORS]     = {200u, 200u, 200u};
    uint16_t const       black[LINE_LOGIC_SENSORS]     = {3800u, 3800u,
                                                          3800u};
    uint16_t const       under_mid[LINE_LOGIC_SENSORS]  = {200u, 3800u,
                                                           200u};
    uint16_t const       under_edge[LINE_LOGIC_SENSORS] = {3800u, 200u,
                                                           200u};
    uint16_t const       both[LINE_LOGIC_SENSORS]       = {3800u, 3800u,
                                                           200u};
    uint16_t const       dark[LINE_LOGIC_SENSORS]       = {4000u, 4000u,
                                                           4000u};
    line_logic_calib_t   cal;
    line_logic_t         logic;
    packed_line_status_t status;
    float32_t            error = 1.0f;
    uint32_t             junctions = 0u;

    line_logic_calib_begin(&cal);
    line_logic_calib_feed(&cal, white);
    line_logic_calib_feed(&cal, black);
    CHECK((line_logic_calib_finish(&cal)) && (cal.outer_ok));
    line_logic_init(&logic, &cal, 0u);

    status = line_logic_update(&logic, white, 10u, 0.0f, &error);
    CHECK((0u == status.f.lost) && (fabsf(error) < 1e-6f));   /* Centred. */
    status = line_logic_update(&logic, under_mid, 20u, 1.0f, &error);
    CHECK((error > 0.5f)                                    /* Left: +. */
          && (packed_sign_extend(status.f.error, LINE_ERROR_BITS) > 7));
    status = line_logic_update(&logic, under_edge, 30u, 2.0f, &error);
    CHECK((error < -0.5f)                                   /* Right: -. */
          && (packed_sign_extend(status.f.error, LINE_ERROR_BITS) < -7)
          && (0u == status.f.last_side));
    status = line_logic_update(&logic, white, 40u, 3.0f, &error);
    CHECK(0u == status.f.lost);
    status = line_logic_update(&logic, white, 800u, 4.0f, &error);
    CHECK(0u != status.f.lost);                           /* Blind 700 ms. */

    /* Crossing: both black -> crossing; a junction after 12 along_mm, once. */
    line_logic_reset(&logic, 1000u);

    for (uint32_t step = 0u; step < 10u; step++)
    {
        status = line_logic_update(&logic, both, 1000u + (step * 10u),
                                   100.0f + (step * 2.0f), &error);
        CHECK(0u != status.f.crossing);
        junctions += status.f.junction;
    }

    CHECK(1u == junctions);

    /* Off track: all dark for 600 ms. */
    line_logic_reset(&logic, 2000u);
    status = line_logic_update(&logic, dark, 2000u, 200.0f, &error);
    CHECK(0u == status.f.off_track);
    status = line_logic_update(&logic, dark, 2700u, 201.0f, &error);
    CHECK(0u != status.f.off_track);
}

/*!
 * @brief MQTT frames: round trip, spare bits, the reference frame bytes,
 * and command validation.
 */
static void
host_test_frames (void)
{
    /* The frame the PC decoder (tools/decode_frames.py) is checked with. */
    static uint8_t const expected[TELEMETRY_FRAME_BYTES] =
    {
        0x39u, 0x09u, 0xA1u, 0x4Du, 0x7Eu, 0xFFu, 0xF5u,
        0x0Cu, 0x63u, 0x7Fu, 0xF3u, 0x91u, 0xFFu, 0x80u
    };
    frame_telemetry_t sent =
    {
        .seq = 200u, .state = STATE_FOLLOW, .stop_reason = STOP_PICKED_UP,
        .pending_nav = NAV_RIGHT, .faults = FAULT_IMU | FAULT_WIFI_LOST,
        .speed_left = -321, .speed_right = 1023, .distance_cm = 54321u,
        .line_error = -15, .line_lost = true, .crossing = false,
        .off_track = true, .obstacle_cm = 511u, .pitch_half_deg = -100,
        .barcode_symbol = 35u, .hump_peak_mm = 255u
    };
    frame_telemetry_t got;
    frame_command_t   command;
    uint8_t           buf[TELEMETRY_FRAME_BYTES];
    uint8_t           byte;

    frame_pack_telemetry(&sent, buf);
    memset(&got, 0, sizeof(got));
    CHECK(frame_unpack_telemetry(buf, &got));
    CHECK((200u == got.seq) && (STATE_FOLLOW == got.state)
          && (STOP_PICKED_UP == got.stop_reason));
    CHECK((NAV_RIGHT == got.pending_nav)
          && ((FAULT_IMU | FAULT_WIFI_LOST) == got.faults));
    CHECK((-321 == got.speed_left) && (1023 == got.speed_right)
          && (54321u == got.distance_cm));
    CHECK((-15 == got.line_error) && (got.line_lost) && (!got.crossing)
          && (got.off_track));
    CHECK((511u == got.obstacle_cm) && (-100 == got.pitch_half_deg));
    CHECK((35u == got.barcode_symbol) && (255u == got.hump_peak_mm));
    CHECK(0u == (buf[TELEMETRY_FRAME_BYTES - 1u] & 0x7Fu)); /* Spare bits. */
    CHECK(0 == memcmp(buf, expected, sizeof(buf)));    /* Wire unchanged. */
    printf("sample telemetry frame: ");

    for (uint32_t index = 0u; index < TELEMETRY_FRAME_BYTES; index++)
    {
        printf("%02x", buf[index]);
    }

    printf("\n");

    byte = frame_pack_command(RCMD_NAV, NAV_LEFT);
    CHECK((frame_unpack_command(&byte, 1u, &command))
          && (RCMD_NAV == command.f.cmd) && (NAV_LEFT == command.f.arg));
    /* Cast: the expected command byte, built by hand. */
    CHECK(command.raw == (uint8_t) ((RCMD_NAV << 5u) | NAV_LEFT));
    byte = frame_pack_command(RCMD_NAV, 7u);
    CHECK(!frame_unpack_command(&byte, 1u, &command));      /* Bad nav.  */
    byte = 0u;
    CHECK(!frame_unpack_command(&byte, 1u, &command));      /* No command. */
}

/*!
 * @brief The live frame and the barcode capture parts (tools/live.py).
 */
static void
host_test_live_frames (void)
{
    frame_live_t live =
    {
        .seq = 7u, .state = STATE_FOLLOW, .ir_edge = 4095u,
        .ir_center = 1234u, .ir_outer = 5000u, .line_error = -7,
        .line_lost = false, .crossing = true, .barcode_busy = true,
        .speed_left = -150, .speed_right = 2000, .distance_mm = 65535u,
        .roll_10th_deg = -512, .lift_10th_mm = 600u, .steady = true,
        .obstacle_cm = 25u, .mag_x = -1300, .mag_y = 3000
    };
    frame_barcode_header_t header =
    {
        .capture = 33u, .part = 2u, .parts = 3u, .count = 300u,
        .symbol = 10u, .by_time = false, .strong_peaks = 15u
    };
    uint16_t samples[BARCODE_PART_SAMPLES];
    uint8_t  buf[BARCODE_PART_MAX_BYTES];
    uint16_t bitpos = 0u;
    uint16_t length;
    bool     b_same = true;

    frame_pack_live(&live, buf);
    CHECK((1u == frame_bits_get(buf, &bitpos, 3u))
          && (7u == frame_bits_get(buf, &bitpos, 8u))
          && (STATE_FOLLOW == frame_bits_get(buf, &bitpos, STATE_BITS)));
    CHECK((4095u == frame_bits_get(buf, &bitpos, 12u))
          && (1234u == frame_bits_get(buf, &bitpos, 12u))
          && (4095u == frame_bits_get(buf, &bitpos, 12u)));   /* Clamped. */
    CHECK((-7 == frame_bits_get_signed(buf, &bitpos, LINE_ERROR_BITS))
          && (0u == frame_bits_get(buf, &bitpos, 1u))
          && (1u == frame_bits_get(buf, &bitpos, 1u))
          && (1u == frame_bits_get(buf, &bitpos, 1u)));
    CHECK((-150 == frame_bits_get_signed(buf, &bitpos, SPEED_FIELD_BITS))
          && (1023 == frame_bits_get_signed(buf, &bitpos,
                                            SPEED_FIELD_BITS)));
    CHECK((65535u == frame_bits_get(buf, &bitpos, 16u))
          && (-512 == frame_bits_get_signed(buf, &bitpos, IMU_TILT_BITS))
          && (511u == frame_bits_get(buf, &bitpos, IMU_LIFT_BITS))
          && (1u == frame_bits_get(buf, &bitpos, 1u))
          && (25u == frame_bits_get(buf, &bitpos, 9u)));
    CHECK((-1300 == frame_bits_get_signed(buf, &bitpos, 12u))
          && (2047 == frame_bits_get_signed(buf, &bitpos, 12u))); /* Clamp. */
    CHECK((149u == bitpos) && (0u == (buf[LIVE_FRAME_BYTES - 1u] & 0x07u)));
    printf("sample live frame: ");

    for (uint32_t index = 0u; index < LIVE_FRAME_BYTES; index++)
    {
        printf("%02x", buf[index]);
    }

    printf("\n");

    for (uint32_t index = 0u; index < BARCODE_PART_SAMPLES; index++)
    {
        /* Cast: test readings 0..4095 that use every bit. */
        samples[index] = (uint16_t) ((index * 1021u) & 0xFFFu);
    }

    length = frame_pack_barcode_part(&header, samples, 44u, buf);
    CHECK((BARCODE_HEADER_BYTES + 66u) == length);       /* 44 x 12 bits. */
    bitpos = 0u;
    CHECK((1u == frame_bits_get(buf, &bitpos, 3u))
          && (1u == frame_bits_get(buf, &bitpos, 5u))     /* 33 wraps.  */
          && (2u == frame_bits_get(buf, &bitpos, 4u))
          && (3u == frame_bits_get(buf, &bitpos, 4u))
          && (300u == frame_bits_get(buf, &bitpos, 11u))
          && (10u == frame_bits_get(buf, &bitpos, 6u))
          && (0u == frame_bits_get(buf, &bitpos, 1u))
          && (15u == frame_bits_get(buf, &bitpos, 6u)));
    bitpos = BARCODE_HEADER_BYTES * 8u;

    for (uint32_t index = 0u; index < 44u; index++)
    {
        b_same = b_same && (samples[index]
                            == frame_bits_get(buf, &bitpos, 12u));
    }

    CHECK(b_same);
    CHECK(BARCODE_PART_MAX_BYTES
          == frame_pack_barcode_part(&header, samples, 500u, buf));

    {
        frame_raw_header_t   raw_header = { .capture = 3u, .part = 31u,
                                            .parts = 32u, .total = 2048u };
        packed_barcode_raw_t raw[2];
        uint8_t              raw_buf[BARCODE_RAW_PART_MAX_BYTES];

        raw[0].raw       = 0u;
        raw[0].f.value   = 4000u;
        raw[0].f.d_left  = packed_to_field(-8, BARCODE_DELTA_BITS);
        raw[0].f.d_right = packed_to_field(7, BARCODE_DELTA_BITS);
        raw[1].raw       = 0u;
        raw[1].f.value   = 17u;
        raw[1].f.d_left  = packed_to_field(1, BARCODE_DELTA_BITS);
        raw[1].f.d_right = packed_to_field(-1, BARCODE_DELTA_BITS);
        CHECK((BARCODE_RAW_HEADER_BYTES + 5u)
              == frame_pack_barcode_raw_part(&raw_header, raw, 2u, raw_buf));
        bitpos = 0u;
        CHECK((1u == frame_bits_get(raw_buf, &bitpos, 3u))
              && (3u == frame_bits_get(raw_buf, &bitpos, 5u))
              && (31u == frame_bits_get(raw_buf, &bitpos, 6u))
              && (32u == frame_bits_get(raw_buf, &bitpos, 6u))
              && (2048u == frame_bits_get(raw_buf, &bitpos, 12u)));
        CHECK((4000u == frame_bits_get(raw_buf, &bitpos, 12u))
              && (-8 == frame_bits_get_signed(raw_buf, &bitpos, 4u))
              && (7 == frame_bits_get_signed(raw_buf, &bitpos, 4u))
              && (17u == frame_bits_get(raw_buf, &bitpos, 12u))
              && (1 == frame_bits_get_signed(raw_buf, &bitpos, 4u))
              && (-1 == frame_bits_get_signed(raw_buf, &bitpos, 4u)));
        printf("sample raw part: ");

        for (uint32_t index = 0u; index < (BARCODE_RAW_HEADER_BYTES + 5u);
             index++)
        {
            printf("%02x", raw_buf[index]);
        }

        printf("\n");
    }
}

/*!
 * @brief Packed records: signed fields, widths and the fault mask.
 */
static void
host_test_packing (void)
{
    packed_motion_cmd_t  cmd  = { .raw = 0u };
    packed_line_status_t line = { .raw = 0u };
    packed_imu_status_t  imu  = { .raw = 0u };

    cmd.f.left  = packed_to_field(-1023, SPEED_FIELD_BITS);
    cmd.f.right = packed_to_field(1023, SPEED_FIELD_BITS);
    cmd.f.mode  = MOTION_DUTY;
    CHECK((-1023 == packed_sign_extend(cmd.f.left, SPEED_FIELD_BITS))
          && (1023 == packed_sign_extend(cmd.f.right, SPEED_FIELD_BITS))
          && (MOTION_DUTY == cmd.f.mode));
    line.f.error = packed_to_field(-15, LINE_ERROR_BITS);
    CHECK(-15 == packed_sign_extend(line.f.error, LINE_ERROR_BITS));
    imu.f.pitch_half_deg = packed_to_field(-128, IMU_PITCH_BITS);
    imu.f.yaw_rate_dps   = packed_to_field(511, IMU_YAW_BITS);
    CHECK((-128 == packed_sign_extend(imu.f.pitch_half_deg, IMU_PITCH_BITS))
          && (511 == packed_sign_extend(imu.f.yaw_rate_dps, IMU_YAW_BITS)));
    CHECK(0u == imu.f.accel_16th_g);              /* Neighbours untouched. */
    CHECK(-7 == packed_clamp_i32(-9, -7, 7));

    faults_set(FAULT_NO_ECHO | FAULT_IMU);
    faults_clear(FAULT_IMU);
    CHECK((FAULT_NO_ECHO == faults_get()) && (faults_any(FAULT_NO_ECHO))
          && (!faults_any(FAULT_IMU)));
}

/*** end of file ***/
