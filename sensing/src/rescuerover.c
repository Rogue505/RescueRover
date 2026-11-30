/*
 * RescueRover - Sensing & Detecting Subsystem (Raspberry Pi Pico 2 / RP2350)
 *
 * Core 0: MLX90640 thermal camera, SEN0395 radar, GP2Y1010 smoke sensor,
 *         thermal+radar fusion, detection logic, Pi 4 link / test display.
 * Core 1: ICS-43434 I2S microphone (PIO), voice-band loudness.
 *
 * Packets are one JSON object per line. In TEST_MODE nothing is sent to the
 * Pi 4; a readable dashboard is printed on the Pico's USB serial instead.
 */
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pico/multicore.h"
#include "hardware/uart.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"

#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"

/* ==========================================================================
 * SETTINGS
 * ==========================================================================
 * Pin map (Pico 2 physical pin in brackets)
 *   Pi 4 link   GP0 [1] TX -> Pi RXD,  GP1 [2] RX <- Pi TXD,  GND [3]
 *   MLX90640    GP4 [6] SDA,  GP5 [7] SCL               (I2C0, 3V3)
 *   SEN0395     GP8 [11] TX -> radar RX, GP9 [12] RX <- radar TX (5 V)
 *               GP6 [9] optional radar GPIO2 (presence output)
 *   ICS-43434   GP10 [14] BCLK, GP11 [15] WS, GP12 [16] SD (SEL to GND)
 *   GP2Y1010    GP15 [20] LED via 1k -> 2N3904, GP26 [31] Vo via 10k/20k
 *   GP25        on-board LED: slow blink = OK, fast blink = alert
 */

/* ---- Mode ---------------------------------------------------------------- */
#define TEST_MODE              1     /* 1 = Pi 4 not connected: show results on
                                        USB serial. 0 = send packets to Pi 4. */
#define TEST_SHOW_JSON         0     /* test mode: also print raw packets      */
#define TEST_SHOW_HEATMAP      1     /* test mode: draw thermal frames as text */
#define TEST_PRINT_MS          500   /* dashboard refresh period               */
#define TEST_WAIT_FOR_USB_MS   5000  /* wait for serial monitor at power-up    */

/* ---- Pi 4 link (UART0) ---------------------------------------------------- */
#define LINK_UART              uart0
#define LINK_TX_PIN            0
#define LINK_RX_PIN            1
#define LINK_BAUD              460800
#define STATUS_PERIOD_MS       250
#define FRAME_PERIOD_MS        1000

/* ---- MLX90640 thermal camera (I2C0) --------------------------------------- */
#define THERM_I2C              i2c0
#define THERM_SDA_PIN          4
#define THERM_SCL_PIN          5
#define THERM_I2C_HZ           400000
#define THERM_ADDR             0x33
#define THERM_REFRESH_CODE     0x03   /* 4 Hz sub-pages = 2 Hz full frames */
#define THERM_EMISSIVITY       0.95f
#define THERM_TA_SHIFT         8.0f   /* Melexis value for open air */
#define THERM_W                32
#define THERM_H                24
#define THERM_HFOV_DEG         55.0f
#define THERM_FLIP_H           0      /* 1 if left/right come out mirrored */
#define THERM_BODY_MIN_C       28.0f
#define THERM_BODY_MAX_C       40.0f
#define THERM_BODY_ABOVE_MEAN  1.5f   /* must be this much warmer than scene */
#define THERM_MIN_BLOB         4      /* pixels needed without radar support */
#define THERM_HOTSPOT_C        60.0f  /* fire risk */

/* ---- SEN0395 mmWave radar (UART1) ----------------------------------------- */
#define RADAR_UART             uart1
#define RADAR_TX_PIN           8
#define RADAR_RX_PIN           9
#define RADAR_IO_PIN           6
#define RADAR_USE_IO_PIN       0
#define RADAR_BAUD             115200
#define RADAR_RANGE_UNITS      60     /* x 0.15 m = 9 m */
#define RADAR_STALE_MS         3000

/* ---- Thermal + radar fusion ----------------------------------------------- */
#define FUSION_MIN_BLOB_WITH_RADAR 2      /* smaller blob accepted when radar sees someone */
#define FUSION_RADAR_HOLD_MS       2500
#define FUSION_THERMAL_MIN_HITS    2      /* of the last 4 checks */
#define FUSION_OBJECT_MS           10000  /* warm + radar silent this long = object */
#define SOUND_CONF_BONUS           8      /* % added when the mic also hears sound */
#define SOUND_ONLY_CONF            20     /* % when sound is the only clue */
#define CONF_MAX                   98     /* never claim 100% */

/* ---- ICS-43434 microphone (PIO0, core 1) ---------------------------------- */
#define MIC_PIO                pio0
#define MIC_BCLK_PIN           10     /* WS must be BCLK + 1 */
#define MIC_DATA_PIN           12
#define MIC_SAMPLE_RATE        32000
#define MIC_WINDOW_MS          50
#define MIC_HPF_HZ             85.0f
#define MIC_LPF_HZ             4000.0f
#define MIC_DBFS_TO_SPL        120.0f /* 94 dB SPL reads -26 dBFS */
#define MIC_ALERT_ABOVE_AMB_DB 10.0f
#define MIC_ALERT_MIN_SPL      45.0f
#define MIC_BAR_MIN_DB         30.0f
#define MIC_BAR_MAX_DB         100.0f
#define SOUND_LOW_DB           3.0f   /* indicator: dB above background */
#define SOUND_MED_DB           6.0f   /* HIGH = sound alert (10 dB)      */

/* ---- GP2Y1010AU0F smoke sensor -------------------------------------------- */
#define SMOKE_LED_PIN          15
#define SMOKE_ADC_PIN          26
#define SMOKE_ADC_INPUT        0
#define SMOKE_DIVIDER_GAIN     1.5f   /* undo 10k/20k divider */
#define SMOKE_ADC_VREF         3.3f
#define SMOKE_PERIOD_US        10000  /* datasheet: pulse every 10 ms   */
#define SMOKE_SAMPLE_DELAY_US  280    /* datasheet: sample 0.28 ms in   */
#define SMOKE_PULSE_US         320    /* datasheet: 0.32 ms LED pulse   */
#define SMOKE_AVG_SAMPLES      25     /* 250 ms average                 */
#define SMOKE_WARMUP_MS        5000   /* learn clean air, no alarms     */
#define SMOKE_SENS_V_PER_MG    5.0f
#define SMOKE_LOW_MG_M3        0.05f  /* indicator LOW                  */
#define SMOKE_MED_MG_M3        0.10f  /* indicator MEDIUM               */
#define SMOKE_ALARM_MG_M3      0.15f  /* indicator HIGH = alarm         */
#define SMOKE_CLEAR_MG_M3      0.10f  /* alarm clears below this        */
#define SMOKE_ALARM_COUNT      4      /* readings in a row (1 s)        */
#define SMOKE_BAR_MAX_MG_M3    0.50f

/* ---- Misc ----------------------------------------------------------------- */
#define STATUS_LED_PIN         25
#define WATCHDOG_MS            2000

#if TEST_MODE
#define NOTE "# "
#else
#define NOTE ""
#endif

/* ==========================================================================
 * TYPES
 * ========================================================================== */
typedef enum { IND_NONE = 0, IND_LOW, IND_MEDIUM, IND_HIGH } indicator_t;
static const char *IND_NAMES[]  = { "NONE", "LOW", "MEDIUM", "HIGH" };

typedef struct {
    bool     ok, new_frame;
    uint32_t frame_count;
    float    ta, t_min, t_max, t_mean;
    int      max_row, max_col, body_pixels, blob_pixels;
    float    blob_bearing;           /* deg, negative = left */
    bool     person, hotspot;
} thermal_result_t;

typedef struct {
    bool     ok, present;
    uint32_t last_msg_ms, msg_count;
} radar_result_t;

typedef struct {
    bool        ok, sound, stuck;    /* stuck = data line never changes */
    int32_t     raw_min, raw_max;    /* raw samples, last window */
    float       spl_db, peak_db, ambient_db;
    int         level, alert_mark;   /* 0..100 bar and alert position */
    indicator_t ind;
} mic_result_t;

typedef struct {
    bool        ok, warming_up, alarm;
    float       vo, baseline_v, density;
    int         level, alarm_mark;   /* 0..100 bar and alarm position */
    indicator_t ind;
} smoke_result_t;

typedef enum {
    FUSION_NONE = 0, FUSION_WARM_OBJECT, FUSION_RADAR_ONLY,
    FUSION_THERMAL_ONLY, FUSION_CONFIRMED
} fusion_state_t;
static const char *FUSION_NAMES[] = {
    "NONE", "WARM_OBJECT", "RADAR_ONLY", "THERMAL_ONLY", "CONFIRMED"
};

typedef struct {
    fusion_state_t state;
    int        confidence;
    bool       has_bearing, thermal_seen, radar_seen;
    float      bearing;
    int        min_blob_used;
    uint32_t   thermal_only_ms;
    const char *hint;
} fusion_result_t;

typedef enum { ALERT_NONE = 0, ALERT_POSSIBLE, ALERT_LIKELY } survivor_alert_t;
static const char *ALERT_NAMES[] = { "NONE", "POSSIBLE", "LIKELY" };

static thermal_result_t g_therm;
static radar_result_t   g_radar;
static mic_result_t     g_mic;
static smoke_result_t   g_smoke;
static fusion_result_t  g_fusion;
static uint32_t g_seq = 0;
static bool g_send_frames = true;
static bool g_show_json = TEST_SHOW_JSON;
static bool g_show_map  = TEST_SHOW_HEATMAP;
static bool g_show_dash = true;
static bool g_radar_loop = false;   /* LOOP ON: send test text out GP8 */

static inline uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

/* ==========================================================================
 * MLX90640 I2C DRIVER (functions the Melexis library calls)
 * ========================================================================== */
#define I2C_TIMEOUT_US 100000

void MLX90640_I2CInit(void)
{
    i2c_init(THERM_I2C, THERM_I2C_HZ);
    gpio_set_function(THERM_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(THERM_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(THERM_SDA_PIN);
    gpio_pull_up(THERM_SCL_PIN);
}

/* Pico SDK refuses reserved address 0x00; the reset is optional. */
int MLX90640_I2CGeneralReset(void) { return 0; }

void MLX90640_I2CFreqSet(int freq_khz) { i2c_set_baudrate(THERM_I2C, (uint)freq_khz * 1000u); }

int MLX90640_I2CRead(uint8_t addr, uint16_t start, uint16_t count, uint16_t *data)
{
    uint8_t cmd[2] = { (uint8_t)(start >> 8), (uint8_t)(start & 0xFF) };
    if (i2c_write_timeout_us(THERM_I2C, addr, cmd, 2, true, I2C_TIMEOUT_US) != 2)
        return -1;
    uint8_t *bytes = (uint8_t *)data;
    int n = (int)count * 2;
    if (i2c_read_timeout_us(THERM_I2C, addr, bytes, (size_t)n, false,
                            I2C_TIMEOUT_US + (uint32_t)n * 30u) != n)
        return -1;
    for (int i = 0; i < count; i++)            /* big-endian -> native */
        data[i] = (uint16_t)((bytes[2 * i] << 8) | bytes[2 * i + 1]);
    return 0;
}

int MLX90640_I2CWrite(uint8_t addr, uint16_t reg, uint16_t value)
{
    uint8_t buf[4] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
                       (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    if (i2c_write_timeout_us(THERM_I2C, addr, buf, 4, false, I2C_TIMEOUT_US) != 4)
        return -1;
    uint16_t check = 0;
    if (MLX90640_I2CRead(addr, reg, 1, &check) != 0) return -1;
    return (check == value) ? 0 : -2;
}

/* ==========================================================================
 * THERMAL CAMERA - frame capture + warm-blob detection
 * ========================================================================== */
#define NPIX (THERM_W * THERM_H)

static float          s_pixels[NPIX];
static paramsMLX90640 s_params;
static uint16_t       s_ee[832];
static uint16_t       s_frame[835];
static bool           s_therm_ok = false;
static uint32_t       s_frames = 0;
static uint8_t        s_mask[NPIX];
static uint16_t       s_stack[NPIX];

/* Largest 4-connected group of body pixels; returns size, sets centre column. */
static int largest_blob(float *centroid_col)
{
    int best = 0;
    float best_c = (THERM_W - 1) / 2.0f;
    for (int start = 0; start < NPIX; start++) {
        if (!s_mask[start]) continue;
        int sp = 0, size = 0, col_sum = 0;
        s_stack[sp++] = (uint16_t)start;
        s_mask[start] = 0;
        while (sp) {
            int p = s_stack[--sp], r = p / THERM_W, c = p % THERM_W;
            size++;
            col_sum += c;
            const int nr[4] = { r - 1, r + 1, r, r };
            const int nc[4] = { c, c, c - 1, c + 1 };
            for (int k = 0; k < 4; k++) {
                if (nr[k] < 0 || nr[k] >= THERM_H || nc[k] < 0 || nc[k] >= THERM_W) continue;
                int q = nr[k] * THERM_W + nc[k];
                if (s_mask[q]) { s_mask[q] = 0; s_stack[sp++] = (uint16_t)q; }
            }
        }
        if (size > best) { best = size; best_c = (float)col_sum / (float)size; }
    }
    *centroid_col = best_c;
    return best;
}

static bool thermal_init(void)
{
    MLX90640_I2CInit();
    sleep_ms(80);
    if (MLX90640_SetRefreshRate(THERM_ADDR, THERM_REFRESH_CODE) != 0) return false;
    if (MLX90640_SetChessMode(THERM_ADDR) != 0) return false;
    if (MLX90640_DumpEE(THERM_ADDR, s_ee) != 0) return false;
    int ep = MLX90640_ExtractParameters(s_ee, &s_params);
    if (ep != 0)   /* only flags factory-marked bad pixels; corrected below */
        printf(NOTE "thermal: EEPROM reports deviating pixels (code %d) - corrected in software\n", ep);
    memset(s_pixels, 0, sizeof s_pixels);
    s_therm_ok = true;
    return true;
}

/* Non-blocking: only reads when the camera flags a new sub-page. */
static bool thermal_poll(thermal_result_t *r)
{
    r->ok = s_therm_ok;
    r->new_frame = false;
    if (!s_therm_ok) return false;

    uint16_t status;
    if (MLX90640_I2CRead(THERM_ADDR, 0x8000, 1, &status) != 0) { r->ok = false; return false; }
    if (!(status & 0x0008)) return false;
    if (MLX90640_GetFrameData(THERM_ADDR, s_frame) < 0) { r->ok = false; return false; }

    float ta = MLX90640_GetTa(s_frame, &s_params);
    MLX90640_CalculateTo(s_frame, &s_params, THERM_EMISSIVITY, ta - THERM_TA_SHIFT, s_pixels);
    MLX90640_BadPixelsCorrection(s_params.brokenPixels,  s_pixels, 1, &s_params);
    MLX90640_BadPixelsCorrection(s_params.outlierPixels, s_pixels, 1, &s_params);
    s_frames++;

    float tmin = 1e9f, tmax = -1e9f, sum = 0;
    int max_i = 0;
    for (int i = 0; i < NPIX; i++) {
        float t = s_pixels[i];
        if (isnan(t)) { t = ta; s_pixels[i] = t; }
        sum += t;
        if (t < tmin) tmin = t;
        if (t > tmax) { tmax = t; max_i = i; }
    }
    float mean = sum / NPIX;

    int body = 0;
    for (int i = 0; i < NPIX; i++) {
        float t = s_pixels[i];
        bool b = t >= THERM_BODY_MIN_C && t <= THERM_BODY_MAX_C &&
                 t >= mean + THERM_BODY_ABOVE_MEAN;
        s_mask[i] = b;
        body += b;
    }

    float centroid_col;
    int blob = largest_blob(&centroid_col);
    float bearing = (centroid_col - (THERM_W - 1) / 2.0f) * (THERM_HFOV_DEG / THERM_W);
#if THERM_FLIP_H
    bearing = -bearing;
#endif

    r->new_frame    = true;
    r->frame_count  = s_frames;
    r->ta           = ta;
    r->t_min        = tmin;
    r->t_max        = tmax;
    r->t_mean       = mean;
    r->max_row      = max_i / THERM_W;
    r->max_col      = max_i % THERM_W;
    r->body_pixels  = body;
    r->blob_pixels  = blob;
    r->blob_bearing = blob ? bearing : 0.0f;
    r->person       = blob >= THERM_MIN_BLOB;
    r->hotspot      = tmax >= THERM_HOTSPOT_C;
    return true;
}

/* ==========================================================================
 * SEN0395 mmWave RADAR - "$JYBSS,1, , , *" = present, "$JYBSS,0..." = none
 * ========================================================================== */
static char s_radar_line[64];
static int  s_radar_len = 0;
static uint32_t s_radar_bytes = 0;      /* every byte received  */
static char     s_radar_last[64] = "";  /* last line, any type  */

static void radar_poll(radar_result_t *r);

/* Send one command; the reply ("Done"/"Error") is read by radar_poll and
 * shows on the dashboard as the radar's last line. */
static void radar_cmd(const char *cmd)
{
    uart_puts(RADAR_UART, cmd);
    uart_puts(RADAR_UART, "\r\n");
    for (int i = 0; i < 15; i++) { sleep_ms(10); radar_poll(&g_radar); }
    watchdog_update();
}

#define RADAR_KEY "0x45670123 0xCDEF89AB 0x956128C6 0xDF54AC89"

/* USB "RADAR SETUP": set the 9 m range and save it in the radar (needed
 * once - the radar refuses sensorStart while it has unsaved settings). */
static void radar_setup(void)
{
    char cmd[40];
    radar_cmd("sensorStop");
    snprintf(cmd, sizeof cmd, "detRangeCfg -1 0 %d", RADAR_RANGE_UNITS);
    radar_cmd(cmd);
    radar_cmd("saveCfg " RADAR_KEY);
    radar_cmd("sensorStart");
}

/* USB "RADAR RESET": restore the radar's factory settings, then start it. */
static void radar_factory_reset(void)
{
    radar_cmd("sensorStop");
    radar_cmd("factoryReset " RADAR_KEY);
    radar_cmd("sensorStart");
}

static void radar_init(void)
{
    uart_init(RADAR_UART, RADAR_BAUD);
    gpio_set_function(RADAR_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(RADAR_RX_PIN, GPIO_FUNC_UART);
    uart_set_format(RADAR_UART, 8, 1, UART_PARITY_NONE);
#if RADAR_USE_IO_PIN
    gpio_init(RADAR_IO_PIN);
    gpio_set_dir(RADAR_IO_PIN, GPIO_IN);
#endif
    while (now_ms() < 3000) sleep_ms(10);   /* let the radar finish booting */
    radar_cmd("sensorStart");               /* "Error" = already running */
}

static void radar_poll(radar_result_t *r)
{
    while (uart_is_readable(RADAR_UART)) {
        char c = uart_getc(RADAR_UART);
        s_radar_bytes++;
        if (c == '\r') continue;
        if (c == '\n') {
            s_radar_line[s_radar_len] = '\0';
            if (s_radar_len > 0) {                     /* keep a printable copy */
                for (int i = 0; i <= s_radar_len; i++) {
                    char ch = s_radar_line[i];
                    s_radar_last[i] = (ch == '\0' || (ch >= 32 && ch <= 126)) ? ch : '?';
                }
            }
            s_radar_len = 0;
            const char *j = strstr(s_radar_line, "$JYBSS,");   /* may follow a prompt */
            if (j && (j[7] == '0' || j[7] == '1')) {
                r->present = j[7] == '1';
                r->last_msg_ms = now_ms();
                r->msg_count++;
            }
        } else if (s_radar_len < (int)sizeof s_radar_line - 1) {
            s_radar_line[s_radar_len++] = c;
        } else {
            s_radar_len = 0;
        }
    }
    r->ok = r->msg_count > 0 && (now_ms() - r->last_msg_ms) < RADAR_STALE_MS;
    if (!r->ok) r->present = false;
#if RADAR_USE_IO_PIN
    if (gpio_get(RADAR_IO_PIN)) r->present = true;
#endif
}

/* ==========================================================================
 * ICS-43434 I2S MICROPHONE - PIO receiver + loudness on core 1
 * ==========================================================================
 * PIO program (side-set bits = WS:BCLK), 128 PIO cycles per stereo sample:
 *   0      set x,29      side 00     ; left word, WS low
 *   1  L:  in pins,1     side 01
 *   2      jmp x-- L     side 00
 *   3      in pins,1     side 01
 *   4      nop           side 10     ; WS goes high one bit early (I2S)
 *   5      in pins,1     side 11     ; autopush left word
 *   6      set x,29      side 10     ; right word
 *   7  R:  in pins,1     side 11
 *   8      jmp x-- R     side 10
 *   9      in pins,1     side 11
 *  10      nop           side 00
 *  11      in pins,1     side 01     ; autopush right word, wrap to 0
 */
#define I2S_PROG_LEN   12
#define WINDOW_SAMPLES ((MIC_SAMPLE_RATE * MIC_WINDOW_MS) / 1000)
#define FULL_SCALE     8388608.0f   /* 2^23 */

static uint16_t      s_i2s_instr[I2S_PROG_LEN];
static pio_program_t s_i2s_prog = { .instructions = s_i2s_instr, .length = I2S_PROG_LEN, .origin = -1 };
static PIO  s_pio;
static uint s_sm;

static volatile float    s_level_db = 0.0f;
static volatile float    s_peak_db  = 0.0f;
static volatile uint32_t s_windows  = 0;
static volatile int32_t  s_raw_min  = 0;   /* raw 24-bit range */
static volatile int32_t  s_raw_max  = 0;

static void i2s_build_program(void)
{
#define SS(v) pio_encode_sideset(2, (v))
    const uint16_t in1 = (uint16_t)pio_encode_in(pio_pins, 1);
    uint16_t *p = s_i2s_instr;
    p[0]  = pio_encode_set(pio_x, 29) | SS(0);
    p[1]  = in1                       | SS(1);
    p[2]  = pio_encode_jmp_x_dec(1)   | SS(0);
    p[3]  = in1                       | SS(1);
    p[4]  = pio_encode_nop()          | SS(2);
    p[5]  = in1                       | SS(3);
    p[6]  = pio_encode_set(pio_x, 29) | SS(2);
    p[7]  = in1                       | SS(3);
    p[8]  = pio_encode_jmp_x_dec(7)   | SS(2);
    p[9]  = in1                       | SS(3);
    p[10] = pio_encode_nop()          | SS(0);
    p[11] = in1                       | SS(1);
#undef SS
}

static void i2s_start(PIO pio, uint sm, uint offset)
{
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, offset, offset + I2S_PROG_LEN - 1);
    sm_config_set_sideset(&c, 2, false, false);
    sm_config_set_sideset_pins(&c, MIC_BCLK_PIN);
    sm_config_set_in_pins(&c, MIC_DATA_PIN);
    sm_config_set_in_shift(&c, false, true, 32);       /* MSB first, autopush 32 */
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (float)(MIC_SAMPLE_RATE * 128u));

    pio_gpio_init(pio, MIC_BCLK_PIN);
    pio_gpio_init(pio, MIC_BCLK_PIN + 1);
    pio_gpio_init(pio, MIC_DATA_PIN);
    gpio_set_pulls(MIC_DATA_PIN, false, false);        /* RP2350-E9: use external 100k pull-down */
    pio_sm_set_consecutive_pindirs(pio, sm, MIC_BCLK_PIN, 2, true);
    pio_sm_set_consecutive_pindirs(pio, sm, MIC_DATA_PIN, 1, false);
    pio_sm_init(pio, sm, offset, &c);
    pio_sm_set_enabled(pio, sm, true);
}

static void mic_core1_entry(void)
{
    const float fs   = (float)MIC_SAMPLE_RATE;
    const float hp_a = 1.0f - (2.0f * (float)M_PI * MIC_HPF_HZ / fs);
    const float lp_a = 1.0f - expf(-2.0f * (float)M_PI * MIC_LPF_HZ / fs);
    float hp_x1 = 0, hp_y1 = 0, lp_y = 0, peak = -200.0f;
    double acc = 0;
    int n = 0;
    int32_t win_min = INT32_MAX, win_max = INT32_MIN;
    int32_t l_min = INT32_MAX, l_max = INT32_MIN, r_min = INT32_MAX, r_max = INT32_MIN;
    bool use_right = false;

    for (int i = 0; i < MIC_SAMPLE_RATE / 4; i++) {    /* discard 250 ms start-up */
        (void)pio_sm_get_blocking(s_pio, s_sm);
        (void)pio_sm_get_blocking(s_pio, s_sm);
    }

    while (true) {
        int32_t lraw = (int32_t)pio_sm_get_blocking(s_pio, s_sm) >> 8;  /* 24-bit signed */
        int32_t rraw = (int32_t)pio_sm_get_blocking(s_pio, s_sm) >> 8;
        if (lraw < l_min) l_min = lraw;
        if (lraw > l_max) l_max = lraw;
        if (rraw < r_min) r_min = rraw;
        if (rraw > r_max) r_max = rraw;
        int32_t raw = use_right ? rraw : lraw;   /* SEL low = left, SEL high = right */
        if (raw < win_min) win_min = raw;
        if (raw > win_max) win_max = raw;
        float x = (float)raw;

        float hp = hp_a * (hp_y1 + x - hp_x1);
        hp_x1 = x;
        hp_y1 = hp;
        lp_y += lp_a * (hp - lp_y);

        acc += (double)lp_y * lp_y;
        if (++n >= WINDOW_SAMPLES) {
            float rms = sqrtf((float)(acc / n));
            float spl = 20.0f * log10f(rms / FULL_SCALE + 1e-9f) + MIC_DBFS_TO_SPL;
            if (spl > peak) peak = spl;
            s_level_db = spl;
            s_peak_db  = peak;
            s_raw_min  = win_min;
            s_raw_max  = win_max;
            win_min = INT32_MAX;
            win_max = INT32_MIN;
            /* Use whichever slot the mic answers in; prefer left. */
            bool l_live = l_max != l_min, r_live = r_max != r_min;
            if (l_live)      use_right = false;
            else if (r_live) use_right = true;
            l_min = r_min = INT32_MAX;
            l_max = r_max = INT32_MIN;
            s_windows++;
            if (multicore_fifo_rvalid()) {             /* core 0 read the peak */
                (void)multicore_fifo_pop_blocking();
                peak = -200.0f;
            }
            acc = 0;
            n = 0;
        }
    }
}

static void mic_init(void)
{
    s_pio = MIC_PIO;
    i2s_build_program();
    uint offset = pio_add_program(s_pio, &s_i2s_prog);
    s_sm = (uint)pio_claim_unused_sm(s_pio, true);
    i2s_start(s_pio, s_sm, offset);
    multicore_launch_core1(mic_core1_entry);
}

static int db_to_level(float db)
{
    float lvl = (db - MIC_BAR_MIN_DB) * (100.0f / (MIC_BAR_MAX_DB - MIC_BAR_MIN_DB));
    return lvl < 0 ? 0 : (lvl > 100 ? 100 : (int)lvl);
}

static void mic_poll(mic_result_t *r)
{
    static uint32_t last_windows = 0, last_change_ms = 0;
    static bool ambient_set = false;

    uint32_t now = now_ms();
    uint32_t w = s_windows;
    if (w == last_windows) {
        r->ok = (w > 0) && (now - last_change_ms) < 500 && !r->stuck;
        if (!r->ok) r->ind = IND_NONE;
        return;
    }
    last_windows = w;
    last_change_ms = now;
    r->raw_min = s_raw_min;
    r->raw_max = s_raw_max;
    r->stuck   = (r->raw_min == r->raw_max);   /* no mic: line never changes */
    r->ok      = !r->stuck;
    if (r->stuck) { r->ind = IND_NONE; r->sound = false; return; }
    r->spl_db  = s_level_db;
    r->peak_db = s_peak_db;
    if (multicore_fifo_wready()) multicore_fifo_push_blocking(1);

    /* Background: follow drops fast, rises slowly, freeze during an alert. */
    if (!ambient_set) { r->ambient_db = r->spl_db; ambient_set = true; }
    if (r->spl_db < r->ambient_db) r->ambient_db += 0.20f  * (r->spl_db - r->ambient_db);
    else if (!r->sound)            r->ambient_db += 0.005f * (r->spl_db - r->ambient_db);

    r->sound = r->peak_db >= r->ambient_db + MIC_ALERT_ABOVE_AMB_DB &&
               r->peak_db >= MIC_ALERT_MIN_SPL;

    float rise = r->peak_db - r->ambient_db;
    if (r->sound)                 r->ind = IND_HIGH;
    else if (rise >= SOUND_MED_DB) r->ind = IND_MEDIUM;
    else if (rise >= SOUND_LOW_DB) r->ind = IND_LOW;
    else                           r->ind = IND_NONE;

    float alert_db = r->ambient_db + MIC_ALERT_ABOVE_AMB_DB;
    if (alert_db < MIC_ALERT_MIN_SPL) alert_db = MIC_ALERT_MIN_SPL;
    r->level      = db_to_level(r->spl_db);
    r->alert_mark = db_to_level(alert_db);
}

/* ==========================================================================
 * GP2Y1010AU0F SMOKE SENSOR - 0.32 ms LED pulse every 10 ms, sample at 0.28 ms
 * ========================================================================== */
static uint32_t s_smoke_sum = 0;
static int      s_smoke_count = 0, s_over = 0, s_under = 0;
static float    s_baseline = 10.0f;
static uint32_t s_smoke_start_ms;

static void smoke_init(void)
{
    gpio_init(SMOKE_LED_PIN);
    gpio_set_dir(SMOKE_LED_PIN, GPIO_OUT);
    gpio_put(SMOKE_LED_PIN, 0);
    adc_init();
    adc_gpio_init(SMOKE_ADC_PIN);
    adc_select_input(SMOKE_ADC_INPUT);
    s_smoke_start_ms = now_ms();
}

static bool smoke_tick(smoke_result_t *r)
{
    uint32_t irq = save_and_disable_interrupts();
    gpio_put(SMOKE_LED_PIN, 1);
    busy_wait_us_32(SMOKE_SAMPLE_DELAY_US);
    uint16_t raw = adc_read();
    busy_wait_us_32(SMOKE_PULSE_US - SMOKE_SAMPLE_DELAY_US);
    gpio_put(SMOKE_LED_PIN, 0);
    restore_interrupts(irq);

    s_smoke_sum += raw;
    if (++s_smoke_count < SMOKE_AVG_SAMPLES) return false;

    float vo = ((float)s_smoke_sum / s_smoke_count) * (SMOKE_ADC_VREF / 4095.0f) * SMOKE_DIVIDER_GAIN;
    s_smoke_sum = 0;
    s_smoke_count = 0;

    r->vo = vo;
    r->ok = vo > 0.05f && vo < 4.2f;
    r->warming_up = (now_ms() - s_smoke_start_ms) < SMOKE_WARMUP_MS;

    if (r->ok && vo < s_baseline) s_baseline = vo;     /* clean air = lowest seen */
    r->baseline_v = s_baseline;
    float d = (vo - s_baseline) / SMOKE_SENS_V_PER_MG;
    r->density = d > 0 ? d : 0;

    float lvl = r->density * (100.0f / SMOKE_BAR_MAX_MG_M3);
    r->level = lvl > 100 ? 100 : (int)lvl;
    r->alarm_mark = (int)(SMOKE_ALARM_MG_M3 * (100.0f / SMOKE_BAR_MAX_MG_M3) + 0.5f);

    if (r->warming_up || !r->ok) {
        r->alarm = false;
        r->ind = IND_NONE;
        s_over = s_under = 0;
        return true;
    }

    if (r->density >= SMOKE_ALARM_MG_M3)      { s_over++;  s_under = 0; }
    else if (r->density <= SMOKE_CLEAR_MG_M3) { s_under++; s_over = 0; }
    if (!r->alarm && s_over  >= SMOKE_ALARM_COUNT) r->alarm = true;
    if ( r->alarm && s_under >= SMOKE_ALARM_COUNT) r->alarm = false;

    if (r->alarm)                             r->ind = IND_HIGH;
    else if (r->density >= SMOKE_MED_MG_M3)   r->ind = IND_MEDIUM;
    else if (r->density >= SMOKE_LOW_MG_M3)   r->ind = IND_LOW;
    else                                      r->ind = IND_NONE;
    return true;
}

/* ==========================================================================
 * THERMAL + RADAR FUSION
 * ==========================================================================
 * Camera gives direction but can't tell a person from a heater; radar senses
 * breathing/movement (living people only) but gives no direction.
 *   warm blob + radar      -> CONFIRMED (camera supplies bearing)
 *   warm blob, radar quiet -> THERMAL_ONLY, then WARM_OBJECT after 10 s
 *   radar, no warm blob    -> RADAR_ONLY (hidden or outside 55 deg view)
 * While radar senses someone the camera accepts a smaller blob (2 px vs 4),
 * so a partly buried or distant person can still be located.
 */
static uint8_t  s_hist = 0;
static uint32_t s_last_radar_ms = 0, s_thermal_only_start = 0;
static bool     s_radar_ever = false, s_thermal_only_timing = false;

static void fusion_update(const thermal_result_t *th, const radar_result_t *rd, fusion_result_t *f)
{
    uint32_t now = now_ms();

    if (rd->ok && rd->present) { s_last_radar_ms = now; s_radar_ever = true; }
    f->radar_seen = rd->ok && s_radar_ever && (now - s_last_radar_ms) < FUSION_RADAR_HOLD_MS;

    f->min_blob_used = f->radar_seen ? FUSION_MIN_BLOB_WITH_RADAR : THERM_MIN_BLOB;
    bool warm_now = th->ok && th->blob_pixels >= f->min_blob_used;
    s_hist = (uint8_t)(((s_hist << 1) | warm_now) & 0x0F);
    int hits = (s_hist & 1) + ((s_hist >> 1) & 1) + ((s_hist >> 2) & 1) + ((s_hist >> 3) & 1);
    f->thermal_seen = hits >= FUSION_THERMAL_MIN_HITS;

    if (f->thermal_seen && !f->radar_seen) {
        if (!s_thermal_only_timing) { s_thermal_only_start = now; s_thermal_only_timing = true; }
        f->thermal_only_ms = now - s_thermal_only_start;
    } else {
        s_thermal_only_timing = false;
        f->thermal_only_ms = 0;
    }

    if (f->thermal_seen && f->radar_seen) {
        f->state = FUSION_CONFIRMED;    f->confidence = 90;
        f->hint = "living person confirmed by camera and radar";
    } else if (f->thermal_seen && rd->ok && f->thermal_only_ms >= FUSION_OBJECT_MS) {
        f->state = FUSION_WARM_OBJECT;  f->confidence = 10;
        f->hint = "warm area with no breathing/movement - probably an object";
    } else if (f->thermal_seen) {
        f->state = FUSION_THERMAL_ONLY; f->confidence = 50;
        f->hint = "warm body shape - waiting for radar to confirm";
    } else if (f->radar_seen) {
        f->state = FUSION_RADAR_ONLY;   f->confidence = 40;
        f->hint = "person sensed but not visible - turn rover or check behind debris";
    } else {
        f->state = FUSION_NONE;         f->confidence = 0;
        f->hint = "no one detected";
    }

    f->has_bearing = f->thermal_seen && th->blob_pixels > 0;
    f->bearing     = f->has_bearing ? th->blob_bearing : 0.0f;
}

/* Score: CONFIRMED 3, THERMAL_ONLY 2, RADAR_ONLY 1, sound +1.
 * >= 3 LIKELY, 1-2 POSSIBLE. Sound also raises the fusion confidence %. */
static survivor_alert_t evaluate(int *score_out)
{
    int score = 0;
    switch (g_fusion.state) {
        case FUSION_CONFIRMED:    score += 3; break;
        case FUSION_THERMAL_ONLY: score += 2; break;
        case FUSION_RADAR_ONLY:   score += 1; break;
        default: break;
    }
    bool heard = g_mic.ok && g_mic.sound;
    if (heard) score += 1;

    /* Keep the % in step with the score: sound raises confidence too.
     * (fusion_update() sets the base % from camera + radar only.) */
    if (heard) {
        if (g_fusion.state == FUSION_NONE) {
            g_fusion.confidence = SOUND_ONLY_CONF;
        } else if (g_fusion.state != FUSION_WARM_OBJECT) {
            g_fusion.confidence += SOUND_CONF_BONUS;
            if (g_fusion.confidence > CONF_MAX) g_fusion.confidence = CONF_MAX;
        }
    }
    *score_out = score;
    return score >= 3 ? ALERT_LIKELY : (score >= 1 ? ALERT_POSSIBLE : ALERT_NONE);
}

static bool fire_warning(void) { return g_smoke.alarm || (g_therm.ok && g_therm.hotspot); }

/* ==========================================================================
 * PI 4 LINK  (test mode: packets go to USB only if JSON output is on)
 * ========================================================================== */
static void link_init(void)
{
#if !TEST_MODE
    uart_init(LINK_UART, LINK_BAUD);
    gpio_set_function(LINK_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(LINK_RX_PIN, GPIO_FUNC_UART);
    uart_set_format(LINK_UART, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(LINK_UART, true);
#endif
}

static void link_send(const char *s, size_t n)
{
#if TEST_MODE
    if (g_show_json) { printf("%.*s", (int)n, s); stdio_flush(); }
#else
    uart_write_blocking(LINK_UART, (const uint8_t *)s, n);
#endif
}

static void reply(const char *s) { link_send(s, strlen(s)); }

/* PING, FRAMES ON/OFF from the Pi (or USB). Test display commands from USB. */
static void handle_command(const char *line, bool from_usb)
{
    if      (!strcmp(line, "PING"))       reply("{\"type\":\"pong\"}\n");
    else if (!strcmp(line, "FRAMES ON"))  { g_send_frames = true;  reply("{\"type\":\"ack\",\"frames\":1}\n"); }
    else if (!strcmp(line, "FRAMES OFF")) { g_send_frames = false; reply("{\"type\":\"ack\",\"frames\":0}\n"); }
    else if (!from_usb)                   return;
    else if (!strcmp(line, "JSON ON"))    g_show_json = true;
    else if (!strcmp(line, "JSON OFF"))   g_show_json = false;
    else if (!strcmp(line, "MAP ON"))     g_show_map = true;
    else if (!strcmp(line, "MAP OFF"))    g_show_map = false;
    else if (!strcmp(line, "DASH ON"))    g_show_dash = true;
    else if (!strcmp(line, "DASH OFF"))   g_show_dash = false;
    else if (!strcmp(line, "LOOP ON"))    g_radar_loop = true;
    else if (!strcmp(line, "LOOP OFF"))   g_radar_loop = false;
    else if (!strcmp(line, "RADAR SETUP")) { radar_setup();         printf("# radar: range saved, started - watch its last line\n"); }
    else if (!strcmp(line, "RADAR RESET")) { radar_factory_reset(); printf("# radar: factory reset sent - watch its last line\n"); }
    else { printf("# unknown '%s' (PING, FRAMES/JSON/MAP/DASH/LOOP ON|OFF, RADAR SETUP|RESET)\n", line); return; }
    if (from_usb) printf("# ok: %s\n", line);
}

typedef struct { char buf[32]; int len; } line_rx_t;

static void line_feed(line_rx_t *lr, int c, bool from_usb)
{
    if (c != '\n' && c != '\r') {
        if (lr->len < (int)sizeof lr->buf - 1) lr->buf[lr->len++] = (char)toupper(c);
        return;
    }
    if (lr->len == 0) return;
    lr->buf[lr->len] = '\0';
    lr->len = 0;
    handle_command(lr->buf, from_usb);
}

static void poll_commands(void)
{
    static line_rx_t usb_rx, pi_rx;
    int c;
    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) line_feed(&usb_rx, c, true);
#if !TEST_MODE
    while (uart_is_readable(LINK_UART)) line_feed(&pi_rx, (unsigned char)uart_getc(LINK_UART), false);
#else
    (void)pi_rx;
#endif
}

static void send_status(survivor_alert_t alert, int score)
{
    char buf[900];
    int n = snprintf(buf, sizeof buf,
        "{\"type\":\"status\",\"seq\":%lu,\"t_ms\":%lu,"
        "\"survivor\":\"%s\",\"score\":%d,\"fire_warning\":%d,"
        "\"fusion\":{\"state\":\"%s\",\"confidence\":%d,\"has_bearing\":%d,\"bearing\":%.1f,"
            "\"min_blob\":%d,\"thermal_seen\":%d,\"radar_seen\":%d,\"hint\":\"%s\"},"
        "\"thermal\":{\"ok\":%d,\"ta\":%.1f,\"min\":%.1f,\"max\":%.1f,\"mean\":%.1f,"
            "\"max_rc\":[%d,%d],\"blob\":%d,\"bearing\":%.1f,\"person\":%d,\"hotspot\":%d},"
        "\"radar\":{\"ok\":%d,\"present\":%d},"
        "\"mic\":{\"ok\":%d,\"spl\":%.1f,\"peak\":%.1f,\"ambient\":%.1f,\"level\":%d,"
            "\"alert_mark\":%d,\"ind\":\"%s\",\"ind_lvl\":%d,\"sound\":%d},"
        "\"smoke\":{\"ok\":%d,\"warmup\":%d,\"vo\":%.3f,\"voc\":%.3f,\"mg_m3\":%.3f,\"level\":%d,"
            "\"alarm_mark\":%d,\"ind\":\"%s\",\"ind_lvl\":%d,\"alarm\":%d}}\n",
        (unsigned long)g_seq++, (unsigned long)now_ms(),
        ALERT_NAMES[alert], score, fire_warning(),
        FUSION_NAMES[g_fusion.state], g_fusion.confidence, g_fusion.has_bearing, g_fusion.bearing,
        g_fusion.min_blob_used, g_fusion.thermal_seen, g_fusion.radar_seen, g_fusion.hint,
        g_therm.ok, g_therm.ta, g_therm.t_min, g_therm.t_max, g_therm.t_mean,
        g_therm.max_row, g_therm.max_col, g_therm.blob_pixels, g_therm.blob_bearing,
        g_therm.person, g_therm.hotspot,
        g_radar.ok, g_radar.present,
        g_mic.ok, g_mic.spl_db, g_mic.peak_db, g_mic.ambient_db, g_mic.level,
        g_mic.alert_mark, IND_NAMES[g_mic.ind], g_mic.ind, g_mic.sound,
        g_smoke.ok, g_smoke.warming_up, g_smoke.vo, g_smoke.baseline_v, g_smoke.density,
        g_smoke.level, g_smoke.alarm_mark, IND_NAMES[g_smoke.ind], g_smoke.ind, g_smoke.alarm);
    if (n > 0 && n < (int)sizeof buf) link_send(buf, (size_t)n);
}

/* Frame: 768 temperatures x10 as integers (~3.5 kB). */
static void send_frame(void)
{
    static char buf[NPIX * 5 + 96];
    int n = snprintf(buf, sizeof buf, "{\"type\":\"frame\",\"n\":%lu,\"w\":%d,\"h\":%d,\"scale\":10,\"data\":[",
                     (unsigned long)g_therm.frame_count, THERM_W, THERM_H);
    for (int i = 0; i < NPIX; i++) {
        int v = (int)(s_pixels[i] * 10.0f + (s_pixels[i] >= 0 ? 0.5f : -0.5f));
        n += snprintf(buf + n, sizeof buf - (size_t)n, i ? ",%d" : "%d", v);
    }
    n += snprintf(buf + n, sizeof buf - (size_t)n, "]}\n");
    link_send(buf, (size_t)n);
}

/* ==========================================================================
 * USB DASHBOARD (test display on the Pico's serial monitor)
 * ==========================================================================
 * Bar: '#' = level, '-' = empty, '|' = alert/alarm threshold.
 */
static void make_bar(char *out, int level, int mark)
{
    const int W = 30;
    int filled = level * W / 100, m = mark * W / 100;
    if (m > W - 1) m = W - 1;
    out[0] = '[';
    for (int i = 0; i < W; i++) out[1 + i] = (i == m) ? '|' : (i < filled ? '#' : '-');
    out[1 + W] = ']';
    out[2 + W] = '\0';
}

static void print_dashboard(survivor_alert_t alert, int score)
{
    char bar[40];
    printf("\n==== t=%6.1fs  seq %lu %sfw 1.4 ==========\n",
           now_ms() / 1000.0f, (unsigned long)g_seq, TEST_MODE ? "[TEST MODE] " : "");
    printf("SURVIVOR  %-8s (score %d)\n", ALERT_NAMES[alert], score);

    printf("TARGET    %-12s %3d%%  ", FUSION_NAMES[g_fusion.state], g_fusion.confidence);
    if (g_fusion.has_bearing) printf("bearing %+5.1f deg  ", g_fusion.bearing);
    printf("- %s\n", g_fusion.hint);

    if (g_therm.ok)
        printf("  thermal max %5.1fC mean %5.1fC  blob %3d px (need %d)  %s\n",
               g_therm.t_max, g_therm.t_mean, g_therm.blob_pixels, g_fusion.min_blob_used,
               g_fusion.thermal_seen ? "WARM BODY" : "-");
    else
        printf("  thermal NOT CONNECTED\n");
    if (g_radar.ok)
        printf("  radar   %s\n", g_fusion.radar_seen ? "PRESENCE (breathing/movement)" : "no presence");
    else if (s_radar_bytes == 0)
        printf("  radar   NOT CONNECTED - 0 bytes received (check 5 V, GND, radar TX -> GP9)\n");
    else
        printf("  radar   TALKING BUT NOT SENSING - %lu bytes, last line: '%s' (type RADAR SETUP)\n",
               (unsigned long)s_radar_bytes, s_radar_last);

    make_bar(bar, g_mic.level, g_mic.alert_mark);
    if (g_mic.ok)
        printf("SOUND     %s %5.1f dB (bg %4.1f)  raw %ld..%ld\n", bar, g_mic.spl_db,
               g_mic.ambient_db, (long)g_mic.raw_min, (long)g_mic.raw_max);
    else if (g_mic.stuck)
        printf("SOUND     %s  NOT CONNECTED - data line stuck at %ld (check SD -> GP12, 3V3, GND)\n",
               bar, (long)g_mic.raw_min);
    else
        printf("SOUND     %s  NOT CONNECTED - no data from PIO\n", bar);

    make_bar(bar, g_smoke.level, g_smoke.alarm_mark);
    if (!g_smoke.ok)
        printf("SMOKE     %s  NOT CONNECTED (no 5 V?)\n", bar);
    else if (g_smoke.warming_up)
        printf("SMOKE     %s %5.3f mg/m3  WARMING UP\n", bar, g_smoke.density);
    else
        printf("SMOKE     %s %5.3f mg/m3\n", bar, g_smoke.density);

    if (g_smoke.alarm)
        printf("*** FIRE WARNING: smoke alarm - withdraw rover ***\n");
    if (g_therm.ok && g_therm.hotspot)
        printf("*** FIRE WARNING: hot spot %.0f C in view - withdraw rover ***\n", g_therm.t_max);
    stdio_flush();
}

static void print_heatmap(void)
{
    static const char shades[] = " .:-=+*#%@";
    float lo = s_pixels[0], hi = s_pixels[0];
    for (int i = 1; i < NPIX; i++) {
        if (s_pixels[i] < lo) lo = s_pixels[i];
        if (s_pixels[i] > hi) hi = s_pixels[i];
    }
    float span = (hi - lo) > 0.5f ? (hi - lo) : 0.5f;
    printf("\n# heat map %lu: %.1f C (' ') to %.1f C ('@')%s\n",
           (unsigned long)g_therm.frame_count, lo, hi,
           g_fusion.thermal_seen ? "  <- WARM BODY" : "");
    for (int r = 0; r < THERM_H; r++) {
        char row[THERM_W * 2 + 1];
        for (int c = 0; c < THERM_W; c++) {
            int k = (int)((s_pixels[r * THERM_W + c] - lo) / span * 9.0f + 0.5f);
            k = k < 0 ? 0 : (k > 9 ? 9 : k);
            row[2 * c] = row[2 * c + 1] = shades[k];
        }
        row[THERM_W * 2] = '\0';
        printf("# %s\n", row);
    }
    stdio_flush();
}

/* ==========================================================================
 * MAIN
 * ========================================================================== */
int main(void)
{
    stdio_init_all();
    gpio_init(STATUS_LED_PIN);
    gpio_set_dir(STATUS_LED_PIN, GPIO_OUT);
    gpio_put(STATUS_LED_PIN, 1);

    link_init();
#if TEST_MODE
    for (int ms = 0; ms < TEST_WAIT_FOR_USB_MS && !stdio_usb_connected(); ms += 10) sleep_ms(10);
    sleep_ms(200);
    printf("\n# RescueRover sensing subsystem - Pico 2\n"
           "# *** TEST MODE: Pi 4 link off, results shown here ***\n"
           "# Commands: PING, FRAMES ON|OFF, JSON ON|OFF, MAP ON|OFF, DASH ON|OFF, LOOP ON|OFF,\n#           RADAR SETUP, RADAR RESET\n#\n");
#else
    sleep_ms(1500);
    printf("\nRescueRover sensing subsystem - Pico 2 (Pi 4 link on UART0)\n");
#endif

    smoke_init();
    radar_init();
    mic_init();
    bool therm_ok = thermal_init();
    g_therm.ok = therm_ok;
    printf(NOTE "thermal: %s\n", therm_ok ? "MLX90640 ready" : "NOT FOUND - check wiring / I2C address");
    if (!therm_ok) {                       /* list what is on the I2C bus */
        int found = 0;
        printf(NOTE "I2C0 scan (GP4/GP5):");
        for (int a = 0x08; a <= 0x77; a++) {
            uint8_t b;
            if (i2c_read_timeout_us(THERM_I2C, (uint8_t)a, &b, 1, false, 2000) >= 0) {
                printf(" 0x%02X", a);
                found++;
            }
        }
        printf("%s", found ? "\n" : " nothing found\n");
    }

    reply("{\"type\":\"boot\",\"fw\":\"rescuerover-sense 1.4\"}\n");
    watchdog_enable(WATCHDOG_MS, true);

    uint64_t next_smoke  = time_us_64();
    uint64_t next_status = next_smoke + STATUS_PERIOD_MS * 1000ull;
    uint64_t next_frame  = next_smoke + FRAME_PERIOD_MS * 1000ull;
    uint64_t next_dash   = next_smoke + TEST_PRINT_MS * 1000ull;
    uint32_t last_frame_sent = 0, led_ms = 0;
    survivor_alert_t alert = ALERT_NONE;
    int score = 0;

    while (true) {
        watchdog_update();
        uint64_t now = time_us_64();

        if (now >= next_smoke) {
            smoke_tick(&g_smoke);
            next_smoke += SMOKE_PERIOD_US;
            if (now > next_smoke) next_smoke = now + SMOKE_PERIOD_US;  /* keep 10 ms spacing */
        }

        radar_poll(&g_radar);
        mic_poll(&g_mic);
        poll_commands();
        if (therm_ok) thermal_poll(&g_therm);

        if (now >= next_status) {
            next_status += STATUS_PERIOD_MS * 1000ull;
            fusion_update(&g_therm, &g_radar, &g_fusion);
            alert = evaluate(&score);
            send_status(alert, score);
        }

        if (g_show_dash && now >= next_dash) {
            next_dash = now + TEST_PRINT_MS * 1000ull;
            print_dashboard(alert, score);
        }

        if (therm_ok && now >= next_frame) {
            next_frame += FRAME_PERIOD_MS * 1000ull;
            if (g_therm.frame_count != last_frame_sent) {
                last_frame_sent = g_therm.frame_count;
                if (g_send_frames && (!TEST_MODE || g_show_json)) send_frame();
                if (TEST_MODE && g_show_map) print_heatmap();
            }
        }

        uint32_t ms = now_ms();
        static uint32_t kick_ms = 0;          /* radar talks but is stopped: restart */
        if (!g_radar_loop && s_radar_bytes > 0 && !g_radar.ok && ms - kick_ms >= 5000) {
            kick_ms = ms;
            uart_puts(RADAR_UART, "sensorStart\r\n");
        }
        static uint32_t loop_ms = 0;          /* LOOP ON: GP8 -> jumper -> GP9 test */
        if (g_radar_loop && ms - loop_ms >= 500) {
            loop_ms = ms;
            uart_puts(RADAR_UART, "LOOPBACK OK\r\n");
        }
        uint32_t half = (alert != ALERT_NONE || fire_warning()) ? 100 : 500;
        if (ms - led_ms >= half) {
            led_ms = ms;
            gpio_xor_mask(1u << STATUS_LED_PIN);
        }
    }
}
