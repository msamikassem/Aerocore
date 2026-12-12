/**
 * @file flight_log.c
 * @brief Flight recorder. See flight_log.h for how to use it.
 *
 * Each sample is stored as small integers to keep it at 40 bytes:
 *
 *   t      ms since the recording started
 *   roll   pitch            attitude estimate, 0.01 deg
 *   p q r                   gyro rates, 0.1 deg/s
 *   sr sp sy                roll / pitch / yaw stick, -1000..1000
 *   thr                     throttle stick, 0..1000
 *   m1..m4                  motor outputs, 0..10000 (= 0..1)
 *   ir ip iy                roll / pitch / yaw I terms, x10000
 *   at                      autotune state (see at_state_t)
 *   f                       flags: 1 = armed, 2 = autotune paused,
 *                                  4 = manual tuning on, 8 = acro mode
 */
#include "flight_log.h"
#include "autotune.h"
#include "manual_tune.h"

#include <string.h>

#ifdef AT_HOST_BUILD
  #include <stdio.h>
  #define FL_PRINT(...)   printf(__VA_ARGS__)
  #define FL_NOW_MS()     at_host_millis()
#else
  #include "stm32f4xx_hal.h"
  #include "usb_comm.h"
  #define FL_PRINT(...)   usb_printf(__VA_ARGS__)
  #define FL_NOW_MS()     HAL_GetTick()
#endif

#define FL_QUIET_MS     60000U      /* debug prints pause this long after a dump */

typedef struct
{
    uint32_t t;
    int16_t  roll, pitch;
    int16_t  p, q, r;
    int16_t  sr, sp, sy, thr;
    int16_t  m[4];
    int16_t  ir, ip, iy;
    uint8_t  at, f;
} fl_sample_t;

static fl_sample_t buf[FL_SAMPLES];
static uint16_t    head;            /* next slot to write                   */
static uint16_t    count;           /* valid samples (<= FL_SAMPLES)         */
static uint8_t     recording;       /* 1 = armed and recording               */
static uint8_t     dumping;         /* 1 = printing, do not start recording  */
static float       t_rec;           /* seconds since the recording started   */
static float       t_next;          /* time of the next sample               */
static uint32_t    quiet_until;     /* debug prints quiet until this tick    */
static uint8_t     quiet;
static float       g_kp, g_ki, g_kd, g_ykp, g_yki;   /* gains in use, last sample */

static int16_t clamp16(float v)
{
    if (v >  32767.0f) return  32767;
    if (v < -32767.0f) return -32767;
    return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static float stick_norm(uint16_t raw)
{
    float v = ((float)raw - RC_MID) / RC_HALF_RANGE;
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;
    return v;
}

void flight_log_init(void)
{
    memset(buf, 0, sizeof(buf));
    head = 0; count = 0; recording = 0; dumping = 0;
    t_rec = 0.0f; t_next = 0.0f; quiet = 0; quiet_until = 0;
}

void flight_log_record(const Control *c, const uint16_t rc[16], const float rates[3],
                       float roll_rad, float pitch_rad, const float motor[4], float dt)
{
    float thr = ((float)rc[CH_THROTTLE - 1] - CRSF_MIN) / (CRSF_MAX - CRSF_MIN);

    if (!c->armed)
    {
        recording = 0;                    /* keep the samples until next flight */
        return;
    }
    if (!recording)
    {
        if (dumping || thr < FL_START_THR) return;
        head = 0; count = 0;              /* a new flight starts */
        t_rec = 0.0f; t_next = 0.0f;
        recording = 1;
    }

    t_rec += dt;
    if (t_rec < t_next) return;
    t_next += 1.0f / (float)FL_RATE_HZ;
    if (t_next < t_rec) t_next = t_rec;   /* never fall behind after a gap */

    const float R2D = 57.2957795f;
    fl_sample_t *s = &buf[head];
    s->t     = (uint32_t)(t_rec * 1000.0f);
    s->roll  = clamp16(roll_rad  * R2D * 100.0f);
    s->pitch = clamp16(pitch_rad * R2D * 100.0f);
    s->p     = clamp16(rates[0] * R2D * 10.0f);
    s->q     = clamp16(rates[1] * R2D * 10.0f);
    s->r     = clamp16(rates[2] * R2D * 10.0f);
    s->sr    = clamp16(stick_norm(rc[CH_ROLL  - 1]) * 1000.0f);
    s->sp    = clamp16(stick_norm(rc[CH_PITCH - 1]) * 1000.0f);
    s->sy    = clamp16(stick_norm(rc[CH_YAW   - 1]) * 1000.0f);
    s->thr   = clamp16(thr * 1000.0f);
    for (int i = 0; i < 4; i++) s->m[i] = clamp16(motor[i] * 10000.0f);
    s->ir    = clamp16(c->roll_rate.integral  * 10000.0f);
    s->ip    = clamp16(c->pitch_rate.integral * 10000.0f);
    s->iy    = clamp16(c->yaw_rate.integral   * 10000.0f);

    g_kp = c->roll_rate.kp; g_ki = c->roll_rate.ki; g_kd = c->roll_rate.kd;
    g_ykp = c->yaw_rate.kp; g_yki = c->yaw_rate.ki;

    const at_status_t *a = autotune_status();
    s->at    = (uint8_t)a->state;
    s->f     = (uint8_t)(1U | (a->paused ? 2U : 0U) | (manual_tune_active() ? 4U : 0U) |
                         (rc[CH_MODE - 1] > SWITCH_HIGH ? 8U : 0U));

    head = (uint16_t)((head + 1U) % FL_SAMPLES);
    if (count < FL_SAMPLES) count++;
}

void flight_log_dump(void)
{
    dumping = 1;
    uint16_t first = (uint16_t)((head + FL_SAMPLES - count) % FL_SAMPLES);

    FL_PRINT("# Aerocore flight log: %u samples at %u Hz (oldest first)\r\n",
             (unsigned)count, (unsigned)FL_RATE_HZ);
    FL_PRINT("# t ms | roll,pitch 0.01deg | p,q,r 0.1deg/s | sticks -1000..1000 | thr 0..1000\r\n");
    FL_PRINT("# m1..m4 0..10000 | ir,ip,iy x10000 | at autotune state | f 1 armed 2 paused 4 manual 8 acro\r\n");
    FL_PRINT("# gains in use P %.4f I %.4f D %.5f | yaw P %.4f I %.4f | ANGLE_KP %.2f | MAX_ANGLE %.1f\r\n",
             (double)g_kp, (double)g_ki, (double)g_kd, (double)g_ykp, (double)g_yki, (double)ANGLE_KP,
             (double)(MAX_ANGLE_RAD * 57.2957795f));
    FL_PRINT("t,roll,pitch,p,q,r,sr,sp,sy,thr,m1,m2,m3,m4,ir,ip,iy,at,f\r\n");

    for (uint16_t k = 0; k < count; k++)
    {
        const fl_sample_t *s = &buf[(first + k) % FL_SAMPLES];
        FL_PRINT("%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u\r\n",
                 (unsigned long)s->t, s->roll, s->pitch, s->p, s->q, s->r,
                 s->sr, s->sp, s->sy, s->thr, s->m[0], s->m[1], s->m[2], s->m[3],
                 s->ir, s->ip, s->iy, (unsigned)s->at, (unsigned)s->f);
    }
    FL_PRINT("# end\r\n");
    dumping = 0;
}

#ifndef AT_HOST_BUILD
static char    cmd[24];             /* the line being typed                   */
static uint8_t cmd_n;
static uint8_t prev_cr;             /* last byte was \r (to treat \r\n as one) */

/* One typed line is complete (Enter was pressed): act on it. */
static void handle_line(void)
{
    cmd[cmd_n] = 0;
    cmd_n = 0;

    /* lower-case and trim */
    char *p = cmd;
    while (*p == ' ' || *p == '\t') p++;
    for (char *q = p; *q; q++) if (*q >= 'A' && *q <= 'Z') *q = (char)(*q - 'A' + 'a');
    size_t n = strlen(p);
    while (n > 0 && (p[n-1] == ' ' || p[n-1] == '\t')) p[--n] = 0;

    if (strcmp(p, "log") == 0)
    {
        if (recording)
        {
            FL_PRINT("# disarm first: the recorder is still running\r\n");
            return;
        }
        if (count == 0)
        {
            FL_PRINT("# nothing recorded yet (it starts when armed and throttle > 20%%)\r\n");
            return;
        }
        quiet = 1;                          /* keep the screen still for copying */
        flight_log_dump();
        FL_PRINT("# debug prints paused for 60 s so you can copy (press Enter to resume)\r\n");
        quiet_until = HAL_GetTick() + FL_QUIET_MS;
    }
    else
    {
        quiet = 0;                          /* any other line: prints back on */
    }
}

void flight_log_usb_poll(void)
{
    uint8_t ch;
    if (quiet && (int32_t)(HAL_GetTick() - quiet_until) >= 0) quiet = 0;

    /* Serial monitors send Enter as \r, \n or \r\n: any of them ends the
     * line, so "log" works whatever your monitor's line-ending setting is. */
    while (usb_read(&ch))
    {
        if (ch == '\n' && prev_cr) { prev_cr = 0; continue; }   /* the \n of \r\n */
        prev_cr = (ch == '\r');

        if (ch == '\r' || ch == '\n')
        {
            handle_line();
        }
        else if (cmd_n < sizeof(cmd) - 1U)
        {
            cmd[cmd_n++] = (char)ch;
        }
    }
}
#else
void flight_log_usb_poll(void) { }
#endif

uint8_t flight_log_quiet(void)
{
    return quiet;
}
