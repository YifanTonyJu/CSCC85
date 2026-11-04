#ifndef WEEK2_SUPPORT_H
#define WEEK2_SUPPORT_H

/*
 * Week 2 EV3 support routines - ISO C11 implementation.
 * CHANGED: Replaced C++ namespaces, vectors, references, default arguments,
 * chrono, and algorithms with C functions, arrays, pointers, and POSIX I/O.
 * Included only by EV3_Localization.c (one translation unit).
 */
#include "week2_config.h"
#include "project2_config.h"
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

#ifndef EV3_OFFLINE_TEST
extern int *socket_id;
#endif
/* Latched by road/drive checks, not building scans. */
static int p2_red_seen = 0;
static double w2_last_red_rgb[3];
static int w2_last_red_ambient = 0, w2_last_red_valid = 0;
extern int map[400][4], sx, sy;
extern double beliefs[400][4];

/* PROJECT2: hardware faults abort automatic retries. A trace records actual
 * encoder displacements between stops, including in-place road corrections.
 * It permits reversing a boundary excursion without a guessed turn/distance. */
static int p2_hardware_fault = 0;
static int p2_trace_enabled = 0, p2_trace_active = 0, p2_trace_count = 0;
static int p2_trace_l0, p2_trace_r0, p2_trace_origin_l, p2_trace_origin_r;
static double p2_trace[P2_TRACE_CAPACITY][2];
static int w2_encoders(int *left, int *right);
static volatile sig_atomic_t w2_interrupted = 0;
static int w2_connected = 0, w2_calibrated = 0, w2_centred = 0;
static double w2_centre[7][3], w2_spread[7][3];
static const char *const w2_names[7] = {
    "unknown", "black", "blue", "green", "yellow", "red", "white"
};
static const int w2_dx[4] = {0, 1, 0, -1};
static const int w2_dy[4] = {-1, 0, 1, 0};
static int w2_ambient = 0;
static double w2_white_ref[3] = {1, 1, 1};
/* HSV V3: classification uses calibrated H, S and log(V), never RGB distances.
 * RGB remains the physical sensor input and diagnostic output only. */
static void w2_signal_stop(int signum)
{
    (void)signum;
    w2_interrupted = 1;
}

/* POSIX monotonic time and sleep; the language itself is ISO C11. */
static double w2_now(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return -1.0;
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static void w2_sleep(unsigned int microseconds)
{
    struct timespec req, rem;
    req.tv_sec = (time_t)(microseconds / 1000000U);
    req.tv_nsec = (long)(microseconds % 1000000U) * 1000L;
    while (nanosleep(&req, &rem) != 0 && errno == EINTR && !w2_interrupted)
        req = rem;
}

/* Read/write every byte of an RFCOMM message, with a bounded timeout. */
static int w2_transfer(unsigned char *p, size_t n, int output)
{
    double start = w2_now();
    if (start < 0.0 || socket_id == NULL) return 0;
    /* Do not skip a stop command on SIGINT; cleanup still needs I/O. */
    while (n != 0U) {
        double remaining = 2.0 - (w2_now() - start);
        int ms;
        struct pollfd fd;
        int r;
        ssize_t k;
        if (remaining <= 0.0) return 0;
        ms = (int)(remaining * 1000.0);
        if (ms <= 0) ms = 1;
        fd.fd = *socket_id;
        fd.events = (short)(output ? POLLOUT : POLLIN);
        fd.revents = 0;
        r = poll(&fd, 1, ms);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0 || (fd.revents & (POLLERR | POLLHUP | POLLNVAL))) return 0;
        if (output)
            k = send(*socket_id, p, n, MSG_NOSIGNAL);
        else
            k = recv(*socket_id, p, n, 0);
        if (k < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
        if (k <= 0) return 0;
        p += (size_t)k;
        n -= (size_t)k;
    }
    return n == 0U;
}

/*
 * The original EV3 direct-command frame is preserved byte for byte.
 * Reply: 2-byte length, 2-byte ID, 1-byte status, global bytes.
 */
static int w2_command(const unsigned char *ops, size_t ops_len, int globals,
                      unsigned char *data, size_t data_capacity)
{
    unsigned char q[1024], reply[1024], length[2];
    unsigned int id, length_field;
    size_t q_len;
    if (!w2_connected || ops_len > sizeof(q) - 7U || globals < 0 ||
        globals > 1021 || (size_t)globals > data_capacity ||
        (globals != 0 && data == NULL)) return 0;

    id = (unsigned int)message_id_counter++ & 65535U;
    q_len = 7U + ops_len;
    length_field = (unsigned int)(q_len - 2U);
    q[0] = (unsigned char)(length_field & 255U);
    q[1] = (unsigned char)(length_field >> 8);
    q[2] = (unsigned char)id;
    q[3] = (unsigned char)(id >> 8);
    q[4] = 0;
    q[5] = (unsigned char)globals;
    q[6] = (unsigned char)((unsigned int)globals >> 8);
    if (ops_len != 0U) memcpy(q + 7, ops, ops_len);
    if (!w2_transfer(q, q_len, 1) || !w2_transfer(length, 2, 0)) { p2_hardware_fault=1; return 0; }
    length_field = (unsigned int)length[0] + 256U * (unsigned int)length[1];
    if (length_field < 3U || length_field > sizeof(reply) ||
        length_field != (unsigned int)globals + 3U) { p2_hardware_fault=1; return 0; }
    if (!w2_transfer(reply, length_field, 0)) { p2_hardware_fault=1; return 0; }
    if (reply[0] != (unsigned char)id || reply[1] != (unsigned char)(id >> 8) ||
        reply[2] != 2U) { p2_hardware_fault=1; return 0; }
    if (globals != 0) memcpy(data, reply + 3, (size_t)globals);
    return 1;
}

static void w2_append_i32(unsigned char *buffer, size_t *length, int value)
{
    uint32_t u = (uint32_t)value;
    int k;
    buffer[(*length)++] = 0x83;
    for (k = 0; k < 4; ++k) buffer[(*length)++] = (unsigned char)(u >> (8 * k));
}

static int32_t w2_unpack_i32(const unsigned char *b)
{
    uint32_t u = 0;
    int k;
    int32_t v;
    for (k = 0; k < 4; ++k) u |= (uint32_t)b[k] << (8 * k);
    memcpy(&v, &u, sizeof(v));
    return v;
}

static int w2_stop(void)
{
    const unsigned char ops[] = {
        0xA3, 0, (unsigned char)((1U << W2_LEFT_PORT) | (1U << W2_RIGHT_PORT)), 1
    };
    /* PROJECT2: snapshot only after braking, never recursively issue a stop. */
    int ok = w2_command(ops, sizeof(ops), 0, NULL, 0);
    if (p2_trace_active) {
        int l, r;
        p2_trace_active=0;
        if (!ok || !w2_encoders(&l,&r) || p2_trace_count>=P2_TRACE_CAPACITY) {
            p2_hardware_fault=1;
            return 0;
        }
        p2_trace[p2_trace_count][0]=(double)l-p2_trace_l0;
        p2_trace[p2_trace_count++][1]=(double)r-p2_trace_r0;
    }
    return ok;
}

static int w2_encoders(int *left, int *right)
{
    const unsigned char ops[] = {
        0xB3, 0, W2_LEFT_PORT, 0x60, 0xB3, 0, W2_RIGHT_PORT, 0x64
    };
    unsigned char out[8];
    if (!w2_command(ops, sizeof(ops), 8, out, sizeof(out))) return 0;
    *left = (int)w2_unpack_i32(out) * W2_LEFT_SIGN;
    *right = (int)w2_unpack_i32(out + 4) * W2_RIGHT_SIGN;
    return 1;
}

/* CHANGED: Start a bounded EV3 OUTPUT_STEP_SPEED move without waiting for
 * completion. During forward driving, this allows the host to keep sampling
 * the colour sensor and BRAKE immediately on yellow/red/off-road.
 * Each segment has an on-brick end point, so a lost Bluetooth link cannot
 * leave the motors running indefinitely. The C11 code does not modify btcomm.
 */
static int w2_begin_step(double left, double right, int speed)
{
    unsigned char ops[64];
    size_t used = 0;
    double target[2] = {left, right};
    int ports[2] = {W2_LEFT_PORT, W2_RIGHT_PORT};
    int signs[2] = {W2_LEFT_SIGN, W2_RIGHT_SIGN};
    int j;
    if (w2_interrupted) return 0;
    for (j = 0; j < 2; ++j) {
        int steps = (int)lround(fabs(target[j]));
        if (steps == 0) continue;
        ops[used++] = 0xAE; /* OUTPUT_STEP_SPEED */
        ops[used++] = 0;
        ops[used++] = (unsigned char)(1U << ports[j]);
        ops[used++] = 0x81;
        ops[used++] = (unsigned char)(signed char)
            ((target[j] < 0 ? -1 : 1) * signs[j] * speed);
        w2_append_i32(ops, &used, 0);
        w2_append_i32(ops, &used, steps);
        w2_append_i32(ops, &used, 0);
        ops[used++] = 1;
    }
    if (used == 0U) return 1;
    /* PROJECT2: refuse motion rather than lose the return path. */
    if (p2_trace_enabled) {
        if (p2_trace_active || p2_trace_count>=P2_TRACE_CAPACITY ||
            !w2_encoders(&p2_trace_l0,&p2_trace_r0)) {
            p2_hardware_fault=1; return 0;
        }
        if(p2_trace_count==0) {
            p2_trace_origin_l=p2_trace_l0; p2_trace_origin_r=p2_trace_r0;
        }
        p2_trace_active=1;
    }
    if (!w2_command(ops, used, 0, NULL, 0)) {
        (void)w2_stop();
        return 0;
    }
    return 1;
}

/* Encoder-feedback finite moves are still used for centering and turning. */
static int w2_wheels(double left, double right, int speed)
{
    int l0, r0;
    double deadline;
    if (w2_interrupted) return 0;
    if (!w2_encoders(&l0, &r0)) { (void)w2_stop(); return 0; }
    if (!w2_begin_step(left, right, speed)) return 0;
    {
        double start = w2_now();
        if (start < 0.0) { (void)w2_stop(); return 0; }
        deadline = start + 3.0 + fmax(fabs(left), fabs(right)) / 30.0;
    }
    while (!w2_interrupted) {
        int l, r;
        double current = w2_now();
        if (current < 0.0 || current >= deadline) break;
        w2_sleep(20000);
        if (!w2_encoders(&l, &r)) break;
        if (fabs(((double)l - l0) - left) <= 3.0 &&
            fabs(((double)r - r0) - right) <= 3.0) return w2_stop();
    }
    (void)w2_stop();
    p2_hardware_fault=1;
    fprintf(stderr, "Encoder move failed/stalled/interrupted.\n");
    return 0;
}

static int w2_move(double mm)
{
    double deg = mm * 360.0 / (3.141592653589793 * W2_WHEEL_MM);
    return w2_wheels(deg, deg, W2_SPEED);
}

static int w2_rotate(double clockwise)
{
    double deg;
    /* CHANGED: reject an accidentally enormous recovery rotation. */
    if (!isfinite(clockwise) || fabs(clockwise) > 180.0) {
        fprintf(stderr, "Unsafe turn request %.1f degrees rejected.\n", clockwise);
        (void)w2_stop();
        return 0;
    }
    deg = clockwise * W2_TRACK_MM / W2_WHEEL_MM * W2_TURN_SCALE;
    if (fabs(clockwise) >= 30.0)
        fprintf(stderr, "Rotate command: %+.1f robot degrees, %.1f motor degrees each.\n",
                clockwise, fabs(deg));
    return w2_wheels(deg, -deg, W2_TURN_SPEED);
}

/*
 * Matches the supplied EV3_RobotControl/btcomm.c exactly:
 * BT_read_colour_RGBraw_NXT sends READY_RAW (0x99, 0x1C), sensor type 4,
 * mode 5 and three 4-byte global slots. The existing API interprets the
 * reply as four packed 16-bit readings (R, G, B, ambient). Maintain this
 * layout for source compatibility; subtract ambient as that API does.
 */
static int w2_decode_nxt(const unsigned char out[12], double rgb[3])
{
    int v[4], k;
    for (k = 0; k < 4; ++k)
        v[k] = (int)out[2 * k] + 256 * (int)out[2 * k + 1];
    for (k = 0; k < 4; ++k) if (v[k] > 1023) {
        p2_hardware_fault=1;
        fprintf(stderr, "Invalid NXT RGB+A data: %d %d %d %d\n",
                v[0], v[1], v[2], v[3]);
        return 0;
    }
    w2_ambient = v[3];
    for (k = 0; k < 3; ++k) rgb[k] = (double)(v[k] > v[3] ? v[k] - v[3] : 0);
    return 1;
}

static int w2_raw(double rgb[3])
{
    /* The byte sequence below was cross-checked against the provided API. */
    const unsigned char ops[] = {
        0x99, 0x1C, 0, W2_SENSOR_PORT, 4, 5, 3, 0x60, 0x64, 0x68
    };
    unsigned char out[12];
    if (!w2_command(ops, sizeof(ops), 12, out, sizeof(out))) return 0;
    return w2_decode_nxt(out, rgb);
}

static double w2_hue_delta(double a, double b)
{
    return fmod(a - b + 540.0, 360.0) - 180.0;
}

static void w2_hsv(const double rgb[3], double hsv[3])
{
    double r = rgb[0] / w2_white_ref[0];
    double g = rgb[1] / w2_white_ref[1];
    double b = rgb[2] / w2_white_ref[2];
    double hi = fmax(r, fmax(g, b));
    double lo = fmin(r, fmin(g, b));
    double diff = hi - lo;
    hsv[0] = 0;
    hsv[1] = hi > 0 ? diff / hi : 0;
    hsv[2] = hi;
    if (diff > 1e-9) {
        if (hi == r) hsv[0] = 60 * fmod((g - b) / diff, 6.0);
        else if (hi == g) hsv[0] = 60 * ((b - r) / diff + 2);
        else hsv[0] = 60 * ((r - g) / diff + 4);
        if (hsv[0] < 0) hsv[0] += 360;
    }
}

/* A circular hue residual is weighted by both saturations: hue has little
 * meaning near white/grey. Dim black is NOT classified by V alone, because
 * the measured blue patch can be equally dim. V is compared logarithmically
 * to tolerate proportional illumination changes. */
static double w2_hsv_score(const double hsv[3], int c)
{
    double sat = fmin(hsv[1], w2_centre[c][1]);
    double h = sat * w2_hue_delta(hsv[0], w2_centre[c][0]) / w2_spread[c][0];
    double ss = (hsv[1] - w2_centre[c][1]) / w2_spread[c][1];
    double v = (log(hsv[2] + 0.01) - log(w2_centre[c][2] + 0.01)) /
               w2_spread[c][2];
    return h*h + ss*ss + v*v;
}

static int w2_classify(const double rgb[3])
{
    double hsv[3], best = 1e100, second = 1e100;
    int c = 0, i;
    w2_hsv(rgb, hsv);
    if (!isfinite(hsv[2]) || hsv[2] <= 0.0) return 0;
    for (i = 1; i <= 6; ++i) {
        double d = w2_hsv_score(hsv, i);
        if (d < best) { second = best; best = d; c = i; }
        else if (d < second) second = d;
    }
    /* Allow 10% more standardized distance for all six colours.
     * Keep the competing-colour margins unchanged to reject ambiguity. */
    return best <= 43.56 && second >= best + 1.5 && second >= best * 1.3 ? c : 0;
}

/* Context-specific low-light override. V is relative to calibrated white.
 * A valid nonzero reading up to 8% of white is road black or scan green.
 * Calibration and the neutral sensor diagnostic still use w2_classify. */
#define W2_LOW_VALUE_MAX 0.08
static int w2_classify_context(const double rgb[3], int building)
{
    double hsv[3];
    int k;
    for (k = 0; k < 3; ++k)
        if (!isfinite(rgb[k]) || rgb[k] < 0 || rgb[k] > 1023) return 0;
    w2_hsv(rgb, hsv);
    if (!isfinite(hsv[2]) || hsv[2] <= 0.0) return 0;
    if (hsv[2] <= W2_LOW_VALUE_MAX) return building ? 3 : 1;
    return w2_classify(rgb);
}

static int w2_colour_context(int samples, int building)
{
    int votes[7] = {0}, i, best = 1, c;
    if (samples <= 0) return 0;
    for (i = 0; i < samples && !w2_interrupted; ++i) {
        double rgb[3];
        if (!w2_raw(rgb)) return -1;
        c = w2_classify_context(rgb, building);
        if (!building && c == 5) {
            memcpy(w2_last_red_rgb, rgb, sizeof(w2_last_red_rgb));
            w2_last_red_ambient = w2_ambient;
            w2_last_red_valid = 1;
        }
        ++votes[c];
        w2_sleep(15000);
    }
    for (c = 2; c <= 6; ++c) if (votes[c] > votes[best]) best = c;
    return votes[best] > samples / 2 ? best : 0;
}

/* Existing drive, acquisition and road-recovery callers use road context. */
static int w2_colour(int samples)
{
    return w2_colour_context(samples, 0);
}

/* Stationary observations: never turn to compensate for an invalid vote.
 * Transport errors abort immediately; only classification uncertainty retries. */
static int w2_stationary_colour(int building, const char *label)
{
    int attempt;
    for (attempt = 0; attempt < W2_SCAN_ATTEMPTS && !w2_interrupted; ++attempt) {
        int c;
        w2_sleep(attempt == 0 ? W2_SCAN_SETTLE_US : W2_SCAN_RETRY_US);
        if (w2_interrupted) return -1;
        c = w2_colour_context(building ? 9 : 5, building);
        fprintf(stderr, "%s attempt %d/%d: %s (%d)\n", label, attempt+1,
                W2_SCAN_ATTEMPTS, c >= 0 && c <= 6 ? w2_names[c] : "I/O failure", c);
        if (c < 0) return -1;
        if (building ? (c == 2 || c == 3 || c == 6) : c == 1) return c;
        /* A red road check is a boundary, not a reason to keep searching. */
        if (!building && c == 5) return c;
        {
            double rgb[3], hsv[3];
            if (!w2_raw(rgb)) return -1;
            w2_hsv(rgb, hsv);
            fprintf(stderr, "  diagnostic RGB=%.0f,%.0f,%.0f HSV=%.1f,%.3f,%.3f\n",
                    rgb[0],rgb[1],rgb[2],hsv[0],hsv[1],hsv[2]);
        }
    }
    return 0;
}

/* Limited in-place recovery after a stopped road departure. A successful
 * black vote is confirmed by a second batch. This aligns the front sensor
 * with the road; it does not measure the exact road centre or robot yaw.
 * Colour helper: 1=black, 2=yellow, 3=red, 0=not found, -1=I/O failure. */
static int w2_recovery_colour(void)
{
    int c = w2_colour(5);
    if (c < 0 || w2_interrupted) return -1;
    if (c == 5) { p2_red_seen=1; return 3; }
    if (c == 4) return 2;
    if (c == 1) {
        c = w2_colour(5);
        if (c < 0 || w2_interrupted) return -1;
        if (c == 1) return 1;
        if (c == 5) { p2_red_seen=1; return 3; }
        if (c == 4) return 2;
    }
    return 0;
}

/* Recovery-only tuning lives here so replacing this header cannot overwrite
 * experimentally tuned drivecenter/normal turn settings in week2_config.h.
 * These replace the old W2_RECOVER_STEP_DEG/MAX_DEG/SETTLE_US settings.
 * The per-street W2_RECOVER_LIMIT still applies. */
#define W2_ROAD_RECOVERY_SPEED 7
#define W2_ROAD_RECOVERY_STEP_DEG 10.0
#define W2_ROAD_RECOVERY_MAX_DEG 90.0
#define W2_ROAD_RECOVERY_SETTLE_US 250000U

/* Absolute encoder targets keep interrupted probes from accumulating a
 * guessed angle. Both outward and return paths use live colour readings.
 * 0=target reached, 1=black, 2=yellow, 3=red, -1=failure. */
static int w2_recovery_trials = 0;
static int w2_recovery_target(double target_l, double target_r)
{
    double start = w2_now(), deadline;
    int moving = 0, result = -1;
    if (start < 0.0) return -1;
    deadline = start + 15.0;
    while (!w2_interrupted) {
        int l, r, c;
        double now = w2_now(), dl, dr;
        if (now < 0.0 || now >= deadline) break;
        if (!w2_encoders(&l, &r)) break;
        dl = target_l - l; dr = target_r - r;
        if (!moving) {
            if (fabs(dl) <= 3.0 && fabs(dr) <= 3.0) {
                result = 0; break;
            }
            if (!w2_begin_step(dl, dr, W2_ROAD_RECOVERY_SPEED)) break;
            moving = 1;
        }
        /* Single live sample minimizes travel before braking. Confirmation
         * takes place with the wheels stopped, never while crossing a line. */
        c = w2_colour(1);
        if (c < 0) break;
        if (c == 1 || c == 4 || c == 5) {
            if (!w2_stop()) return -1;
            moving = 0;
            if (c == 5) {
                /* A moving single-sample red candidate only requests a stop.
                 * Latch a boundary after two stationary majority batches. */
                int first, second;
                w2_sleep(W2_ROAD_RECOVERY_SETTLE_US);
                first = w2_colour(5);
                if (first < 0 || w2_interrupted) return -1;
                w2_sleep(W2_ROAD_RECOVERY_SETTLE_US);
                second = w2_colour(5);
                if (second < 0 || w2_interrupted) return -1;
                fprintf(stderr, "Recovery red confirmation: %d, %d (5=red).\n",
                        first, second);
                if (first == 5 && second == 5) {
                    p2_red_seen=1; result=3; break;
                }
                fprintf(stderr, "Transient red rejected; resume bounded probe.\n");
                continue;
            }
            w2_sleep(W2_ROAD_RECOVERY_SETTLE_US);
            c = w2_recovery_colour();
            fprintf(stderr, "Recovery stopped observation=%d.\n", c);
            if (c != 0) { result = c; break; }
            /* Rejected candidate: resume toward the same absolute target. */
            continue;
        }
        if (fabs(dl) <= 3.0 && fabs(dr) <= 3.0) {
            result = 0; break;
        }
    }
    if (!w2_stop()) return -1;
    return w2_interrupted ? -1 : result;
}

/* Context-aware edge correction. Unknown is permitted to trigger a small
 * bounded probe after stationary retries; it is never accepted as road.
 * 1=black, 2=yellow (only when allowed), 0=not found, -1=failure/red.
 * Road checks search +/-90 degrees; intersection centering uses +/-30.
 * All probes retain live colour checks and absolute encoder return targets.
 */
static int w2_edge_recover(int allow_yellow, const char *label)
{
    int attempt, c, l0, r0;
    double angle;
    const int centering = strcmp(label, "Centering") == 0;
    const double max_angle = centering ? 30.0 : 90.0;
    const double step_angle = centering ? 5.0 : 10.0;
    if (!w2_stop()) return -1;
    for (attempt=0; attempt<3 && !w2_interrupted; ++attempt) {
        w2_sleep(W2_ROAD_RECOVERY_SETTLE_US);
        c=w2_recovery_colour();
        fprintf(stderr,"%s stationary %d/3: result=%d.\n",label,attempt+1,c);
        if (c<0 || c==3) return -1;
        if (c==1 || (allow_yellow && c==2)) return c;
        if (c==2) return 0; /* black-only contexts must not cross yellow */
    }
    if (w2_interrupted || !w2_encoders(&l0,&r0)) return -1;
    for (angle=step_angle; angle<=max_angle; angle+=step_angle) {
        int sign, leg;
        for (sign=1; sign>=-1; sign-=2) {
            double d=sign*angle*W2_TRACK_MM/W2_WHEEL_MM*W2_TURN_SCALE;
            for (leg=0; leg<2; ++leg) {
                fprintf(stderr,"%s edge probe: target=%+.1f degrees.\n",
                        label,leg?0.0:sign*angle);
                c=w2_recovery_target(l0+(leg?0.0:d),r0-(leg?0.0:d));
                if(c<0 || c==3) return -1;
                if(c==1 || (allow_yellow && c==2)) {
                    w2_recovery_trials=3;
                    return c;
                }
                if(c==2) return 0;
            }
        }
    }
    fprintf(stderr,"%s: no confirmed road within +/-%.0f degrees; stopped.\n",label,max_angle);
    return 0;
}

/* Require persistent evidence before steering. Unknown-only observations
 * stop the run rather than inventing a direction from uncertain colour. */
/* During road recovery, yellow and black both count as a found road.
 * Normal forward driving still detects yellow intersections separately. */
static int w2_recover_road(void)
{
    double angle;
    int c, attempt, known_off = 0, l0, r0;
    if (!w2_stop()) return -1;
    for (attempt = 0; attempt < 3 && !w2_interrupted; ++attempt) {
        w2_sleep(W2_ROAD_RECOVERY_SETTLE_US);
        c = w2_recovery_colour();
        fprintf(stderr, "Stationary road check %d/3: result=%d.\n", attempt+1,c);
        if (c == 1 || c == 2) {
                    if (c == 2) fprintf(stderr,"Yellow accepted as road during recovery.\n");
                    w2_recovery_trials = 3; return 1;
                }
        if (c != 0) return c;
        c = w2_colour(5);
        if (c < 0) return -1;
        if (c == 5) { p2_red_seen=1; return 3; }
        if (c == 4) { w2_recovery_trials = 3; return 1; }
        if (c == 2 || c == 3 || c == 6) ++known_off;
    }
    if (w2_interrupted || known_off < 2) {
        if (w2_interrupted) return -1;
        c = w2_edge_recover(1, "Uncertain road");
        if (c == 1 || c == 2) { w2_recovery_trials = 3; return 1; }
        return p2_red_seen ? 3 : -1;
    }
    if (!w2_encoders(&l0, &r0)) return -1;
    for (angle = W2_ROAD_RECOVERY_STEP_DEG; angle <= W2_ROAD_RECOVERY_MAX_DEG;
         angle += W2_ROAD_RECOVERY_STEP_DEG) {
        int sign;
        for (sign = 1; sign >= -1; sign -= 2) {
            double d = sign * angle * W2_TRACK_MM / W2_WHEEL_MM * W2_TURN_SCALE;
            int leg;
            for (leg = 0; leg < 2; ++leg) {
                c = w2_recovery_target(l0 + (leg ? 0.0 : d),
                                       r0 - (leg ? 0.0 : d));
                if (c == 1 || c == 2) {
                    if (c == 2) fprintf(stderr,"Yellow accepted as road during recovery.\n");
                    w2_recovery_trials = 3; return 1;
                }
                if (c == 3) {
                    fprintf(stderr, "Red during angled recovery; boundary turn requested.\n");
                    p2_red_seen=1; return 3;
                }
                if (c != 0) return c;
            }
        }
    }
    fprintf(stderr, "Road not found within +/-%.0f degrees; stopped.\n",
            W2_ROAD_RECOVERY_MAX_DEG);
    return 0;
}

/* Finite live-sampled straight motion. 1=yellow, 2=red, 3=complete,
 * 4=off-road (stopped, caller may recover), 0=hardware/timeout failure.
 * Actual encoder travel is reported even when the segment stops early. */
static int w2_drive_segment(double mm, double *travelled)
{
    int left0, right0, result = 0;
    double degrees, deadline, start;
    *travelled = 0.0;
    if (mm <= 0 || mm > W2_DRIVE_SEGMENT_MM || w2_interrupted) return 0;
    if (!w2_encoders(&left0, &right0)) { (void)w2_stop(); return 0; }
    if (w2_recovery_trials > 0) {
        mm = fmin(mm, 12.0);
        fprintf(stderr, "Recovery verification: %.1f mm at speed 10.\n", mm);
    }
    degrees = mm * 360.0 / (3.141592653589793 * W2_WHEEL_MM);
    if (!w2_begin_step(degrees, degrees,
                       w2_recovery_trials > 0 ? 10 : W2_DRIVE_SPEED)) return 0;
    start = w2_now();
    if (start < 0) { (void)w2_stop(); return 0; }
    deadline = start + 3.0 + degrees / 30.0;
    while (!w2_interrupted) {
        int c, l, r;
        double current = w2_now();
        if (current < 0 || current >= deadline) break;
        c = w2_colour(W2_DRIVE_SAMPLES);
        if (c < 0) break;
        if (c == 4) { result = 1; break; }
        if (c == 5) { p2_red_seen=1; result = 2; break; }
        if (c != 1) { result = 4; break; }
        if (!w2_encoders(&l, &r)) break;
        if (((double)l-left0) >= degrees-3.0 && ((double)r-right0) >= degrees-3.0) {
            result = 3; break;
        }
    }
    if (!w2_stop()) return 0;
    {
        int l, r;
        if (!w2_encoders(&l, &r)) return 0;
        *travelled = fmax(0.0, ((double)l-left0 + (double)r-right0) * 0.5) *
                      (3.141592653589793 * W2_WHEEL_MM) / 360.0;
    }
    if (w2_interrupted) return 0;
    if (result == 3 && w2_recovery_trials > 0) --w2_recovery_trials;
    if (result == 1) fprintf(stderr, "Yellow detected: braking at sensor position.\n");
    else if (result == 2) fprintf(stderr, "Red boundary: braking.\n");
    else if (result == 4) fprintf(stderr, "Off-road/uncertain colour: braked before recovery.\n");
    else if (result == 0) fprintf(stderr, "Drive failed/stalled/timed out.\n");
    return result;
}

static int w2_load(void)
{
    FILE *f = fopen(W2_CAL_FILE, "r");
    char magic[32] = {0};
    int ok, c, k;
    w2_calibrated = 0;
    if (!f) return 0;
    ok = fscanf(f, "%31s", magic) == 1 && strcmp(magic, "W2_HSV_ONLY_V3") == 0;
    for (k = 0; ok && k < 3; ++k)
        if (fscanf(f, "%lf", &w2_white_ref[k]) != 1 ||
            !isfinite(w2_white_ref[k]) || w2_white_ref[k] < 10 ||
            w2_white_ref[k] > 1023) ok = 0;
    for (c = 1; ok && c <= 6; ++c) for (k = 0; ok && k < 3; ++k) {
        if (fscanf(f, "%lf%lf", &w2_centre[c][k], &w2_spread[c][k]) != 2 ||
            !isfinite(w2_centre[c][k]) || !isfinite(w2_spread[c][k]) ||
            w2_spread[c][k] <= 0 || w2_centre[c][k] < 0 ||
            (k == 0 && w2_centre[c][k] >= 360) ||
            (k == 1 && w2_centre[c][k] > 1) ||
            (k == 2 && w2_centre[c][k] <= 0)) ok = 0;
    }
    fclose(f);
    w2_calibrated = ok;
    if (!ok) fprintf(stderr, "Old/invalid calibration: recalibrate for HSV V3 (-1 -1).\n");
    else fprintf(stderr, "Loaded HSV-only calibration V3.\n");
    return ok;
}

static int w2_compare_doubles(const void *a, const void *b)
{
    double x = *(const double *)a;
    double y = *(const double *)b;
    return (x > y) - (x < y);
}

static double w2_median(const double *values, int count)
{
    double sorted[40];
    memcpy(sorted, values, (size_t)count * sizeof(double));
    qsort(sorted, (size_t)count, sizeof(double), w2_compare_doubles);
    return (sorted[(count - 1) / 2] + sorted[count / 2]) / 2.0;
}

static int w2_calibration(void)
{
    double samples[7][3][40];
    int c, k, i, tries;
    w2_calibrated = 0;
    for (c = 1; c <= 6; ++c) {
        char line[128];
        double warm[3];
        printf("Place sensor over %s at installed height, keep still, press Enter: ", w2_names[c]);
        fflush(stdout);
        if (!fgets(line, sizeof(line), stdin)) return 0;
        for (i = 0; i < 5; ++i) {
            if (!w2_raw(warm)) return 0;
            w2_sleep(25000);
        }
        /* Ambient-subtracted zero is invalid, even on black. Retry with a
         * finite bound; never teach the classifier that missing light is road. */
        for (i = 0, tries = 0; i < 40 && tries < 160; ++tries) {
            double rgb[3];
            if (w2_interrupted || !w2_raw(rgb)) return 0;
            w2_sleep(25000);
            if (!isfinite(rgb[0]) || !isfinite(rgb[1]) || !isfinite(rgb[2]) ||
                rgb[0] < 0 || rgb[1] < 0 || rgb[2] < 0 ||
                rgb[0] > 1023 || rgb[1] > 1023 || rgb[2] > 1023 ||
                rgb[0] + rgb[1] + rgb[2] <= 0) continue;
            for (k = 0; k < 3; ++k) samples[c][k][i] = rgb[k];
            ++i;
        }
        if (i < 40) {
            fprintf(stderr, "%s: only %d/40 valid samples in 160 attempts; not saved.\n",
                    w2_names[c], i);
            return 0;
        }
        printf("%s RGB median: %.1f %.1f %.1f\n", w2_names[c],
               w2_median(samples[c][0], 40), w2_median(samples[c][1], 40),
               w2_median(samples[c][2], 40));
    }
    for (k = 0; k < 3; ++k) {
        w2_white_ref[k] = w2_median(samples[6][k], 40);
        if (w2_white_ref[k] < 10) {
            fprintf(stderr, "White channel %d too weak; check sensor and white patch.\n", k);
            return 0;
        }
    }
    for (c = 1; c <= 6; ++c) {
        double values[3][40], cs = 0, sn = 0, anchor;
        for (i = 0; i < 40; ++i) {
            double rgb[3] = {
                samples[c][0][i], samples[c][1][i], samples[c][2][i]
            };
            double hsv[3];
            w2_hsv(rgb, hsv);
            for (k = 0; k < 3; ++k) values[k][i] = hsv[k];
            cs += cos(hsv[0] * 3.141592653589793 / 180.0);
            sn += sin(hsv[0] * 3.141592653589793 / 180.0);
        }
        anchor = atan2(sn, cs) * 180.0 / 3.141592653589793;
        for (i = 0; i < 40; ++i)
            values[0][i] = anchor + w2_hue_delta(values[0][i], anchor);
        for (k = 0; k < 3; ++k) {
            w2_centre[c][k] = w2_median(values[k], 40);
            if (k == 2) for (i = 0; i < 40; ++i)
                values[k][i] = log(values[k][i] + 0.01);
            qsort(values[k], 40, sizeof(double), w2_compare_doubles);
            w2_spread[c][k] = fmax(k == 0 ? 10.0 : k == 1 ? 0.06 : 0.25,
                                   (values[k][30] - values[k][10]) / 1.349);
        }
        w2_centre[c][0] = fmod(w2_centre[c][0] + 720.0, 360.0);
        printf("%s HSV centre: H=%.1f S=%.3f V=%.3f; spread(H,S,logV)=%.1f %.3f %.3f\n",
               w2_names[c], w2_centre[c][0], w2_centre[c][1], w2_centre[c][2],
               w2_spread[c][0], w2_spread[c][1], w2_spread[c][2]);
    }
    /* Verify class centres are distinguishable using the actual HSV metric. */
    for (c = 1; c <= 6; ++c) {
        int j;
        for (j = c + 1; j <= 6; ++j) {
            double separation = fmin(w2_hsv_score(w2_centre[c], j),
                                     w2_hsv_score(w2_centre[j], c));
            if (separation < 9.0) {
                fprintf(stderr, "HSV overlap: %s / %s (%.2f); not saved.\n",
                        w2_names[c], w2_names[j], separation);
                return 0;
            }
        }
    }
    /* Keep the original >=36/40 calibration acceptance criterion. */
    for (c = 1; c <= 6; ++c) {
        int good = 0;
        for (i = 0; i < 40; ++i) {
            double rgb[3] = {
                samples[c][0][i], samples[c][1][i], samples[c][2][i]
            };
            if (w2_classify(rgb) == c) ++good;
        }
        printf("%s calibration check: %d/40 correct\n", w2_names[c], good);
        if (good < 36) {
            fprintf(stderr, "Unstable/overlapping %s samples; calibration not saved.\n", w2_names[c]);
            return 0;
        }
    }
    {
        FILE *f = fopen(W2_CAL_FILE ".tmp", "w");
        int ok;
        if (!f) return 0;
        fprintf(f, "W2_HSV_ONLY_V3\n%.9g %.9g %.9g\n",
                w2_white_ref[0], w2_white_ref[1], w2_white_ref[2]);
        for (c = 1; c <= 6; ++c) {
            for (k = 0; k < 3; ++k)
                fprintf(f, "%.9g %.9g ", w2_centre[c][k], w2_spread[c][k]);
            fprintf(f, "\n");
        }
        ok = !ferror(f);
        if (fclose(f) != 0) ok = 0;
        if (ok) ok = rename(W2_CAL_FILE ".tmp", W2_CAL_FILE) == 0;
        if (!ok) remove(W2_CAL_FILE ".tmp");
        w2_calibrated = ok;
        return ok;
    }
}

static int w2_tone(int c)
{
    unsigned char ops[] = {0x94, 1, 15, 0x82, 0, 0, 0x82, 120, 0};
    int hz = 250 + c * 110;
    ops[4] = (unsigned char)hz;
    ops[5] = (unsigned char)(hz >> 8);
    return w2_command(ops, sizeof(ops), 0, NULL, 0);
}

/* Startup acquisition covers every heading, unlike local edge correction.
 * Sweep 0 -> +180 -> 0 -> -180 -> 0, in <=30-degree encoder segments.
 * Live colour checks stop at a confirmed road before a segment completes. */
static int w2_acquire(int allow_yellow)
{
    const double ends[4] = {180.0, 0.0, -180.0, 0.0};
    double angle = 0.0;
    int l0, r0, c, attempt, leg;
    if (!w2_stop()) return 0;
    for (attempt=0; attempt<3 && !w2_interrupted; ++attempt) {
        w2_sleep(W2_ROAD_RECOVERY_SETTLE_US);
        c=w2_recovery_colour();
        fprintf(stderr,"Road acquisition stationary %d/3: result=%d.\n",attempt+1,c);
        if (c<0 || c==3) return 0;
        if (c==1 || (allow_yellow && c==2)) return 1;
        if (c==2) return 0;
    }
    if (w2_interrupted || !w2_encoders(&l0,&r0)) return 0;
    for (leg=0; leg<4; ++leg) {
        while (fabs(angle-ends[leg])>0.1 && !w2_interrupted) {
            double d;
            angle += ends[leg]>angle ? 30.0 : -30.0;
            d=angle*W2_TRACK_MM/W2_WHEEL_MM*W2_TURN_SCALE;
            fprintf(stderr,"Road acquisition wide sweep: target=%+.0f degrees.\n",angle);
            c=w2_recovery_target(l0+d,r0-d);
            if (c<0 || c==3) return 0;
            if (c==1 || (allow_yellow && c==2)) {
                w2_recovery_trials=3;
                return 1;
            }
            if (c==2) return 0;
        }
    }
    (void)w2_stop();
    fprintf(stderr,"Road acquisition: no confirmed road within +/-180 degrees; stopped.\n");
    return 0;
}

/* CHANGED (drivecenter fix): Do not attempt many 4-mm stop/start moves
 * while crossing yellow. Such tiny encoder-controlled moves may stall, and
 * the old exit-yellow calculation also rejected short sensor offsets.
 *
 * From the first confirmed yellow detection, advance the user-configured
 * W2_DRIVECENTER_EXTRA_MM with a single bounded EV3 motor command. Poll the
 * colour sensor and encoders during the move, stopping on red, buildings,
 * persistent unknown readings, stalled motors or a timed-out command.
 * This is an empirically calibrated stopping position, NOT an automatic
 * measurement of the intersection's geometric centre.
 */
static int w2_centre_intersection_impl(void)
{
    const double mm=W2_DRIVECENTER_EXTRA_MM;
    const double degrees=mm*360.0/(3.141592653589793*W2_WHEEL_MM);
    double done=0.0, start=w2_now();
    int corrections=0;
    w2_centred=0;
    if(!isfinite(mm) || mm<5.0 || mm>120.0 || start<0.0) {
        (void)w2_stop(); return 0;
    }
    fprintf(stderr,"Yellow found. Drivecenter advancing a fixed %.1f mm.\n",mm);
    while(!w2_interrupted && done<degrees-3.0) {
        int l0,r0,l,r,c,paused=0,finished=0;
        double remaining=degrees-done, deadline, now=w2_now();
        if(now<0.0 || now-start>90.0) break;
        c=w2_colour(3);
        if(c<0 || c==5) { if(c==5) p2_red_seen=1; break; }
        if(c!=1 && c!=4) {
            corrections=1; /* Remember reduced speed; no correction-count limit. */
            if(w2_edge_recover(1,"Centering")<=0) break;
        }
        /* Snapshot AFTER rotation: recovery wheel travel must not count
         * toward the experimentally chosen forward distance. */
        if(!w2_encoders(&l0,&r0)) break;
        if(!w2_begin_step(remaining,remaining,
                          corrections ? 10 : W2_SPEED)) break;
        deadline=w2_now()+3.0+remaining/30.0;
        while(!w2_interrupted) {
            now=w2_now();
            if(now<0.0 || now>=deadline) break;
            c=w2_colour(3);
            if(c<0 || c==5) { if(c==5) p2_red_seen=1; break; }
            if(c!=1 && c!=4) { paused=1; break; }
            if(!w2_encoders(&l,&r)) break;
            if((double)l-l0>=remaining-3.0 && (double)r-r0>=remaining-3.0) {
                finished=1; break;
            }
        }
        if(!w2_stop() || !w2_encoders(&l,&r)) return 0;
        done+=fmax(0.0,((double)l-l0+(double)r-r0)*0.5);
        if(w2_interrupted || (!paused && !finished)) break;
        if(done>=degrees-3.0) {
            w2_centred=1;
            fprintf(stderr,"Drivecenter finished: forward travel %.1f mm.\n",
                    done*3.141592653589793*W2_WHEEL_MM/360.0);
            return 1;
        }
        if(paused) {
            fprintf(stderr,"Centering paused at %.1f/%.1f mm; checking edge.\n",
                    done*3.141592653589793*W2_WHEEL_MM/360.0,mm);
            corrections=1; /* Remember reduced speed; no correction-count limit. */
            if(w2_edge_recover(1,"Centering")<=0) break;
            /* Continue only the untravelled portion. */
        }

    }
    (void)w2_stop();
    fprintf(stderr,"Drivecenter stopped: no road, red, I/O, timeout or stall.\n");
    return 0;
}

/* Used by full navigation as well as the standalone centering command.
 * Unexpected red after yellow is a controlled abort, not boundary evidence.
 * The shared cancellation flag blocks caller retries and trace-unwind motion. */
static int w2_centre_intersection(void)
{
    int ok;
    if (p2_red_seen) {
        (void)w2_stop();
        w2_centred = 0;
        w2_interrupted = 1;
        p2_red_seen = 0;
        fprintf(stderr, "Centering entered with pending red; navigation stopped.\n");
        return 0;
    }
    w2_last_red_valid = 0;
    ok = w2_centre_intersection_impl();
    if (p2_red_seen) {
        (void)w2_stop();
        w2_centred = 0;
        w2_interrupted = 1;
        p2_red_seen = 0;
        fprintf(stderr, "Unexpected red during intersection centering: navigation stopped; boundary U-turn suppressed.\n");
        if (w2_last_red_valid) {
            double hsv[3];
            w2_hsv(w2_last_red_rgb, hsv);
            fprintf(stderr, "Last red-classified sample: RGB=%.0f,%.0f,%.0f A=%d HSV=%.1f,%.3f,%.3f\n",
                    w2_last_red_rgb[0], w2_last_red_rgb[1], w2_last_red_rgb[2],
                    w2_last_red_ambient, hsv[0], hsv[1], hsv[2]);
        }
        return 0;
    }
    return ok;
}

static int w2_normalize(void)
{
    double sum = 0;
    int i, d;
    for (i = 0; i < sx * sy; ++i)
        for (d = 0; d < 4; ++d) {
            if (!isfinite(beliefs[i][d]) || beliefs[i][d]<0) return 0;
            sum += beliefs[i][d];
        }
    if (!(sum > 0) || !isfinite(sum)) return 0;
    for (i = 0; i < sx * sy; ++i)
        for (d = 0; d < 4; ++d) beliefs[i][d] /= sum;
    return 1;
}

static int w2_observe(const int obs[4])
{
    int i, d, k;
    /* Observations FL,FR,RR,RL; map NW,NE,SE,SW. */
    for (i = 0; i < sx * sy; ++i) for (d = 0; d < 4; ++d) {
        double likelihood = 1.0;
        for (k = 0; k < 4; ++k)
            if (obs[k] == 2 || obs[k] == 3 || obs[k] == 6)
                likelihood *= obs[k] == map[i][(k + d) % 4] ? 0.85 : 0.075;
        beliefs[i][d] *= likelihood;
    }
    return w2_normalize();
}

static void w2_predict_turn(int q)
{
    double next[400][4] = {{0}};
    int i, d;
    for (i = 0; i < sx * sy; ++i) for (d = 0; d < 4; ++d) {
        next[i][(d + q + 4) % 4] += 0.96 * beliefs[i][d];
        next[i][d] += 0.04 * beliefs[i][d];
    }
    memcpy(beliefs, next, sizeof(next));
    (void)w2_normalize();
}

static void w2_predict_step(void)
{
    double next[400][4] = {{0}};
    int i, d;
    for (i = 0; i < sx * sy; ++i) for (d = 0; d < 4; ++d) {
        int x = i % sx + w2_dx[d], y = i / sx + w2_dy[d];
        next[i][d] += 0.10 * beliefs[i][d];
        if (x >= 0 && x < sx && y >= 0 && y < sy)
            next[x + y * sx][d] += 0.90 * beliefs[i][d];
        /* PROJECT2: a confirmed next intersection is evidence against an
         * outward-facing edge hypothesis. Keep only the 0.10 failure mass;
         * do not invent a successful forward move that stayed on the edge. */
    }
    memcpy(beliefs, next, sizeof(next));
    (void)w2_normalize();
}

static void w2_boundary_evidence(void)
{
    int i, d;
    for (i = 0; i < sx * sy; ++i) for (d = 0; d < 4; ++d) {
        int x = i % sx + w2_dx[d], y = i / sx + w2_dy[d];
        beliefs[i][d] *= (x < 0 || x >= sx || y < 0 || y >= sy) ? 0.95 : 0.05;
    }
    (void)w2_normalize();
}

static double w2_best(int *x, int *y, int *d)
{
    double p = -1;
    int i, h;
    for (i = 0; i < sx * sy; ++i) for (h = 0; h < 4; ++h) {
        if (beliefs[i][h] > p) {
            p = beliefs[i][h];
            *x = i % sx;
            *y = i / sx;
            *d = h;
        }
    }
    return p;
}

static int w2_connect(void)
{
    const char *address = getenv("EV3_ADDRESS");
    if (address == NULL || address[0] == '\0') address = HEXKEY;
    if (BT_open(address) != 0) {
        if (socket_id != NULL) { close(*socket_id); free(socket_id); socket_id = NULL; }
        return 0;
    }
    w2_connected = 1;
    signal(SIGINT, w2_signal_stop);
    signal(SIGTERM, w2_signal_stop);
    if (w2_stop()) return 1;
    if (socket_id != NULL) { close(*socket_id); free(socket_id); socket_id = NULL; }
    w2_connected = 0;
    return 0;
}

static void w2_close(void)
{
    if (w2_connected) {
        (void)w2_stop();
        if (socket_id != NULL) { close(*socket_id); free(socket_id); socket_id = NULL; }
        w2_connected = 0;
    }
}

#endif /* WEEK2_SUPPORT_H */
