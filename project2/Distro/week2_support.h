#ifndef WEEK2_SUPPORT_H
#define WEEK2_SUPPORT_H

/*
 * Week 2 EV3 support routines - ISO C11 implementation.
 * CHANGED: Replaced C++ namespaces, vectors, references, default arguments,
 * chrono, and algorithms with C functions, arrays, pointers, and POSIX I/O.
 * Included only by EV3_Localization.c (one translation unit).
 */
#include "week2_config.h"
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

extern int *socket_id;
extern int map[400][4], sx, sy;
extern double beliefs[400][4];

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
static double w2_black_limit = 0, w2_white_s_limit = 0;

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
        if (k < 0 && errno == EINTR) continue;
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
    if (!w2_transfer(q, q_len, 1) || !w2_transfer(length, 2, 0)) return 0;
    length_field = (unsigned int)length[0] + 256U * (unsigned int)length[1];
    if (length_field < 3U || length_field > sizeof(reply) ||
        length_field != (unsigned int)globals + 3U) return 0;
    if (!w2_transfer(reply, length_field, 0)) return 0;
    if (reply[0] != (unsigned char)id || reply[1] != (unsigned char)(id >> 8) ||
        reply[2] != 2U) return 0;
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
    return w2_command(ops, sizeof(ops), 0, NULL, 0);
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
        if (fabs((double)(l - l0) - left) <= 3.0 &&
            fabs((double)(r - r0) - right) <= 3.0) return w2_stop();
    }
    (void)w2_stop();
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

static double w2_score(const double hsv[3], int c)
{
    double d = 0;
    int k;
    /* Hue is undefined for black/white. Black uses value only. */
    for (k = (c == 1 ? 2 : c == 6 ? 1 : 0); k < 3; ++k) {
        double delta = k == 0 ? w2_hue_delta(hsv[k], w2_centre[c][k])
                              : hsv[k] - w2_centre[c][k];
        double z = delta / w2_spread[c][k];
        d += z * z;
    }
    return d;
}

static int w2_classify(const double rgb[3])
{
    double hsv[3], best = 1e100;
    int c = 0, i;
    w2_hsv(rgb, hsv);
    if (hsv[2] < w2_black_limit) return w2_score(hsv, 1) <= 36 ? 1 : 0;
    if (hsv[1] < w2_white_s_limit) return w2_score(hsv, 6) <= 36 ? 6 : 0;
    for (i = 2; i <= 5; ++i) {
        double d = w2_score(hsv, i);
        if (d < best) { best = d; c = i; }
    }
    return best <= 36 ? c : 0;
}

static int w2_colour(int samples)
{
    int votes[7] = {0}, i, best = 1, c;
    if (samples <= 0) return 0;
    for (i = 0; i < samples && !w2_interrupted; ++i) {
        double rgb[3];
        if (!w2_raw(rgb)) return -1;
        ++votes[w2_classify(rgb)];
        w2_sleep(15000);
    }
    for (c = 2; c <= 6; ++c) if (votes[c] > votes[best]) best = c;
    return votes[best] > samples / 2 ? best : 0;
}

/* CHANGED: Move smoothly within one finite segment, checking the sensor while
 * both motors run. Codes: 1 yellow, 2 red, 3 segment completed, 0 failure.
 * Black is the only safe transit colour; unexpected building/white/unknown
 * stops movement rather than spinning to search while the motor is active.
 */
static int w2_drive_segment(double mm)
{
    int left0, right0;
    double degrees, deadline;
    if (mm <= 0.0 || mm > W2_DRIVE_SEGMENT_MM || w2_interrupted) return 0;
    if (!w2_encoders(&left0, &right0)) { (void)w2_stop(); return 0; }
    degrees = mm * 360.0 / (3.141592653589793 * W2_WHEEL_MM);
    if (!w2_begin_step(degrees, degrees, W2_SPEED)) return 0;
    deadline = w2_now() + 3.0 + degrees / 30.0;
    while (!w2_interrupted && w2_now() < deadline) {
        int c = w2_colour(W2_DRIVE_SAMPLES);
        int l, r;
        if (c == 4) {
            (void)w2_stop();
            fprintf(stderr, "Yellow detected: braking at sensor position.\n");
            return 1;
        }
        if (c == 5) {
            (void)w2_stop();
            fprintf(stderr, "Red map boundary: braking.\n");
            return 2;
        }
        if (c != 1) {
            /* Stop first; an edge may initially vote 'unknown'. */
            (void)w2_stop();
            if (c == 0 && w2_colour(5) == 4) {
                fprintf(stderr, "Yellow confirmed after braking on an uncertain edge.\n");
                return 1;
            }
            fprintf(stderr, "Drive stopped: unexpected colour %d (expected black).\n", c);
            return 0;
        }
        if (!w2_encoders(&l, &r)) break;
        if ((double)(l - left0) >= degrees - 3.0 &&
            (double)(r - right0) >= degrees - 3.0) {
            (void)w2_stop();
            return 3;
        }
    }
    (void)w2_stop();
    fprintf(stderr, "Drive segment failed, timed out or was interrupted.\n");
    return 0;
}

static int w2_load(void)
{
    FILE *f = fopen(W2_CAL_FILE, "r");
    char magic[32] = {0};
    int ok, c, k;
    if (!f) return 0;
    ok = fscanf(f, "%31s", magic) == 1 &&
         strcmp(magic, "W2_HSV_PACKED16_V1") == 0;
    for (k = 0; ok && k < 3; ++k)
        if (fscanf(f, "%lf", &w2_white_ref[k]) != 1 ||
            !isfinite(w2_white_ref[k]) || w2_white_ref[k] <= 0 ||
            w2_white_ref[k] > 1023) ok = 0;
    if (ok) {
        ok = fscanf(f, "%lf%lf", &w2_black_limit, &w2_white_s_limit) == 2 &&
             isfinite(w2_black_limit) && w2_black_limit > 0 &&
             isfinite(w2_white_s_limit) && w2_white_s_limit > 0 &&
             w2_white_s_limit < 1;
    }
    for (c = 1; ok && c <= 6; ++c)
        for (k = 0; ok && k < 3; ++k)
            if (fscanf(f, "%lf%lf", &w2_centre[c][k], &w2_spread[c][k]) != 2 ||
                !isfinite(w2_centre[c][k]) || !isfinite(w2_spread[c][k]) ||
                w2_spread[c][k] <= 0) ok = 0;
    fclose(f);
    w2_calibrated = ok;
    if (!ok) fprintf(stderr, "Invalid/old calibration. Recalibrate with this HSV version.\n");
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
    int c, k, i;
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
        for (i = 0; i < 40; ++i) {
            double rgb[3];
            if (w2_interrupted || !w2_raw(rgb)) return 0;
            for (k = 0; k < 3; ++k) samples[c][k][i] = rgb[k];
            w2_sleep(25000);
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
            double floor_value;
            w2_centre[c][k] = w2_median(values[k], 40);
            qsort(values[k], 40, sizeof(double), w2_compare_doubles);
            floor_value = k == 0 ? 8.0 : k == 1 ? 0.04 :
                          fmax(0.025, w2_centre[c][2] * 0.12);
            w2_spread[c][k] = fmax(floor_value,
                                  (values[k][30] - values[k][10]) / 1.349);
        }
        w2_centre[c][0] = fmod(w2_centre[c][0] + 720.0, 360.0);
        printf("%s HSV centre: H=%.1f S=%.3f V=%.3f; spread=%.1f %.3f %.3f\n",
               w2_names[c], w2_centre[c][0], w2_centre[c][1], w2_centre[c][2],
               w2_spread[c][0], w2_spread[c][1], w2_spread[c][2]);
    }
    {
        double min_v = w2_centre[2][2], min_s = w2_centre[2][1];
        for (c = 2; c <= 6; ++c) min_v = fmin(min_v, w2_centre[c][2]);
        for (c = 2; c <= 5; ++c) min_s = fmin(min_s, w2_centre[c][1]);
        if (min_v <= w2_centre[1][2] + 0.03 ||
            min_s <= w2_centre[6][1] + 0.08) {
            fprintf(stderr, "HSV black/value or white/saturation separation too small. See printed RGB/HSV.\n");
            return 0;
        }
        w2_black_limit = (w2_centre[1][2] + min_v) / 2.0;
        w2_white_s_limit = (w2_centre[6][1] + min_s) / 2.0;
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
        fprintf(f, "W2_HSV_PACKED16_V1\n%.9g %.9g %.9g\n%.9g %.9g\n",
                w2_white_ref[0], w2_white_ref[1], w2_white_ref[2],
                w2_black_limit, w2_white_s_limit);
        for (c = 1; c <= 6; ++c) {
            for (k = 0; k < 3; ++k)
                fprintf(f, "%.9g %.9g ", w2_centre[c][k], w2_spread[c][k]);
            fprintf(f, "\n");
        }
        ok = fclose(f) == 0;
        if (ok) ok = rename(W2_CAL_FILE ".tmp", W2_CAL_FILE) == 0;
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

/* Probe an angular window, returning to origin on unsuccessful probes. */
static int w2_acquire(int allow_yellow)
{
    double angle;
    int c = w2_colour(5);
    /* Stop searching rather than rotating on an observed red boundary. */
    if (c < 0 || c == 5) return 0;
    if (c == 1 || (allow_yellow && c == 4)) return 1;
    for (angle = 4.0; angle <= W2_SEARCH_DEG; angle += 4.0) {
        int s;
        for (s = 1; s >= -1; s -= 2) {
            if (!w2_rotate(s * angle)) return 0;
            c = w2_colour(5);
            if (c < 0 || c == 5) { (void)w2_stop(); return 0; }
            if (c == 1 || (allow_yellow && c == 4)) return 1;
            if (!w2_rotate(-s * angle)) return 0;
        }
    }
    return 0;
}

/* CHANGED: Only called by 'drivecenter' / localization, never by plain
 * 'drive'. This moves the WHEEL AXLE onto yellow after the FORWARD-MOUNTED
 * sensor has detected it, so some continued forward travel is intentional.
 * Geometry is a physical parameter; we must not guess a new sensor offset.
 */
static int w2_centre_intersection(void)
{
    double span = 0.0;
    while (span < W2_MAX_YELLOW_SPAN_MM && !w2_interrupted) {
        int c;
        if (!w2_move(W2_STEP_MM)) return 0;
        span += W2_STEP_MM;
        c = w2_colour(5);
        if (c < 0 || c == 5 || c == 0) {
            (void)w2_stop();
            fprintf(stderr, "Unsafe/uncertain colour during centering: %d.\n", c);
            return 0;
        }
        if (c != 4) {
            double correction = W2_SENSOR_FORWARD_MM - span / 2.0;
            int front_colour;
            if (c != 1 || correction <= 0 || correction > W2_SENSOR_FORWARD_MM) {
                (void)w2_stop();
                fprintf(stderr, "Centering geometry invalid: span=%.1f, colour=%d.\n", span, c);
                return 0;
            }
            fprintf(stderr, "Yellow span ~%.1f mm; moving axle another %.1f mm to centre.\n",
                    span, correction);
            if (!w2_move(correction)) return 0;
            front_colour = w2_colour(5);
            if (front_colour != 1) {
                (void)w2_stop();
                fprintf(stderr, "Axle-centre check failed (front sensor colour=%d, expected black).\n",
                        front_colour);
                return 0;
            }
            w2_centred = 1;
            fprintf(stderr, "Axle positioned near intersection centre (sensor is forward on black).\n");
            return 1;
        }
    }
    (void)w2_stop();
    fprintf(stderr, "Yellow span too long; centering aborted.\n");
    return 0;
}

static int w2_normalize(void)
{
    double sum = 0;
    int i, d;
    for (i = 0; i < sx * sy; ++i)
        for (d = 0; d < 4; ++d) sum += beliefs[i][d];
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
        else next[i][d] += 0.90 * beliefs[i][d];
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
