#ifndef WEEK2_CONFIG_H
#define WEEK2_CONFIG_H
/* ISO C11-compatible configuration; geometry values are unchanged. */
// These are STARTING VALUES, not measured geometry.
#define W2_LEFT_PORT 1                 // B: zero-based output index (not MOTOR_B mask)
#define W2_RIGHT_PORT 2                // C
#define W2_SENSOR_PORT 0               // input 1
#define W2_LEFT_SIGN 1                 // change to -1 if positive rotates backward
#define W2_RIGHT_SIGN 1
#define W2_WHEEL_MM 56.0
#define W2_TRACK_MM 120.0              // distance between tire contact centres
#define W2_SENSOR_FORWARD_MM 65.0      // axle midpoint -> downward sensor, positive forward
#define W2_TURN_SCALE 1.0              // MUST be measured with a physical 90-degree turn
/* Angle scale is not auto-calibrated. Change W2_TURN_SCALE only after turn test. */
#define W2_SPEED 20         // slightly faster; reduce if braking overshoots
#define W2_TURN_SPEED 12
#define W2_STEP_MM 4.0                 // small centering corrections only
/* CHANGED: smooth, finite motor segments with live colour polling (not 4 mm stop/go). */
#define W2_DRIVE_SEGMENT_MM 85.0       // hard cap if Bluetooth communication is lost
#define W2_DRIVE_SAMPLES 3            // majority vote while motors are running
#define W2_MAX_YELLOW_SPAN_MM 65.0    // reject impossible intersection spans
#define W2_SEARCH_DEG 24.0
#define W2_MAX_STREET_MM 700.0
#define W2_MAX_EXPLORE 30
#define W2_CONFIDENCE 0.90
#define W2_CAL_FILE "week2_colours.txt"

/* CHANGED: Reject impossible EV3 port/motor settings at compile time. */
#if W2_LEFT_PORT < 0 || W2_LEFT_PORT > 3 || \
    W2_RIGHT_PORT < 0 || W2_RIGHT_PORT > 3 || \
    W2_LEFT_PORT == W2_RIGHT_PORT
#error "Motor ports must be two distinct indexes in [0,3]."
#endif
#if W2_SENSOR_PORT < 0 || W2_SENSOR_PORT > 3
#error "Sensor port index must be in [0,3]."
#endif
#if (W2_LEFT_SIGN != 1 && W2_LEFT_SIGN != -1) || \
    (W2_RIGHT_SIGN != 1 && W2_RIGHT_SIGN != -1)
#error "Motor directions must be either 1 or -1."
#endif
#if W2_SPEED < 1 || W2_SPEED > 100 || \
    W2_TURN_SPEED < 1 || W2_TURN_SPEED > 100
#error "Motor speed must be in [1,100]."
#endif
#endif
