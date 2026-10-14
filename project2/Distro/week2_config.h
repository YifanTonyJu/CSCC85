#ifndef WEEK2_CONFIG_H
#define WEEK2_CONFIG_H
// These are STARTING VALUES, not measured geometry.
#define W2_LEFT_PORT 1                 // B: zero-based output index (not MOTOR_B mask)
#define W2_RIGHT_PORT 2                // C
#define W2_SENSOR_PORT 0               // input 1
#define W2_LEFT_SIGN 1                 // change to -1 if positive rotates backward
#define W2_RIGHT_SIGN 1
#define W2_WHEEL_MM 56.0
#define W2_TRACK_MM 120.0              // distance between tire contact centres
#define W2_SENSOR_FORWARD_MM 65.0      // axle midpoint -> downward sensor, positive forward
#define W2_TURN_SCALE 1.0              // measured correction for effective track width
#define W2_SPEED 16
#define W2_TURN_SPEED 12
#define W2_STEP_MM 4.0                 // stop/read/move cycle; conservative first demo
#define W2_SEARCH_DEG 24.0
#define W2_MAX_STREET_MM 700.0
#define W2_MAX_EXPLORE 30
#define W2_CONFIDENCE 0.90
#define W2_CAL_FILE "week2_colours.txt"
#endif
