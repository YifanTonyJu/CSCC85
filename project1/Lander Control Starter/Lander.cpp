/*
  Lander Control simulation.

  Updated by F. Estrada for CSC C85, Oct. 2013
  Updated by Per Parker, Sep. 2015

  Learning goals:

  - To explore the implementation of control software
    that is robust to malfunctions/failures.

  The exercise:

  - The program loads a terrain map from a .ppm file.
    the map shows a red platform which is the location
    a landing module should arrive at.
  - The control software has to navigate the lander
    to this location and deposit the lander on the
    ground considering:

    * Maximum vertical speed should be less than 10 m/s at touchdown
    * Maximum landing angle should be less than 15 degrees w.r.t vertical

  - Of course, touching any part of the terrain except
    for the landing platform will result in destruction
    of the lander

  This has been made into many videogames. The oldest one
  I know of being a C64 game called 1985 The Day After.
        There are older ones! (for bonus credit, find the oldest
        one and send me a description/picture plus info about the
        platform it ran on!)

  Your task:

  - These are the 'sensors' you have available to control
          the lander.

    Velocity_X();  - Gives you the lander's horizontal velocity
    Velocity_Y();	 - Gives you the lander's vertical velocity
    Position_X();  - Gives you the lander's horizontal position (0 to 1024)
    Position Y();  - Gives you the lander's vertical position (0 to 1024)

          Angle();	 - Gives the lander's angle w.r.t. vertical in DEGREES (upside-down = 180 degrees)

    SONAR_DIST[];  - Array with distances obtained by sonar. Index corresponds
                           to angle w.r.t. vertical direction measured clockwise, so that
                           SONAR_DIST[0] is distance at 0 degrees (pointing upward)
                           SONAR_DIST[1] is distance at 10 degrees from vertical
                           SONAR_DIST[2] is distance at 20 degrees from vertical
                           .
                           .
                           .
                           SONAR_DIST[35] is distance at 350 degrees from vertical

                           if distance is '-1' there is no valid reading. Note that updating
                           the sonar readings takes time! Readings remain constant between
                           sonar updates.

          RangeDist();   - Uses a laser range-finder to accurately measure the distance to ground
                           in the direction of the lander's main thruster.
                           The laser range finder never fails (probably was designed and
                           built by PacoNetics Inc.)

          Note: All sensors are NOISY. This makes your life more interesting.

  - Variables accessible to your 'in flight' computer

    MT_OK		- Boolean, if 1 indicates the main thruster is working properly
    RT_OK		- Boolean, if 1 indicates the right thruster is working properly
    LT_OK		- Boolean, if 1 indicates thr left thruster is working properly
          PLAT_X	- X position of the landing platform
          PLAY_Y        - Y position of the landing platform

  - Control of the lander is via the following functions
          (which are noisy!)

    Main_Thruster(double power);   - Sets main thurster power in [0 1], 0 is off
    Left_Thruster(double power);	 - Sets left thruster power in [0 1]
    Right_Thruster(double power);  - Sets right thruster power in [0 1]
    Rotate(double angle);	 	 - Rotates module 'angle' degrees clockwise
             (ccw if angle is negative) from current
                                           orientation (i.e. rotation is not w.r.t.
                                           a fixed reference direction).

             Note that rotation takes time!


  - Important constants

    G_ACCEL = 8.87	- Gravitational acceleration on Venus
    MT_ACCEL = 35.0	- Max acceleration provided by the main thruster
    RT_ACCEL = 25.0	- Max acceleration provided by right thruster
    LT_ACCEL = 25.0	- Max acceleration provided by left thruster
          MAX_ROT_RATE = .075    - Maximum rate of rotation (in radians) per unit time

  - Functions you need to analyze and possibly change

    * The Lander_Control(); function, which determines where the lander should
      go next and calls control functions
          * The Safety_Override(); function, which determines whether the lander is
            in danger of crashing, and calls control functions to prevent this.

  - You *can* add your own helper functions (e.g. write a robust thruster
    handler, or your own robust sensor functions - of course, these must
    use the noisy and possibly faulty ones!).

  - The rest is a black box... life sometimes is like that.

        - Program usage: The program is designed to simulate different failure
                         scenarios. Mode '1' allows for failures in the
                         controls. Mode '2' allows for failures of both
                         controls and sensors. There is also a 'custom' mode
                         that allows you to test your code against specific
                         component failures.

       Initial lander position, orientation, and velocity are
                         randomized.

    * The code I am providing will land the module assuming nothing goes wrong
          with the sensors and/or controls, both for the 'easy.ppm' and 'hard.ppm'
          maps.

    * Failure modes: 0 - Nothing ever fails, life is simple
         1 - Controls can fail, sensors are always reliable
         2 - Both controls and sensors can fail (and do!)
         3 - Selectable failure mode, remaining arguments determine
                               failing component(s):
                               1 - Main thruster
                               2 - Left Thruster
                               3 - Right Thruster
                               4 - Horizontal velocity sensor
                               5 - Vertical velocity sensor
                               6 - Horizontal position sensor
                               7 - Vertical position sensor
                               8 - Angle sensor
                               9 - Sonar

        e.g.

             Lander_Control easy.ppm 3 1 5 8

             Launches the program on the 'easy.ppm' map, and disables the main thruster,
             vertical velocity sensor, and angle sensor.

    * Note - while running. Pressing 'q' on the keyboard terminates the
      program.

        * Be sure to complete the attached REPORT.TXT and submit the report as well as
          your code by email. Subject should be 'C85 Safe Landings, name_of_your_team'

  Have fun! try not to crash too many landers, they are expensive!

    Credits: Lander image and rocky texture provided by NASA
     Per Parker spent some time making sure you will have fun! thanks Per!
*/

/*
  Standard C libraries
*/
#include <math.h>
#include <stdio.h>

#include "Lander_Control.h"

/*
   Coordinates:
     Position_Y increases downward.
     Velocity_Y is positive upward.
     Angle increases clockwise from upright.
*/
struct ThrusterControlState {
  double x;
  double y;
  double vx;
  double vy;
  double angle;
};

static ThrusterControlState control_state;

static double desired_ax = 0.0;
static double desired_ay = 0.0;
static bool control_ready = false;

/* Limit a value to the specified interval. */
static double clamp_value(double value, double low, double high) {
  return fmax(low, fmin(value, high));
}

/* Convert an angle to [-180, 180). */
static double wrap_angle(double angle) {
  angle = fmod(angle, 360.0);

  if (angle < 0.0)
    angle += 360.0;

  if (angle >= 180.0)
    angle -= 360.0;

  return angle;
}

/*
 * Read each sensor directly once per control update.
 * These readings are not filtered.
 */
static void read_control_state(void) {
  control_state.x = Position_X();
  control_state.y = Position_Y();
  control_state.vx = Velocity_X();
  control_state.vy = Velocity_Y();
  control_state.angle = Angle();
}

/*
 * Robust sensor extension.
 * Uses only public sensor functions, control functions,
 * and the variables exposed by Lander_Control.h.
 */
struct SensorValue {
  double value;
  double error;
  bool good;
};

static bool sensor_finite(double x) {
  return x == x && fabs(x) < 1.0e12;
}

/*
 * Read multiple samples and remove extreme values.
 *
 * Repeated sampling reduces noise only when the sensor
 * generates a new noise sample on each call.
 *
 * For angles, first unwrap samples around a circular mean.
 */
static SensorValue sensor_sample(
    double (*reader)(void),
    double low,
    double high,
    double max_spread,
    bool circular) {

  const int N = 25;
  double values[N];
  int count = 0;
  double sn = 0.0;
  double cs = 0.0;

  for (int i = 0; i < N; ++i) {
    double x = reader();

    if (!sensor_finite(x) || x < low || x > high)
      continue;

    values[count++] = x;

    if (circular) {
      sn += sin(x * PI / 180.0);
      cs += cos(x * PI / 180.0);
    }
  }

  SensorValue out = {0.0, 1000.0, false};

  if (count < 20)
    return out;

  double reference = 0.0;

  if (circular) {
    double concentration =
        sqrt(sn * sn + cs * cs) / count;

    if (concentration < 0.85)
      return out;

    reference = atan2(sn, cs) * 180.0 / PI;

    for (int i = 0; i < count; ++i)
      values[i] = wrap_angle(values[i] - reference);
  }

  /* Insertion sort: the sample array is small. */
  for (int i = 1; i < count; ++i) {
    double x = values[i];
    int j = i - 1;

    while (j >= 0 && values[j] > x) {
      values[j + 1] = values[j];
      --j;
    }

    values[j + 1] = x;
  }

  const int trim = 4;
  int used = count - 2 * trim;
  double mean = 0.0;
  double variance = 0.0;

  for (int i = trim; i < count - trim; ++i)
    mean += values[i];

  mean /= used;

  for (int i = trim; i < count - trim; ++i) {
    double difference = values[i] - mean;
    variance += difference * difference;
  }

  variance /= used;

  out.error = fmax(0.25, sqrt(variance / used));
  out.value = circular ? wrap_angle(reference + mean) : mean;
  out.good = sqrt(variance) <= max_spread;

  return out;
}

/*
 * Record the commands actually sent to the simulator.
 *
 * These values describe the previous control interval when
 * read_control_state_robust() runs at the next update.
 *
 * Safety_Override must also use these wrappers.
 */
static double sensor_main = 0.0;
static double sensor_left = 0.0;
static double sensor_right = 0.0;
static double sensor_rotation_remaining = 0.0;

static void tracked_main(double p) {
  sensor_main = clamp_value(p, 0.0, 1.0);
  Main_Thruster(p);
}

static void tracked_left(double p) {
  sensor_left = clamp_value(p, 0.0, 1.0);
  Left_Thruster(p);
}

static void tracked_right(double p) {
  sensor_right = clamp_value(p, 0.0, 1.0);
  Right_Thruster(p);
}

static void tracked_rotate(double a) {
  sensor_rotation_remaining = a;
  Rotate(a);
}

/*
 * Initial integration estimates.
 *
 * These are controller-side estimates, not changes to the
 * simulator constants. Accepted sensor histories refine them.
 */
static double sensor_dt = T_STEP;
static double sensor_position_step = T_STEP * S_SCALE;
static double sensor_turn_step = MAX_ROT_RATE * 180.0 / PI;

static double sensor_heading = 0.0;
static bool sensor_heading_known = false;
static double sensor_heading_uncertainty = 5.0;

struct AxisEstimate {
  double p;
  double v;

  bool p_known;
  bool v_known;
  bool p_ok;
  bool v_ok;

  double p_uncertainty;
  double v_uncertainty;

  double anchor_p;
  double anchor_error;
  double span;
  double displacement;
  double anchor_prediction;
  double delta_velocity;

  int age;
  int p_hold;
  int v_hold;

  bool history_good;
  bool velocity_history_good;
};

static AxisEstimate sensor_axis[2] = {};

static bool sensor_accept(
    SensorValue s,
    double prediction,
    double uncertainty,
    double floor_gate,
    double maximum_gate) {

  double gate = clamp_value(
      4.0 * s.error + uncertainty,
      floor_gate,
      maximum_gate);

  return s.good && fabs(s.value - prediction) <= gate;
}

/*
 * Estimate current velocity from a rolling position history.
 * Remove modeled acceleration before fitting position against time.
 */
static SensorValue sensor_position_velocity(
    AxisEstimate &a, SensorValue p, double acceleration) {

  const int N = 61;

  struct History {
    double t[N], z[N];
    double time, model_v, model_p;
    int next, count;
  };

  static History history[2] = {};
  History &h = history[&a == &sensor_axis[0] ? 0 : 1];

  SensorValue out = {0.0, 1000.0, false};

  if (!a.p_ok || sensor_position_step <= 0.0) {
    h.next = h.count = 0;
    h.time = h.model_v = h.model_p = 0.0;
    return out;
  }

  double dv = acceleration * sensor_dt;

  h.model_p +=
      sensor_position_step * (h.model_v + 0.5 * dv);

  h.model_v += dv;
  h.time += sensor_position_step;

  h.t[h.next] = h.time;
  h.z[h.next] = p.value - h.model_p;

  h.next = (h.next + 1) % N;

  if (h.count < N)
    ++h.count;

  if (h.count < 31)
    return out;

  double mt = 0.0;
  double mz = 0.0;

  for (int i = 0; i < h.count; ++i) {
    mt += h.t[i];
    mz += h.z[i];
  }

  mt /= h.count;
  mz /= h.count;

  double tt = 0.0;
  double tz = 0.0;

  for (int i = 0; i < h.count; ++i) {
    double dt = h.t[i] - mt;
    tt += dt * dt;
    tz += dt * (h.z[i] - mz);
  }

  if (tt < 1.0e-9)
    return out;

  double slope = tz / tt;
  double residual = 0.0;

  for (int i = 0; i < h.count; ++i) {
    double e =
        h.z[i] - mz - slope * (h.t[i] - mt);

    residual += e * e;
  }

  double variance = residual / (h.count - 2);

  out.value = slope + h.model_v;
  out.error = fmax(0.25, sqrt(variance / tt));

  out.good =
      sensor_finite(out.value) &&
      fabs(out.value) < 200.0 &&
      sqrt(variance) < fmax(4.0, 4.0 * p.error);

  return out;
}

/*
 * Internally, both axes use screen-position coordinates.
 * Therefore the y-axis velocity is -Velocity_Y().
 */
static void sensor_update_axis(
    AxisEstimate &a,
    SensorValue p,
    SensorValue v,
    double acceleration) {

  if (a.p_hold > 0)
    --a.p_hold;

  if (a.v_hold > 0)
    --a.v_hold;
  
  /*
  * Reject persistently noisy velocity measurements.
  * A single quiet batch must not immediately restore trust.
  * During the hold, use prediction and position-based correction.
  */
  if (!v.good)
    a.v_hold = 100;
  
  if (!a.p_known && p.good) {
    a.p = p.value;
    a.p_known = true;
  }

  if (!a.v_known && v.good) {
    a.v = v.value;
    a.v_known = true;
  }

  double old_v = a.v;

  double predicted_p =
      a.p + sensor_position_step *
                (old_v + 0.5 * acceleration * sensor_dt);

  double predicted_v =
      old_v + acceleration * sensor_dt;

  a.p_uncertainty = fmin(
      40.0,
      a.p_uncertainty +
          sensor_position_step * (a.v_uncertainty + 0.2));

  a.v_uncertainty = fmin(
      8.0,
      a.v_uncertainty + 8.0 * sensor_dt);

  a.p_ok =
      a.p_hold == 0 &&
      sensor_accept(p, predicted_p, a.p_uncertainty, 8.0, 60.0);

  a.v_ok =
      a.v_hold == 0 &&
      sensor_accept(v, predicted_v, a.v_uncertainty, 3.0, 15.0);

  a.p = predicted_p;
  a.v = predicted_v;

  if (a.v_ok) {
    a.v += 0.65 * (v.value - a.v);
    a.v_uncertainty = fmax(0.5, 2.0 * v.error);
  }

  if (a.p_ok) {
    a.p += 0.65 * (p.value - a.p);
    a.p_uncertainty = fmax(2.0, 2.0 * p.error);
  }

  /*
   * Update fallback velocity every frame using position history.
   * Leave accepted velocity measurements on the original path.
   */
  SensorValue position_v =
      sensor_position_velocity(a, p, acceleration);

  if (!a.v_ok && position_v.good) {
    a.v =
        predicted_v + 0.15 * (position_v.value - predicted_v);

    a.v_known = true;
    a.v_uncertainty = fmax(0.5, position_v.error);
  }

  /*
   * Compare position changes with velocity over a window.
   * A longer window avoids differentiating frame-to-frame noise.
   */
  if (a.age == 0) {
    a.anchor_p = p.value;
    a.anchor_error = p.error;
    a.anchor_prediction = a.p;

    a.span = 0.0;
    a.displacement = 0.0;
    a.delta_velocity = 0.0;

    a.history_good = a.p_ok;
    a.velocity_history_good = a.v_ok;
  } else {
    a.span += sensor_position_step;
    a.delta_velocity += acceleration * sensor_dt;

    a.displacement +=
        sensor_position_step * 0.5 * (old_v + a.v);

    a.history_good = a.history_good && a.p_ok;
    a.velocity_history_good =
        a.velocity_history_good && a.v_ok;
  }

  ++a.age;

  if (a.age >= 81) {
    if (a.history_good && a.span > 0.0) {
      double delta = p.value - a.anchor_p;

      double noise =
          fmax(2.0, 3.0 * (p.error + a.anchor_error));

      double difference_v = delta / a.span;
      double velocity_error = noise / a.span;

      /*
       * Position barely changes, but consistently accepted
       * velocity readings indicate substantial movement.
       */
      if (a.velocity_history_good &&
          fabs(delta) < noise &&
          fabs(a.displacement) > 3.0 * noise) {

        a.p_hold = 80;
        a.p_ok = false;
        a.p = a.anchor_prediction + a.displacement;
      } else {
        /*
         * Finite differences give average velocity.
         * Approximate the current velocity using the change
         * predicted by the acceleration model.
         */
        double endpoint_v =
            difference_v + 0.5 * a.delta_velocity;

        bool contradiction =
            v.good &&
            fabs(delta) > 3.0 * noise &&
            fabs(endpoint_v - v.value) >
                fmax(2.0, 2.0 * velocity_error);

        if (contradiction) {
          a.v_hold = 100;
          a.v_ok = false;
        }

        if (!a.v_ok && !position_v.good) {
          a.v += 0.8 *
                 clamp_value(endpoint_v - a.v, -20.0, 20.0);

          a.v_known = true;
          a.v_uncertainty = fmax(0.5, velocity_error);
        }
      }
    }

    a.age = 0;
  }
}

/*
 * Estimate effective integration scales from accepted readings.
 * No simulator constants are modified.
 */
static void sensor_calibrate(
    SensorValue px,
    SensorValue py,
    SensorValue vx,
    SensorValue vy,
    bool heading_ok,
    double ax,
    double ay) {

  static int n = 0;

  static double x0, y0, vx0, vy0;
  static double sum_vx, sum_vy, sum_ax, sum_ay;

  static bool positions_ok;
  static bool velocities_ok;
  static bool angles_ok;

  bool pgood = sensor_axis[0].p_ok && sensor_axis[1].p_ok;
  bool vgood = sensor_axis[0].v_ok && sensor_axis[1].v_ok;

  if (n == 0) {
    x0 = px.value;
    y0 = py.value;
    vx0 = vx.value;
    vy0 = vy.value;

    sum_vx = sum_vy = sum_ax = sum_ay = 0.0;

    positions_ok = pgood;
    velocities_ok = vgood;
    angles_ok = heading_ok;
  } else {
    sum_vx += vx.value;
    sum_vy += vy.value;
    sum_ax += ax;
    sum_ay += ay;

    positions_ok = positions_ok && pgood;
    velocities_ok = velocities_ok && vgood;
    angles_ok = angles_ok && heading_ok;
  }

  ++n;

  if (n < 65)
    return;

  if (positions_ok && velocities_ok) {
    double dx = px.value - x0;
    double dy = py.value - y0;
    double den = sum_vx * sum_vx + sum_vy * sum_vy;

    if (den > 1.0 && sqrt(dx * dx + dy * dy) > 12.0) {
      double candidate =
          (dx * sum_vx + dy * sum_vy) / den;

      double ex = dx - candidate * sum_vx;
      double ey = dy - candidate * sum_vy;

      if (candidate > 0.0001 &&
          candidate < 1.0 &&
          sqrt(ex * ex + ey * ey) < 8.0) {

        sensor_position_step =
            0.8 * sensor_position_step + 0.2 * candidate;
      }
    }
  }

  if (velocities_ok && angles_ok) {
    double dx = vx.value - vx0;
    double dy = vy.value - vy0;
    double den = sum_ax * sum_ax + sum_ay * sum_ay;

    if (den > 100.0 && sqrt(dx * dx + dy * dy) > 2.0) {
      double candidate =
          (dx * sum_ax + dy * sum_ay) / den;

      double ex = dx - candidate * sum_ax;
      double ey = dy - candidate * sum_ay;

      if (candidate > 0.0001 &&
          candidate < 0.1 &&
          sqrt(ex * ex + ey * ey) < 1.5) {

        sensor_dt = 0.8 * sensor_dt + 0.2 * candidate;
      }
    }
  }

  n = 0;
}

/*
 * Recent laser hits provide limited obstacle coverage.
 * They do not provide a complete replacement for the sonar.
 */
struct LaserHit {
  double x;
  double y;
  double age;
  bool valid;
};

static LaserHit sensor_hits[24] = {};
static int sensor_hit_next = 0;

static double robust_sonar[36];
static double sensor_last_sonar[36];
static double sensor_raw_sonar[36];
static bool sensor_sonar_started = false;

static void sensor_update_ranges(void) {
  /*
   * Sonar is asynchronous.
   * Unchanged readings are not automatically treated as failures.
   */
  for (int i = 0; i < 36; ++i) {
    double d = SONAR_DIST[i];

    bool valid =
        sensor_finite(d) && d >= 0.0 && d < 2000.0;

    if (!sensor_sonar_started) {
      sensor_last_sonar[i] = valid ? d : -1.0;
    } else if (d == sensor_raw_sonar[i]) {
      /* No detectable new sample: keep the current estimate. */
    } else if (!valid) {
      sensor_last_sonar[i] = -1.0;
    } else if (sensor_last_sonar[i] < 0.0 ||
               d < sensor_last_sonar[i]) {
      /* Respond immediately to a closer obstacle. */
      sensor_last_sonar[i] = d;
    } else {
      /* Smooth increasing distances to reduce sudden release. */
      sensor_last_sonar[i] +=
          0.35 * (d - sensor_last_sonar[i]);
    }

    sensor_raw_sonar[i] = d;
    robust_sonar[i] = sensor_last_sonar[i];
  }

  sensor_sonar_started = true;

  SensorValue laser =
      sensor_sample(RangeDist, 0.0, 2000.0, 80.0, false);

  if (!sensor_heading_known)
    return;

  if (laser.good) {
    /*
     * Laser ray points along the main engine exhaust.
     * At an upright attitude, this direction is downward.
     */
    double ray =
        (control_state.angle + 180.0) * PI / 180.0;

    LaserHit &h = sensor_hits[sensor_hit_next];

    h.x = control_state.x + laser.value * sin(ray);
    h.y = control_state.y - laser.value * cos(ray);
    h.age = 0.0;
    h.valid = true;

    sensor_hit_next = (sensor_hit_next + 1) % 24;
  }

  for (int i = 0; i < 24; ++i) {
    LaserHit &h = sensor_hits[i];

    if (!h.valid)
      continue;

    h.age += sensor_dt;

    if (h.age > 0.5) {
      h.valid = false;
      continue;
    }

    double dx = h.x - control_state.x;
    double dy = control_state.y - h.y;

    double distance = sqrt(dx * dx + dy * dy);
    double bearing = atan2(dx, dy) * 180.0 / PI;

    if (bearing < 0.0)
      bearing += 360.0;

    int bin =
        ((int)floor((bearing + 5.0) / 10.0)) % 36;

    if (robust_sonar[bin] < 0.0 ||
        distance < robust_sonar[bin]) {
      robust_sonar[bin] = distance;
    }
  }
}

static void read_control_state_robust(void) {
  SensorValue px =
      sensor_sample(Position_X, -128.0, 1152.0, 80.0, false);

  SensorValue py =
      sensor_sample(Position_Y, -128.0, 1152.0, 80.0, false);

  SensorValue vx =
      sensor_sample(Velocity_X, -200.0, 200.0, 1.0, false);

  SensorValue vy =
      sensor_sample(Velocity_Y, -200.0, 200.0, 1.0, false);

  SensorValue heading =
      sensor_sample(Angle, -360.0, 720.0, 15.0, true);

  if (!sensor_heading_known && heading.good) {
    sensor_heading = heading.value;
    sensor_heading_known = true;
  }

  double old_heading = sensor_heading;

  /*
   * Predict using the outstanding rotation from the previous
   * control update, not the command we will issue this update.
   */
  double turn = clamp_value(
      sensor_rotation_remaining,
      -sensor_turn_step,
      sensor_turn_step);

  sensor_rotation_remaining -= turn;

  double predicted_heading =
      wrap_angle(old_heading + turn);

  sensor_heading_uncertainty =
      fmin(45.0, sensor_heading_uncertainty + 0.2);

  static int angle_hold = 0;

  if (angle_hold > 0)
    --angle_hold;

  bool heading_ok =
      angle_hold == 0 &&
      heading.good &&
      fabs(wrap_angle(heading.value - predicted_heading)) <
          clamp_value(
              4.0 * heading.error + sensor_heading_uncertainty,
              8.0,
              60.0);

  if (heading_ok) {
    double observed_turn =
        wrap_angle(heading.value - old_heading);

    if (fabs(turn) > 1.0 &&
        fabs(observed_turn) > 0.5 &&
        observed_turn * turn > 0.0 &&
        fabs(sensor_rotation_remaining) > sensor_turn_step) {

      sensor_turn_step =
          0.98 * sensor_turn_step +
          0.02 * clamp_value(fabs(observed_turn), 0.01, 30.0);
    }

    sensor_heading = wrap_angle(
        predicted_heading +
        0.8 * wrap_angle(heading.value - predicted_heading));

    sensor_heading_uncertainty =
        fmax(2.0, 2.0 * heading.error);
  } else {
    sensor_heading = predicted_heading;
  }

  /*
   * Detect an apparently frozen angle sensor while sustained
   * rotation commands predict a substantial angle change.
   */
  static int angle_count = 0;
  static double angle_anchor;
  static double model_anchor;
  static double requested_turns;
  static bool angle_history_good;

  if (angle_count == 0) {
    angle_anchor = heading.value;
    model_anchor = sensor_heading;
    requested_turns = 0.0;
    angle_history_good = heading_ok;
  } else {
    requested_turns += turn;
    angle_history_good = angle_history_good && heading_ok;
  }

  if (++angle_count >= 41) {
    if (angle_history_good &&
        fabs(requested_turns) > 20.0 &&
        fabs(wrap_angle(heading.value - angle_anchor)) < 2.0) {

      angle_hold = 100;
      heading_ok = false;
      sensor_heading = wrap_angle(model_anchor + requested_turns);
    }

    angle_count = 0;
  }

  /*
   * Predict acceleration from actual commanded engine powers.
   * ay is positive downward inside this estimator.
   */
  double mid =
      (old_heading +
       0.5 * wrap_angle(sensor_heading - old_heading)) *
      PI / 180.0;

  double main_force =
      MT_OK ? sensor_main * MT_ACCEL : 0.0;

  double side_force =
      (LT_OK ? sensor_left * LT_ACCEL : 0.0) -
      (RT_OK ? sensor_right * RT_ACCEL : 0.0);

  double ax =
      main_force * sin(mid) + side_force * cos(mid);

  double ay =
      G_ACCEL - main_force * cos(mid) + side_force * sin(mid);

  vy.value = -vy.value;

  sensor_update_axis(sensor_axis[0], px, vx, ax);
  sensor_update_axis(sensor_axis[1], py, vy, ay);

  sensor_calibrate(px, py, vx, vy, heading_ok, ax, ay);

  /*
   * Temporary diagnostics: print once every 100 control updates.
   */
  static unsigned debug_frame = 0;

  if ((++debug_frame % 100) == 0) {
    printf(
        "SENSOR vx_mean=%.3f vx_err=%.3f batch_ok=%d "
        "accepted=%d hold=%d vx_est=%.3f px_ok=%d "
        "dt=%.6f pstep=%.6f\n",
        vx.value,
        vx.error,
        (int)vx.good,
        (int)sensor_axis[0].v_ok,
        sensor_axis[0].v_hold,
        sensor_axis[0].v,
        (int)sensor_axis[0].p_ok,
        sensor_dt,
        sensor_position_step);
  }

  /*
   * If the angle measurement is rejected, measured acceleration
   * can help correct attitude while rotation is small.
   *
   * Velocity direction itself is NOT the lander's attitude.
   */
  static int count = 0;
  static double start_vx, start_vy;
  static double duration, impulse_x, impulse_y, turns;
  static bool velocities_good;

  if (count == 0) {
    start_vx = vx.value;
    start_vy = vy.value;

    duration = impulse_x = impulse_y = turns = 0.0;

    velocities_good =
        sensor_axis[0].v_ok && sensor_axis[1].v_ok;
  } else {
    duration += sensor_dt;
    impulse_x += ax * sensor_dt;
    impulse_y += (G_ACCEL - ay) * sensor_dt;
    turns += fabs(turn);

    velocities_good =
        velocities_good &&
        sensor_axis[0].v_ok &&
        sensor_axis[1].v_ok;
  }

  ++count;

  if (count >= 31) {
    double mx = vx.value - start_vx;

    double my =
        -(vy.value - start_vy) + G_ACCEL * duration;

    double predicted_size =
        sqrt(impulse_x * impulse_x + impulse_y * impulse_y);

    double measured_size =
        sqrt(mx * mx + my * my);

    if (velocities_good &&
        turns < 8.0 &&
        predicted_size > 2.0 &&
        measured_size > 1.0 &&
        measured_size < 2.0 * predicted_size &&
        measured_size > 0.5 * predicted_size &&
        !heading_ok) {

      double correction = wrap_angle(
          (atan2(mx, my) - atan2(impulse_x, impulse_y)) *
          180.0 / PI);

      sensor_heading = wrap_angle(
          sensor_heading +
          0.25 * clamp_value(correction, -45.0, 45.0));

      sensor_heading_known = true;
    }

    count = 0;
  }

  control_state.x = sensor_axis[0].p;
  control_state.y = sensor_axis[1].p;
  control_state.vx = sensor_axis[0].v;
  control_state.vy = -sensor_axis[1].v;
  control_state.angle = sensor_heading;

  sensor_update_ranges();
}

static bool sensor_navigation_ready(void) {
  return sensor_axis[0].p_known &&
         sensor_axis[1].p_known &&
         sensor_axis[0].v_known &&
         sensor_axis[1].v_known &&
         sensor_heading_known;
}

/* Clear all previous thrust commands. */
static void stop_thrusters(void) {
  tracked_main(0.0);
  tracked_left(0.0);
  tracked_right(0.0);
}

/*
 * Produce the requested net acceleration using a working engine.
 *
 * At an upright body orientation:
 *   Main engine:  thrust upward.
 *   Left engine:  thrust rightward.
 *   Right engine: thrust leftward.
 *
 * Rotation allows any one working engine to provide lift and
 * horizontal acceleration.
 */
static void command_acceleration(double ax, double ay, bool emergency = false) {
  stop_thrusters();

  int engine;
  double engine_offset;
  double maximum_acceleration;

  if (MT_OK) {
    engine = 0;
    engine_offset = 0.0;
    maximum_acceleration = MT_ACCEL;
  } else if (LT_OK) {
    engine = 1;
    engine_offset = 90.0;
    maximum_acceleration = LT_ACCEL;
  } else if (RT_OK) {
    engine = 2;
    engine_offset = -90.0;
    maximum_acceleration = RT_ACCEL;
  } else {
    /*
     * No working engine remains.
     * Rotation still works, but powered braking is impossible.
     */
    tracked_rotate(wrap_angle(-control_state.angle));
    return;
  }

  /*
   * Convert net acceleration into engine acceleration
   * by compensating for gravity.
   */
  double thrust_x = ax;
  double thrust_y = ay + G_ACCEL;

  double magnitude =
      sqrt(thrust_x * thrust_x + thrust_y * thrust_y);

  if (magnitude < 0.001) {
    tracked_rotate(wrap_angle(-control_state.angle));
    return;
  }

  /*
   * atan2(x, y) measures clockwise from the upward direction.
   * Subtract the engine's body-relative thrust direction.
   */
  double thrust_angle =
      atan2(thrust_x, thrust_y) * 180.0 / PI;

  double target_angle =
      wrap_angle(thrust_angle - engine_offset);

  double rotation_error =
      wrap_angle(target_angle - control_state.angle);

  tracked_rotate(rotation_error);

  /*
   * Rotation is not instantaneous.
   * Do not fire while the engine points far from the target.
   */
  if (fabs(rotation_error) > 60.0)
    return;

  double power =
      magnitude * cos(rotation_error * PI / 180.0) / maximum_acceleration;

  power = clamp_value(power, 0.0, 1.0);

  /* Full power for emergency braking once aligned. */
  if (emergency && !MT_OK &&
      fabs(rotation_error) <= 30.0) {
    power = 1.0;
  }

  if (engine == 0)
    tracked_main(power);
  else if (engine == 1)
    tracked_left(power);
  else
    tracked_right(power);
}

/*
 * Final unpowered descent when the main engine is unavailable.
 * Sideways powered flight must end before upright touchdown.
 */
static void coast_upright(void) {
  stop_thrusters();
  tracked_rotate(wrap_angle(-control_state.angle));
}

void Lander_Control(void) {
  /*
    This is the main control function for the lander. It attempts
    to bring the ship to the location of the landing platform
    keeping landing parameters within the acceptable limits.

    How it works:

    - First, if the lander is rotated away from zero-degree angle,
      rotate lander back onto zero degrees.
    - Determine the horizontal distance between the lander and
      the platform, fire horizontal thrusters appropriately
      to change the horizontal velocity so as to decrease this
      distance
    - Determine the vertical distance to landing platform, and
      allow the lander to descend while keeping the vertical
      speed within acceptable bounds. Make sure that the lander
      will not hit the ground before it is over the platform!

    As noted above, this function assumes everything is working
    fine.
 */

  /*************************************************
   TO DO: Modify this function so that the ship safely
          reaches the platform even if components and
          sensors fail!

          Note that sensors are noisy, even when
          working properly.

          Finally, YOU SHOULD provide your own
          functions to provide sensor readings,
          these functions should work even when the
          sensors are faulty.

          For example: Write a function Velocity_X_robust()
          which returns the module's horizontal velocity.
          It should determine whether the velocity
          sensor readings are accurate, and if not,
          use some alternate method to determine the
          horizontal velocity of the lander.

          NOTE: Your robust sensor functions can only
          use the available sensor functions and control
          functions!
    DO NOT WRITE SENSOR FUNCTIONS THAT DIRECTLY
          ACCESS THE SIMULATION STATE. That's cheating,
          I'll give you zero.
  **************************************************/

  read_control_state_robust();
  control_ready = sensor_navigation_ready();

  /*
   * Do not navigate toward the platform using uninitialized
   * absolute position estimates.
   *
   * If attitude is available, attempt to reduce motion while
   * waiting for enough sensor information.
   */
  if (!control_ready) {
    if (sensor_heading_known) {
      command_acceleration(
          clamp_value(-control_state.vx, -7.0, 7.0),
          clamp_value(-control_state.vy, -5.0, 10.0));
    } else {
      stop_thrusters();
    }

    return;
  }

  double horizontal_error = PLAT_X - control_state.x;
  double horizontal_distance = fabs(horizontal_error);
  double height = PLAT_Y - control_state.y;

  /*
   * Approach the platform horizontally.
   * Reduce target speed as the position error decreases.
   */
  double target_vx =
      clamp_value(0.06 * horizontal_error, -12.0, 12.0);

  desired_ax =
      clamp_value(0.9 * (target_vx - control_state.vx),
                  -7.0, 7.0);

  /*
   * Stay above the platform during the horizontal approach.
   * Lower the height target as horizontal alignment improves.
   */
  double target_height =
      140.0 * clamp_value((horizontal_distance - 8.0) / 70.0,
                          0.0, 1.0);

  double target_vy =
      clamp_value(0.045 * (target_height - height), -6.0, 6.0);

  /*
   * Near platform height, stop descending if still too far
   * sideways or moving horizontally too quickly.
   */
  if (height < 60.0 &&
      (horizontal_distance > 25.0 ||
       fabs(control_state.vx) > 2.0)) {
    target_vy = fmax(target_vy, 2.0);
  }

  /*
   * Slow final descent after horizontal alignment.
   * Use a slower descent with a side engine because the
   * craft must rotate upright before touchdown.
   */
  if (horizontal_distance < 12.0 &&
      fabs(control_state.vx) < 2.0) {
    if (MT_OK && height < 80.0)
      target_vy = -3.0;
    else if (!MT_OK && height < 55.0)
      target_vy = -1.0;
  }

  printf("height=%.2f xdist=%.2f vx=%.2f vy=%.2f target_vy=%.2f\n",
         height,
         horizontal_distance,
         control_state.vx,
         control_state.vy,
         target_vy);

  desired_ay =
      clamp_value(1.0 * (target_vy - control_state.vy),
                  -5.0, 10.0);

  /*
   * With no main engine, cut thrust near the platform
   * and rotate upright for the final descent.
   *
   * This height threshold must be tested in the simulator.
   */
  if (!MT_OK &&
      horizontal_distance < 15.0 &&
      height < 40.0) {
    coast_upright();
    return;
  }

  /*
   * When the main engine works, limit final tilt by reducing
   * the horizontal acceleration near touchdown.
   */
  if (MT_OK &&
      horizontal_distance < 12.0 &&
      height < 35.0) {
    desired_ax = clamp_value(desired_ax, -1.0, 1.0);
  }

  command_acceleration(desired_ax, desired_ay);
}

void Safety_Override(void) {
  /*
    This function is intended to keep the lander from
    crashing. It checks the sonar distance array,
    if the distance to nearby solid surfaces and
    uses thrusters to maintain a safe distance from
    the ground unless the ground happens to be the
    landing platform.

    Additionally, it enforces a maximum speed limit
    which when breached triggers an emergency brake
    operation.
  */

  /**************************************************
   TO DO: Modify this function so that it can do its
          work even if components or sensors
          fail
  **************************************************/

  /**************************************************
    How this works:
    Check the sonar readings, for each sonar
    reading that is below a minimum safety threshold
    AND in the general direction of motion AND
    not corresponding to the landing platform,
    carry out speed corrections using the thrusters
  **************************************************/

  if (!control_ready)
    return;

  double horizontal_distance =
      fabs(PLAT_X - control_state.x);

  double height = PLAT_Y - control_state.y;

  /*
   * Trust landing guidance near the platform.
   * Otherwise sonar would treat the landing surface
   * as an obstacle and prevent touchdown.
   */
  if (horizontal_distance < 25.0 && height < 100.0)
    return;

  double ax = desired_ax;
  double ay = desired_ay;
  bool override_needed = false;

  /*
   * Horizontal obstacle detection.
   * Sonar directions are world-relative, as documented
   * in the starter code.
   */
  if (fabs(control_state.vx) > 0.5) {
    double nearest = 1.0e30;

    int first = control_state.vx > 0.0 ? 5 : 23;
    int last = control_state.vx > 0.0 ? 13 : 31;

    for (int i = first; i <= last; ++i) {
      if (robust_sonar[i] >= 0.0)
        nearest = fmin(nearest, robust_sonar[i]);
    }

    /*
     * Clearance includes a braking-distance estimate
     * and additional allowance for rotation.
     */
    double margin =
        45.0 + S_SCALE * control_state.vx * control_state.vx / 10.0 + S_SCALE * fabs(control_state.vx) * 0.3;

    if (nearest < margin) {
      ax = control_state.vx > 0.0 ? -7.0 : 7.0;
      ay = fmax(ay, 6.0);
      override_needed = true;
    }
  }

  /*
   * Ground avoidance.
   */
  double nearest_ground = 1.0e30;

  for (int i = 14; i <= 22; ++i) {
    if (robust_sonar[i] >= 0.0)
      nearest_ground = fmin(nearest_ground, robust_sonar[i]);
  }

  double downward_speed = fmax(0.0, -control_state.vy);

  double ground_margin =
      45.0 + S_SCALE * downward_speed * downward_speed / 16.0 + S_SCALE * downward_speed * 0.3;

  if (nearest_ground < ground_margin &&
      control_state.vy < 2.0) {
    ay = 10.0;
    override_needed = true;
  }

  /*
   * Overhead obstacle avoidance while rising.
   * Removing thrust allows gravity to slow the ascent.
   */
  if (control_state.vy > 2.0) {
    double nearest_roof = 1.0e30;

    for (int i = 0; i <= 4; ++i) {
      if (robust_sonar[i] >= 0.0)
        nearest_roof = fmin(nearest_roof, robust_sonar[i]);
    }

    for (int i = 32; i < 36; ++i) {
      if (robust_sonar[i] >= 0.0)
        nearest_roof = fmin(nearest_roof, robust_sonar[i]);
    }

    double roof_margin =
        35.0 + S_SCALE * control_state.vy * control_state.vy / (2.0 * G_ACCEL);

    if (nearest_roof < roof_margin) {
      ax = 0.0;
      ay = -G_ACCEL;
      override_needed = true;
    }
  }

  /*
   * Safety corrections use the same working-engine selection
   * as normal flight, so they never rely on a failed engine.
   */
  if (override_needed)
    command_acceleration(ax, ay, true);
}
