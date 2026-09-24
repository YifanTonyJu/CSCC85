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
static double clamp_value(double value, double low, double high)
{
    return fmax(low, fmin(value, high));
}

/* Convert an angle to [-180, 180). */
static double wrap_angle(double angle)
{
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
static void read_control_state(void)
{
    control_state.x = Position_X();
    control_state.y = Position_Y();
    control_state.vx = Velocity_X();
    control_state.vy = Velocity_Y();
    control_state.angle = Angle();
}

/* Clear all previous thrust commands. */
static void stop_thrusters(void)
{
    Main_Thruster(0.0);
    Left_Thruster(0.0);
    Right_Thruster(0.0);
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
static void command_acceleration(double ax, double ay)
{
    stop_thrusters();

    int engine;
    double engine_offset;
    double maximum_acceleration;

    if (MT_OK) {
        engine = 0;
        engine_offset = 0.0;
        maximum_acceleration = MT_ACCEL;
    }
    else if (LT_OK) {
        engine = 1;
        engine_offset = 90.0;
        maximum_acceleration = LT_ACCEL;
    }
    else if (RT_OK) {
        engine = 2;
        engine_offset = -90.0;
        maximum_acceleration = RT_ACCEL;
    }
    else {
        /*
         * No working engine remains.
         * Rotation still works, but powered braking is impossible.
         */
        Rotate(wrap_angle(-control_state.angle));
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
        Rotate(wrap_angle(-control_state.angle));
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

    Rotate(rotation_error);

    /*
     * Rotation is not instantaneous.
     * Do not fire while the engine points far from the target.
     */
    if (fabs(rotation_error) > 60.0)
        return;

    double power =
        magnitude * cos(rotation_error * PI / 180.0)
        / maximum_acceleration;

    power = clamp_value(power, 0.0, 1.0);

    if (engine == 0)
        Main_Thruster(power);
    else if (engine == 1)
        Left_Thruster(power);
    else
        Right_Thruster(power);
}

/*
 * Final unpowered descent when the main engine is unavailable.
 * Sideways powered flight must end before upright touchdown.
 */
static void coast_upright(void)
{
    stop_thrusters();
    Rotate(wrap_angle(-control_state.angle));
}

void Lander_Control(void)
{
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

 read_control_state();
    control_ready = true;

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
        (horizontal_distance > 12.0 ||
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

        if (MT_OK && height < 45.0)
            target_vy = -2.0;
        else if (!MT_OK && height < 55.0)
            target_vy = -1.0;
    }

    desired_ay =
        clamp_value(1.8 * (target_vy - control_state.vy),
                    -5.0, 10.0);

    /*
     * With no main engine, cut thrust near the platform
     * and rotate upright for the final descent.
     *
     * This height threshold must be tested in the simulator.
     */
    if (!MT_OK &&
        horizontal_distance < 15.0 &&
        height < 22.0) {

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

void Safety_Override(void)
{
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
    if (horizontal_distance < 18.0 && height < 60.0)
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
        int last  = control_state.vx > 0.0 ? 13 : 31;

        for (int i = first; i <= last; ++i) {
            if (SONAR_DIST[i] >= 0.0)
                nearest = fmin(nearest, SONAR_DIST[i]);
        }

        /*
         * Clearance includes a braking-distance estimate
         * and additional allowance for rotation.
         */
        double margin =
            45.0
            + S_SCALE * control_state.vx * control_state.vx / 10.0
            + S_SCALE * fabs(control_state.vx) * 0.3;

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
        if (SONAR_DIST[i] >= 0.0)
            nearest_ground = fmin(nearest_ground, SONAR_DIST[i]);
    }

    double downward_speed = fmax(0.0, -control_state.vy);

    double ground_margin =
        45.0
        + S_SCALE * downward_speed * downward_speed / 16.0
        + S_SCALE * downward_speed * 0.3;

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
            if (SONAR_DIST[i] >= 0.0)
                nearest_roof = fmin(nearest_roof, SONAR_DIST[i]);
        }

        for (int i = 32; i < 36; ++i) {
            if (SONAR_DIST[i] >= 0.0)
                nearest_roof = fmin(nearest_roof, SONAR_DIST[i]);
        }

        double roof_margin =
            35.0
            + S_SCALE * control_state.vy * control_state.vy
              / (2.0 * G_ACCEL);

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
        command_acceleration(ax, ay);
}
