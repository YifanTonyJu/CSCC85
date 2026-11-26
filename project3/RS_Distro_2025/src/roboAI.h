/***************************************************
 CSC C85 - UTSC RoboSoccer AI core
 
 This file contains the definition of the AI data
 structure which holds the state of your bot's AI.

 You must become familiar with this structure and
 its contents. 

 You will need to modify this file to add headers
 for any functions you added to implemet the 
 soccer playing functionality of your bot.

 Be sure to document everything you do thoroughly.

 AI scaffold: Parker-Lee-Estrada, Summer 2013
 Updated by F. Estrada, Jul. 2022

***************************************************/

#ifndef _ROBO_AI_H
#define _ROBO_AI_H

#include "imagecapture/imageCapture.h"
#include "API/btcomm.h"
#include <stdio.h>
#include <stdlib.h>

// Change this to match the ports your bots motors are connected to
#define LEFT_MOTOR MOTOR_B
#define RIGHT_MOTOR MOTOR_C

/* The drive gears reverse motor rotation on both sides. Positive wheel
 * power always means travel toward the front of the robot. */
static inline int robot_wheel_power(int forward_power)
{
 return -forward_power;
}

#define AI_SOCCER 0 	// Play soccer!
#define AI_PENALTY 1    // Go score some goals!
#define AI_CHASE 2 	    // Kick the ball around and chase it!

#define NOISE_VAR 5.0                   // Minimum amount of displacement considered NOT noise (in pixels).

// Provisional measured-field configuration: x is goal-to-goal, y is width.
// Update these values after measuring the calibrated field rectangle.
#define FIELD_LENGTH_CM 170
#define FIELD_WIDTH_CM 115
#define FIELD_EDGE_MARGIN_CM 10.0 // Minimum roof-marker centre clearance from each field edge.

// Measured marker-to-front-crossbar offset and provisional tennis-ball radius.
#define MARKER_TO_BAR_CM 15.0
#define BALL_RADIUS_CM 3.3

#define SHOT_LINE_TOLERANCE_DEG 8.0
// Left duty relative to right duty. On the field, 54 and 55 bracketed straight at 60.
#define DRIVE_LEFT_TRIM (54.5 / 60.0)
int robot_drive_continuous(int left, int right);

#define TARGET_ARRIVAL_CM 3.0
#define BALL_REALIGN_DEG 9.0
#define CONFIRM_FRAMES 2

/* The following axle/bar geometry belongs to the existing chase controller. */
#ifndef PENALTY_MARKER_TO_AXLE_FORWARD_CM
#define PENALTY_MARKER_TO_AXLE_FORWARD_CM 0.0
#endif
#ifndef PENALTY_MARKER_TO_AXLE_RIGHT_CM
#define PENALTY_MARKER_TO_AXLE_RIGHT_CM 0.0
#endif
#ifndef PENALTY_AXLE_TO_BAR_CM
#define PENALTY_AXLE_TO_BAR_CM MARKER_TO_BAR_CM
#endif
#define PENALTY_SETUP_HALF_WIDTH_CM 10.0
#define PENALTY_MAX_SPEED_CM_S 75.0  // Conservative upper bound at full duty
#define PENALTY_DRIVE_MAX 100.0      // Maximum penalty wheel duty, percent

struct WheelPenalty {
 double bx,by,ux,uy;                // Original stationary ball and goalward unit vector
 double start_x,open_x,open_y,standoff,field_inset;
 double strike_start_time,strike_start_range,max_update_interval;
 double last_speed_time,last_speed_range,strike_speed;
 double precontact_speed,precontact_gap;  // Last camera speed interval ending before the estimated impact
 double marker_x,marker_y;           // Corrected center used to align and draw the jersey
 double observe_until;              // Finish any pending ball measurements after the brake
 double ball_sample_time,ball_sample_along,ball_sample_cross;
 double last_ball_sample,last_ball_along,rollout_speed;
 double follow_last_progress,follow_progress_time,follow_pulse_end,settle_at;
 double follow_peak_speed;           // Full-duty speed measured before slowing the follow-through
 int follow_started,ball_confirmed,speed_reported;
 double last_strike_frame_time;     // Last fresh observation during the wheel strike
 double strike_integral,strike_yaw_rate,previous_strike_yaw;
 double last_steer,prior_steer,delayed_steer;  // Applied steering history for camera lag
 double next_steer_report;
 int strike_pid_sample;
 double next_brake_retry;           // Monotonic time to poll an unconfirmed brake again
 int resume_after_brake;            // 100 to acquire heading, 102 to replan
 double pivot_offset,pivot_fit,pivot_weight;  // Signed axle-to-marker-front distance fitted in turns
 double prior_fx,prior_fy,prior_hx,prior_hy;
 double roll_fx,roll_fy;            // Start of a staging drive with provisional heading
 int inward_assumed,roll_gear;
 int turning;
 double wx,wy;                     // Current rear or clearance waypoint
 int runup_tried;                   // Only one retreat for acceleration per penalty
 double runup_progress_gap,runup_progress_time;
 int started,goal_locked,open_origin_valid,holding,drift_frames;
 int escape_gear,route_side,waypoint_valid,rear_waypoint;
};

/* Coordinates measured after the floor homography and optional legacy height
 * adjustment. The two maps independently project the uniform and the ball
 * to their ground positions. The label image is borrowed for one callback. */
struct GoalLineObservation {
 int complete,seen;
 double x,y;                       /* Ball centre in field coordinates, including beyond the line. */
};
struct PistonCameraFrame {
 const struct image *labels;
 double marker_scale[2], marker_shift[2];
 double ball_scale[2], ball_shift[2];
 int calibrated;
 const unsigned char *field_rgb;   /* rectified RGB before blob smoothing */
 unsigned char marker_rgb[3];
 int goal_view_complete,goal_ball_seen; /* Chase-only observation across the target goal line. */
 double goal_ball_x,goal_ball_y;        /* Calibrated centimetres; may lie beyond the pitch. */
 struct GoalLineObservation match_goals[2]; /* Left and right goal mouths, sampled on the same frame. */
};

/* Mode 0 attacks the goal opposite its starting half. On attack, state 1
 * starts collection, 14 takes the ball and 15 turns for the release. Only
 * state 6 draws the shot line and strikes. 7 watches the released ball and
 * 8/12 await kickoff after a goal for/against. State 10 guards the line
 * between the ball and our own goal, 11 yields, and 13/90 recover tracking. */
/* Mode 2 selects a goal from the signed robot heading at the start of each
 * attempt, stages behind the ball and drives the bar along the shot line.
 * Run: ./src/roboSoccer /dev/video0 1 2 (red uniform, chase mode).
 * 201 plan -> 202 turn -> 203 drive -> 204 align -> 205 verify launch
 * -> 206 strike -> 207 observe -> 201 retry, or 208 hold after a confirmed goal.
 * 209 watches a possible off-camera goal and resumes play if the ball returns.
 * 200 signs the forward heading during the opening drive. 290 handles lost tracking or motor communication.
 * With no safe route, brake and retry planning. A ball against the border may be
 * unreachable without moving the body outside the permitted field margin.
 *
 * Mode 2: dimensions are provisional; measure the actual robot before use.
 * Radius encloses the body around the tracked marker, for every heading.
 * MAX_SPEED is an upper bound at all chase powers, not a target speed.
 */
#define CHASE_BODY_RADIUS_CM 18.0
#define CHASE_CLEARANCE_CM 2.0
#define CHASE_OPP_RADIUS_CM 18.0
#define CHASE_MAX_SPEED_CM_S 75.0
#define CHASE_STOP_MARGIN_CM 3.0
#define CHASE_REPLAN_CM 4.0
#ifndef CHASE_GOAL_WIDTH_CM
#define CHASE_GOAL_WIDTH_CM 30.0   // Assumed clear opening between centered posts. Measure on the field.
#endif
#define CHASE_OPENING_REVERSE_RANGE_CM 30.0
#define CHASE_TURN_MIN_POWER 24
#define CHASE_TURN_MAX_POWER 55
#define CHASE_ROUTE_MIN_POWER 35
#define CHASE_ROUTE_MAX_POWER 88
#define CHASE_ROUTE_LEASE_MS 220
#define CHASE_RUN_TIMEOUT_SEC 2.0
#define CHASE_COOLDOWN_SEC 0.45
#define CHASE_ROUTE_MAX 20
#define CHASE_RETRY_SEC 0.35
#define CHASE_FRAME_GAP_SEC 0.65
/* Chase fork in top view. The 13 cm crossbar joins the two sloping arms.
 * The two tips span 20 cm, and their midpoint is 11 cm ahead of the red
 * marker's FRONT EDGE. All three dimensions are assembly measurements.
 * The tracked point is the marker centre; its distance to the front edge
 * is estimated at 10.8 cm from the calibrated images and can be overridden.
 * The centreline of the crossbar retains its separate mounting calibration.
 * Vertex coordinates below are relative to the axle; lateral is positive right. */
#ifndef CHASE_MARKER_TO_FRONT_EDGE_CM
#define CHASE_MARKER_TO_FRONT_EDGE_CM 10.8
#endif
#define CHASE_FRONT_EDGE_TO_TIPS_CM 11.0
#define CHASE_CROSSBAR_WIDTH_CM 13.0
#define CHASE_TIP_SPAN_CM 20.0
#ifndef CHASE_WALL_BASE_CM
#define CHASE_WALL_BASE_CM PENALTY_AXLE_TO_BAR_CM
#endif
#ifndef CHASE_WALL_BASE_HALF_CM
#define CHASE_WALL_BASE_HALF_CM (CHASE_CROSSBAR_WIDTH_CM / 2.0)
#endif
#ifndef CHASE_WALL_TIP_CM
#define CHASE_WALL_TIP_CM (CHASE_MARKER_TO_FRONT_EDGE_CM + CHASE_FRONT_EDGE_TO_TIPS_CM - PENALTY_MARKER_TO_AXLE_FORWARD_CM)
#endif
#ifndef CHASE_WALL_TIP_HALF_CM
#define CHASE_WALL_TIP_HALF_CM (CHASE_TIP_SPAN_CM / 2.0)
#endif
#ifndef CHASE_WALL_ROD_RADIUS_CM
#define CHASE_WALL_ROD_RADIUS_CM 0.45
#endif
#define CHASE_MARKER_TO_BAR_FACE_CM (PENALTY_MARKER_TO_AXLE_FORWARD_CM + CHASE_WALL_BASE_CM + CHASE_WALL_ROD_RADIUS_CM)
#ifndef CHASE_WALL_BODY_FRONT_CM
#define CHASE_WALL_BODY_FRONT_CM 10.0
#endif
#ifndef CHASE_WALL_BODY_REAR_CM
#define CHASE_WALL_BODY_REAR_CM 11.0
#endif
#ifndef CHASE_WALL_BODY_HALF_CM
#define CHASE_WALL_BODY_HALF_CM PENALTY_SETUP_HALF_WIDTH_CM
#endif
#define CHASE_WALL_WOOD_GAP_CM 0.75 // Free space from the outside of the rod to the board
struct ChaseData {
 double rx,ry,bx,by,hx,hy,ox,oy;
 int match_mode,match_defending,match_driving,match_clearance;
 double match_opp_seen,match_opp_vx,match_opp_vy,match_guard_x,match_guard_y;
 double match_guard_ox,match_guard_oy,match_guard_near_since;
 int match_guard_step_out;
 double match_outlet_distance,match_screen_until;
 double match_contested_at,match_contest_ox,match_contest_oy,match_contest_bx,match_contest_by;
 int match_challenging,match_contact,match_pivoting;
 double last_fork_at,collision_seen_at,collision_theirs_since,collision_reverse_until;
 double collision_progress_at,collision_x,collision_y,collision_heading;
 int collision_turn,collision_released,collision_defending;
 double match_intake_bx,match_intake_by,match_intake_at,match_intake_speed; // Free-ball motion just outside the bar.
 int match_acquiring; // Direct ball-center approach before aligning to the shot line.
 double match_last_progress,match_progress_x,match_progress_y,match_hold_since,match_hold_gap;
 double match_ball_seen_at; // Last fresh camera observation with a valid ball position.
 int match_recollecting; // Recover a ball that slipped during the possession turn.
 double match_line_bx,match_line_by; // Launch ball in floor coordinates. Fixed through impact and follow-through.
 double pivot_offset,pivot_weight; // Signed roof-center offset from the wheel axle, estimated during turns.
 int force_rear; // A close, misaligned approach needs a rear setup before another attempt.
 double marker_to_bar,heading_step; // Measured roof center to bar, and yaw change since last frame.
 int opponent;
 int goal_dir,shot_goal_dir,shot_taken; // Planned goal from signed heading; last fired shot observed separately.
 int goal_steps,goal_missing;
 int match_goal_entry,match_center_frames;
 double match_ball_at,match_ball_x,match_ball_y;
 double goal_ref_speed,goal_ref_mid,goal_sample_at,goal_ball_x,goal_ball_y,goal_exit_at;
 double now,entered,plan_started,pulse_until,cooldown_until;
 int pulse_active,frames,resume_state;
 int brake_confirmed,heading_confirmed,opening_active,opening_gear;
 double retry_at,last_frame,opening_x,opening_y,opening_hx,opening_hy;
 const char *wait_reason;
 double planned_bx,planned_by,kick_x,kick_y,stroke_limit;
 double route_x[CHASE_ROUTE_MAX],route_y[CHASE_ROUTE_MAX];
 int route_count,route_index;
 int route_reverse,kick_started;
 double kick_started_at,kick_bx,kick_by,kick_hx,kick_hy;
 double speed_sample_time,speed_x,speed_y,last_speed_report;
 double match_drive_mean,match_drive_diff,match_drive_at; // Last acknowledged match drive, in duty points and seconds.
 double last_bx,last_by,last_seen,ball_vx,ball_vy;
};

/* Carry integer motor rounding error across overlapping timed commands. */
struct WheelTrim {
 double sent_at, duration, rounding_error, error_seconds;
};

struct AI_data{
    struct WheelTrim wheel_trim;
    struct WheelPenalty penalty;
    int last_control_frame;
    struct ChaseData chase;
	// This data structure is used to hold all data relevant to the state of the AI.
	// This includes, of course, the current state, as well as the status of
	// our own bot, the opponent (if present), and the ball (if present).
	// For each agent in the game we keep a pointer to the blob that corresponds
	// to the agent (see the blob data structure in imageCapture.h), and data
	// about its old position, as well as current velocity and heading vectors.
	//
	// MIND THE NOISE.

	// Robot's playfield side id (w.r.t. the viepoint of the camera).
	int side;		// side=0 implies the robot's own side is the left side
                    // side=1 implies the robot's own side is the right side
                    // This is set based on the robot's initial position
                    // on the field
    int botCol;		// Own bot's colour. 0 - green, 1 - red

	int state;		// Current AI state

    double turn_heading_x, turn_heading_y;   // Signed jersey axis in rectified pixels
    int shot_started, shot_fault;

	// Object ID status for self, opponent, and ball. Just boolean 
        // values indicating whether blobs have been found for each of these
	// entities.
	int selfID;
	int oppID;
	int ballID;

	// Blob track data. Ball likely needs to be detected at each frame
	// separately. So we keep old location to estimate v
	struct blob *ball;		       // Current ball blob *NULL* if ball is not visible/found
	double old_bcx, old_bcy;	   // Previous ball cx,cy
	double bvx,bvy;			       // Ball velocity vector
	double bmx,bmy;			       // Ball motion vector
	double bdx,bdy;                // Ball heading direction (from blob shape)

	// Self track data. Done separately each frame
    struct blob *self;		       // Current self blob *NULL* if not visible/found
	double old_scx, old_scy;	   // Previous self (cx,cy)
	double svx,svy;			       // Current self [vx vy]
	double smx,smy;			       // Self motion vector
	double sdx,sdy;                // Self heading direction (from blob shape)

	// Opponent track data. Done separately each frame
    struct blob *opp;		       // Current opponent blob *NULL* if not visible/found
	double old_ocx, old_ocy;	   // Previous opponent (cx,cy)
	double ovx,ovy;			       // Current opponent [vx vy]
	double omx,omy;			       // Opponent motion vector
	double odx,ody;                // Opponent heading direction (from blob shape)
};

struct RoboAI {
	// Main AI data container. It allows us to specify which function
	// will handle the AI, and sets up a data structure to store the
	// AI's data (see above).
	void (* runAI)(struct RoboAI *ai, struct blob *, void *state);
	void (* calibrate)(struct RoboAI *ai, struct blob *);
	struct AI_data st;
    struct displayList *DPhead;
};

/**
 * \brief Set up an AI structure for playing roboSoccer
 *
 * Set up an AI structure for playing roboSoccer. Must be
 * called before using the AI structure during gameplay.
 * \param[in] mode The operational mode for the AI
 * \param[out] ai A structure containing data necessary for
 * 		AI algorithms
 * \pre ai is uninitialized
 * \post ai is set up for use, and must be cleaned up using
 * 		cleanupAI
 */
int setupAI(int mode, int own_col, struct RoboAI *ai);

/**
 * \brief Top-level AI loop.
 * 
 * Decides based on current state and blob configuration what
 * the bot should do next, and calls the appropriate behaviour
 * function.
 *
 * \param[in] ai, pointer to the data structure for the running AI
 * \param[in] blobs, pointer to the current list of tracked blobs
 * \param[out] void, but the state description in the AI structure may have changed
 * \pre ai is not NULL, blobs is not NULL
 * \post ai is not NULL, blobs is not NULL
 */
void AI_main(struct RoboAI *ai, struct blob *blobs, void *state);

// Calibration stub
void AI_calibrate(struct RoboAI *ai, struct blob *blobs);

/* PaCode - just the function headers - see the functions for descriptions */
void id_bot(struct RoboAI *ai, struct blob *blobs);
struct blob *id_coloured_blob2(struct RoboAI *ai, struct blob *blobs, int col);
void track_agents(struct RoboAI *ai, struct blob *blobs);

// Display List functions
// the AI data structure provides a way for you to add graphical markers on-screen,
// the functions below add points or lines at a specified location and with the
// colour you want. Items you add will remain there until cleared. Do not mess
// with the list directly, use the functions below!
// Colours are specified as floating point values in [0,255], black is [0,0,0]
// white is [255,255,255].
struct displayList *addPoint(struct displayList *head, int x, int y, double R, double G, double B);
struct displayList *addLine(struct displayList *head, int x1, int y1, int x2, int y2, double R, double G, double B);
struct displayList *addVector(struct displayList *head, int x1, int y1, double dx, double dy, int length, double R, double G, double B);
struct displayList *addCross(struct displayList *head, int x, int y, int length, double R, double G, double B);
struct displayList *clearDP(struct displayList *head);

/****************************************************************************
 TO DO:
   Add headers for your own functions implementing the bot's soccer
   playing functionality below.
*****************************************************************************/

void reset_chase(struct RoboAI *ai);
void run_chase(struct RoboAI *ai);
int plan_chase_kick(struct RoboAI *ai);
int turn_to_waypoint(struct RoboAI *ai);
int drive_to_waypoint(struct RoboAI *ai);
int align_to_ball(struct RoboAI *ai);
int approach_for_kick(struct RoboAI *ai);
int execute_safe_push(struct RoboAI *ai);
int observe_ball_motion(struct RoboAI *ai);

#endif
