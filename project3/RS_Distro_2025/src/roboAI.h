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

#define AI_SOCCER 0 	// Play soccer!
#define AI_PENALTY 1    // Go score some goals!
#define AI_CHASE 2 	    // Kick the ball around and chase it!

#define NOISE_VAR 5.0                   // Minimum amount of displacement considered NOT noise (in pixels).

// Provisional measured-field configuration: x is goal-to-goal, y is width.
// Update these values after measuring the calibrated field rectangle.
#define FIELD_LENGTH_CM 170
#define FIELD_WIDTH_CM 115
#define SHOT_DISTANCE_CM 30.0

// State 105: measured marker-to-crossbar offset; provisional tennis-ball radius.
#define MARKER_TO_BAR_CM 15.0
#define BALL_RADIUS_CM 3.3
#define APPROACH_GAP_CM 3.0
#define APPROACH_POWER 22
#define APPROACH_NEAR_POWER 15
#define APPROACH_READY_EXTRA_CM 1.5
#define APPROACH_MIN_GAP_CM 1.5

// State 106 trial settings: milliseconds, motor power in [0,100].
#define SHOT_LINE_TOLERANCE_DEG 8.0
#define SHOT_LEFT_POWER 77
#define SHOT_RIGHT_POWER 100
#define SHOT_RAMP_UP_MS 150
#define SHOT_RUN_MS 1000
#define SHOT_RAMP_DOWN_MS 150

// Faster penalty profile. Tune these on the actual calibrated field.
#define TARGET_TURN_POWER 18
#define TARGET_HEADING_TOLERANCE_DEG 12.0
#define DRIVE_REALIGN_DEG 24.0
#define TARGET_ARRIVAL_CM 3.0
#define DRIVE_SLOW_DISTANCE_CM 10.0
#define DRIVE_FAST_POWER 45
#define DRIVE_SLOW_POWER 20
#define SHOT_ALIGN_POWER 16
#define BALL_ALIGN_TOLERANCE_DEG 6.0
// Hysteresis: leave alignment within 6 deg; return only above 9 deg.
#define BALL_REALIGN_DEG 9.0
#define CONFIRM_FRAMES 2
#define ARRIVAL_SETTLE_SEC 0.20
#define ALIGN_INITIAL_SETTLE_SEC 0.20
#define ALIGN_PULSE_SETTLE_SEC 0.25
#define APPROACH_SETTLE_SEC 0.20

/* Mode 1 only: aim at a distant run-up point, accelerate once, then brake.
 * SHOT_DISTANCE_CM and the older approach/push settings above are retained
 * for mode 2. All distances below require the measured field calibration.
 * Speed/latency/footprint values are INITIAL ESTIMATES: calibrate on the bot.
 */
#define PENALTY_RUNUP_CM 45.0       // Marker centre to ball centre at staging
#define PENALTY_MIN_RUNUP_GAP_CM 18.0 // Free travel before crossbar contact
#define PENALTY_TURN_MIN_POWER 18
#define PENALTY_TURN_MAX_POWER 38
#define PENALTY_TURN_KP 0.65        // Power per degree, clamped to min/max
#define PENALTY_DRIVE_FAST_POWER 65
#define PENALTY_DRIVE_NEAR_POWER 24
#define PENALTY_STEER_KP 0.65
#define PENALTY_STEER_MAX 12.0
#define PENALTY_AIM_SETTLE_SEC 0.08
#define PENALTY_AIM_FINE_DEG 18.0
#define PENALTY_AIM_PULSE_MS 60
#define PENALTY_START_POWER 40
#define PENALTY_ACCEL_SEC 0.30
#define PENALTY_COMMAND_MS 250      // EV3 auto-brakes if updates cease
#define PENALTY_MAX_SPEED_CM_S 75.0 // Measured upper bound needed for leases
#define PENALTY_STOP_LATENCY_SEC 0.035 // Camera/command/braking lead estimate
#define PENALTY_FOLLOW_THROUGH_CM 0.8 // Maximum planned travel past contact
#define PENALTY_COMMIT_GAP_CM 8.0   // Straight wheels close to contact
#define PENALTY_BALL_MOVED_CM 1.5
#define PENALTY_BALL_PLAN_DRIFT_CM 3.0
#define PENALTY_LANE_ERROR_CM 5.0
#define PENALTY_RUN_TIMEOUT_SEC 2.0
#define PENALTY_BODY_RADIUS_CM 18.0 // Must enclose the entire rotating robot
#define PENALTY_CLEARANCE_CM 2.0

struct PenaltyData {
 double planned_bx,planned_by;       // Staging plan, in cm
 double bx,by,ux,uy;                // Frozen ball and shot direction at launch
 double started,last_time,last_rx,last_ry,speed,command_until;
 int finished;                     // Latches after any run-up stop; no re-kick
};

/* Mode 2 uses the same faster tolerance profile as Mode 1 above.
 * Run: ./src/roboSoccer /dev/video0 1 2 (red uniform, chase mode).
 * 201 plan -> 202 turn -> 203 drive -> 204 align -> 205 approach
 * -> 206 bounded push -> 207 observe -> 201 repeat.
 * 290 brakes until usable tracking/clearance returns; 299 requires AI reset.
 * No safe route: remain stopped in 201. A ball against the border may be
 * unreachable without moving the body outside the permitted field margin.
 *
 * Mode 2: dimensions are provisional; measure the actual robot before use.
 * Radius encloses the body around the tracked marker, for every heading.
 * MAX_SPEED is an upper bound at all chase powers, not a target speed.
 */
#define CHASE_BODY_RADIUS_CM 18.0
#define CHASE_CLEARANCE_CM 2.0
#define CHASE_OPP_RADIUS_CM 18.0
#define CHASE_MAX_SPEED_CM_S 60.0
#define CHASE_STOP_MARGIN_CM 3.0
#define CHASE_REPLAN_CM 4.0
#define CHASE_PUSH_MS 220
#define CHASE_PUSH_LEFT_POWER 38
#define CHASE_PUSH_RIGHT_POWER 50
#define CHASE_COOLDOWN_SEC 0.45
#define CHASE_PLAN_TIMEOUT_SEC 45.0
#define CHASE_ROUTE_MAX 20

struct ChaseData {
 double rx,ry,bx,by,hx,hy,ox,oy;
 int opponent;
 double now,entered,plan_started,pulse_until,settle_until,cooldown_until;
 int pulse_active,frames,valid_frames,resume_state;
 double planned_bx,planned_by,kick_x,kick_y;
 double route_x[CHASE_ROUTE_MAX],route_y[CHASE_ROUTE_MAX];
 int route_count,route_index;
 double last_bx,last_by,last_seen,ball_vx,ball_vy;
};

struct AI_data{
    struct PenaltyData penalty;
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

    // Shot point is the target for our tracked marker centre, in unwarped pixels.
    double shot_point_x, shot_point_y;
    double turn_heading_x, turn_heading_y;
    double turn_started_at;
    int turn_aligned_frames, turn_fault;
    int shot_turn_phase; // 0: observe, 1: short turn, 2: brake and settle
    double shot_phase_until;
    double drive_started_at;
    int drive_fault;
    double arrival_until;
    int arrival_frames;
    int shot_point_valid; // Written by choose_shot_point() before state 102.
    int approach_phase, approach_frames, approach_fault;
    double approach_until;
    int shot_started, shot_fault;
    double shot_until; // Absolute deadline for the single penalty run-up.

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

// Returns 1 when a usable shot point has been stored, otherwise 0.
int choose_shot_point(struct RoboAI *ai);
int turn_to_shot_point(struct RoboAI *ai);
int drive_to_shot_point(struct RoboAI *ai);
int align_shot(struct RoboAI *ai);
int check_shot_line(struct RoboAI *ai, const char *stage);
int approach_ball(struct RoboAI *ai);
int execute_shot(struct RoboAI *ai);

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
