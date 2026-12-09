/**************************************************************************
  CSC C85 - UTSC RoboSoccer AI core

  This file is where the actual planning is done and commands are sent
  to the robot.

  Please read all comments in this file, and add code where needed to
  implement your game playing logic. 

  Things to consider:

  - Plan - don't just react
  - Use the heading vectors!
  - Mind the noise (it's everywhere)
  - Try to predict what your oponent will do
  - Use feedback from the camera

  What your code should not do: 

  - Attack the opponent, or otherwise behave aggressively toward the
    oponent
  - Hog the ball (you can kick it, push it, or leave it alone)
  - Sit at the goal-line or inside the goal
  - Run completely out of bounds

  AI scaffold: Parker-Lee-Estrada, Summer 2013

  EV3 Version 2.0 - Updated Jul. 2022 - F. Estrada
***************************************************************************/

#include <math.h>
#include <string.h>
#include <time.h>
#include <initializer_list>
#include "roboAI.h"			// <--- Look at this header file!
extern int sx;              // Get access to the image size from the imageCapture module
extern int sy;
extern int frameNo;                 // Incremented by getFrame after a successful capture
extern double camera_frame_capture_time;  // CLOCK_MONOTONIC from V4L2, or zero if unavailable
int laggy=0;
static void run_wheel_penalty(struct RoboAI *ai);
static void penalty_stop(struct RoboAI *ai,const char *message);
static const struct PistonCameraFrame *penalty_camera_frame;

/**************************************************************
 * Display List Management
 * 
 * The display list head is kept as a pointer inside the A.I. 
 * data structure. Initially NULL (of course). It works like
 * any other linked list - anytime you add a graphical marker
 * it's added to the list, the imageCapture code loops over
 * the list and draws any items in there.
 * 
 * The list IS NOT CLEARED between frames (so you can display
 * things like motion paths that go over mutiple frames).
 * Your code will need to call clearDP() when you want this
 * list cleared.
 * 
 * ***********************************************************/
struct displayList *addPoint(struct displayList *head, int x, int y, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addPoint(): Out of memory!\n");
    return head;
  }
  newNode->type=0;
  newNode->x1=x;
  newNode->y1=y;
  newNode->x2=-1;
  newNode->y2=-1;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  
  newNode->next=head;
  return(newNode);
}

struct displayList *addLine(struct displayList *head, int x1, int y1, int x2, int y2, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x1;
  newNode->y1=y1;
  newNode->x2=x2;
  newNode->y2=y2;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);  
}

struct displayList *addVector(struct displayList *head, int x1, int y1, double dx, double dy, int length, double R, double G, double B)
{
  struct displayList *newNode;
  double l;
  
  l=sqrt((dx*dx)+(dy*dy));
  dx=dx/l;
  dy=dy/l;
  
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addVector(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x1;
  newNode->y1=y1;
  newNode->x2=x1+(length*dx);
  newNode->y2=y1+(length*dy);
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);
}

struct displayList *addCross(struct displayList *head, int x, int y, int length, double R, double G, double B)
{
  struct displayList *newNode;
  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x-length;
  newNode->y1=y;
  newNode->x2=x+length;
  newNode->y2=y;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  head=newNode;

  newNode=(struct displayList *)calloc(1,sizeof(struct displayList));
  if (newNode==NULL)
  {
    fprintf(stderr,"addLine(): Out of memory!\n");
    return head;
  }
  newNode->type=1;
  newNode->x1=x;
  newNode->y1=y-length;
  newNode->x2=x;
  newNode->y2=y+length;
  newNode->R=R;
  newNode->G=G;
  newNode->B=B;
  newNode->next=head;
  return(newNode);
}

struct displayList *clearDP(struct displayList *head)
{
  struct displayList *q;
  while(head)
  {
      q=head->next;
      free(head);
      head=q;
  }
  return(NULL);
}

/**************************************************************
 * End of Display List Management
 * ***********************************************************/

/*************************************************************
 * Blob identification and tracking
 * ***********************************************************/

struct blob *id_coloured_blob2(struct RoboAI *ai, struct blob *blobs, int col)
{
 /////////////////////////////////////////////////////////////////////////////
 // This function looks for and identifies a blob with the specified colour.
 // It uses the hue and saturation values computed for each blob and tries to
 // select the blob that is most like the expected colour (red, green, or blue)
 //
 // If you find that tracking of blobs is not working as well as you'd like,
 // you can try to improve the matching criteria used in this function.
 // Remember you also have access to shape data and orientation axes for blobs.
 //
 // Inputs: The robot's AI data structure, a list of blobs, and a colour target:
 // Colour parameter: 0 -> Blue bot
 //                   1 -> Red bot
 //                   2 -> Yellow ball
 // Returns: Pointer to the blob with the desired colour, or NULL if no such
 // 	     blob can be found.
 /////////////////////////////////////////////////////////////////////////////

 struct blob *p, *fnd;
 double vr_x,vr_y,maxfit,mincos,dp;
 double vb_x,vb_y,fit;
 double maxsize=0;
 double maxgray;
 int grayness;
 int i;
 static double Mh[4]={-1,-1,-1,-1};
 static double mx0,my0,mx1,my1,mx2,my2;
 FILE *f;
 
 // Import calibration data from file - this will contain the colour values selected by
 // the user in the U.I.
 if (Mh[0]==-1)
 {
  f=fopen("colours.dat","r");
  if (f!=NULL)
  {
   fread(&Mh[0],4*sizeof(double),1,f);
   fclose(f);
   mx0=cos(Mh[0]);
   my0=sin(Mh[0]);
   mx1=cos(Mh[1]);
   my1=sin(Mh[1]);
   mx2=cos(Mh[2]);
   my2=sin(Mh[2]);
  }
 }

 if (Mh[0]==-1)
 {
     fprintf(stderr,"roboAI.c :: id_coloured_blob2(): No colour calibration data, can not ID blobs. Please capture colour calibration data on the U.I. first\n");
     return NULL;
 }
 
 maxfit=.025;                                             // Minimum fitness threshold
 mincos=.9;                                               // Threshold on colour angle similarity
 maxgray=.25;                                             // Maximum allowed difference in colour
                                                          // to be considered gray-ish (as a percentage
                                                          // of intensity)

 // The reference colours here are in the HSV colourspace, we look at the hue component, which is a
 // defined within a colour-wheel that contains all possible colours. Hence, the hue component
 // is a value in [0 360] degrees, or [0 2*pi] radians, indicating the colour's location on the
 // colour wheel. If we want to detect a different colour, all we need to do is figure out its
 // location in the colour wheel and then set the angles below (in radians) to that colour's
 // angle within the wheel.
 // For reference: Red is at 0 degrees, Yellow is at 60 degrees, Green is at 120, and Blue at 240.

  // Agent IDs are as follows: 0 : blue bot,  1 : red bot, 2 : yellow ball
  if (col==0) {vr_x=mx0; vr_y=my0;}                                                    
  else if (col==1) {vr_x=mx1; vr_y=my1;}
  else if (col==2) {vr_x=mx2; vr_y=my2;}

 // In what follows, colours are represented by a unit-length vector in the direction of the
 // hue for that colour. Similarity between two colours (e.g. a reference above, and a pixel's
 // or blob's colour) is measured as the dot-product between the corresponding colour vectors.
 // If the dot product is 1 the colours are identical (their vectors perfectly aligned), 
 // from there, the dot product decreases as the colour vectors start to point in different
 // directions. Two colours that are opposite will result in a dot product of -1.
 
 p=blobs;
 while (p!=NULL)
 { 
  if (p->size>maxsize) maxsize=p->size;
  p=p->next;
 }

 p=blobs;
 fnd=NULL;
 while (p!=NULL)
 {
  // Normalization and range extension
  vb_x=cos(p->H);
  vb_y=sin(p->H);

  dp=(vb_x*vr_x)+(vb_y*vr_y);                                       // Dot product between the reference color vector, and the
                                                                    // blob's color vector.

  fit=dp*p->S*p->S*(p->size/maxsize);                               // <<< --- This is the critical matching criterion.
                                                                    // * THe dot product with the reference direction,
                                                                    // * Saturation squared
                                                                    // * And blob size (in pixels, not from bounding box)
                                                                    // You can try to fine tune this if you feel you can
                                                                    // improve tracking stability by changing this fitness
                                                                    // computation

  // Check for a gray-ish blob - they tend to give trouble
  grayness=0;
  if (fabs(p->R-p->G)/p->R<maxgray&&fabs(p->R-p->G)/p->G<maxgray&&fabs(p->R-p->B)/p->R<maxgray&&fabs(p->R-p->B)/p->B<maxgray&&\
      fabs(p->G-p->B)/p->G<maxgray&&fabs(p->G-p->B)/p->B<maxgray) grayness=1;
  
  if (fit>maxfit&&dp>mincos&&grayness==0)
  {
   fnd=p;
   maxfit=fit;
  }
  
  p=p->next;
 }

 return(fnd);
}

void track_agents(struct RoboAI *ai, struct blob *blobs)
{
 ////////////////////////////////////////////////////////////////////////
 // This function does the tracking of each agent in the field. It looks
 // for blobs that represent the bot, the ball, and our opponent (which
 // colour is assigned to each bot is determined by a command line
 // parameter).
 // It keeps track within the robot's AI data structure of multiple 
 // parameters related to each agent:
 // - Position
 // - Velocity vector. Not valid while rotating, but possibly valid
 //   while turning.
 // - Motion direction vector. Not valid
 //   while rotating - possibly valid while turning
 // - Heading direction - vector obtained from the blob shape, it is
 //   correct up to a factor of (-1) (i.e. it may point backward w.r.t.
 //   the direction your bot is facing). This vector remains valid
 //   under rotation.
 // - Pointers to the blob data structure for each agent
 //
 // This function will update the blob data structure with the velocity
 // and heading information from tracking. 
 //
 // NOTE: If a particular agent is not found, the corresponding field in
 //       the AI data structure (ai->st.ball, ai->st.self, ai->st.opp)
 //       will remain NULL. Make sure you check for this before you 
 //       try to access an agent's blob data! 
 //
 // In addition to this, if calibration data is available then this
 // function adjusts the Y location of the bot and the opponent to 
 // adjust for perspective projection error. See the handout on how
 // to perform the calibration process.
 //
 // This function receives a pointer to the robot's AI data structure,
 // and a list of blobs.
 //
 // You can change this function if you feel the tracking is not stable.
 // First, though, be sure to completely understand what it's doing.
 /////////////////////////////////////////////////////////////////////////

 struct blob *p;
 double mg,vx,vy,pink,doff,dmin,dmax,adj;
 
 // Reset ID flags and agent blob pointers
 ai->st.ballID=0;
 ai->st.selfID=0;
 ai->st.oppID=0;
 ai->st.ball=NULL;			// Be sure you check these are not NULL before
 ai->st.self=NULL;			// trying to access data for the ball/self/opponent!
 ai->st.opp=NULL;
 
 // Find the ball
 p=id_coloured_blob2(ai,blobs,2);
 if (p)
 {
  ai->st.ball=p;			// New pointer to ball
  ai->st.ballID=1;			// Set ID flag for ball (we found it!)
  ai->st.bvx=p->cx-ai->st.old_bcx;	// Update ball velocity in ai structure and blob structure
  ai->st.bvy=p->cy-ai->st.old_bcy;
  ai->st.ball->vx=ai->st.bvx;
  ai->st.ball->vy=ai->st.bvy;
  ai->st.bdx=p->dx;
  ai->st.bdy=p->dy;

  ai->st.old_bcx=p->cx; 		// Update old position for next frame's computation
  ai->st.old_bcy=p->cy;
  ai->st.ball->idtype=3;

  vx=ai->st.bvx;			// Compute motion direction (normalized motion vector)
  vy=ai->st.bvy;
  mg=sqrt((vx*vx)+(vy*vy));
  if (mg>NOISE_VAR)			// Update heading vector if meaningful motion detected
  {
   vx/=mg;
   vy/=mg;
   ai->st.bmx=vx;
   ai->st.bmy=vy;
  }
  else
  {
    ai->st.bmx=0;
    ai->st.bmy=0;
  }
  ai->st.ball->mx=ai->st.bmx;
  ai->st.ball->my=ai->st.bmy;
 }
 else {
  ai->st.ball=NULL;
 }
 
 // ID our bot - the colour is set from commane line, 0=Blue, 1=Red
 p=id_coloured_blob2(ai,blobs,ai->st.botCol);
 if (p!=NULL&&p!=ai->st.ball)
 {
  ai->st.self=p;			// Update pointer to self-blob
  ai->st.selfID=1;
  ai->st.svx=p->cx-ai->st.old_scx;
  ai->st.svy=p->cy-ai->st.old_scy;
  ai->st.self->vx=ai->st.svx;
  ai->st.self->vy=ai->st.svy;
  ai->st.sdx=p->dx;
  ai->st.sdy=p->dy;

  vx=ai->st.svx;
  vy=ai->st.svy;
  mg=sqrt((vx*vx)+(vy*vy));
//  printf("--->    Track agents(): d=[%lf, %lf], [x,y]=[%3.3lf, %3.3lf], old=[%3.3lf, %3.3lf], v=[%2.3lf, %2.3lf], motion=[%2.3lf, %2.3lf]\n",ai->st.sdx,ai->st.sdy,ai->st.self->cx,ai->st.self->cy,ai->st.old_scx,ai->st.old_scy,vx,vy,vx/mg,vy/mg);
  if (mg>NOISE_VAR)
  {
   vx/=mg;
   vy/=mg;
   ai->st.smx=vx;
   ai->st.smy=vy;
  }
  else
  {
   ai->st.smx=0;
   ai->st.smy=0;
  }
  ai->st.self->mx=ai->st.smx;
  ai->st.self->my=ai->st.smy;
  ai->st.old_scx=p->cx; 
  ai->st.old_scy=p->cy;
  ai->st.self->idtype=1;
 }
 else ai->st.self=NULL;

 // ID our opponent - whatever colour is not botCol
 if (ai->st.botCol==0) p=id_coloured_blob2(ai,blobs,1);
 else p=id_coloured_blob2(ai,blobs,0);
 if (p!=NULL&&p!=ai->st.ball&&p!=ai->st.self)
 {
  ai->st.opp=p;	
  ai->st.oppID=1;
  ai->st.ovx=p->cx-ai->st.old_ocx;
  ai->st.ovy=p->cy-ai->st.old_ocy;
  ai->st.opp->vx=ai->st.ovx;
  ai->st.opp->vy=ai->st.ovy;
  ai->st.odx=p->dx;
  ai->st.ody=p->dy;

  ai->st.old_ocx=p->cx; 
  ai->st.old_ocy=p->cy;
  ai->st.opp->idtype=2;

  vx=ai->st.ovx;
  vy=ai->st.ovy;
  mg=sqrt((vx*vx)+(vy*vy));
  if (mg>NOISE_VAR)
  {
   vx/=mg;
   vy/=mg;
   ai->st.omx=vx;
   ai->st.omy=vy;
  }
  else
  {
   ai->st.omx=0;
   ai->st.omy=0;
  }
  ai->st.opp->mx=ai->st.omx;
  ai->st.opp->my=ai->st.omy;
 }
 else ai->st.opp=NULL;

}

void id_bot(struct RoboAI *ai, struct blob *blobs)
{
 ///////////////////////////////////////////////////////////////////////////////
 // ** DO NOT CHANGE THIS FUNCTION **
 // This routine calls track_agents() to identify the blobs corresponding to the
 // robots and the ball. It commands the bot to move forward slowly so heading
 // can be established from blob-tracking.
 //
 // NOTE 1: All heading estimates, velocity vectors, position, and orientation
 //         are noisy. Remember what you have learned about noise management.
 //
 // NOTE 2: Heading and velocity estimates are not valid while the robot is
 //         rotating in place (and the final heading vector is not valid either).
 //         To re-establish heading, forward/backward motion is needed.
 //
 // NOTE 3: However, you do have a reliable orientation vector within the blob
 //         data structures derived from blob shape. It points along the long
 //         side of the rectangular 'uniform' of your bot. It is valid at all
 //         times (even when rotating), but may be pointing backward and the
 //         pointing direction can change over time.
 //
 // You should *NOT* call this function during the game. This is only for the
 // initialization step. Calling this function during the game will result in
 // unpredictable behaviour since it will update the AI state.
 ///////////////////////////////////////////////////////////////////////////////
 
 struct blob *p;
 static double stepID=0;
 static double oldX,oldY;
 double frame_inc=1.0/5.0;
 double dist;
 
 track_agents(ai,blobs);		// Call the tracking function to find each agent

 robot_drive_continuous(30,30);			// Start forward motion to establish heading
                                                // Will move for a few frames.
  
 if (ai->st.selfID==1&&ai->st.self!=NULL)
  fprintf(stderr,"Successfully identified self blob at (%f,%f)\n",ai->st.self->cx,ai->st.self->cy);
 if (ai->st.oppID==1&&ai->st.opp!=NULL)
  fprintf(stderr,"Successfully identified opponent blob at (%f,%f)\n",ai->st.opp->cx,ai->st.opp->cy);
 if (ai->st.ballID==1&&ai->st.ball!=NULL)
  fprintf(stderr,"Successfully identified ball blob at (%f,%f)\n",ai->st.ball->cx,ai->st.ball->cy);

 stepID+=frame_inc;
 if (stepID>=1&&ai->st.selfID==1)	// Stop after a suitable number of frames.
 {
  ai->st.state+=1;
  stepID=0;
  BT_all_stop(0);
 }
 else if (stepID>=1) stepID=0;

 // At each point, each agent currently in the field should have been identified.
 return;
}
/*********************************************************************************
 * End of blob ID and tracking code
 * ******************************************************************************/

/*********************************************************************************
 * Routine to initialize the AI 
 * *******************************************************************************/
/* A roof marker indicates position only. Set the measured footprint for a
 * match, or use the ordinary 20 cm square. Match planning uses half the estimated body width. */
static double match_opponent_side=20.;
/* setupAI is also called on first startup, before any previous match exists. */
static struct {
 struct RoboAI *owner;
 int colour,goal;
 double reset_at,hx,hy;
} match_restart={};
static double controller_clock(void);

static void remember_match_reset(struct RoboAI *ai,int mode,int colour,double now)
{
 const int previous=mode==AI_SOCCER && match_restart.owner==ai && match_restart.colour==colour;
 if(previous && ai->st.chase.goal_dir){
  const struct ChaseData *c=&ai->st.chase;
  match_restart.goal=c->goal_dir;
  match_restart.hx=c->heading_confirmed?c->hx:0.;
  match_restart.hy=c->heading_confirmed?c->hy:0.;
  match_restart.reset_at=now;
 }else if(!previous || ai->st.state!=0){
  match_restart.goal=0;
 }
 match_restart.owner=mode==AI_SOCCER?ai:NULL;
 match_restart.colour=colour;
}

static int resume_match_reset(struct RoboAI *ai,double now)
{
 const int goal=match_restart.goal;
 match_restart.goal=0;
 const double age=now-match_restart.reset_at;
 if(!goal || match_restart.owner!=ai || match_restart.colour!=ai->st.botCol ||
    !isfinite(age) || age<0. || age>3.)return 0;
 struct ChaseData *c=&ai->st.chase;
 c->goal_dir=goal;ai->st.side=goal<0;
 c->hx=match_restart.hx;c->hy=match_restart.hy;
 c->heading_confirmed=hypot(c->hx,c->hy)>.9;
 ai->st.state=c->heading_confirmed?214:200;
 fprintf(stderr,"Match: quick reset after %.2f s, still attacking %s.\n",age,goal<0?"left":"right");
 return 1;
}

int setupAI(int mode, int own_col, struct RoboAI *ai)
{
 /////////////////////////////////////////////////////////////////////////////
 // ** DO NOT CHANGE THIS FUNCTION **
 // This sets up the initial AI for the robot. There are three different modes:
 //
 // SOCCER -> Complete AI, tries to win a soccer game against an opponent
 // PENALTY -> Score a goal (no goalie!)
 // CHASE -> Kick the ball and chase it around the field
 //
 // Each mode sets a different initial state (0, 100, 200). Hence, 
 // AI states for SOCCER will be 0 through 99
 // AI states for PENALTY will be 100 through 199
 // AI states for CHASE will be 200 through 299
 //
 // You will of course have to add code to the AI_main() routine to handle
 // each mode's states and do the right thing.
 //
 // Your bot should not become confused about what mode it started in!
 //////////////////////////////////////////////////////////////////////////////        

 remember_match_reset(ai,mode,own_col,controller_clock());
 memset(&ai->st.wheel_trim,0,sizeof(ai->st.wheel_trim));
 switch (mode) {
 case AI_SOCCER:
	fprintf(stderr,"Match controller: match-corner-release-v112\n");
        {
         const char *setting=getenv("ROBO_OPPONENT_CM");
         char *end=NULL;
         const double side=setting?strtod(setting,&end):20.;
         match_opponent_side=setting && (end==setting || *end || !isfinite(side) || side<20. || side>30.)?30.:side;
         fprintf(stderr,"Match: opponent footprint %.1f x %.1f cm.\n",match_opponent_side,match_opponent_side);
        }
        ai->st.last_control_frame=frameNo;
        ai->st.state=0;		// <-- Set AI initial state to 0
        break;
 case AI_PENALTY:
	fprintf(stderr,"Penalty controller: wheel-strike-v13-runup17\n");
        memset(&ai->st.penalty,0,sizeof(ai->st.penalty));
        ai->st.turn_heading_x=ai->st.turn_heading_y=0.;
        ai->st.shot_started=ai->st.shot_fault=0;
        ai->st.state=100;	// <-- Set AI initial state to 100
	ai->st.last_control_frame=frameNo;
        break;
 case AI_CHASE:
	fprintf(stderr,"Chase controller: chase-line-v4-rear-setup\n");
	ai->st.state=200;	// <-- Set AI initial state to 200
	ai->st.last_control_frame=frameNo;
        break;	
 default:
	fprintf(stderr, "AI mode %d is not implemented, setting mode to SOCCER\n", mode);
	ai->st.state=0;
	}

 BT_all_stop(0);			// Stop bot,
 ai->runAI = AI_main;		// and initialize all remaining AI data
 ai->calibrate = AI_calibrate;
 ai->st.ball=NULL;
 ai->st.self=NULL;
 ai->st.opp=NULL;
 ai->st.side=0;
 ai->st.botCol=own_col;
 ai->st.old_bcx=0;
 ai->st.old_bcy=0;
 ai->st.old_scx=0;
 ai->st.old_scy=0;
 ai->st.old_ocx=0;
 ai->st.old_ocy=0;
 ai->st.bvx=0;
 ai->st.bvy=0;
 ai->st.svx=0;
 ai->st.svy=0;
 ai->st.ovx=0;
 ai->st.ovy=0;
 ai->st.sdx=0;
 ai->st.sdy=0;
 ai->st.odx=0;
 ai->st.ody=0;
 ai->st.bdx=0;
 ai->st.bdy=0;
 ai->st.selfID=0;
 ai->st.oppID=0;
 ai->st.ballID=0;
 ai->DPhead=NULL;
 if(mode==AI_CHASE || ai->st.state==0)reset_chase(ai);
 ai->st.chase.match_mode=(ai->st.state==0);
 fprintf(stderr,"Initialized!\n");

 return(1);
}

void AI_calibrate(struct RoboAI *ai, struct blob *blobs)
{
 // Basic colour blob tracking loop for calibration of vertical offset
 // See the handout for the sequence of steps needed to achieve calibration.
 // The code here just makes sure the image processing loop is constantly
 // tracking the bots while they're placed in the locations required
 // to do the calibration (i.e. you DON'T need to add anything more
 // in this function).
 track_agents(ai,blobs);
}

/**************************************************************************
 * AI state machine - this is where you will implement your soccer
 * playing logic
 * ************************************************************************/
/* A manually placed kickoff uses the known inward-facing setup. */
enum { MATCH_PLACED_KICKOFF = 216, MATCH_DRIBBLE_CW = 217, MATCH_DRIBBLE_CCW = 218, MATCH_AIM_AFTER_PASS = 219, MATCH_CARRY_IN = 220, MATCH_COLLISION = 221, MATCH_EDGE_SWEEP = 222,
       MATCH_RUSH_UNKNOWN, MATCH_RUSH_DIAGONAL, MATCH_RUSH_SAME, MATCH_PUSH_AHEAD, MATCH_CHASE_PUSH, MATCH_DIAGONAL_SWEEP_IN, MATCH_KICKOFF_SWIPE, MATCH_SAME_FINISH, MATCH_LOOSE_CHALLENGE, MATCH_GOAL_SPRINT };

/* The match exposes states 1..99. During its synchronous controller callback
 * it shares the chase navigation/strike states 201..299. State 13 measures
 * heading again after tracking loss without repeating starter identification. */
static int play_state(const struct ChaseData *c,int state)
{
 return c->match_mode?(state==200?13:state-200):state;
}

void AI_main(struct RoboAI *ai, struct blob *blobs, void *state)
{
 /*************************************************************************
  This is your robot's state machine.
  
  It is called by the imageCapture code *once* per frame. And it *must not*
  enter a loop or wait for visual events, since no visual refresh will happen
  until this call returns!
  
  Therefore. Everything you do in here must be based on the states in your
  AI and the actions the robot will perform must be started or stopped 
  depending on *state transitions*. 

  E.g. If your robot is currently standing still, with state = 03, and
   your AI determines it should start moving forward and transition to
   state 4. Then what you must do is 
   - send a command to start forward motion at the desired speed
   - update the robot's state
   - return
  
  I can not emphasize this enough. Unless this call returns, no image
  processing will occur, no new information will be processed, and your
  bot will be stuck on its last action/state.

  You will be working with a state-based AI. You are free to determine
  how many states there will be, what each state will represent, and
  what actions the robot will perform based on the state as well as the
  state transitions.

  You must *FULLY* document your state representation in the report

  The first two states for each more are already defined:
  State 0,100,200 - Before robot ID has taken place (this state is the initial
            	    state, or is the result of pressing 'r' to reset the AI)
  State 1,101,201 - State after robot ID has taken place. At this point the AI
            	    knows where the robot is, as well as where the opponent and
            	    ball are (if visible on the playfield)

  Relevant UI keyboard commands:
  'r' - reset the AI. Will set AI state to zero and re-initialize the AI
	data structure.
  't' - Toggle the AI routine (i.e. start/stop calls to AI_main() ).
  'o' - Robot immediate all-stop! - do not allow your EV3 to get damaged!

   IMPORTANT NOTE: There are TWO sources of information about the 
                   location/parameters of each agent
                   1) The 'blob' data structures from the imageCapture module
                   2) The values in the 'ai' data structure.
                      The 'blob' data is incomplete and changes frame to frame
                      The 'ai' data should be more robust and stable
                      BUT in order for the 'ai' data to be updated, you
                      must call the function 'track_agents()' in your code
                      after eah frame!
                      
    DATA STRUCTURE ORGANIZATION:

    'RoboAI' data structure 'ai'
         \    \    \   \--- calibrate()  (pointer to AI_clibrate() )
          \    \    \--- runAI()  (pointer to the function AI_main() )
           \    \------ Display List head pointer 
            \_________ 'ai_data' data structure 'st'
                         \  \   \------- AI state variable and other flags
                          \  \---------- pointers to 3 'blob' data structures
                           \             (one per agent)
                            \------------ parameters for the 3 agents
                              
  ** Do not change the behaviour of the robot ID routine **
 **************************************************************************/

  static double ux,uy,len,mmx,mmy,tx,ty,x1,y1,x2,y2;
  double angDif;
  char line[1024];
  static int count=0;
      
  /************************************************************
   * Standard initialization routine for starter code,
   * from state **0 performs agent detection and initializes
   * directions, motion vectors, and locations
   * Triggered by toggling the AI on.
   * - Modified now (not in starter code!) to have local
   *   but STATIC data structures to keep track of robot
   *   parameters across frames (blob parameters change
   *   frame to frame, memoryless).
   ************************************************************/
 // getFrame can return the previous image after a capture error. Reusing its
 // blobs would falsely renew a motor command or confirm a stationary pose.
 const int match=ai->st.chase.match_mode && ai->st.state>=0 && ai->st.state<100;
 if(match){
  if(ai->st.state==0){
   if(!resume_match_reset(ai,controller_clock()))ai->st.state=MATCH_PLACED_KICKOFF;
  }
  else ai->st.state=(ai->st.state==13?200:ai->st.state+200);
 }
 if (ai->st.state>=100 && ai->st.state<=299) {
  if(ai->st.state==107 && (long long)frameNo-ai->st.last_control_frame>1)
   ai->st.penalty.observe_until=ai->st.penalty.settle_at=0.; // A pause may include manually replacing the ball.
  if(ai->st.state==109 && (long long)frameNo-ai->st.last_control_frame>1)
   ai->st.penalty.resume_after_brake=100;
  if (ai->st.last_control_frame==frameNo)
   blobs=NULL;
  if(ai->st.state>=100 && ai->st.state<=108 && ai->st.state!=107 && ai->st.penalty.started &&
     frameNo!=ai->st.last_control_frame &&
     (long long)frameNo-(long long)ai->st.last_control_frame!=1){
   /* The user may have turned or carried the robot while AI was toggled off.
    * Preserve its original ball and attacking goal, then re-sign the heading. */
   if(ai->st.shot_started){
    penalty_stop(ai,"camera frames interrupted during the wheel strike");
    return;
   }
   BT_all_stop(1);
   ai->st.state=100;
   ai->st.turn_heading_x=ai->st.turn_heading_y=0.;
   ai->st.penalty.open_origin_valid=ai->st.penalty.escape_gear=0;
   ai->st.penalty.inward_assumed=ai->st.penalty.roll_gear=0;
   ai->st.penalty.turning=0;
   ai->st.penalty.waypoint_valid=ai->st.penalty.route_side=0;
  }
  if(ai->st.state>=200 && ai->st.state<=299 && frameNo!=ai->st.last_control_frame &&
     ai->st.chase.last_frame>0 &&
     (long long)frameNo-(long long)ai->st.last_control_frame!=1){
   // The AI may have been toggled off while the car was moved by hand.
   // Reacquire from fresh frames before moving. Finish uncertain contact
   // observation first if a stroke was already issued.
   if(match){
    ai->st.chase.match_ball_at=0.;ai->st.chase.match_goal_entry=0;ai->st.chase.match_center_frames=0;
   }
   if(!ai->st.chase.kick_started)
    ai->st.chase.heading_confirmed=0;
   blobs=NULL;
  }
  ai->st.last_control_frame=frameNo;
 }
 // Sign the camera axis from the opening drive.
 if(ai->st.state>=200 && ai->st.state<=299){
  track_agents(ai,blobs);
  penalty_camera_frame=(const struct PistonCameraFrame *)state;
  run_chase(ai);
  if(match)ai->st.state=play_state(&ai->st.chase,ai->st.state);
  penalty_camera_frame=NULL;
  // Show the camera's white marker axis with its measured forward sign.
  const struct ChaseData *c=&ai->st.chase;
  if(ai->st.self && c->heading_confirmed && c->last_seen==c->now &&
     ai->st.self->dx*c->hx+ai->st.self->dy*c->hy<0){
   ai->st.self->dx=-ai->st.self->dx;ai->st.self->dy=-ai->st.self->dy;
  }
  return;
 }
 if (ai->st.state==0)  	// Initial set up - find own, ball, and opponent blobs
 {
  // Carry out self id process.
  fprintf(stderr,"Initial state, self-id in progress...\n");
  
  id_bot(ai,blobs);
  if ((ai->st.state%100)!=0)	  // The id_bot() routine will change the AI state to initial state + 1
  {				                 // if robot identification is successful.
      
   if (ai->st.self->cx>=sx/2.0) ai->st.side=1; else ai->st.side=0;         // This sets the side the bot thinks as its own side 0->left, 1->right
   BT_all_stop(0);
   
   fprintf(stderr,"Self-ID complete. Current position: (%f,%f), current heading: [%f, %f], blob direction=[%f, %f], AI state=%d\n",ai->st.self->cx,ai->st.self->cy,ai->st.smx,ai->st.smy,ai->st.sdx,ai->st.sdy,ai->st.state);
   
   if (ai->st.self!=NULL)
   {
       // This checks that the motion vector and the blob direction vector
       // are pointing in the same direction. If they are not (the dot product
       // is less than 0) it inverts the blob direction vector so it points
       // in the same direction as the motion vector.
       int sign=(ai->st.smx*ai->st.sdx+ai->st.smy*ai->st.sdy)<0 ? -1 : 1;
       if (sign<0)
       {
           ai->st.self->dx*=-1.0;
           ai->st.self->dy*=-1.0;
           ai->st.sdx*=-1;
           ai->st.sdy*=-1;
       }

   }
  
   if (ai->st.opp!=NULL)
   {
       // Checks motion vector and blob direction for opponent. See above.
       if (((ai->st.omx*ai->st.odx)+(ai->st.omy*ai->st.ody))<0)
       {
           ai->st.opp->dx*=-1;
           ai->st.opp->dy*=-1;
           ai->st.odx*=-1;
           ai->st.ody*=-1;
       }       
   }

         
  }
  
 }
 else
 {
  /****************************************************************************
   TO DO:
   You will need to replace this 'catch-all' code with actual program logic to
   implement your bot's state-based AI.

   After id_bot() has successfully completed its work, the state should be
   1 - if the bot is in SOCCER mode
   101 - if the bot is in PENALTY mode
   201 - if the bot is in CHASE mode

   Your AI code needs to handle these states and their associated state
   transitions which will determine the robot's behaviour for each mode.

   Please note that in this function you should add appropriate functions below
   to handle each state's processing, and the code here should mostly deal with
   state transitions and with calling the appropriate function based on what
   the bot is supposed to be doing.
  *****************************************************************************/
//  fprintf(stderr,"Just trackin'!\n");	// bot, opponent, and ball.
  track_agents(ai,blobs); // Refresh detections once per camera frame.
  if(ai->st.state>=100 && ai->st.state<200){
   penalty_camera_frame=(const struct PistonCameraFrame *)state;
   run_wheel_penalty(ai);
   penalty_camera_frame=NULL;
  }
 }
}

/**********************************************************************************
 TO DO:

 Add the rest of your game playing logic below. Create appropriate functions to
 handle different states (be sure to name the states/functions in a meaningful
 way), and do any processing required in the space below.

 AI_main() should *NOT* do any heavy lifting. It should only call appropriate
 functions based on the current AI state.

 You will lose marks if AI_main() is cluttered with code that doesn't belong
 there.
**********************************************************************************/



static double penalty_clip(double x,double lo,double hi)
{ return fmax(lo,fmin(hi,x)); }
static double penalty_angle(double hx,double hy,double dx,double dy)
{ return atan2(hx*dy-hy*dx,hx*dx+hy*dy)*180.0/3.141592653589793; }
static double penalty_edge_distance(double x,double y)
{
 return fmin(fmin(x,FIELD_LENGTH_CM-x),fmin(y,FIELD_WIDTH_CM-y));
}
static int penalty_inside(double x,double y)
{
 return isfinite(x)&&isfinite(y)&&penalty_edge_distance(x,y)>=FIELD_EDGE_MARGIN_CM;
}
static double penalty_segment_distance(double ax,double ay,double bx,double by,
                                       double px,double py)
{
 const double dx=bx-ax,dy=by-ay,n=dx*dx+dy*dy;
 const double t=n>1e-9?penalty_clip(((px-ax)*dx+(py-ay)*dy)/n,0,1):0;
 return hypot(px-ax-t*dx,py-ay-t*dy);
}
/* Manual commands remain active until stopped. Use the nearest whole duty. */
int robot_drive_continuous(int left,int right)
{
 if(left < -100 || left > 100 || right < -100 || right > 100)return -1;
 return BT_turn(LEFT_MOTOR,robot_wheel_power((int)lround(left*DRIVE_LEFT_TRIM)),
                RIGHT_MOTOR,robot_wheel_power(right));
}

/* Metric pose for the wheel-strike penalty. A fresh label image allows us
 * to measure the actual jersey front edge, regardless of the mounting or
 * the sign ambiguity of the long axis. */


static void penalty_camera_scales(double *kx,double *ky)
{
 *kx=FIELD_LENGTH_CM/(sx-2.);
 *ky=FIELD_WIDTH_CM/(sy-2.);
 if(penalty_camera_frame && penalty_camera_frame->calibrated){
  *kx*=penalty_camera_frame->marker_scale[0];
  *ky*=penalty_camera_frame->marker_scale[1];
 }
}

static void penalty_camera_raw_heading(double hx,double hy,double *dx,double *dy)
{
 double kx,ky;
 penalty_camera_scales(&kx,&ky);
 const double length=hypot(hx/kx,hy/ky);
 *dx=length>0 ? hx/kx/length : 0;
 *dy=length>0 ? hy/ky/length : 0;
}

/* Blob detection expands nonzero pixels with a Gaussian. Measure the edge
 * against the original rectified colour inside this component's label. */
static int penalty_marker_pixel(const struct PistonCameraFrame *f,size_t index,int label)
{
 if(f->labels->layers[0][index]!=label)return 0;
 if(!f->field_rgb)return 1;
 const unsigned char *rgb=f->field_rgb+3*index;
 return rgb[0]==f->marker_rgb[0] && rgb[1]==f->marker_rgb[1] && rgb[2]==f->marker_rgb[2];
}

static int penalty_ball_position(const struct RoboAI *ai,double *x,double *y)
{
 const struct blob *ball=ai->st.ball;
 if(!ai->st.ballID || !ball || sx<=2 || sy<=2)return 0;
 *x=(ball->cx-1.)*FIELD_LENGTH_CM/(sx-2.);
 *y=(ball->cy-1.)*FIELD_WIDTH_CM/(sy-2.);
 if(penalty_camera_frame && penalty_camera_frame->calibrated){
  *x=*x*penalty_camera_frame->ball_scale[0]+penalty_camera_frame->ball_shift[0];
  *y=*y*penalty_camera_frame->ball_scale[1]+penalty_camera_frame->ball_shift[1];
 }
 return isfinite(*x) && isfinite(*y);
}

static int penalty_camera_marker(struct RoboAI *ai,double *mx,double *my,double *fx,double *fy,
                                 double *hx,double *hy)
{
 if(!ai || sx<=2 || sy<=2 || !ai->st.selfID || !ai->st.self)return 0;
 const struct blob *mark=ai->st.self;
 /* The H warp clips at the image edge. A partial jersey could put the
  * apparent front several centimetres beyond or behind the real edge. */
 if(mark->x1<=1 || mark->x2>=sx-2 || mark->y1<=1 || mark->y2>=sy-2 ||
    mark->x2<=mark->x1 || mark->y2<=mark->y1 || mark->size<=0 ||
    !isfinite(mark->cx) || !isfinite(mark->cy))return 0;
 double kx,ky;
 penalty_camera_scales(&kx,&ky);
 const double cpx=.5*(mark->x1+mark->x2),cpy=.5*(mark->y1+mark->y2);
 *mx=(cpx-1.)*kx; *my=(cpy-1.)*ky;
 const struct PistonCameraFrame *frame=penalty_camera_frame;
 if(frame && frame->calibrated){
  *mx+=frame->marker_shift[0]; *my+=frame->marker_shift[1];
 }
 if(!isfinite(*mx) || !isfinite(*my))return 0;
 const struct image *labels=frame?frame->labels:NULL;
 const int with_pixels=labels && labels->layers[0] && labels->sx==sx && labels->sy==sy && mark->label>0;
 double half;
 if(with_pixels){
  int count=0;
  double xx=0,xy=0,yy=0;
  for(int y=mark->y1;y<=mark->y2;y++){
   const double dy=(y-mark->cy)*ky;
   const size_t row=(size_t)y*sx;
   for(int x=mark->x1;x<=mark->x2;x++)if(penalty_marker_pixel(frame,row+x,mark->label)){
    const double dx=(x-mark->cx)*kx;
    xx+=dx*dx; xy+=dx*dy; yy+=dy*dy; count++;
   }
  }
  /* A nearly circular fragment has no usable forward axis. */
  if(count<16 || hypot(xx-yy,2.*xy)<=.15*(xx+yy))return 0;
  const double angle=.5*atan2(2.*xy,xx-yy);
  *hx=cos(angle); *hy=sin(angle);
  double lo=0,hi=0;
  for(int y=mark->y1;y<=mark->y2;y++){
   const double along_y=(y-cpy)*ky * (*hy);
   const size_t row=(size_t)y*sx;
   for(int x=mark->x1;x<=mark->x2;x++)if(penalty_marker_pixel(frame,row+x,mark->label)){
    const double along=(x-cpx)*kx * (*hx)+along_y;
    lo=fmin(lo,along); hi=fmax(hi,along);
   }
  }
  half=.5*(hi-lo);
  /* fieldUnwarp2 splats one pixel to either side on both axes. The
   * support of that one-pixel square along the jersey axis is additive. */
  if(frame->field_rgb)half-=fabs(*hx)*kx+fabs(*hy)*ky;
  *mx+=.5*(hi+lo) * (*hx); *my+=.5*(hi+lo) * (*hy);
 }else{
  /* Compatibility with older capture callers lacking label pixels. For a
   * rectangular jersey, bbox_width+bbox_height=(length+width)(|hx|+|hy|)
   * and blob area is approximately length*width. */
  *hx=mark->dx*kx; *hy=mark->dy*ky;
  const double norm=hypot(*hx,*hy);
  if(!isfinite(norm) || norm<1e-7)return 0;
  *hx/=norm; *hy/=norm;
  const double sides=((mark->x2-mark->x1+1.)*kx+(mark->y2-mark->y1+1.)*ky)/(fabs(*hx)+fabs(*hy));
  half=.25*(sides+sqrt(fmax(0.,sides*sides-4.*mark->size*kx*ky)));
 }
 if(!isfinite(half) || half<=0)return 0;
 if((*hx/kx)*ai->st.turn_heading_x+(*hy/ky)*ai->st.turn_heading_y<0){*hx=-*hx; *hy=-*hy;}
 *fx=*mx+half * (*hx); *fy=*my+half * (*hy);
 return 1;
}

/* The measured 12 cm ends at the flat striking face of the transverse bar.
 * All distances below are on the ground plane after camera calibration. */
#define PENALTY_BAR_REACH_CM 12.0
#define WHEEL_SETUP_POWER (0.60*PENALTY_DRIVE_MAX)
#define WHEEL_SETUP_BUFFER_CM 24.0
#define WHEEL_RUNUP_GAP_CM 16.5
#define WHEEL_REAR_STANDOFF_CM (PENALTY_BAR_REACH_CM+BALL_RADIUS_CM+WHEEL_RUNUP_GAP_CM+3.0)
#define WHEEL_SHORT_RUNUP_CM 11.0
#define WHEEL_FOLLOW_CM 10.0
#define WHEEL_LAUNCH_CENTER_CM 1.0
#define WHEEL_LAUNCH_YAW_DEG 3.0
#define WHEEL_JERSEY_LINE_CM 1.0
#define WHEEL_BALL_MOVED_CM 1.5
#define WHEEL_STRIKE_LEASE_MS 250
#define WHEEL_RAD (3.14159265358979323846/180.0)

/* shot_started is zero until launch and nonzero throughout these phases. */
enum WheelStrikePhase { WHEEL_AIM = 1, WHEEL_IMPACT };

struct PenaltyPose { double mx,my,fx,fy,hx,hy,bx,by; };

static double controller_clock(void)
{
 struct timespec t;
 if(clock_gettime(CLOCK_MONOTONIC,&t)!=0)return -1.;
 return t.tv_sec+t.tv_nsec/1e9;
}

struct WheelPower { int left,right; };

static struct WheelPower timed_wheel_duty(struct RoboAI *ai,double left_duty,double right,int ms)
{
 struct WheelTrim *trim=&ai->st.wheel_trim;
 const double target=penalty_clip(left_duty,-100.,100.);
 const double now=controller_clock(),elapsed=now-trim->sent_at;
 const double duration=fmax(1,ms)/1000.;
 double interval=fmin(duration,.1); // Initial estimate at the field camera's 10 fps.
 if(now>=0. && trim->duration>0. && elapsed>=0. && elapsed<=trim->duration+.1){
  // The next pulse can replace the previous one before its brick timer expires.
  trim->error_seconds+=trim->rounding_error*fmin(elapsed,trim->duration);
  if(elapsed>.001)interval=fmin(duration,elapsed);
 }else trim->error_seconds=0.;
 // At 60% this shares time between 54 and 55. Each command stays within
 // one motor power unit of its requested value, including while steering.
 const double compensated=target+trim->error_seconds/interval;
 const int duty=(int)penalty_clip(lround(compensated),floor(target),ceil(target));
 trim->rounding_error=target-duty;
 trim->sent_at=now;
 trim->duration=now>=0. ? duration : 0.;
 const struct WheelPower w={duty,(int)lround(penalty_clip(right,-100.,100.))};
 return w;
}

static struct WheelPower timed_wheel_power(struct RoboAI *ai,double left,double right,int ms)
{
 return timed_wheel_duty(ai,penalty_clip(left,-100.,100.)*DRIVE_LEFT_TRIM,right,ms);
}

/* Equal full duty tracks straight over the short strike with fresh batteries.
 * Apply any approach correction to the inner wheel only. */
static struct WheelPower wheel_strike_power(struct RoboAI *ai,double steer,int ms)
{
 const double left=PENALTY_DRIVE_MAX+fmin(steer,0.);
 const double right=PENALTY_DRIVE_MAX-fmax(steer,0.);
 return timed_wheel_duty(ai,left,right,ms);
}

static void penalty_stop(struct RoboAI *ai,const char *message)
{
 ai->st.state=107;
 ai->st.shot_fault=1;
 BT_all_stop(1);
 fprintf(stderr,"Penalty ended: %s. Reset with r for a new attempt.\n",message);
}

static int robot_drive_timed(int left,int right,int ms)
{
 return BT_timed_motor_pair(LEFT_MOTOR,robot_wheel_power(left),
                            RIGHT_MOTOR,robot_wheel_power(right),ms);
}

/* A wheel command may have run even when its Bluetooth reply was lost.
 * Acknowledge a brake first and plan from a later camera frame. */
static void penalty_retry_brake(struct RoboAI *ai)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const double now=controller_clock();
 if(now>=0. && now<p->next_brake_retry)return;
 p->next_brake_retry=now+.35;
 p->holding=BT_chase_brake()==0;
 if(p->holding)
  fprintf(stderr,"Penalty 109: EV3 brake acknowledged; resuming from the next camera frame.\n");
}

static void penalty_recover_link(struct RoboAI *ai,const char *command)
{
 struct WheelPenalty *p=&ai->st.penalty;
 fprintf(stderr,"Penalty %d: %s unconfirmed; retrying EV3 connection and brake automatically.\n",
         ai->st.state,command);
 p->resume_after_brake=(p->goal_locked && ai->st.state!=108 && ai->st.state!=100 && !p->inward_assumed)?102:100;
 p->holding=0;p->next_brake_retry=0.;
 p->open_origin_valid=p->inward_assumed=p->roll_gear=p->turning=0;
 p->waypoint_valid=p->route_side=p->escape_gear=0;
 ai->st.state=109;
 penalty_retry_brake(ai);
}

static int penalty_drive(struct RoboAI *ai,int left,int right,int ms)
{
 if(robot_drive_timed(left,right,ms)==0)return 1;
 ai->st.wheel_trim.duration=0.;
 penalty_recover_link(ai,"wheel command");
 return 0;
}

static struct WheelPower penalty_wheel_power(struct RoboAI *ai,int direction,double base,double trim,int ms)
{
 const double limit=fmax(base,WHEEL_SETUP_POWER);
 const double l=direction*penalty_clip(base+trim,0.,limit);
 const double r=direction*penalty_clip(base-trim,0.,limit);
 return timed_wheel_power(ai,l,r,ms);
}

static struct WheelPower penalty_roll(struct RoboAI *ai,int direction,double base,double trim,int ms)
{
 struct WheelPenalty *p=&ai->st.penalty;
 if(p->inward_assumed && p->roll_gear!=direction){
  p->roll_fx=p->prior_fx;
  p->roll_fy=p->prior_fy;
  p->roll_gear=direction;
 }
 const struct WheelPower w=penalty_wheel_power(ai,direction,base,trim,ms);
 penalty_drive(ai,w.left,w.right,ms);
 return w;
}

static void penalty_turn(struct RoboAI *ai,double error)
{
 ai->st.penalty.roll_gear=0;
 /* Geared wheels need starting torque even for a small correction. Shorten
  * the pulse near alignment so the next camera frame can refine the aim. */
 const double angle=fabs(error);
 /* Fine aiming at the rear waypoint can start from rest. Keep both geared
  * wheels above breakaway and limit the angle with the pulse length. */
 const int aiming=ai->st.state==104;
 const double power=lround(fmax(aiming?36.:0.,21.+angle));
 const int direction=error<0 ? -1 : 1;
 const int ms=(int)penalty_clip(2.5*angle,aiming?52.:38.,145.);
 const double duty=direction*fmin(power,PENALTY_DRIVE_MAX);
 const struct WheelPower wheels=timed_wheel_power(ai,duty,-duty,ms);
 if(penalty_drive(ai,wheels.left,wheels.right,ms))ai->st.penalty.turning=1;
}

static void penalty_flip_pose(struct PenaltyPose *q)
{
 q->hx=-q->hx;q->hy=-q->hy;
 q->fx=2*q->mx-q->fx;q->fy=2*q->my-q->fy;
}

/* A partly visible uniform is sufficient for forward travel. Its truncated
 * center and axis are never used to measure a shot or infer heading. */
static void penalty_open(struct RoboAI *ai,struct PenaltyPose *q,int full,double ball_clearance)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const int first=ai->st.state!=108;
 ai->st.state=108;

 if(full && p->open_origin_valid){
  const double dx=q->mx-p->open_x,dy=q->my-p->open_y;
  const double along=dx*q->hx+dy*q->hy,side=dx*q->hy-dy*q->hx;
  if(fabs(along)>=1.45 && fabs(side)<.6*fabs(along)){
   if(along<0)penalty_flip_pose(q);
   fprintf(stderr,"Penalty 108: signed the jersey axis from %.1f cm of travel.\n",fabs(along));
   ai->st.state=102;return;
  }
 }
 if(full && !p->open_origin_valid){p->open_x=q->mx;p->open_y=q->my;}
 p->open_origin_valid=full;
 if(full){
  /* Both signs of the camera axis describe the same straight corridor. */
  const double dx=q->bx-q->mx,dy=q->by-q->my;
  const double sideways=fabs(q->hx*dy-q->hy*dx);
  if(sideways>WHEEL_SETUP_BUFFER_CM)ball_clearance=FIELD_LENGTH_CM;
 }
 /* Limit the travel of each individual drive at the ball, where a penalty
  * must keep the ball stationary. Distance to any wall is irrelevant. */
 const double power=WHEEL_SETUP_POWER;
 const double speed=PENALTY_MAX_SPEED_CM_S*power/100.;
 const int ms=(int)penalty_clip(1000.*ball_clearance/speed,0.,300.);
 if(ms>=40){
  const int report=first || p->holding;
  p->holding=0;
  const struct WheelPower wheels=penalty_roll(ai,1,power,0.,ms);
  if(report && ai->st.state==108){
   fprintf(stderr,"Penalty 108: opening drive acknowledged B=%+d C=%+d, %d ms, jersey pose %s.\n",
           robot_wheel_power(wheels.left),robot_wheel_power(wheels.right),ms,full?"available":"partial or uncertain");
  }
 }else if(full){
  /* Already within reach of the ball on startup. Use the operator's
   * inward placement to stage from here and verify it on normal travel. */
  const double toward=q->hx*(.5*FIELD_LENGTH_CM-q->mx)+q->hy*(.5*FIELD_WIDTH_CM-q->my);
  if(toward<0)penalty_flip_pose(q);
  p->inward_assumed=1;ai->st.state=102;
 }else{
  if(first || !p->holding)fprintf(stderr,"Penalty 108: ball within reach and jersey pose incomplete; holding wheels.\n");
  if(!p->holding && BT_all_stop(1)!=0){penalty_recover_link(ai,"brake");return;}
  p->holding=1;
 }
}

/* Check the placement assumption during the first normal drive. Turns and
 * changes of gear reset the displacement baseline. No test move is issued. */
static void penalty_follow_start_heading(struct RoboAI *ai,struct PenaltyPose *q)
{
 struct WheelPenalty *p=&ai->st.penalty;
 if(!p->inward_assumed || !p->roll_gear)return;
 const double dx=q->fx-p->roll_fx,dy=q->fy-p->roll_fy;
 const double along=dx*q->hx+dy*q->hy,side=dx*q->hy-dy*q->hx;
 if(fabs(along)<1.6 || fabs(side)>.6*fabs(along))return;
 if(p->roll_gear*along<0){
  penalty_flip_pose(q);
  p->escape_gear=p->waypoint_valid=p->route_side=p->turning=0;
  p->pivot_offset=p->pivot_weight=p->pivot_fit=0.;
  ai->st.state=102;
  fprintf(stderr,"Penalty: actual driving direction reversed the initial heading; continuing to the rear point.\n");
 }
 p->roll_gear=p->inward_assumed=0;
}

/* Distance available along a rearward ray before the marker front reaches
 * the field inset. Reserving the jersey length keeps its rear edge visible
 * when the car faces the opponent goal, including under oblique projection. */
static double penalty_room_on_ray(double x,double y,double dx,double dy,double inset)
{
 /* A raised jersey can leave the rectified camera image while its floor
  * position is still on the pitch. Use the same calibration as tracking
  * when choosing a rear waypoint or measuring room for a run-up. */
 double xmin=0.,xmax=FIELD_LENGTH_CM,ymin=0.,ymax=FIELD_WIDTH_CM;
 const struct PistonCameraFrame *f=penalty_camera_frame;
 if(f && f->calibrated){
  xmin=fmax(xmin,f->marker_shift[0]);
  xmax=fmin(xmax,FIELD_LENGTH_CM*f->marker_scale[0]+f->marker_shift[0]);
  ymin=fmax(ymin,f->marker_shift[1]);
  ymax=fmin(ymax,FIELD_WIDTH_CM*f->marker_scale[1]+f->marker_shift[1]);
 }
 double range=WHEEL_REAR_STANDOFF_CM;
 if(dx>1e-6)range=fmin(range,(xmax-inset-x)/dx);
 if(dx< -1e-6)range=fmin(range,(xmin+inset-x)/dx);
 if(dy>1e-6)range=fmin(range,(ymax-inset-y)/dy);
 if(dy< -1e-6)range=fmin(range,(ymin+inset-y)/dy);
 return range;
}

static int penalty_lock_goal(struct RoboAI *ai,const struct PenaltyPose *q)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const double half=hypot(q->fx-q->mx,q->fy-q->my);
 /* Recover the front on the first frame, before the measured opening drive:
  * the long roof marker may overhang into the other half near midfield. */
 const double start_front=p->start_x+half*q->hx;
 ai->st.side=start_front>=.5*FIELD_LENGTH_CM;
 const char *goal=getenv("ROBO_PENALTY_GOAL");
 if(goal && *goal){
  if(!strcmp(goal,"left"))ai->st.side=1;
  else if(!strcmp(goal,"right"))ai->st.side=0;
  else{penalty_stop(ai,"ROBO_PENALTY_GOAL must be left or right");return 0;}
 }
 const double gx=ai->st.side?0.:FIELD_LENGTH_CM,gy=.5*FIELD_WIDTH_CM;
 const double len=hypot(gx-p->bx,gy-p->by);
 if(len<1.){penalty_stop(ai,"ball is already on the goal");return 0;}
 p->ux=(gx-p->bx)/len;p->uy=(gy-p->by)/len;
 p->field_inset=2.*half+1.5;
 p->standoff=penalty_room_on_ray(p->bx,p->by,-p->ux,-p->uy,p->field_inset);
 if(p->standoff<WHEEL_SETUP_BUFFER_CM){
  /* With little room behind the ball, an already aligned car can still
   * shoot directly from its current position. */
  const double dx=p->bx-q->fx,dy=p->by-q->fy;
  if(dx*p->ux+dy*p->uy<=0. || fabs(q->hx*dy-q->hy*dx)>WHEEL_LAUNCH_CENTER_CM ||
     fabs(p->ux*(p->by-q->my)-p->uy*(p->bx-q->mx))>WHEEL_JERSEY_LINE_CM ||
     fabs(penalty_angle(q->hx,q->hy,p->ux,p->uy))>WHEEL_LAUNCH_YAW_DEG){
   penalty_stop(ai,"insufficient room behind ball for the stationary-ball setup");return 0;
  }
 }
 fprintf(stderr,"Penalty: attacking %s; rear point (%.1f, %.1f) cm.\n",
  ai->st.side?"left":"right",p->bx-p->standoff*p->ux,p->by-p->standoff*p->uy);
 p->goal_locked=1;
 return 1;
}

static void penalty_set_waypoint(struct RoboAI *ai,const struct PenaltyPose *q,double clearance)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const double tx=p->bx-p->standoff*p->ux,ty=p->by-p->standoff*p->uy;
 p->rear_waypoint=penalty_segment_distance(q->fx,q->fy,tx,ty,p->bx,p->by)>=fmin(clearance,p->standoff-.3);
 if(p->rear_waypoint){p->wx=tx;p->wy=ty;}
 else{
  double a=atan2(q->fy-p->by,q->fx-p->bx);
  double b=atan2(-p->uy,-p->ux);
  double angle=remainder(b-a,2.*3.14159265358979323846);
  if(!p->route_side)p->route_side=angle<0?-1:1;
  if(p->route_side*angle<0)angle+=p->route_side*2.*3.14159265358979323846;
  a+=p->route_side*fmin(fabs(angle),40.*WHEEL_RAD);
  double ring=penalty_room_on_ray(p->bx,p->by,cos(a),sin(a),p->field_inset);
  p->wx=p->bx+ring*cos(a);p->wy=p->by+ring*sin(a);
 }
 p->waypoint_valid=1;
}

static void penalty_back_out(struct RoboAI *ai,const struct PenaltyPose *q)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const double fore=(p->bx-q->fx)*q->hx+(p->by-q->fy)*q->hy;
 if(!p->escape_gear)
  fprintf(stderr,"Penalty 102: making room to align, marker front %.1f cm from ball.\n",
          hypot(p->bx-q->fx,p->by-q->fy));
 /* Re-evaluate clearance as the car coasts out of a turn. At broadside
  * retain the last gear so camera jitter cannot reverse the command. */
 if(!p->escape_gear || fabs(fore)>1.)p->escape_gear=fore>=0?-1:1;
 p->waypoint_valid=p->route_side=0;
 ai->st.state=102;
 penalty_roll(ai,p->escape_gear,.37*PENALTY_DRIVE_MAX,0.,100);
}

/* During a pivot, delta(heading) is perpendicular to the average heading.
 * Projecting delta(front) on it measures front-to-axle offset without a
 * ruler and cancels forward drift due to unequal wheel speeds. Using the
 * pivot for the last waypoint keeps the subsequent turn on the shot line. */
static void penalty_observe_pivot(struct WheelPenalty *p,const struct PenaltyPose *q)
{
 if(p->turning){
  double dx=q->hx-p->prior_hx,dy=q->hy-p->prior_hy,weight=dx*dx+dy*dy;
  if(weight>.025 && weight<1.5){
   const double delta=(q->fx-p->prior_fx)*dx+(q->fy-p->prior_fy)*dy;
   if(fabs(delta)<=15.*weight){
    p->pivot_fit=.94*p->pivot_fit+delta;
    p->pivot_weight=.94*p->pivot_weight+weight;
    p->pivot_offset=p->pivot_fit/p->pivot_weight;
   }
  }
 }
 p->turning=0;
 p->prior_fx=q->fx;p->prior_fy=q->fy;p->prior_hx=q->hx;p->prior_hy=q->hy;
}

static void penalty_stage(struct RoboAI *ai,const struct PenaltyPose *q)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const double dx=p->bx-q->fx,dy=p->by-q->fy;
 const double range=hypot(dx,dy),fore=dx*p->ux+dy*p->uy;
 const double pivotx=q->fx-p->pivot_offset*q->hx,pivoty=q->fy-p->pivot_offset*q->hy;
 const double aimed_x=pivotx+p->pivot_offset*p->ux,aimed_y=pivoty+p->pivot_offset*p->uy;
 const double side=p->ux*(p->by-aimed_y)-p->uy*(p->bx-aimed_x);
 const double yaw=penalty_angle(q->hx,q->hy,p->ux,p->uy);
 const double clearance=WHEEL_SETUP_BUFFER_CM;
 /* Once a rear leg is under way, finish it. Crossing the line with the
  * nose while still backing does not put the axle on a usable run-up. */
 if(!p->waypoint_valid && !p->escape_gear && fore>BALL_RADIUS_CM &&
    (fore<p->standoff+6. || (fore<=WHEEL_RUNUP_GAP_CM+PENALTY_BAR_REACH_CM+BALL_RADIUS_CM &&
                             fabs(yaw)<=WHEEL_LAUNCH_YAW_DEG)) &&
    fabs(side)<=2.0 && (fabs(yaw)<=7. || range>=clearance+1.)){
  ai->st.state=104;
  fprintf(stderr,"Penalty 104: already behind ball, aligning from %.1f cm with line offset %+.2f cm.\n",
          range,side);
  return;
 }
 const int nearly_behind=fore>clearance-2. && fabs(side)<4.;
 if((!nearly_behind && range<clearance) || (p->escape_gear && range<clearance+4.)){
  penalty_back_out(ai,q);return;
 }
 p->escape_gear=0;
 if(!p->waypoint_valid){
  penalty_set_waypoint(ai,q,clearance+.7);
  fprintf(stderr,"Penalty 102: moving to %s waypoint (%.1f, %.1f) cm.\n",
          p->rear_waypoint?"rear":"clearance",p->wx,p->wy);
 }
 const double wx=p->wx-(p->rear_waypoint?aimed_x:pivotx);
 const double wy=p->wy-(p->rear_waypoint?aimed_y:pivoty),distance=hypot(wx,wy);
 if(distance<=3.){
  p->waypoint_valid=0;
  if(p->rear_waypoint){
   /* This leg already provided the available runway. Do not reverse a
    * second time just because fine centering finishes closer to the ball. */
   p->runup_tried=1;
   ai->st.state=104;
   fprintf(stderr,"Penalty 104: rear waypoint reached; aiming along the goal line.\n");
   return;
  }
  penalty_set_waypoint(ai,q,clearance+.7);
 }
 const double ex=p->wx-(p->rear_waypoint?aimed_x:pivotx);
 const double ey=p->wy-(p->rear_waypoint?aimed_y:pivoty),d=hypot(ex,ey);
 /* A leg wholly behind us can be travelled in reverse; avoiding a
  * half-turn is particularly helpful when starting alongside a board. */
 const int gear=ex*q->hx+ey*q->hy<0?-1:1;
 const double error=penalty_angle(gear*q->hx,gear*q->hy,ex,ey);
 if(fabs(error)>17.){penalty_turn(ai,error);return;}
 const double base=WHEEL_SETUP_POWER;
 const double trim=penalty_clip(error*.95,-.45*base,.45*base);
 const double max_speed=PENALTY_MAX_SPEED_CM_S*base/100.;
 penalty_roll(ai,gear,base,gear*trim,(int)penalty_clip(1000.*d/max_speed-20.,20.,220.));
}

/* Project the original ball center on the jersey centerline. Subtract the
 * ball radius once to get the gap from the bar face to the near ball edge. */
static double wheel_bar_gap(double forward_to_ball)
{
 return forward_to_ball-PENALTY_BAR_REACH_CM-BALL_RADIUS_CM;
}

/* Use the same calibrated floor coordinates for the goal line and the signed
 * jersey axis. Positive line error is the ball to the right of the robot
 * when viewed along the goalward line. */
static double wheel_jersey_line_error(const struct WheelPenalty *p,const struct PenaltyPose *q)
{
 return p->ux*(p->by-q->my)-p->uy*(p->bx-q->mx);
}

/* Gain a rolling-start lane when the robot first aligns unusually close to
 * the ball. Measure the distance to the field behind the rear of the jersey.
 * A visible opposing robot can shorten that lane independently of the board. */
static double wheel_reverse_room(const struct RoboAI *ai,const struct PenaltyPose *q)
{
 const double rear_x=2.*q->mx-q->fx,rear_y=2.*q->my-q->fy;
 double room=penalty_room_on_ray(rear_x,rear_y,-q->hx,-q->hy,PENALTY_SETUP_HALF_WIDTH_CM);
 if(ai->st.oppID && ai->st.opp){
  const double ox=(ai->st.opp->cx-1.)*FIELD_LENGTH_CM/(sx-2.);
  const double oy=(ai->st.opp->cy-1.)*FIELD_WIDTH_CM/(sy-2.);
  const double dx=rear_x-ox,dy=rear_y-oy;
  const double along=dx*q->hx+dy*q->hy,side=dx*q->hy-dy*q->hx;
  const double width=2.*PENALTY_SETUP_HALF_WIDTH_CM;
  if(along>=0. && fabs(side)<width)room=fmin(room,along-sqrt(width*width-side*side));
 }
 return fmax(0.,room-3.);
}

static int wheel_extend_runup(struct RoboAI *ai,const struct PenaltyPose *q,
                              double gap,double yaw,double line,int aligned)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const int backing=ai->st.state==103;
 if(!backing && (p->runup_tried || !aligned || gap>=WHEEL_SHORT_RUNUP_CM))return 0;
 const double now=controller_clock();
 const double room=wheel_reverse_room(ai,q);
 const double remaining=fmin(WHEEL_RUNUP_GAP_CM-gap,room);
 if(!backing){
  p->runup_tried=1;
  if(remaining<6. || now<0.)return 0;
  ai->st.state=103;
  p->runup_progress_gap=gap;
  p->runup_progress_time=now;
  fprintf(stderr,"Penalty 103: extending %.1f cm run-up toward %.1f cm.\n",gap,gap+remaining);
 }
 if(gap>=p->runup_progress_gap+1.){
  p->runup_progress_gap=gap;p->runup_progress_time=now;
 }
 if(remaining<=1.5 || fabs(yaw)>10. || fabs(line)>3. ||
    now<p->runup_progress_time || now-p->runup_progress_time>.8){
  fprintf(stderr,"Penalty 103: approaching from %.1f cm of run-up.\n",gap);
  ai->st.state=104;
  return 0;
 }
 /* In reverse the target lies behind the car; its lateral correction
  * therefore has the opposite sign from the forward approach. */
 const double desired=yaw-atan2(line,26.)/WHEEL_RAD;
 const double power=penalty_clip(30.+2.*remaining,36.,WHEEL_SETUP_POWER);
 const int ms=(int)penalty_clip(1000.*remaining/(PENALTY_MAX_SPEED_CM_S*power/100.),35.,240.);
 penalty_roll(ai,-1,power,penalty_clip(-1.8*desired,-15.,15.),ms);
 return 1;
}

/* At 10 fps the next camera sample can still show the effect of an older
 * command. Leave small errors alone and change the wheel difference slowly. */
static double wheel_strike_steering(const struct WheelPenalty *p,double yaw,double line,double dt)
{
 const double error=yaw+atan2(line,38.)/WHEEL_RAD;
 const double demand=copysign(fmax(0.,fabs(error)-2.),error);
 const double target=penalty_clip(demand,-4.,4.);
 const double step=20.*penalty_clip(dt,0.,.15);
 return penalty_clip(target,p->last_steer-step,p->last_steer+step);
}

/* For a rightward shot the field y axis increases to the shooter's right.
 * A positive cross component therefore means right of the intended direction. */
static void wheel_observe_rollout(struct RoboAI *ai,double now,double along,double cross)
{
 struct WheelPenalty *p=&ai->st.penalty;
 if(!isfinite(along) || along<=WHEEL_BALL_MOVED_CM || along<fabs(cross)){
  p->ball_sample_time=-1.;
  return;
 }
 const double dt=now-p->last_ball_sample;
 if(p->ball_sample_time<0. || dt<=0. || dt>.25){
  p->ball_sample_time=p->last_ball_sample=now;
  p->ball_sample_along=along;
  p->ball_sample_cross=cross;
  return;
 }
 if(dt<.03)return;
 p->last_ball_sample=now;
 if(!p->ball_confirmed){
  p->ball_confirmed=1;
  fprintf(stderr,"Penalty: goalward ball travel confirmed (%.1f cm).\n",along);
 }
 const double span=now-p->ball_sample_time;
 if(span>=.24 && !p->speed_reported){
  const double forward=along-p->ball_sample_along,side=cross-p->ball_sample_cross;
  fprintf(stderr,"Penalty: early goalward ball speed %.1f cm/s over %.0f ms (camera estimate)",
          forward/span,1000.*span);
  if(hypot(forward,side)>1.)
   fprintf(stderr,", exit angle %+.1f deg (positive right)",atan2(side,forward)/WHEEL_RAD);
  fprintf(stderr,".\n");
  p->speed_reported=1;
 }
}

/* Distance of the middle of the bar past the original near face of the ball,
 * measured along the locked goal line in calibrated floor coordinates. */
static double wheel_bar_progress(const struct WheelPenalty *p,const struct PenaltyPose *q)
{
 return (q->fx+PENALTY_BAR_REACH_CM*q->hx-p->bx)*p->ux+
        (q->fy+PENALTY_BAR_REACH_CM*q->hy-p->by)*p->uy+BALL_RADIUS_CM;
}

static void penalty_observe_after_brake(struct RoboAI *ai)
{
 struct WheelPenalty *p=&ai->st.penalty;
 if(p->observe_until<=0. && p->settle_at<=0.)return;
 const double now=controller_clock();
 if(p->settle_at>0. && now>=p->settle_at){
  struct PenaltyPose q={0};
  if(now>p->settle_at+.5)p->settle_at=0.;
  else if(penalty_camera_marker(ai,&q.mx,&q.my,&q.fx,&q.fy,&q.hx,&q.hy)){
   fprintf(stderr,"Penalty: follow-through distance after brake %.1f cm (camera, target %.1f cm).\n",
           wheel_bar_progress(p,&q),WHEEL_FOLLOW_CM);
   p->settle_at=0.;
  }
 }
 if(p->observe_until<=0.)return;
 if(now<0. || now>p->observe_until){
  p->observe_until=0.;
  if(!p->ball_confirmed)fprintf(stderr,"Penalty: goalward ball travel unconfirmed after braking.\n");
  return;
 }
 double x,y;
 if(!penalty_ball_position(ai,&x,&y)){p->ball_sample_time=-1.;return;}
 const double dx=x-p->bx,dy=y-p->by;
 wheel_observe_rollout(ai,now,dx*p->ux+dy*p->uy,dy*p->ux-dx*p->uy);
 if(p->ball_confirmed)ai->st.shot_fault=0;
 if(p->speed_reported)p->observe_until=0.;
}

static void wheel_strike(struct RoboAI *ai,const struct PenaltyPose *q)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const double dx=p->bx-q->fx,dy=p->by-q->fy;
 const double gap=wheel_bar_gap(dx*q->hx+dy*q->hy);
 const double side=q->hx*dy-q->hy*dx;
 const double yaw=penalty_angle(q->hx,q->hy,p->ux,p->uy);
 const double line=wheel_jersey_line_error(p,q);
 const double range=p->ux*(p->bx-q->mx)+p->uy*(p->by-q->my);
 const double now=controller_clock();
 const double age=camera_frame_capture_time>0. && camera_frame_capture_time<=now?
                  now-camera_frame_capture_time:0.;
 if(age>WHEEL_STRIKE_LEASE_MS*.001){
  if(p->follow_pulse_end>0. && now<=p->follow_pulse_end+WHEEL_STRIKE_LEASE_MS*.001)return;
  penalty_stop(ai,"stale camera pose during the wheel strike");return;
 }
 const double image_time=now-age;
 const double frame_dt=now-p->last_strike_frame_time;
 if(!ai->st.shot_started){
  p->strike_start_time=now;p->last_speed_time=image_time;
  p->strike_start_range=p->last_speed_range=range;
 }else{
  p->max_update_interval=fmax(p->max_update_interval,now-p->last_strike_frame_time);
  if(image_time-p->last_speed_time>=.18){
   p->strike_speed=(p->last_speed_range-range)/(image_time-p->last_speed_time);
   if(p->strike_speed>0.){
    const double speed=fmin(p->strike_speed,PENALTY_MAX_SPEED_CM_S);
    p->follow_peak_speed=p->follow_peak_speed>0.? .5*(p->follow_peak_speed+speed):speed;
   }
   if(gap>0. && p->strike_speed>0.){
    p->precontact_speed=p->strike_speed;
    p->precontact_gap=gap;
   }
   p->last_speed_time=image_time;
   p->last_speed_range=range;
  }
 }
 p->last_strike_frame_time=now;

 /* Measure the bar along the fixed shot line, from the plane of the near
  * edge of the ORIGINAL stationary ball. A late first sighting of a moving
  * ball never moves the follow-through endpoint farther downfield. */
 const double progress=wheel_bar_progress(p,q);
 /* Use the same bar coordinate on both sides of impact. A longer camera
  * window averages out individual late images at the field camera's 10 fps. */
 if(!p->follow_started && (!ai->st.shot_started || progress<=-10.)){
  p->follow_progress_time=now;
  p->follow_last_progress=progress;
 }
 const double ball_dx=q->bx-p->bx,ball_dy=q->by-p->by;
 const double goalward=ball_dx*p->ux+ball_dy*p->uy;
 const double sideways=ball_dy*p->ux-ball_dx*p->uy;
 const int moved=hypot(ball_dx,ball_dy)>WHEEL_BALL_MOVED_CM;
 const char *end=NULL;
 int finished=0;
 if(!p->follow_started){
  const double room=penalty_clip(gap-5.,0.,20.);
  if(moved && gap>5.)end="ball moved before estimated contact";
  else if(moved && goalward<fabs(sideways))end="ball moved sideways or away from goal";
  else if(fabs(side)>4.+.25*room)end="ball outside strike centerline";
  else if(fabs(yaw)>12.+.5*room)end="heading outside strike tolerance";
  else if(progress>=0. || moved){
   const double span=now-p->follow_progress_time;
   const double travel=progress-p->follow_last_progress;
   if(ai->st.shot_started && travel>=5. && span>=fmax(.25,1.8*p->max_update_interval) && span<=.85)
    fprintf(stderr,"Penalty 106: contact-window bar speed %.1f cm/s across %.1f cm in %.0f ms (goalward camera average).\n",
            travel/span,travel,1000.*span);
   else
    fprintf(stderr,"Penalty 106: insufficient camera interval for a contact-window speed estimate.\n");
   p->follow_started=1;
   p->follow_progress_time=now;
   p->follow_last_progress=progress;
   p->ball_sample_time=-1.;
   fprintf(stderr,"Penalty 106: full-power follow-through toward %.1f cm past contact; bar at %+.1f cm (%s).\n",
           WHEEL_FOLLOW_CM,progress,moved?"ball movement":"estimated original contact plane");
  }
 }

 int ms=WHEEL_STRIKE_LEASE_MS;
 int final_interval=0;
 if(p->follow_started){
  /* The ball may slow or leave the camera. Its motion is recorded, but the
   * endpoint stays fixed relative to the original contact plane. */
  wheel_observe_rollout(ai,now,goalward,sideways);
  const int advancing=progress>=p->follow_last_progress+.8;
  if(advancing){
   p->follow_progress_time=now;p->follow_last_progress=progress;
  }
  if(fabs(yaw)>27. || fabs(line)>8.)end="left the follow-through line";
  else if(progress>=WHEEL_FOLLOW_CM){
   finished=1;
   end="measured follow-through target reached";
  }else if(now-p->follow_progress_time>1.1)end="no measured advance during follow-through";
 }
 if(!end && p->follow_pulse_end>0.){
  /* A delayed image can still show the bar before contact while the last
   * command is running. Never overwrite that one-shot timer. */
  if(now<=p->follow_pulse_end+WHEEL_STRIKE_LEASE_MS*.001)return;
  end="final wheel interval ended short of the measured follow-through target";
 }
 const int straight_impact=ai->st.shot_started==WHEEL_IMPACT &&
                           fabs(side)<=3. && fabs(yaw)<=7. && fabs(line)<=3.;
 if(!end && (p->follow_started || straight_impact) && p->strike_speed>=12. &&
    p->follow_peak_speed>=12. && image_time>=p->last_speed_time && image_time-p->last_speed_time<.25 &&
    fabs(p->strike_speed-p->follow_peak_speed)<.30*p->follow_peak_speed){
  /* Time the EV3's brake from the measured bar position and frame age.
   * Before contact, leave enough travel to cross the ball even at 80% of
   * the slower speed estimate. The next frame still validates the result. */
  const double seconds=(WHEEL_FOLLOW_CM-progress)/p->follow_peak_speed-age;
  const double to_contact=-progress/(.8*fmin(p->strike_speed,p->follow_peak_speed))-age;
  if(seconds<=.22 && (progress>=0. || to_contact+.025<=fmax(0.,seconds))){
   ms=(int)penalty_clip(ceil(1000.*seconds),1.,220.);
   final_interval=1;
  }
 }
 if(end){
  const int brake=BT_all_stop(1);
  if(finished && brake==0)p->settle_at=now+.75;
  ai->st.state=107;
  ai->st.shot_fault=!finished || !p->ball_confirmed || brake!=0;
  if(finished && brake==0 && !p->speed_reported)p->observe_until=now+.80;
  if(p->follow_started)fprintf(stderr,"Penalty: measured bar position %+.1f cm (target %.1f cm) at %s; goalward ball movement %s.\n",
                               progress,WHEEL_FOLLOW_CM,p->follow_pulse_end>0. && now>=p->follow_pulse_end?
                               "final interval check":"brake command",p->ball_confirmed?"confirmed":"unconfirmed");
  fprintf(stderr,"Penalty 106: %s; bar gap %.1f cm, goalward ball travel ",end,gap);
  if(isfinite(goalward))fprintf(stderr,"%.1f cm",goalward);
  else fprintf(stderr,"unseen");
  fprintf(stderr,", ball-axis %+.2f cm, jersey-line %+.2f cm, yaw %+.1f deg.\n",side,line,yaw);
  fprintf(stderr,"Penalty 106: %.2f s, %.1f cm camera travel, longest camera update %.0f ms",
          now-p->strike_start_time,p->strike_start_range-range,1000.*p->max_update_interval);
  if(p->last_speed_time>p->strike_start_time)fprintf(stderr,", recent camera speed %.1f cm/s",p->strike_speed);
  if(p->precontact_gap>0.)fprintf(stderr,", last pre-contact camera speed %.1f cm/s at %.1f cm gap",p->precontact_speed,p->precontact_gap);
  fprintf(stderr,"; brake %s. Reset with r for a new attempt.\n",brake==0?"acknowledged":"unconfirmed");
  return;
 }
 const int first=!ai->st.shot_started;
 /* Lock immediately on a well-aligned launch. If centering is still
  * needed, allow only gentle trim before the final 10 cm. The gross-miss
  * checks above remain active while the equal-duty command is held. */
 const int lined_up=fabs(side)<=1.5 && fabs(line)<=1.5 && fabs(yaw)<=2.5;
 const int impact=ai->st.shot_started==WHEEL_IMPACT || lined_up ||
                  progress>=-10. || p->follow_started;
 const double steer=first || impact?0.:wheel_strike_steering(p,yaw,line,frame_dt);
 const struct WheelPower w=wheel_strike_power(ai,steer,ms);
 const int entering_impact=impact && ai->st.shot_started!=WHEEL_IMPACT;
 ai->st.shot_started=impact?WHEEL_IMPACT:WHEEL_AIM;
 if(robot_drive_timed(w.left,w.right,ms)!=0){
  penalty_stop(ai,"strike command unconfirmed");return;
 }
 if(entering_impact)
  fprintf(stderr,"Penalty 106: equal-power impact drive acknowledged B=%+d C=%+d, bar gap %.1f cm, ball-axis %+.2f cm, yaw %+.1f deg.\n",
          robot_wheel_power(w.left),robot_wheel_power(w.right),gap,side,yaw);
 if(final_interval){
  p->follow_pulse_end=controller_clock()+ms*.001;
  fprintf(stderr,"Penalty 106: final full-power interval %d ms from measured %+.1f cm, image age %.0f ms, speed %.1f cm/s, target %.1f cm.\n",
          ms,progress,1000.*age,p->follow_peak_speed,WHEEL_FOLLOW_CM);
 }
 p->last_steer=steer;
 if(first){
  fprintf(stderr,"Penalty 106: full straight drive acknowledged B=%+d C=%+d, bar gap %.1f cm, ball-axis %+.2f cm, jersey-line %+.2f cm, goal angle %+.1f deg.\n",
          robot_wheel_power(w.left),robot_wheel_power(w.right),gap,side,line,yaw);
 }else if(!impact && now>=p->next_steer_report){
  fprintf(stderr,"Penalty 106 trim: yaw %+.1f deg, jersey-line %+.2f cm, steer %+.1f, B=%+d C=%+d.\n",
          yaw,line,steer,robot_wheel_power(w.left),robot_wheel_power(w.right));
  p->next_steer_report=now+.25;
 }
}

static void wheel_approach(struct RoboAI *ai,const struct PenaltyPose *q,double heading_step)
{
 struct WheelPenalty *p=&ai->st.penalty;
 const double dx=p->bx-q->fx,dy=p->by-q->fy;
 const double along=dx*q->hx+dy*q->hy,side=q->hx*dy-q->hy*dx;
 const double cross=p->ux*dy-p->uy*dx;
 const double jersey_line=wheel_jersey_line_error(p,q);
 const double range=hypot(dx,dy);
 const double yaw=penalty_angle(q->hx,q->hy,p->ux,p->uy);
 const double bearing=penalty_angle(q->hx,q->hy,dx,dy);
 if(dx*p->ux+dy*p->uy<=0.){penalty_back_out(ai,q);return;}
 const double gap=wheel_bar_gap(along);
 const int aligned=along>0. && fabs(side)<=WHEEL_LAUNCH_CENTER_CM &&
                   fabs(yaw)<=WHEEL_LAUNCH_YAW_DEG && fabs(jersey_line)<=WHEEL_JERSEY_LINE_CM;
 if(wheel_extend_runup(ai,q,gap,yaw,jersey_line,aligned))return;
 /* There is room for a small rolling correction well
  * before contact. Close to the ball use the original bar-axis limit. */
 const double room=penalty_clip((gap-5.)/18.,0.,1.);
 const int rolling_aligned=(p->runup_tried || gap>=WHEEL_SHORT_RUNUP_CM) && along>0. &&
           fabs(side)<=WHEEL_LAUNCH_CENTER_CM+1.5*room &&
           fabs(yaw)<=WHEEL_LAUNCH_YAW_DEG+2.*room &&
           fabs(jersey_line)<=WHEEL_JERSEY_LINE_CM+room;
 /* The marker can pass through the target heading while a pivot is still
  * carrying the axle around. Keep steering on the move through that frame. */
 const double projected_turn=penalty_clip(heading_step,-12.,12.);
 const double launch_gap=WHEEL_RUNUP_GAP_CM+.5;
 if(gap<=launch_gap && fabs(heading_step)<=2. && (aligned || rolling_aligned)){
  ai->st.state=106;
  wheel_strike(ai,q);
  return;
 }
 const double turn_error=bearing-projected_turn;
 const int fine_aim=ai->st.state==104 || (gap<=launch_gap+2. && fabs(side)>2.);
 const double turn_threshold=fine_aim?2.5:7.;
 if(range>=WHEEL_SETUP_BUFFER_CM && fabs(bearing)>turn_threshold &&
    bearing*turn_error>0. && fabs(turn_error)>turn_threshold){
  penalty_turn(ai,turn_error);return;
 }
 if(range<WHEEL_SETUP_BUFFER_CM && (fabs(bearing)>14. || fabs(yaw)>12. || fabs(cross)>3.5)){
  penalty_back_out(ai,q);return;
 }
 /* Leave space to realign without nudging the ball during setup. */
 if(along<=WHEEL_SETUP_BUFFER_CM-3.){penalty_back_out(ai,q);return;}
 if(ai->st.state!=105)
  fprintf(stderr,"Penalty 105: centering while advancing, bar gap %.1f cm, ball-axis %+.2f cm, jersey-line %+.2f cm.\n",
          gap,side,jersey_line);
 ai->st.state=105;
 /* Intercept the goal line in front of the jersey, then follow it toward
  * the ball. Aiming only at the ball can leave the whole car diagonally
  * across that line at contact. */
 const double lookahead=fmin(25.,fmax(8.,dx*p->ux+dy*p->uy));
 const double steer=yaw-projected_turn+atan2(cross,lookahead)/WHEEL_RAD;
 const double trim=penalty_clip(1.8*steer,-18.,18.);
 /* Keep rolling at setup power across the launch mark. The next camera
  * frame hands off to the strike. A lease still ends short of the ball
  * if the next frame never arrives. */
 const double power=WHEEL_SETUP_POWER;
 const double travel=fmax(0.,gap-3.);
 const int ms=(int)penalty_clip(1000.*travel/(PENALTY_MAX_SPEED_CM_S*power/100.),35.,250.);
 penalty_roll(ai,1,power,trim,ms);
}

/* Allow for the setup buffer when the uniform is only partly visible. */
static int penalty_open_observation(struct RoboAI *ai,double *mx,double *bx,double *by,double *clearance)
{
 if(!ai->st.selfID || !ai->st.ballID || !ai->st.self || !ai->st.ball || sx<=2 || sy<=2)return 0;
 const struct blob *m=ai->st.self;
 if(m->size<=0 || m->x1<0 || m->y1<0 || m->x2>=sx || m->y2>=sy ||
    m->x1>=m->x2 || m->y1>=m->y2 || !penalty_ball_position(ai,bx,by))return 0;
 const double kx=FIELD_LENGTH_CM/(sx-2.),ky=FIELD_WIDTH_CM/(sy-2.);
 double x0=(m->x1-1.)*kx,x1=(m->x2-1.)*kx,y0=(m->y1-1.)*ky,y1=(m->y2-1.)*ky;
 const struct PistonCameraFrame *f=penalty_camera_frame;
 if(f && f->calibrated){
  x0=x0*f->marker_scale[0]+f->marker_shift[0];x1=x1*f->marker_scale[0]+f->marker_shift[0];
  y0=y0*f->marker_scale[1]+f->marker_shift[1];y1=y1*f->marker_scale[1]+f->marker_shift[1];
 }
 if(!isfinite(x0)||!isfinite(x1)||!isfinite(y0)||!isfinite(y1)||!isfinite(*bx)||!isfinite(*by))return 0;
 *mx=.5*(x0+x1);
 const double dx=fmax(0.,fmax(x0-*bx,*bx-x1)),dy=fmax(0.,fmax(y0-*by,*by-y1));
 *clearance=hypot(dx,dy)-WHEEL_SETUP_BUFFER_CM;
 return 1;
}

static void run_wheel_penalty(struct RoboAI *ai)
{
 struct WheelPenalty *p=&ai->st.penalty;
 if(ai->st.state==107){penalty_observe_after_brake(ai);return;}
 if(ai->st.state==109){
  if(!ai->st.self || !ai->st.ball)p->resume_after_brake=100;
  if(!p->holding){penalty_retry_brake(ai);return;}
  ai->st.state=p->resume_after_brake;
  if(ai->st.state==100)ai->st.turn_heading_x=ai->st.turn_heading_y=0.;
  p->holding=0;
 }
 struct PenaltyPose q={0};
 const int striking=ai->st.state==106;
 double mx=0.,clearance=0.;
 const int observed=striking?penalty_ball_position(ai,&q.bx,&q.by):
                             penalty_open_observation(ai,&mx,&q.bx,&q.by,&clearance);
 const int full=(striking || observed) &&
                penalty_camera_marker(ai,&q.mx,&q.my,&q.fx,&q.fy,&q.hx,&q.hy);
 p->marker_x=full?q.mx:NAN;
 p->marker_y=full?q.my:NAN;
 if(striking){
  /* The bar and jersey can hide the ball at contact. A measured robot pose
   * can finish the fixed line from there. No invisible ball is tracked. */
  if(!observed)q.bx=q.by=NAN;
  const double locked_gap=full?wheel_bar_gap((p->bx-q.fx)*q.hx+(p->by-q.fy)*q.hy):INFINITY;
  if(full && (observed || p->follow_started || locked_gap<=8.)){
   penalty_camera_raw_heading(q.hx,q.hy,&ai->st.turn_heading_x,&ai->st.turn_heading_y);
   wheel_strike(ai,&q);
  }else{
   const double age=controller_clock()-p->last_strike_frame_time;
   if(age<0. || age>=WHEEL_STRIKE_LEASE_MS/1000.)
    penalty_stop(ai,"tracking lost during the wheel strike");
  }
  return;
 }
 if(!observed || (ai->st.state==103 && !full)){
  if(!p->holding)fprintf(stderr,"Penalty %d: waiting for usable tracking (uniform %s, ball %s).\n",
    ai->st.state,ai->st.self?"detected":"missing",ai->st.ball?"detected":"missing");
  if(!p->holding && BT_all_stop(1)!=0){penalty_recover_link(ai,"brake");return;}
  p->holding=1;p->open_origin_valid=0;p->turning=p->roll_gear=0;
  return;
 }
 if(!p->started){
  p->started=1;p->bx=q.bx;p->by=q.by;p->start_x=mx;
 }
 const double shift=hypot(q.bx-p->bx,q.by-p->by);
 if(shift>WHEEL_BALL_MOVED_CM){
  if(++p->drift_frames>=2)penalty_stop(ai,"ball moved before the wheel strike");
  else if(BT_all_stop(1)!=0)penalty_recover_link(ai,"brake");
  return;
 }
 p->drift_frames=0;
 if(ai->st.state==100 || ai->st.state==108 || !full){
  if(!full && ai->st.state!=108){
   p->open_origin_valid=0;p->turning=p->roll_gear=p->inward_assumed=0;
   p->waypoint_valid=p->route_side=p->escape_gear=0;
  }
  penalty_open(ai,&q,full,clearance);
  if(ai->st.state!=102 || !full)return;
 }
 if(ai->st.state==103 && p->holding)ai->st.state=104;
 p->holding=0;
 if(!p->goal_locked && !penalty_lock_goal(ai,&q))return;
 penalty_follow_start_heading(ai,&q);
 /* Save the signed rectified axis against which the next PCA axis is chosen. */
 penalty_camera_raw_heading(q.hx,q.hy,&ai->st.turn_heading_x,&ai->st.turn_heading_y);
 if(ai->st.self->dx*ai->st.turn_heading_x+ai->st.self->dy*ai->st.turn_heading_y<0){
  ai->st.self->dx=-ai->st.self->dx;ai->st.self->dy=-ai->st.self->dy;
 }
 const double heading_step=(p->prior_hx!=0. || p->prior_hy!=0.)?
       penalty_angle(p->prior_hx,p->prior_hy,q.hx,q.hy):0.;
 penalty_observe_pivot(p,&q);
 if(ai->st.state==102)penalty_stage(ai,&q);
 if(ai->st.state>=103 && ai->st.state<=105)wheel_approach(ai,&q,heading_step);
}

/* Mode 2: approach the ball from behind, kick and repeat. */
static double chase_angle(double ax,double ay,double bx,double by)
{ return atan2(ax*by-ay*bx,ax*bx+ay*by)*180.0/3.141592653589793; }
static int chase_inside(double x,double y)
{
 return isfinite(x) && isfinite(y) &&
        penalty_edge_distance(x,y)>=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
}
static double chase_segment_distance(double ax,double ay,double bx,double by,
                                     double px,double py)
{
 const double dx=bx-ax,dy=by-ay,d=dx*dx+dy*dy;
 double t=d>1e-10 ? ((px-ax)*dx+(py-ay)*dy)/d : 0;
 t=penalty_clip(t,0,1);
 return hypot(px-ax-t*dx,py-ay-t*dy);
}

static double opponent_radius(const struct ChaseData *c)
{
 return c->match_mode ? match_opponent_side*.5 : CHASE_OPP_RADIUS_CM;
}

static int chase_clear(struct RoboAI *ai,double ax,double ay,double bx,double by,
                       int avoid_ball)
{
 struct ChaseData *c=&ai->st.chase;
 const double r=CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM;
 if(!chase_inside(ax,ay)){
  // The observed robot may start closer to a board than the planned waypoints.
  // An ordinary leg can leave that position without reducing its clearance.
  const double margin=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
  if(ax!=c->rx || ay!=c->ry ||
     !(ax>=0. && ax<=FIELD_LENGTH_CM && ay>=0. && ay<=FIELD_WIDTH_CM) ||
     !(bx>=fmin(margin,ax) && bx<=fmax(FIELD_LENGTH_CM-margin,ax) &&
       by>=fmin(margin,ay) && by<=fmax(FIELD_WIDTH_CM-margin,ay)))return 0;
 }else if(!chase_inside(bx,by))return 0;
 const double robot_spacing=CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM;
 if(c->opponent && chase_segment_distance(ax,ay,bx,by,c->ox,c->oy)<robot_spacing){
  /* Only the first leg from a measured encroachment may be inside the disk.
   * Its distance from the other robot must increase throughout the leg. */
  if(!(c->match_mode && ax==c->rx && ay==c->ry &&
       hypot(ax-c->ox,ay-c->oy)<robot_spacing &&
       (ax-c->ox)*(bx-ax)+(ay-c->oy)*(by-ay)>=0. &&
       hypot(bx-c->ox,by-c->oy)>hypot(ax-c->ox,ay-c->oy)))return 0;
 }
 if(avoid_ball && chase_segment_distance(ax,ay,bx,by,c->bx,c->by)<r)
 {
  /* A robot already close to the ball may retreat monotonically away from it. */
  if(!(hypot(ax-c->bx,ay-c->by)<r && hypot(bx-c->bx,by-c->by)>hypot(ax-c->bx,ay-c->by) &&
       (ax-c->bx)*(bx-ax)+(ay-c->by)*(by-ay)>=0)) return 0;
 }
 return 1;
}

/* Leave steering room on long collection legs that skim a defender.
 * A robot already inside this extra margin may drive directly away. */
static int match_collect_margin(struct RoboAI *ai,double ax,double ay,double bx,double by)
{
 struct ChaseData *c=&ai->st.chase;
 if(!c->opponent)return 1;
 const double radius=CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM+4.;
 if(chase_segment_distance(ax,ay,bx,by,c->ox,c->oy)>=radius)return 1;
 return hypot(ax-c->ox,ay-c->oy)<radius &&
        (ax-c->ox)*(bx-ax)+(ay-c->oy)*(by-ay)>=0.;
}

/* An unacknowledged drive may have reached the brick. Acknowledge a brake
 * before issuing another one; observe a possibly completed kick first. */
static void chase_recover(struct RoboAI *ai,const char *reason)
{
 struct ChaseData *c=&ai->st.chase;
 if(ai->st.state!=290 || c->wait_reason!=reason)
  fprintf(stderr,"%s: %s.\n",c->match_mode?"Match 90":"Chase 290",reason);
 if(ai->st.state!=290){
  c->resume_state=(c->kick_started || ai->st.state==207)?207:201;
  c->brake_confirmed=BT_chase_brake()==0;
  c->retry_at=c->now+CHASE_RETRY_SEC;
 }
 c->last_fork_at=0.;c->match_intake_at=0.;c->collision_defending=0;c->collision_theirs_since=0.;
 c->wait_reason=reason;c->pulse_active=0;c->opening_active=0;
 ai->st.state=290;
}

static void chase_record_shot(struct ChaseData *c)
{
 c->shot_taken=1;
 c->shot_goal_dir=c->goal_dir;
 c->goal_steps=c->goal_missing=0;c->goal_exit_at=0.;
 c->goal_sample_at=c->now;c->goal_ball_x=c->bx;c->goal_ball_y=c->by;
}

static void chase_select_goal(struct ChaseData *c)
{
 if(c->goal_dir || !c->heading_confirmed)return;
 if(fabs(c->hx)>.035)c->goal_dir=c->hx>0.?1:-1;
 else if(c->shot_goal_dir)c->goal_dir=c->shot_goal_dir;
 else{
  /* Within two degrees of parallel to the goal lines, choose the goal
   * whose bearing is closest to the observed nose. */
  const double dy=.5*FIELD_WIDTH_CM-c->ry;
  const double lx=-c->rx,rx=FIELD_LENGTH_CM-c->rx;
  const double left=(c->hx*lx+c->hy*dy)/fmax(.01,hypot(lx,dy));
  const double right=(c->hx*rx+c->hy*dy)/fmax(.01,hypot(rx,dy));
  c->goal_dir=right>left?1:right<left?-1:c->hx<0.?-1:1;
 }
 fprintf(stderr,"Chase target: %s goal (signed heading %+.2f, %+.2f).\n",
         c->goal_dir>0?"right":"left",c->hx,c->hy);
}

static void chase_enter(struct RoboAI *ai,int state)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->pulse_active && BT_all_stop(1)!=0){
  chase_recover(ai,"transition brake not acknowledged");return;
 }
 if(!c->match_mode && state==201 && (ai->st.state==207 || ai->st.state==209)){
  c->goal_dir=0;  /* Next shot selects afresh; keep watching the previous goal. */
 }
 c->brake_confirmed=1;c->pulse_active=0;c->frames=0;c->entered=c->now;
 c->wait_reason=NULL;ai->st.state=state;
 if(state==201){
  c->route_count=0;c->route_index=0;c->kick_started=0;
  ai->DPhead=clearDP(ai->DPhead);
 }
 if(state==207)c->cooldown_until=c->now+(c->match_mode ? .10 : CHASE_COOLDOWN_SEC);
 fprintf(stderr,"%s: entering state %d.\n",c->match_mode?"Match":"Chase",play_state(c,state));
}
/* Camera observations for a ball pinned between the two robots. */
static struct ContestWatch {
 double since,last,rx,ry,bx,by;
} contest_watch;
static struct ForwardStallWatch {
 double last, driven, x, y, hx, hy;
} forward_stall;
static struct CornerPoseWatch {
 double last,since,x,y,hx,hy;
} corner_pose;
static struct CornerSweepWatch {
 double last,covered_until,tried,x,y,hx,hy,bx,by,reverse_until,left,right;
 double approach_time,turn_sign,stroke_started,stroke_sign;
 int approaching;
 bool corner_release;
} corner_sweep,field_sweep,ball_pivot;
// Keep the strike location independent of the edge planner's moving waypoint.
static struct EdgeStrike {
 bool armed, chasing;
 double x,y;
} edge_strike;
static struct ContestExitCarry {
 bool active;
 int loose_frames;
} contest_exit;
enum SideRetakePhase { SIDE_IDLE, SIDE_BACK, SIDE_TAIL_ESCAPE, SIDE_FRONT_ESCAPE, SIDE_ALIGN, SIDE_APPROACH };
static SideRetakePhase side_retake;
static double side_probe_at,side_probe_x,side_probe_y,side_escape_sign,side_escape_heading;
static int field_sweep_active;
static double kickoff_arc_until;
enum RearClearPhase { REAR_IDLE, REAR_ADVANCE, REAR_FACE };
static RearClearPhase rear_clear;
static double rear_clear_at,rear_clear_dist;
static struct MatchAttemptWatch {
 double since,last,rx,ry,bx,by,hx,hy,release_until;
 int failures;
 bool awaiting_retry;
} attempts;

static void match_start_attempt_window(const ChaseData *c)
{
 attempts.since=attempts.last=c->now;
 attempts.rx=c->rx;attempts.ry=c->ry;
 attempts.bx=c->bx;attempts.by=c->by;
 attempts.hx=c->hx;attempts.hy=c->hy;
 attempts.failures=0;
}
// Accumulate only acknowledged motor time between valid camera observations.
static struct WallTurnProbe {
 bool active;
 double x,y,hx,hy,bx,by,last,covered,driven,release_until;
} wall_probe;
static struct DefensiveTail {
 double last,started,x,release_until;
} defensive_tail;
static struct TouchlineRecovery {
 bool missing;
 double y,lost_at,chase_until;
 bool previous_frame_missing;
} rebound;
static const int MATCH_STALL_RELEASE_MS=560;
static bool match_wall_probe(RoboAI *ai);
void reset_chase(struct RoboAI *ai)
{
 defensive_tail={};
 rebound={};
 wall_probe={};attempts={};rear_clear=REAR_IDLE;kickoff_arc_until=0.;
 forward_stall={};corner_pose={};corner_sweep={};field_sweep={};ball_pivot={};edge_strike={};contest_exit={};side_retake=SIDE_IDLE;side_probe_at=0.;field_sweep_active=0;
 contest_watch={};
 struct ChaseData *c=&ai->st.chase;
 memset(c,0,sizeof(*c));
 c->hx=ai->st.sdx;c->hy=ai->st.sdy;
 if(sx>2 && sy>2){c->hx*=FIELD_LENGTH_CM/(sx-2.0);c->hy*=FIELD_WIDTH_CM/(sy-2.0);}
 const double n=hypot(c->hx,c->hy);
 if(isfinite(n) && n>1e-9){c->hx/=n;c->hy/=n;c->heading_confirmed=ai->st.state!=200;}
 c->now=controller_clock();c->entered=c->now;c->resume_state=201;
}
/* Use this frame only. A ball fully beyond the warped image can still
 * be measured in the original camera's goal-mouth strip. */
static int match_ball_position(const struct RoboAI *ai,double *x,double *y)
{
 if(penalty_ball_position(ai,x,y))return 1;
 const struct PistonCameraFrame *f=penalty_camera_frame;
 if(!f || !!f->match_goals[0].seen==!!f->match_goals[1].seen)return 0;
 const int right=f->match_goals[1].seen!=0;
 const struct GoalLineObservation *g=&f->match_goals[right];
 if(!isfinite(g->x) || !isfinite(g->y) ||
    fabs(g->x-(right?FIELD_LENGTH_CM:0.))>22. ||
    fabs(g->y-.5*FIELD_WIDTH_CM)>.5*CHASE_GOAL_WIDTH_CM+BALL_RADIUS_CM)return 0;
 *x=g->x;*y=g->y;return 1;
}

static int chase_observe(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(sx<=2 || sy<=2 || !ai->st.selfID || !ai->st.self)return 0;
 double bx,by;
 const int visible_ball=c->match_mode?match_ball_position(ai,&bx,&by):penalty_ball_position(ai,&bx,&by);
 if(!visible_ball && (c->match_mode || ai->st.state!=206 || !c->kick_started))return 0;
 const double old_x=c->rx,old_y=c->ry;
 const double kx=FIELD_LENGTH_CM/(sx-2.),ky=FIELD_WIDTH_CM/(sy-2.);
 double hx,hy,fx,fy;
 if(penalty_camera_marker(ai,&c->rx,&c->ry,&fx,&fy,&hx,&hy)){
  c->marker_to_bar=hypot(fx-c->rx,fy-c->ry)+PENALTY_BAR_REACH_CM;
 }else{
  /* A cropped roof may lack a measurable front edge. Retain the last
   * measured length while the centroid and long axis remain visible. */
  double mx,my;
  penalty_camera_scales(&mx,&my);
  c->rx=(ai->st.self->cx-1.)*mx;c->ry=(ai->st.self->cy-1.)*my;
  if(penalty_camera_frame && penalty_camera_frame->calibrated){
   c->rx+=penalty_camera_frame->marker_shift[0];c->ry+=penalty_camera_frame->marker_shift[1];
  }
  hx=ai->st.sdx*mx;hy=ai->st.sdy*my;
  const double n=hypot(hx,hy);
  if(!isfinite(n) || n<=1e-9)return 0;
  hx/=n;hy/=n;
  if(c->marker_to_bar<=0.)c->marker_to_bar=CHASE_MARKER_TO_FRONT_EDGE_CM+PENALTY_BAR_REACH_CM;
 }
 if(!isfinite(c->rx) || !isfinite(c->ry))return 0;
 if(penalty_edge_distance(c->rx,c->ry)<0.){
  /* At a manually placed corner the corrected center of a cropped jersey
   * can fall just outside the board. Its visible centroid still permits kickoff. */
  if(!c->match_mode || !(ai->st.state==MATCH_PLACED_KICKOFF ||
     (ai->st.state>=MATCH_RUSH_UNKNOWN && ai->st.state<=MATCH_RUSH_SAME) ||
     (ai->st.state==214 && !c->match_acquiring && c->pulse_active)))return 0;
  c->rx=(ai->st.self->cx-1.)*kx;c->ry=(ai->st.self->cy-1.)*ky;
  if(!isfinite(c->rx) || !isfinite(c->ry))return 0;
 }
 if(hx*c->hx+hy*c->hy<0){hx=-hx;hy=-hy;}
 if(c->pulse_active && (ai->st.state==202 || ai->st.state==204 ||
    (c->match_mode && ai->st.state==214 && c->match_pivoting))){
  const double dhx=hx-c->hx,dhy=hy-c->hy,weight=dhx*dhx+dhy*dhy;
  if(weight>.004 && weight<.8){
   const double sample=((c->rx-old_x)*dhx+(c->ry-old_y)*dhy)/weight;
   if(fabs(sample)<=20.){
    const double w=.93*c->pivot_weight;
    c->pivot_offset=(w*c->pivot_offset+weight*sample)/(w+weight);
    c->pivot_weight=w+weight;
   }
  }
 }
 c->heading_step=c->last_seen>0.?chase_angle(c->hx,c->hy,hx,hy):0.;
 c->hx=hx;c->hy=hy;
 if(visible_ball){
  c->bx=bx;c->by=by;
  if(c->match_mode)c->match_ball_seen_at=c->now;
 }else if(ai->st.state==206){
  /* The bar can hide the ball at contact. A currently measured roof pose
   * can finish only the short stroke anchored at the last visible ball. */
  const double dx=c->kick_bx-c->rx,dy=c->kick_by-c->ry;
  if(dx*c->kick_x+dy*c->kick_y-c->marker_to_bar*(hx*c->kick_x+hy*c->kick_y)-BALL_RADIUS_CM>6.)return 0;
 }
 c->opponent=ai->st.oppID && ai->st.opp;
 if(c->opponent){
  const double ox=(ai->st.opp->cx-1.)*kx,oy=(ai->st.opp->cy-1.)*ky;
  if(!isfinite(ox)||!isfinite(oy)||penalty_edge_distance(ox,oy)<0.)c->opponent=0;
  else{
   if(c->match_mode){
    const double age=c->now-c->match_opp_seen;
    double vx=0.,vy=0.;
    if(c->match_opp_seen>0. && age>=.02 && age<=.35){
     vx=(ox-c->ox)/age;vy=(oy-c->oy)/age;
     const double scale=CHASE_MAX_SPEED_CM_S/fmax(CHASE_MAX_SPEED_CM_S,hypot(vx,vy));
     vx=.6*scale*vx+.4*c->match_opp_vx;vy=.6*scale*vy+.4*c->match_opp_vy;
    }
    c->match_opp_vx=vx;c->match_opp_vy=vy;
   }
   c->ox=ox;c->oy=oy;
  }
 }
 double dt=c->now-c->last_seen;
 if(visible_ball && c->last_seen>0 && dt>1e-4 && dt<0.5){
  c->ball_vx=0.5*c->ball_vx+0.5*(c->bx-c->last_bx)/dt;
  c->ball_vy=0.5*c->ball_vy+0.5*(c->by-c->last_by)/dt;
 }else{c->ball_vx=0;c->ball_vy=0;}
 c->last_seen=c->now;c->last_bx=c->bx;c->last_by=c->by;
 return 1;
}
/* Anchor the first possession commands to the mean wheel duty actually
 * acknowledged during collection. These intake fields store time and duty. */
static void match_begin_intake(struct ChaseData *c)
{
 const int recent=c->pulse_active && !c->brake_confirmed &&
     c->now>=c->match_drive_at && c->now<=c->pulse_until+.10 &&
     c->match_drive_mean>.5*fabs(c->match_drive_diff);
 c->match_intake_speed=recent?c->match_drive_mean:22.;
 c->match_intake_at=c->now;
 fprintf(stderr,"Match: pickup handoff, mean duty %.1f for 350 ms.\n",c->match_intake_speed);
}

static int match_open_goal_run(const struct ChaseData *c,double *crossing=NULL);

/* Scale both wheels together, preserving the requested turning radius.
 * Use the same reduced duties for swept-arc checks and motor output. */
static constexpr double MATCH_BYPASS_PACE=1.30;
static double match_intake_scale(const struct RoboAI *ai,double left,double right)
{
 const struct ChaseData *c=&ai->st.chase;
 const double age=c->now-c->match_intake_at,mean=.5*(left+right);
 if(!c->match_mode || c->match_intake_at<=0. || age<0. || mean<=0.)return 1.;
 const int state=ai->st.state;
 if(state!=215 && state!=206 && state!=MATCH_DRIBBLE_CW && state!=MATCH_DRIBBLE_CCW &&
    state!=MATCH_AIM_AFTER_PASS && state!=MATCH_CARRY_IN && state!=MATCH_COLLISION && state!=MATCH_EDGE_SWEEP)return 1.;
 if(state==206 && left==100. && right==100. && !c->match_clearance && match_open_goal_run(c))return 1.;
 const bool bypass=state==MATCH_DRIBBLE_CW || state==MATCH_DRIBBLE_CCW;
 const double limit=c->match_intake_speed+(bypass?MATCH_BYPASS_PACE:1.)*44.*fmax(0.,age-.35);
 return fmin(1.,limit/mean);
}

static const double MATCH_TURN_GAIN=1.5;
static constexpr double MATCH_GOAL_STEERING=1.20;

static bool match_aiming_state(int state)
{
 return state==215 || state==MATCH_AIM_AFTER_PASS || state==MATCH_CARRY_IN;
}

// Apply after the tactic has selected a genuine counter-rotating pivot.
static void match_boost_pivot(double &left,double &right)
{
 if(left!=0. && left==-right){
  left=penalty_clip(3.6*left,-100.,100.);
  right=-left;
 }
}

enum BallTurnMode { TACTIC_TURN, CHASE_PIVOT, FORK_ARC };

static BallTurnMode match_ball_turn_mode(const RoboAI *ai)
{
 const ChaseData *c=&ai->st.chase;
 if(!c->match_mode || !c->heading_confirmed || c->now<=0. || c->match_ball_seen_at!=c->now ||
    rear_clear!=REAR_IDLE || (side_retake!=SIDE_IDLE && side_retake!=SIDE_APPROACH))
  return TACTIC_TURN;
 const int state=ai->st.state;
 const bool chasing=state==201 || state==214 || state==MATCH_EDGE_SWEEP ||
                    state==MATCH_LOOSE_CHALLENGE || (state>=MATCH_RUSH_UNKNOWN && state<=MATCH_SAME_FINISH);
 const bool carrying=state==206 || state==215 || (state>=MATCH_DRIBBLE_CW && state<=MATCH_COLLISION);
 if(!chasing && !carrying)return TACTIC_TURN;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=c->hx*dx+c->hy*dy,side=c->hx*dy-c->hy*dx;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 if(fore>0. && gap>=-12. && gap<=24. && fabs(side)<=.5*CHASE_TIP_SPAN_CM+BALL_RADIUS_CM+4.)
  return FORK_ARC;
 return CHASE_PIVOT;
}

// Set the cruising mean while retaining the wheel difference and forward motion.
static void match_fast_carry(const ChaseData *c,double &left,double &right)
{
 if(left<=0. || right<=0. || (c->opponent &&
    (hypot(c->ox-c->rx,c->oy-c->ry)<35. ||
     hypot(c->ox-c->bx,c->oy-c->by)<opponent_radius(c)+BALL_RADIUS_CM+5.)))return;
 const double half_diff=.5*(left-right);
 const double mean=fmin(60.,100.-fabs(half_diff));
 left=mean+half_diff;right=mean-half_diff;
}

/* Mix the requested steering before left-wheel straight-line calibration.
 * A rolling turn may slow its inner wheel to zero without reversing it. */
static void match_wheel_command(const RoboAI *ai,double &l,double &r,int direct_duty=1)
{
 l=penalty_clip(l,-100.,100.);r=penalty_clip(r,-100.,100.);
 if(ai->st.chase.match_mode && l!=r){
  const double lo=l>=0. && r>=0.?0.:-100.;
  const double hi=l<=0. && r<=0.?0.:100.;
  double gain=(l==-r)?1.5*MATCH_TURN_GAIN:MATCH_TURN_GAIN;
  if(l>=0. && r>=0. && match_aiming_state(ai->st.state))gain*=MATCH_GOAL_STEERING;
  const double half=penalty_clip(.5*gain*(l-r),-.5*(hi-lo),.5*(hi-lo));
  const double mean=penalty_clip(.5*(l+r),lo+fabs(half),hi-fabs(half));
  l=mean+half;r=mean-half;
 }
 const BallTurnMode mode=match_ball_turn_mode(ai);
 if(l!=r && l+r>=0. && mode==FORK_ARC){
  // A close turn must keep feeding the ball into the fork even when the
  // caller requested a pivot or a stationary inside wheel.
  const double outer=fmax(l,r),inner=fmax(fmin(l,r),.30*outer);
  if(l>r){l=outer;r=inner;}else{l=inner;r=outer;}
 }else if(l!=r && l+r>=0. && mode==CHASE_PIVOT){
  const double diff=l-r;
  const ChaseData *c=&ai->st.chase;
  const double bearing=chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
  const bool aligned=l>0. && r>0. && !c->route_count && fabs(bearing)<=7.;
  if(fabs(diff)<8. || aligned)l=r=.5*(l+r);
  else{l=copysign(68.,diff);r=-l;}
 }
 if(ai->st.chase.match_mode)match_boost_pivot(l,r);
 if(!direct_duty && !(mode==CHASE_PIVOT && l==-r))l*=DRIVE_LEFT_TRIM;
 const double scale=match_intake_scale(ai,l,r);
 l*=scale;r*=scale;
 const ChaseData *c=&ai->st.chase;
 const int st=ai->st.state;
 if(c->match_mode && c->heading_confirmed && c->match_ball_seen_at==c->now &&
    (match_aiming_state(st) || st==MATCH_DRIBBLE_CCW || st==MATCH_DRIBBLE_CW || st==206)){
  const double dx=c->bx-c->rx,dy=c->by-c->ry;
  const double fore=c->hx*dx+c->hy*dy,gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
  if(!(st==206 && l==100. && r==100. && match_open_goal_run(c)) &&
     fore>0. && gap>=-8. && gap<=8. && fabs(c->hx*dy-c->hy*dx)<=.5*CHASE_TIP_SPAN_CM+2.)
   match_fast_carry(c,l,r);
 }
}

static int match_start_field_sweep(struct RoboAI *ai);
enum MatchArcMode { MATCH_NORMAL_ARC, MATCH_TIGHT_PASS, MATCH_CONTACT_ARC, MATCH_CORNER_ENTRY, MATCH_GOAL_SPRINT_ARC, MATCH_CORNER_RELEASE };
static int match_dribble_arc(struct RoboAI *ai,double left,double right,int ms,MatchArcMode mode=MATCH_NORMAL_ARC,bool already_mixed=false);
static int chase_send_pulse(struct RoboAI *ai,double left,double right,int ms,int direct_duty,
                            int close_pivot=0,bool soft_approach=false,bool extend=true,bool wheels_checked=false)
{
 struct ChaseData *c=&ai->st.chase;
 /* Board sweeps validate the complete arc and intentionally brush the ball. */
 double l=left,r=right;
 if(!wheels_checked)match_wheel_command(ai,l,r,direct_duty);
 if(!close_pivot && ai->st.state!=MATCH_EDGE_SWEEP && l*r<0 &&
    hypot(c->rx-c->bx,c->ry-c->by)<
    CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM)return -2;
 // At 10 Hz a 50-120 ms timer can expire between two identical turn
 // requests. Renew a checked pivot before expiry; each image may replace it.
 if(c->match_mode && c->heading_confirmed && l*r<0. && ms<210 &&
    (extend || (close_pivot && !wheels_checked))){
  const MatchArcMode mode=close_pivot?MATCH_CONTACT_ARC:MATCH_NORMAL_ARC;
  for(int lease:{210,180,150}){
   if(lease<=ms)break;
   if(match_dribble_arc(ai,l,r,lease,mode,true)){ms=lease;break;}
  }
 }
 /* Give the next camera update time to replace a live turn before the
  * brick applies its end brake. Only extend a checked arc, never a retreat. */
 if(extend && c->match_mode && left+right>=0. && ms<250){
  const MatchArcMode mode=soft_approach?MATCH_CORNER_ENTRY:
      ai->st.state==MATCH_EDGE_SWEEP?MATCH_CONTACT_ARC:MATCH_NORMAL_ARC;
  for(int lease:{250,210,165,145,130}){
   if(soft_approach && lease>145)continue;
   if(lease<=ms)break;
   if(match_dribble_arc(ai,l,r,lease,mode,true)){ms=lease;break;}
  }
 }
 if(c->match_mode && direct_duty && l==-r){l=round(l);r=-l;}
 // Reuse an acknowledged command while it covers the next camera frame.
 // A shorter planning horizon or different wheel request replaces it now.
 const double remaining=c->pulse_until-c->now;
 if(c->match_mode && c->pulse_active && !c->brake_confirmed &&
    remaining>.14 && remaining<=ms*.001 && lround(l)==c->match_drive_mean+.5*c->match_drive_diff &&
    lround(r)==c->match_drive_mean-.5*c->match_drive_diff && left+right>=0.)return 0;
 const struct WheelPower w=timed_wheel_duty(ai,l,r,ms);
 if(robot_drive_timed(w.left,w.right,ms)!=0){
  ai->st.wheel_trim.duration=0.;
  BT_all_stop(1);
  return -1;
 }
 if(c->match_mode){
  c->match_drive_mean=.5*(w.left+w.right);
  c->match_drive_diff=w.left-w.right;
  c->match_drive_at=c->now;
  if(attempts.awaiting_retry && (w.left>0 || w.right>0) &&
     c->match_ball_seen_at==c->now && c->last_seen==c->now){
   attempts.awaiting_retry=false;
   match_start_attempt_window(c);
   fprintf(stderr,"Match: post-retreat drive acknowledged; watching fresh progress.\n");
  }
 }
 c->brake_confirmed=0;c->pulse_active=1;c->pulse_until=c->now+ms/1000.0;
 if(left*right>0){
  const double dt=c->now-c->speed_sample_time;
  if(c->speed_sample_time>0 && dt>0 && dt<0.5 &&
     c->now-c->last_speed_report>=(ai->st.state==206?0.20:0.50)){
   fprintf(stderr,"%s %d: measured %.1f cm/s; B=%+d C=%+d, %d ms.\n",
     c->match_mode?"Match":"Chase",play_state(c,ai->st.state),hypot(c->rx-c->speed_x,c->ry-c->speed_y)/dt,
     robot_wheel_power(w.left),robot_wheel_power(w.right),ms);
   c->last_speed_report=c->now;
  }
  c->speed_x=c->rx;c->speed_y=c->ry;c->speed_sample_time=c->now;
 }
 return 0;
}
static int chase_pulse_command(struct RoboAI *ai,double left,double right,int ms,int direct_duty)
{
 if(ai->st.chase.match_mode && left+right<0.)
  return match_start_field_sweep(ai);
 return chase_send_pulse(ai,left,right,ms,direct_duty);
}

static int chase_pulse(struct RoboAI *ai,double left,double right,int ms)
{
 return chase_pulse_command(ai,left,right,ms,ai->st.state==206 || ai->st.state==MATCH_PLACED_KICKOFF);
}

static const double MATCH_PASS_EXTRA_CM=2.;
static double match_pass_spacing(const struct ChaseData *c)
{
 return CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM+MATCH_PASS_EXTRA_CM;
}

static int chase_forward_clear(struct RoboAI *ai,int ms,int avoid_ball)
{
 struct ChaseData *c=&ai->st.chase;
 const double sign=(ai->st.state==203 || (c->match_mode && ai->st.state==210)) &&
                   c->route_reverse ? -1.0:1.0;
 const double d=sign*(CHASE_MAX_SPEED_CM_S*ms/1000.0+CHASE_STOP_MARGIN_CM);
 const double tx=c->rx+d*c->hx,ty=c->ry+d*c->hy;
 if(c->match_mode && c->opponent){
  /* A crossing opponent may enter the lease before the next camera frame.
   * In its translating frame the two moving centers form one relative segment. */
  const double t=fmin(.3,ms/1000.0+fmax(0.,c->now-c->match_opp_seen));
  if(chase_segment_distance(c->rx,c->ry,tx-t*c->match_opp_vx,ty-t*c->match_opp_vy,c->ox,c->oy)
     <(ai->st.state==206?match_pass_spacing(c):CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM))return 0;
 }
 /* On the final match run the end board has an opening. Check both posts
  * over the whole forward segment, including the braking allowance. */
 if(c->match_mode && ai->st.state==206 && c->match_contact && !avoid_ball &&
    c->goal_dir*c->hx>0. && chase_inside(c->rx,c->ry) && !chase_inside(tx,ty)){
  const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
  const double low=(FIELD_WIDTH_CM-CHASE_GOAL_WIDTH_CM)*.5,high=low+CHASE_GOAL_WIDTH_CM;
  const double r=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
  if((gx-tx)*c->goal_dir>=0. && c->ry>=low && c->ry<=high && ty>=low && ty<=high &&
     chase_segment_distance(c->rx,c->ry,tx,ty,gx,low)>=r &&
     chase_segment_distance(c->rx,c->ry,tx,ty,gx,high)>=r &&
     (!c->opponent || chase_segment_distance(c->rx,c->ry,tx,ty,c->ox,c->oy)>=
                        CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM))return 1;
 }
 return chase_clear(ai,c->rx,c->ry,tx,ty,avoid_ball);
}
/* A short lease often fits an off-centre lane where the full watchdog
 * duration would cross a wall. Always keep the physical braking allowance. */
static int chase_lease(struct RoboAI *ai,int requested_ms,int avoid_ball)
{
 int lo=0,hi=requested_ms;
 while(lo<hi){
  const int mid=lo+(hi-lo+1)/2;
  if(chase_forward_clear(ai,mid,avoid_ball))lo=mid;
  else hi=mid-1;
 }
 return lo;
}
/* Route around the ball using a small visibility graph and Dijkstra.
 * The ball exclusion disk is inflated by the robot radius and clearance.
 * A rectangular field is convex: in-field segment endpoints imply the whole
 * centre segment is in-field. Opponent disks are checked on every segment.
 */
static int chase_route(struct RoboAI *ai,double tx,double ty,double *xs,double *ys,
                       int *count)
{
 enum { RING_END=18, ESCAPE=18, OPP_RING=19, MAX_N=35 };
 double x[MAX_N],y[MAX_N],dist[MAX_N];int used[MAX_N],prev[MAX_N],path[MAX_N];
 struct ChaseData *c=&ai->st.chase;
 const int N=c->match_mode && c->opponent ? MAX_N:OPP_RING;
 const double nominal=CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM;
 /* Leave steering room on a rear approach; the guard uses the shortest legal path. */
 const double reserve=c->match_mode && ai->st.state!=210 ?
     penalty_clip(hypot(tx-c->bx,ty-c->by)-nominal-.5,0.,6.) : 0.;
 const double radius=(nominal+reserve)/cos(3.141592653589793/16.0)+2.*TARGET_ARRIVAL_CM;
 x[0]=c->rx;y[0]=c->ry;x[1]=tx;y[1]=ty;
 for(int i=2;i<RING_END;i++){double a=2*3.141592653589793*(i-2)/16.;x[i]=c->bx+radius*cos(a);y[i]=c->by+radius*sin(a);}
 if(N>OPP_RING){
  const double clearance=CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM;
  const double ring=clearance/cos(3.141592653589793/16.)+2.*TARGET_ARRIVAL_CM;
  for(int i=OPP_RING;i<N;i++){
   const double angle=2.*3.141592653589793*(i-OPP_RING)/16.;
   x[i]=c->ox+ring*cos(angle);y[i]=c->oy+ring*sin(angle);
  }
 }
 /* After a kick the bar can be next to the ball. Back out, or drive out,
  * on the current axis before turning the body inside the exclusion disk. */
 const double ball_dx=c->rx-c->bx,ball_dy=c->ry-c->by;
 const double disk=nominal+reserve;
 const int need_escape=hypot(ball_dx,ball_dy)<disk;
 const double projection=ball_dx*c->hx+ball_dy*c->hy;
 const double exit_radius=disk+TARGET_ARRIVAL_CM+CHASE_CLEARANCE_CM;
 const double exit_distance=-fabs(projection)+sqrt(fmax(0,projection*projection+
     exit_radius*exit_radius-ball_dx*ball_dx-ball_dy*ball_dy));
 const int direction=projection<0?-1:1;
 x[ESCAPE]=c->rx+direction*exit_distance*c->hx;
 y[ESCAPE]=c->ry+direction*exit_distance*c->hy;
 for(int i=0;i<N;i++){dist[i]=1e30;used[i]=0;prev[i]=-1;}dist[0]=0;
 for(int step=0;step<N;step++){
  int u=-1;for(int i=0;i<N;i++)if(!used[i]&&(u<0||dist[i]<dist[u]))u=i;
  if(u<0||dist[u]>=1e29)break;
  used[u]=1;if(u==1)break;
  for(int v=1;v<N;v++)if(!used[v] && (need_escape || v!=ESCAPE) &&
    (!need_escape || u!=0 || v==ESCAPE) && chase_clear(ai,x[u],y[u],x[v],y[v],1)){
   if(c->match_mode && ai->st.state==214 &&
      !match_collect_margin(ai,x[u],y[u],x[v],y[v]))continue;
   if(reserve>0. && !(u==0 && need_escape && v==ESCAPE) &&
      chase_segment_distance(x[u],y[u],x[v],y[v],c->bx,c->by)<disk)continue;
   double nd=dist[u]+hypot(x[u]-x[v],y[u]-y[v]);
   if(nd<dist[v]){dist[v]=nd;prev[v]=u;}
  }
 }
 if(dist[1]>=1e29)return 0;
 int n=0,u=1;
 while(u!=0 && u>=0 && n<N){path[n++]=u;u=prev[u];}
 if(u!=0||n>CHASE_ROUTE_MAX)return 0;
 for(int i=0;i<n;i++){xs[i]=x[path[n-1-i]];ys[i]=y[path[n-1-i]];}
 *count=n;return 1;
}
/* A staging point can be slightly off the ray: 204/205 finish the
 * alignment using the observed bar and ball before enabling full power. */
static int chase_goal_route(struct RoboAI *ai,double ux,double uy,double max_adjustment)
{
 struct ChaseData *c=&ai->st.chase;
 const double contact=c->marker_to_bar+BALL_RADIUS_CM;
 const double cx=c->bx-contact*ux,cy=c->by-contact*uy;
 const double margin=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
 const double shortest=fmax(contact+3., CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM+.3);
 for(double runup=contact+WHEEL_RUNUP_GAP_CM+3.;runup>=shortest;runup-=1.){
  const double rear_x=c->bx-runup*ux,rear_y=c->by-runup*uy;
  const double tx=penalty_clip(rear_x,margin,FIELD_LENGTH_CM-margin);
  const double ty=penalty_clip(rear_y,margin,FIELD_WIDTH_CM-margin);
  if(hypot(tx-rear_x,ty-rear_y)>max_adjustment)continue;
  double stroke=WHEEL_FOLLOW_CM;
  while(stroke>0. && !chase_clear(ai,tx,ty,cx+stroke*ux,cy+stroke*uy,0))
   stroke-=1.;
  if(stroke<=0. && !chase_clear(ai,tx,ty,cx,cy,0))continue;
  int n;
  if(!chase_route(ai,tx,ty,c->route_x,c->route_y,&n))continue;
  c->kick_x=ux;c->kick_y=uy;c->stroke_limit=stroke;c->route_count=n;
  return 1;
 }
 return 0;
}
int plan_chase_kick(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(!c->goal_dir)return 0;
 const double goal_x=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double dx=goal_x-c->bx,dy=FIELD_WIDTH_CM*.5-c->by;
 const double length=hypot(dx,dy);
 if(length<1e-6 || c->goal_dir*dx<=0.)return 0;
 const double ux=dx/length,uy=dy/length;
 const double bx=c->bx-c->rx,by=c->by-c->ry;
 const double fore=bx*ux+by*uy,side=ux*by-uy*bx;
 const double contact=c->marker_to_bar+BALL_RADIUS_CM;
 const double endx=c->bx-contact*ux,endy=c->by-contact*uy;
 const int direct=!c->force_rear && fore>0. && fabs(side)<=3.0 &&
                  chase_clear(ai,c->rx,c->ry,endx,endy,0);
 if(direct){
  c->kick_x=ux;c->kick_y=uy;c->stroke_limit=WHEEL_FOLLOW_CM;
  c->route_count=1;c->route_x[0]=endx-WHEEL_RUNUP_GAP_CM*ux;
  c->route_y[0]=endy-WHEEL_RUNUP_GAP_CM*uy;
 }else if(!chase_goal_route(ai,ux,uy,0.) && !chase_goal_route(ai,ux,uy,3.25)){
  // Use another point inside the same opening if a central shot cannot
  // fit. Leave one ball radius and a further margin inside the posts.
  const double inset_y=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-3.;
  const double offset=copysign(inset_y,c->by-.5*FIELD_WIDTH_CM);
  const double aims[]={.5*offset,offset,-.5*offset,-offset};
  int found=0;
  for(int i=0;i<4 && !found;i++){
   const double ray_y=dy+aims[i],distance=hypot(dx,ray_y);
   found=chase_goal_route(ai,dx/distance,ray_y/distance,3.25);
  }
  if(!found && (fabs(dx)>20. || fabs(dy)+BALL_RADIUS_CM+1.>.5*CHASE_GOAL_WIDTH_CM ||
               !chase_goal_route(ai,c->goal_dir,0.,3.25)))return 0;
 }
 c->planned_bx=c->bx;c->planned_by=c->by;c->route_index=0;c->plan_started=c->now;
 if(!direct && !c->shot_taken)
  fprintf(stderr,"%s: rear setup (%.1f, %.1f) cm for ball (%.1f, %.1f) cm.\n",c->match_mode?"Match 1":"Chase 201",
          c->route_x[c->route_count-1],c->route_y[c->route_count-1],c->bx,c->by);
 ai->DPhead=clearDP(ai->DPhead);
 for(int i=0;i<c->route_count;i++)ai->DPhead=addCross(ai->DPhead,
  (int)(1+c->route_x[i]*(sx-2.0)/FIELD_LENGTH_CM),(int)(1+c->route_y[i]*(sy-2.0)/FIELD_WIDTH_CM),8,255,255,255);
 return direct?2:1;
}
static int chase_turn(struct RoboAI *ai,double error,double tolerance)
{
 struct ChaseData *c=&ai->st.chase;
 if(fabs(error)<=tolerance)return 1;
 // If successive fine pulses leave the roof stationary, use the same
 // starting torque that gets the geared wheels turning in penalty aiming.
 if(!c->pulse_active || fabs(c->heading_step)>=1.)c->frames=0;
 else if(c->frames<2)++c->frames;
 const double floor_power=c->frames>=2?36.:CHASE_TURN_MIN_POWER;
 const int magnitude=(int)lround(penalty_clip(CHASE_TURN_MIN_POWER+0.45*(fabs(error)-tolerance),
                                            floor_power,CHASE_TURN_MAX_POWER));
 const int p=error>0?magnitude:-magnitude;
 const int ms=fabs(error)>32 ? 170: (fabs(error)>15 ? 90:55);
 return chase_pulse(ai,p,-p,ms);
}

static int chase_waypoint_ready(struct RoboAI *ai,double distance)
{
 struct ChaseData *c=&ai->st.chase;
 if(distance>TARGET_ARRIVAL_CM)return 0;
 const int next=c->route_index+1;
 return next>=c->route_count || chase_clear(ai,c->rx,c->ry,c->route_x[next],c->route_y[next],1);
}
/* The tracked roof center can be behind the axle. A pivot then swings
 * that center away from the waypoint. Aim the axle where it belongs after
 * the final turn, using the offset observed during the preceding pivots. */
static void chase_waypoint_direction(struct RoboAI *ai,double *dx,double *dy)
{
 const struct ChaseData *c=&ai->st.chase;
 *dx=c->route_x[c->route_index]-c->rx;*dy=c->route_y[c->route_index]-c->ry;
 if(c->route_index+1==c->route_count){
  const double sx=c->pivot_offset*(c->hx-c->kick_x),sy=c->pivot_offset*(c->hy-c->kick_y);
  if(!c->match_mode || chase_clear(ai,c->rx,c->ry,c->rx+*dx+sx,c->ry+*dy+sy,1)){
   *dx+=sx;*dy+=sy;
  }
 }
}
int turn_to_waypoint(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 double dx,dy;chase_waypoint_direction(ai,&dx,&dy);
 if(chase_waypoint_ready(ai,hypot(dx,dy)))return 1;
 /* Back straight out after a kick; also save a large turn on other legs. */
 c->route_reverse=fabs(chase_angle(c->hx,c->hy,dx,dy))>115.0;
 const int sign=c->route_reverse?-1:1;
 double tolerance=6.;
 if(c->match_mode){
  /* A six-degree error on a tangent can turn a valid planned leg into
   * a forbidden motor lease. Finish the turn before switching to drive. */
  const double lead=sign*(CHASE_STOP_MARGIN_CM+CHASE_MAX_SPEED_CM_S*.05);
  if(!chase_clear(ai,c->rx,c->ry,c->rx+lead*c->hx,c->ry+lead*c->hy,1))tolerance=1.;
 }
 return chase_turn(ai,chase_angle(sign*c->hx,sign*c->hy,dx,dy),tolerance);
}

int drive_to_waypoint(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 double dx,dy;chase_waypoint_direction(ai,&dx,&dy);
 const double distance=hypot(dx,dy);
 if(chase_waypoint_ready(ai,distance)){
  if(c->route_index+1<c->route_count){c->route_index++;return 2;}
  c->force_rear=0;return 1;
 }
 c->frames=0;
 const int sign=c->route_reverse?-1:1;
 const double error=chase_angle(sign*c->hx,sign*c->hy,dx,dy);
 if(fabs(error)>20.0)return 2;
 const double speed=CHASE_ROUTE_MIN_POWER+(CHASE_ROUTE_MAX_POWER-CHASE_ROUTE_MIN_POWER)*
                    fmin(1,(distance-TARGET_ARRIVAL_CM)/17.0);
 const int requested=(int)fmin(CHASE_ROUTE_LEASE_MS,1000*distance/CHASE_MAX_SPEED_CM_S);
 const int ms=chase_lease(ai,requested,1);
 if(ms<1)return -2;
 /* Drive straight within each validated chord; realign on the next image
  * if required. Use the chassis trim also used for straight penalty runs. */
 const double trim=penalty_clip(error,-10.,10.);
 return chase_pulse(ai,sign*speed+trim,sign*speed-trim,ms);
}

/* Point the bar along the shot line. Only bias it toward the ball enough
 * to put the ball on the bar when staging left a small lateral error. */
static double chase_shot_error(const struct ChaseData *c)
{
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->kick_x+dy*c->kick_y;
 const double line=c->kick_x*dy-c->kick_y*dx;
 const double yaw=chase_angle(c->hx,c->hy,c->kick_x,c->kick_y);
 return remainder(yaw+atan2(line,penalty_clip(fore,10.,32.))/WHEEL_RAD,360.);
}

int align_to_ball(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double error=chase_shot_error(c);
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double gap=dx*c->hx+dy*c->hy-c->marker_to_bar-BALL_RADIUS_CM;
 const double tolerance=gap<=WHEEL_RUNUP_GAP_CM+.5 && fabs(c->hx*dy-c->hy*dx)>2.5?2.5:4.;
 const int result=chase_turn(ai,error,tolerance);
 if(result==-2)c->force_rear=1;
 return result;
}

static int match_ball_lane(const struct ChaseData *c,double ux,double uy,double distance);

int approach_for_kick(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double side=c->hx*dy-c->hy*dx,along=c->hx*dx+c->hy*dy;
 const double line=c->kick_x*dy-c->kick_y*dx;
 const double yaw=chase_angle(c->hx,c->hy,c->kick_x,c->kick_y);
 const double gap=along-c->marker_to_bar-BALL_RADIUS_CM;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double to_goal=c->goal_dir*c->hx>.1?(gx-c->bx)/c->hx:-1.;
 const int faces_opening=to_goal>0. && fabs(c->by+to_goal*c->hy-.5*FIELD_WIDTH_CM)
                           <=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-1.;
 int aimed=fabs(yaw)<=5. || (fabs(yaw)<=10. && faces_opening);
 int centered=fabs(line)<=3.5 || faces_opening;
 if(c->match_mode){
  const double length=c->match_clearance?c->match_outlet_distance:to_goal;
  aimed=fabs(yaw)<=(c->match_clearance?5.:6.) && (c->match_clearance || faces_opening) &&
        match_ball_lane(c,c->hx,c->hy,length);
  centered=fabs(line)<=3.5;
 }
 if(dx*c->kick_x+dy*c->kick_y<=0.){c->force_rear=1;return -2;}
 if(gap<=WHEEL_RUNUP_GAP_CM+.5 && aimed && centered &&
    fabs(side)<=2.5 && fabs(c->heading_step)<=2.5)return 1;
 const double error=chase_shot_error(c);
 if(fabs(error)>7. || (gap<=WHEEL_RUNUP_GAP_CM+.5 && fabs(side)>2.5 && fabs(error)>2.5))
  return 2;
 if(gap<3. && (fabs(side)>2.5 || !aimed || (c->match_mode && !centered))){c->force_rear=1;return -2;}
 const double steer=penalty_clip(1.6*(error-.5*c->heading_step),-12.,12.);
 const int ms=chase_lease(ai,WHEEL_STRIKE_LEASE_MS,0);
 if(!ms)return -2;
 return chase_pulse(ai,WHEEL_SETUP_POWER+steer,WHEEL_SETUP_POWER-steer,ms);
}

static int chase_stroke_end(struct ChaseData *c,const char *reason)
{
 if(!c->kick_started)return -2;
 fprintf(stderr,"%s: %s after %.2f s; ball moved %.1f cm.\n",c->match_mode?"Match 6":"Chase 206",reason,
         c->now-c->kick_started_at,hypot(c->bx-c->kick_bx,c->by-c->kick_by));
 return 1;
}

#define MATCH_GOAL_STANDOFF_CM 20.0
#define MATCH_FORK_HALF_WINDOW_CM ((CHASE_TIP_SPAN_CM-BALL_RADIUS_CM)/2.)

/* Begin final aim while there is room to bend with both wheels forward. */
#define MATCH_INWARD_TURN_GAIN 1.20
#define MATCH_FINISH_DEPTH_CM 48.0
#define MATCH_FINISH_BAND_CM 2.5

/* Distance from the roof marker to the nearest point between the goalposts,
 * with both positions measured in calibrated floor coordinates. */
static double match_goal_range(const struct ChaseData *c)
{
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double outside=fmax(0.,fabs(c->ry-.5*FIELD_WIDTH_CM)-.5*CHASE_GOAL_WIDTH_CM);
 return hypot(gx-c->rx,outside);
}

/* Project travel of the ball, including its actual offset on the fork,
 * to the goal plane. Leave room for the whole ball between the posts. */
static const double MATCH_ATTACK_MOUTH_CM=fmax(CHASE_GOAL_WIDTH_CM,FIELD_WIDTH_CM/3.);
static int match_goal_ray(const struct ChaseData *c,double hx,double hy,double target_y,
                          double mouth_width=CHASE_GOAL_WIDTH_CM)
{
 if(c->goal_dir*hx<=.05)return 0;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double travel=(gx-c->bx)/hx;
 if(travel<=0.)return 0;
 const double y=c->by+travel*hy;
 return fabs(y-.5*FIELD_WIDTH_CM)<=.5*mouth_width-BALL_RADIUS_CM-1. &&
        fabs(y-target_y)<=8. && match_ball_lane(c,hx,hy,travel);
}

/* Keep the goal line chosen at possession, including while the ball stays
 * against the bar. The stopping distance is measured from the robot. */
static int match_carry_screened(const struct ChaseData *c,double gy,double extra);

static void match_retry_or_hold(RoboAI *ai);
static void match_brake(struct RoboAI *ai);

/* Measure "behind" along the attack, even while the fork is turning.
 * The near edge of the opponent must stay behind the marker for a frame
 * and its motion lead. The swept arc still checks both robot footprints. */
static int match_defender_trailing(const struct ChaseData *c)
{
 if(!c->opponent)return 0;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double dx=gx-c->bx,dy=.5*FIELD_WIDTH_CM-c->by,len=hypot(dx,dy);
 if(dx*c->goal_dir<=0. || len<1.)return 0;
 const double along=((c->ox-c->rx)*dx+(c->oy-c->ry)*dy)/len;
 const double closing=(c->match_opp_vx*dx+c->match_opp_vy*dy)/len;
 return along+.25*fmax(0.,closing)<-opponent_radius(c);
}

static int match_closing_on_fork(const struct ChaseData *c);

/* A ball can overlap a fork tip even with its center outside the tip.
 * Project from the ball itself, both now and after one observed heading step. */
#define MATCH_OPEN_RUN_HALF_CM (CHASE_WALL_TIP_HALF_CM+.5*BALL_RADIUS_CM)
static int match_open_goal_run(const struct ChaseData *c,double *crossing)
{
 if(!c->heading_confirmed || c->match_ball_seen_at!=c->now || c->goal_dir*c->hx<=.05)return 0;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double forward=dx*c->hx+dy*c->hy;
 const double gap=forward-c->marker_to_bar-BALL_RADIUS_CM;
 if(forward<=0. || gap< -2.*BALL_RADIUS_CM || gap>12. ||
    fabs(c->hx*dy-c->hy*dx)>MATCH_OPEN_RUN_HALF_CM)return 0;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double hit=c->by+(gx-c->bx)*c->hy/c->hx;
 if(!match_goal_ray(c,c->hx,c->hy,hit,MATCH_ATTACK_MOUTH_CM) || match_carry_screened(c,hit,0.) ||
    match_closing_on_fork(c))return 0;
 const double step=c->heading_step*WHEEL_RAD;
 const double hx=c->hx*cos(step)-c->hy*sin(step),hy=c->hy*cos(step)+c->hx*sin(step);
 if(!match_goal_ray(c,hx,hy,hit,MATCH_ATTACK_MOUTH_CM))return 0;
 if(crossing)*crossing=hit;
 return 1;
}

static int match_strike(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const int first=!c->kick_started;
 const int visible=c->match_ball_seen_at==c->now;
 if(first){
  if(!visible)return -2;
  const double tx=c->planned_bx+c->match_outlet_distance*c->kick_x;
  const double ty=c->planned_by+c->match_outlet_distance*c->kick_y;
  const double d=hypot(tx-c->bx,ty-c->by);
  if(!isfinite(d) || d<1. || (tx-c->bx)*c->goal_dir<=0.)return -2;
  c->match_line_bx=c->bx;c->match_line_by=c->by;
  c->kick_x=(tx-c->bx)/d;c->kick_y=(ty-c->by)/d;c->match_outlet_distance=d;
  c->kick_bx=c->bx;c->kick_by=c->by;c->kick_started_at=c->now;
  c->match_contact=0;c->match_last_progress=c->now;
  c->match_progress_x=c->rx;c->match_progress_y=c->ry;
 }
 const double projection=c->hx*c->kick_x+c->hy*c->kick_y;
 const double reach=c->marker_to_bar*projection+BALL_RADIUS_CM;
 double contact_gap=(c->kick_bx-c->rx)*c->kick_x+(c->kick_by-c->ry)*c->kick_y-reach;
 if(!isfinite(contact_gap) || projection<=0.)return chase_stroke_end(c,"lost strike direction");
 if(!c->match_contact && visible && contact_gap>4.){
  /* A loose ball rolling down our lane changes the interception point.
   * Track it until it enters the contact window, then hold that plane
   * fixed so its subsequent motion can confirm the kick. */
  const double bx=c->bx-c->rx,by=c->by-c->ry;
  c->kick_bx=c->bx;c->kick_by=c->by;
  contact_gap=bx*c->kick_x+by*c->kick_y-reach;
 }
 const double advance=(c->bx-c->kick_bx)*c->kick_x+(c->by-c->kick_by)*c->kick_y;
 if(!c->match_contact){
  if(contact_gap<=.8 || (contact_gap<=4. && visible && advance>=2.5)){
   c->match_contact=1;
   fprintf(stderr,"Match 6: contact plane reached; goal mouth %.1f cm away, target %.0f cm.\n",match_goal_range(c),MATCH_GOAL_STANDOFF_CM);
  }
 }
 double run_y=0.;
 const int open_run=visible && !c->match_clearance && match_open_goal_run(c,&run_y);
 const double range=match_goal_range(c);
 /* Inside the usual shooting distance, continue a visible, aligned ball
  * on short leases. The score detector owns the goal hold. */
 if(range<=MATCH_GOAL_STANDOFF_CM && visible && !open_run){
  const double dx=c->bx-c->rx,dy=c->by-c->ry;
  if(dx*c->hx+dy*c->hy<=0. || fabs(dx*c->hy-dy*c->hx)>MATCH_FORK_HALF_WINDOW_CM)
   return 1;
 }
 if(!first && c->match_contact && -contact_gap>6.){
  if(!visible)return chase_stroke_end(c,"ball hidden beyond initial contact");
  const double bx=c->bx-c->rx,by=c->by-c->ry;
  const double side=fabs(c->hx*by-c->hy*bx);
  if(c->match_clearance && -contact_gap>=10.)return chase_stroke_end(c,"clearance released; chasing ball");
  /* Let the forward run catch a ball that slipped in the turn. Reacquire
   * once the bar has passed it and it is genuinely beyond the guides. */
  const double fore=bx*c->hx+by*c->hy;
  if(fore<0. || (fore<c->marker_to_bar-BALL_RADIUS_CM && side>.5*CHASE_TIP_SPAN_CM+BALL_RADIUS_CM))
   return chase_stroke_end(c,"ball passed outside guides; chasing again");
 }
 if(hypot(c->rx-c->match_progress_x,c->ry-c->match_progress_y)>1.5){
  c->match_progress_x=c->rx;c->match_progress_y=c->ry;c->match_last_progress=c->now;
 }else if(c->now-c->match_last_progress>.8)return chase_stroke_end(c,"forward movement blocked");
 int lease=WHEEL_STRIKE_LEASE_MS;
 if(range<MATCH_GOAL_STANDOFF_CM+13.){
  /* A short renewable command limits overshoot between camera updates. */
  lease=(int)penalty_clip(1000.*(range-MATCH_GOAL_STANDOFF_CM)/45.,110.,WHEEL_STRIKE_LEASE_MS);
 }
 int ms=chase_lease(ai,lease,0);
 /* Intercept the fixed line ahead of the driven axle. Close to the ball the
  * look-ahead ends at the ball; after release it advances along the line. */
 const double axle=c->pivot_weight>.01?penalty_clip(-c->pivot_offset,0.,12.):
                       .75*fmax(0.,c->marker_to_bar-PENALTY_BAR_REACH_CM);
 const double lateral=c->kick_x*(c->ry+axle*c->hy-c->match_line_by)-
                      c->kick_y*(c->rx+axle*c->hx-c->match_line_bx);
 const double yaw=chase_angle(c->hx,c->hy,c->kick_x,c->kick_y);
 const double lookahead=c->match_contact?penalty_clip(.55*range,24.,42.):penalty_clip(contact_gap+reach-axle,15.,32.);
 const double error=yaw-atan2(lateral,lookahead)/WHEEL_RAD;
 double steer=0.;
 /* The possession turn already authorized the release. Replace its motor
  * command immediately with equal full duty; trim only on a later frame. */
 const double bx=c->bx-c->rx,by=c->by-c->ry;
 const double fore=c->hx*bx+c->hy*by,side=c->hx*by-c->hy*bx;
 const double goal_y=open_run?run_y:c->match_line_by+c->match_outlet_distance*c->kick_y;
 const double goal_dx=(c->goal_dir>0?FIELD_LENGTH_CM:0.)-c->bx;
 const double depth=c->goal_dir*goal_dx;
 const int finishing=visible && !c->match_clearance && depth>0. &&
                     depth<=MATCH_FINISH_DEPTH_CM && c->goal_dir*c->hx>.1 &&
                     fore>0. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM &&
                     fabs(fore-c->marker_to_bar-BALL_RADIUS_CM)<=8.;
 const int straight=visible && fore>0. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM &&
                    fabs(c->heading_step)<=3. && match_goal_ray(c,c->hx,c->hy,goal_y);
 if(!first && !open_run && !straight && fabs(error)>1.6 && (fabs(yaw)>2. || fabs(lateral)>1.)){
  const double command=(c->match_contact?1.65:1.2)*error-.8*penalty_clip(c->heading_step,-6.,6.);
  /* Leave small trims on the normal eight-point budget. When the axle
   * is departing the line, allow enough wheel difference to recover. */
  const double limit=8.+penalty_clip(.65*(fabs(error)-8.),0.,12.);
  steer=penalty_clip(command,-limit,limit);
 }
 /* While the ball is still at the bar, correct its projected crossing
  * directly. An offset ball and an on-line axle can need different trims. */
 if(!first && !open_run && finishing){
  const double miss=c->by+goal_dx*c->hy/c->hx-goal_y;
  if(fabs(miss)>MATCH_FINISH_BAND_CM){
   const double aim=chase_angle(c->hx,c->hy,goal_dx,goal_y-c->by);
   const double closing=penalty_clip(copysign(1.,aim)*c->heading_step,0.,fabs(aim));
   const int correction=(int)lround(copysign(fmin(19.,2.*(fabs(aim)-.65*closing)),aim));
   const double l=100.+fmin(0.,correction),r=100.-fmax(0.,correction);
   if(match_dribble_arc(ai,l,r,ms>0?ms:95))steer=correction;
  }
 }
 const int left=100+(int)lround(fmin(steer,0.)),right=100-(int)lround(fmax(steer,0.));
 /* A passed defender inside the conservative center-distance margin can
  * reject every straight lease even when this command opens clearance.
  * Test the actual short arc, including an additional stopping margin. */
 if(!ms && (open_run || (match_defender_trailing(c) && visible && fore>0. &&
    fabs(side)<=MATCH_FORK_HALF_WINDOW_CM && match_goal_ray(c,c->hx,c->hy,goal_y)))){
  const int pulse=95;
  const int margin=(int)ceil(1000.*CHASE_STOP_MARGIN_CM/(.01*fmin(left,right)*CHASE_MAX_SPEED_CM_S));
  if(match_dribble_arc(ai,left,right,pulse+margin))ms=pulse;
 }
 if(!ms)return chase_stroke_end(c,"strike lane blocked");
 if(open_run){
  while(ms>0 && !match_dribble_arc(ai,left,right,ms))ms-=25;
  if(ms<=0)return chase_stroke_end(c,"no forward clearance at goal");
 }
 if(c->opponent && (match_carry_screened(c,goal_y,0.) || !match_dribble_arc(ai,left,right,ms))){
  fprintf(stderr,"Match 6: defender within pass clearance; holding shot.\n");
  ai->st.state=215;c->kick_started=c->match_contact=0;c->entered=c->now;
  match_retry_or_hold(ai);
  return ai->st.state==290?-1:0;
 }
 const int result=chase_pulse(ai,left,right,ms);
 if(result==0 && (first || (left!=right && c->last_speed_report==c->now))){
  const int b=robot_wheel_power((int)lround(c->match_drive_mean+.5*c->match_drive_diff));
  const int motor_c=robot_wheel_power((int)lround(c->match_drive_mean-.5*c->match_drive_diff));
  if(first){
   fprintf(stderr,"Match 6: wheel strike B=%+d C=%+d, bar gap %.1f cm; carry to %.0f cm from goal mouth.\n",
           b,motor_c,contact_gap,MATCH_GOAL_STANDOFF_CM);
   c->kick_started=1;
  }else fprintf(stderr,"Match 6 line: axle offset %+.1f cm, heading error %+.1f deg, B=%+d C=%+d.\n",
                lateral,yaw,b,motor_c);
 }
 if(result==0 && first)chase_record_shot(c);
 return result;
}

int execute_safe_push(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->match_mode)return match_strike(ai);
 const int first=!c->kick_started;
 if(first){
  c->kick_bx=c->bx;c->kick_by=c->by;c->kick_started_at=c->now;
 }
 const double dx=c->kick_bx-c->rx,dy=c->kick_by-c->ry;
 const double alignment=c->hx*c->kick_x+c->hy*c->kick_y;
 const double gap=dx*c->kick_x+dy*c->kick_y-c->marker_to_bar*alignment-BALL_RADIUS_CM;
 const double side=c->hx*dy-c->hy*dx;
 if(!isfinite(gap) || alignment<=0. ||
    (gap>0. && (fabs(side)>5. || fabs(chase_angle(c->hx,c->hy,c->kick_x,c->kick_y))>15.)))
  return chase_stroke_end(c,"left the kick line");
 if(gap>6. && hypot(c->bx-c->kick_bx,c->by-c->kick_by)>CHASE_REPLAN_CM)
  return chase_stroke_end(c,"ball moved away during the approach");
 if(gap<=-c->stroke_limit)return chase_stroke_end(c,"follow-through reached");
 if(c->now-c->kick_started_at>=CHASE_RUN_TIMEOUT_SEC)
  return chase_stroke_end(c,"drive time elapsed");
 /* Freeze the shot line and contact plane at launch. The bar can hide or
  * push the ball after contact, while the roof still measures progress. */
 const int ms=chase_lease(ai,WHEEL_STRIKE_LEASE_MS,0);
 if(ms<1)return chase_stroke_end(c,"end of clear drive lane");
 if(!c->kick_started){
  fprintf(stderr,"%s: wheel strike B=-100 C=-100, bar gap %.1f cm, ball axis %+.1f cm, follow-through %.1f cm.\n",c->match_mode?"Match 6":"Chase 206",
          gap,side,c->stroke_limit);
  c->kick_started=1;
 }
 c->frames++;
 const int result=chase_pulse(ai,100.,100.,ms);
 if(result==0 && first)chase_record_shot(c);
 return result;
}
int observe_ball_motion(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->match_mode)return 1;
 if(c->now<c->cooldown_until)return 0;
 // Allow a few fresh observations before lining up the next shot.
 return ++c->frames>=CONFIRM_FRAMES;
}

/* Evaluate the ball's path separately from the robot's swept body: a keeper
 * can block a shot without ever entering the approach path of the shooter. */
static int match_ball_lane(const struct ChaseData *c,double ux,double uy,double distance)
{
 return !c->opponent || chase_segment_distance(c->bx,c->by,c->bx+distance*ux,c->by+distance*uy,
                   c->ox,c->oy)>=opponent_radius(c)+BALL_RADIUS_CM+CHASE_CLEARANCE_CM+MATCH_PASS_EXTRA_CM;
}


/* Aim for the nearest face of the ball. When that approach is screened by
 * a robot or a board, take the shortest legal route to another face.
 * No goal position is used to choose this approach. */
static int match_collect_detour(struct RoboAI *ai,double ux,double uy,double contact)
{
 struct ChaseData *c=&ai->st.chase;
 double best=INFINITY;
 c->route_count=c->route_index=0;
 for(int i=0;i<12;i++){
  const double a=((i+1)/2)*(i%2?1.:-1.)*30.*WHEEL_RAD;
  const double hx=cos(a)*ux-sin(a)*uy,hy=sin(a)*ux+cos(a)*uy;
  const double cx=c->bx-contact*hx,cy=c->by-contact*hy;
  const double tx=cx-5.*hx,ty=cy-5.*hy;
  if(!chase_inside(tx,ty) || !chase_clear(ai,tx,ty,cx,cy,0))continue;
  double xs[CHASE_ROUTE_MAX],ys[CHASE_ROUTE_MAX];
  int count=0;
  if(!chase_route(ai,tx,ty,xs,ys,&count))continue;
  double x=c->rx,y=c->ry,length=0.;
  for(int j=0;j<count;j++){
   length+=hypot(xs[j]-x,ys[j]-y);x=xs[j];y=ys[j];
  }
  if(length<best){
   best=length;c->route_count=count;
   memcpy(c->route_x,xs,count*sizeof(*xs));memcpy(c->route_y,ys,count*sizeof(*ys));
  }
 }
 c->planned_bx=c->bx;c->planned_by=c->by;
 return c->route_count>0;
}

static int match_forward_arc(struct RoboAI *ai,double yaw,double power);

/* Limit forward pickup duty using the measured marker-to-ball range.
 * Start easing off before the fork's 5 cm handoff. A receding ball
 * gets a small catch-up allowance without restoring sprint power. */
static double match_pickup_limit(const struct ChaseData *c,double range)
{
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=c->hx*dx+c->hy*dy,side=c->hx*dy-c->hy*dx;
 /* Within the fork's width, the bar can touch an off-center ball just
  * as early as a centered one. Use the normal distance to the bar. */
 const double approach=(fore>0. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM)?fore:range;
 const double gap=approach-c->marker_to_bar-BALL_RADIUS_CM;
 const double away=((c->bx-c->rx)*c->ball_vx+(c->by-c->ry)*c->ball_vy)/fmax(1.,range);
 const double duty=18.+2.85*fmax(0.,gap-6.)+penalty_clip(.5*away,0.,5.);
 return fmin(100.,1.80*duty);
}

/* Reduce hunting during fast pursuit. Taper the correction as the camera
 * sees the nose closing on the ball bearing; don't countersteer on yaw alone. */
static double match_ball_trim(const struct ChaseData *c,double bearing)
{
 const double error=fabs(bearing);
 if(error<=3.)return 0.;
 const double closing=fmax(0.,copysign(1.,bearing)*c->heading_step);
 const double desired=copysign(penalty_clip(1.35*(error-3.)-.60*closing,0.,44.),bearing);
 const double dt=c->now-c->match_drive_at;
 if(!c->pulse_active || c->brake_confirmed || dt<=0. || dt>.25 || c->match_drive_mean<60.)
  return desired;
 if(desired*c->match_drive_diff<0. && error<=12.)return 0.;
 const double step=100.*dt;
 /* Drop obsolete steering immediately, then build the new bend smoothly. */
 const double prior=desired*c->match_drive_diff>0.?fabs(c->match_drive_diff)/MATCH_TURN_GAIN:0.;
 return copysign(fmin(fabs(desired),prior+step),desired);
}

/* A visible ball reaches the front bar before any goal-based aiming begins.
 * Measure its surface gap along the signed nose and its position across the bar. */
static int match_collect_ball(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->match_ball_seen_at!=c->now || c->last_seen!=c->now)return -2;
 const double dx=c->bx-c->rx,dy=c->by-c->ry,range=hypot(dx,dy);
 if(range<.1)return -2;
 const double fore=c->hx*dx+c->hy*dy,side=c->hx*dy-c->hy*dx;
 const double contact=c->marker_to_bar+BALL_RADIUS_CM;
 const double gap=fore-contact;
 /* Switch to the possession turn when the ball surface enters the front
  * guides. The gap is measured along the nose from the calibrated bar. */
 const double fork_gap=5.;
 const double across=.5*(CHASE_CROSSBAR_WIDTH_CM+
       (CHASE_TIP_SPAN_CM-CHASE_CROSSBAR_WIDTH_CM)*penalty_clip(gap/fork_gap,0.,1.));
 // A centered ball can be carried as soon as it enters the guides.
 // A ball escaping ahead or through a wing still needs a collection step.
 const double dt=c->now-c->speed_sample_time;
 double vx=c->ball_vx,vy=c->ball_vy;
 if(c->speed_sample_time>0. && dt>=.04 && dt<=.30){
  vx-=(c->rx-c->speed_x)/dt;vy-=(c->ry-c->speed_y)/dt;
 }
 const double relative_forward=c->hx*vx+c->hy*vy;
 const double lateral_speed=-c->hy*vx+c->hx*vy;
 const bool guided=gap>fork_gap && gap<=7. && relative_forward<=12. &&
     fabs(side)+.10*fabs(lateral_speed)<=.5*CHASE_TIP_SPAN_CM-BALL_RADIUS_CM;
 if(fore>0. && gap>=-2.*BALL_RADIUS_CM &&
    (guided || (gap<=fork_gap && (fabs(side)<=across-.5*BALL_RADIUS_CM || match_open_goal_run(c))))){
  c->force_rear=c->match_acquiring=c->match_pivoting=c->route_count=0;
  fprintf(stderr,"Match 14: ball within fork; turning now, bar gap %+.1f cm, lateral %+.1f cm.\n",gap,side);
  return 1;
 }
 c->force_rear=0;
 const int starting=!c->match_acquiring;
 if(starting){
  c->match_acquiring=1;c->match_pivoting=0;
  c->route_count=c->route_index=0;
  fprintf(stderr,"Match 14: collecting ball; gap %.1f cm, ball bearing %+.1f deg.\n",
          gap,chase_angle(c->hx,c->hy,dx,dy));
 }
 const double ux=dx/range,uy=dy/range;
 const double cx=c->bx-contact*ux,cy=c->by-contact*uy;
 double tx=c->bx,ty=c->by;
 if(range>contact+3. && (!chase_clear(ai,c->rx,c->ry,cx,cy,0) ||
                         !match_collect_margin(ai,c->rx,c->ry,cx,cy))){
  if(!c->route_count || hypot(c->planned_bx-c->bx,c->planned_by-c->by)>CHASE_REPLAN_CM ||
     !chase_clear(ai,c->rx,c->ry,c->route_x[c->route_index],c->route_y[c->route_index],1)){
   if(!match_collect_detour(ai,ux,uy,contact))
    return match_forward_arc(ai,chase_angle(c->hx,c->hy,dx,dy),60.);
  }
  if(c->route_index+1<c->route_count &&
     hypot(c->rx-c->route_x[c->route_index],c->ry-c->route_y[c->route_index])<=TARGET_ARRIVAL_CM)
   ++c->route_index;
  tx=c->route_x[c->route_index];ty=c->route_y[c->route_index];
 }else c->route_count=0;
 const double axle=c->pivot_weight>.01?penalty_clip(-c->pivot_offset,0.,12.):
                    .75*fmax(0.,c->marker_to_bar-PENALTY_BAR_REACH_CM);
 const double ax=tx-c->rx,ay=ty-c->ry;
 /* Final detour waypoints refer to the marker, not the axle. */
 const double offset=c->route_count?0.:axle;
 const double bearing=chase_angle(c->hx,c->hy,ax-offset*c->hx,ay-offset*c->hy);
 const double command=bearing-.85*c->heading_step;
 /* With room ahead, steer into the ball during the run. Keep the tighter
  * pivot threshold for close catches and obstacle detours. */
 const int approach_arc=!c->route_count && gap>12.;
 const double pivot_angle=approach_arc?(c->match_pivoting?20.:38.):(c->match_pivoting?4.:13.);
 c->match_pivoting=fabs(bearing)>pivot_angle;
 if(c->match_pivoting){
  return match_forward_arc(ai,command,68.);
 }
 const double distance=c->route_count?hypot(ax,ay):gap;
 /* Brake while there is still room to collect the ball at low speed. */
 const double catchup=c->route_count?0.:penalty_clip(2.*(c->ball_vx*c->hx+c->ball_vy*c->hy),0.,20.);
 const double base=fmin(match_pickup_limit(c,range),
                        penalty_clip(24.+catchup+4.8*fmax(0.,distance-.5),24.,100.));
 const double limit=(approach_arc?.58:.42)*base;
 const double steer=approach_arc && base>=70.?match_ball_trim(c,bearing):
                    penalty_clip(2.5*command,-limit,limit);
 const int ms=chase_lease(ai,CHASE_ROUTE_LEASE_MS,c->route_count!=0);
 if(!ms)return match_forward_arc(ai,command,62.);
 return chase_pulse_command(ai,base+fmin(0.,steer),base-fmax(0.,steer),ms,approach_arc && base>=70.);
}

/* Evaluate targets only after the ball is at the front bar. Minimize the
 * remaining turn among visible, clear directions through the goal mouth. */
static int match_pick_release(struct RoboAI *ai,int keep_screened_goal)
{
 struct ChaseData *c=&ai->st.chase;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.,mid=.5*FIELD_WIDTH_CM;
 const double inset=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-2.;
 const double dx=gx-c->bx;
 if(!c->goal_dir || dx*c->goal_dir<=0. || c->match_ball_seen_at!=c->now)return 0;
 /* First try the point on the goal mouth nearest the current nose ray. */
 const double nose_y=c->goal_dir*c->hx>.02?
     penalty_clip(c->by+dx*c->hy/c->hx,mid-inset,mid+inset):mid;
 double best=INFINITY,target_y=mid;
 for(int i=-3;i<=2;i++){
  const double y=i==-3?nose_y:mid+.5*i*inset,dy=y-c->by,len=hypot(dx,dy);
  if(match_carry_screened(c,y,0.))continue;
  const double angle=fabs(chase_angle(c->hx,c->hy,dx,dy));
  /* Prefer a little extra space around a defender when that only costs
   * a few degrees. A grazing lane can disappear during a long carry turn. */
  /* A shot near a post has less room for the remaining steering at speed. */
  double cost=angle+1.45*fabs(chase_angle(dx,dy,dx,mid-c->by));
  if(c->opponent){
   const double clearance=chase_segment_distance(c->bx,c->by,gx,y,c->ox,c->oy)
                          -opponent_radius(c)-BALL_RADIUS_CM-CHASE_CLEARANCE_CM;
   cost+=2.2*fmax(0.,10.-clearance);
  }
  if(cost<best){best=cost;target_y=y;}
 }
 /* Under cover, turn toward goal first. Recheck the lanes before release. */
 if(!isfinite(best) && !keep_screened_goal)return 0;
 const double dy=target_y-c->by,len=hypot(dx,dy);
 c->planned_bx=c->bx;c->planned_by=c->by;
 c->kick_x=dx/len;c->kick_y=dy/len;c->match_outlet_distance=len;c->match_clearance=0;
 fprintf(stderr,"Match 15: possession; goal target (%.1f, %.1f) cm, %.1f deg to turn%s.\n",
         gx,target_y,fabs(chase_angle(c->hx,c->hy,dx,dy)),isfinite(best)?"":"; lane screened");
 return 1;
}

static void match_brake(struct RoboAI *ai);

/* Use a short forward lease near a side board. Where the enclosing body
 * circle cannot fit, check the oriented body and the fork at both ends
 * of this travel, including the braking allowance and the moving opponent. */
static int match_carry_lease(struct RoboAI *ai,int max_ms)
{
 const struct ChaseData *c=&ai->st.chase;
 const double axle=c->pivot_weight>.01?penalty_clip(-c->pivot_offset,0.,12.):
                    .75*fmax(0.,c->marker_to_bar-PENALTY_BAR_REACH_CM);
 const double reach=fmax(c->marker_to_bar-axle,CHASE_WALL_TIP_CM);
 const double back=CHASE_WALL_BODY_REAR_CM,half=fmax(CHASE_WALL_BODY_HALF_CM,CHASE_WALL_TIP_HALF_CM);
 const double px=c->rx+axle*c->hx,py=c->ry+axle*c->hy;
 for(int ms=max_ms;ms>=65;ms-=15){
  const double t=.001*ms,stride=CHASE_MAX_SPEED_CM_S*t+CHASE_STOP_MARGIN_CM;
  const double ex=c->rx+stride*c->hx,ey=c->ry+stride*c->hy;
  if(c->opponent && chase_segment_distance(c->rx,c->ry,ex-t*c->match_opp_vx,ey-t*c->match_opp_vy,
       c->ox,c->oy)<CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM)continue;
  if(chase_clear(ai,c->rx,c->ry,ex,ey,0))return ms;
  double margin=INFINITY;
  for(int end=0;end<=1;end++)for(int f=0;f<=1;f++)for(int r=-1;r<=1;r+=2){
   const double along=(f?reach:-back)+end*stride;
   margin=fmin(margin,penalty_edge_distance(px+along*c->hx-r*half*c->hy,
                                           py+along*c->hy+r*half*c->hx));
  }
  if(margin>=CHASE_WALL_WOOD_GAP_CM+CHASE_WALL_ROD_RADIUS_CM+1.)return ms;
 }
 return 0;
}

/* If a full-speed lease does not fit, test a short forward arc at the
 * requested wheel speeds. Sample the swept fork, body, and moving defender. */


/* Clearance of an oriented body box from both solid ends of the goal
 * board. The box can straddle the line while its back is still infield.
 * Each solid region extends outward from a post and behind the line. */
static double match_mouth_distance(const struct ChaseData *c);
static double match_post_clearance(int dir,double x,double y,double hx,double hy,
                                   double reach,double half,double mouth_width)
{
 const double rear=CHASE_WALL_BODY_REAR_CM,along=.5*(reach+rear);
 const double cx=x+.5*(reach-rear)*hx,cy=y+.5*(reach-rear)*hy;
 const double gx=dir>0?FIELD_LENGTH_CM:0.;
 const double axes[][2]={{-(double)dir,0.},{0.,1.},{0.,-1.},
                          {hx,hy},{-hx,-hy},{-hy,hx},{hy,-hx}};
 double room=INFINITY;
 for(int side=-1;side<=1;side+=2){
  const double post_y=.5*(FIELD_WIDTH_CM+side*mouth_width);
  double separation=-INFINITY;
  for(int i=0;i<7;i++){
   const double nx=axes[i][0],ny=axes[i][1];
   if(dir*nx>0. || side*ny>0.)continue;
   const double span=along*fabs(nx*hx+ny*hy)+half*fabs(-nx*hy+ny*hx);
   separation=fmax(separation,(cx-gx)*nx+(cy-post_y)*ny-span);
  }
  room=fmin(room,separation);
 }
 return room;
}

static double match_opponent_gap(const struct ChaseData *c,double x,double y,double hx,double hy,
                                 double ox,double oy,double reach,double half)
{
  const double fore=(ox-x)*hx+(oy-y)*hy,side=(oy-y)*hx-(ox-x)*hy;
  const double along_gap=fmax(-CHASE_WALL_BODY_REAR_CM-fore,fore-reach);
  const double side_gap=fabs(side)-half;
  return hypot(fmax(0.,along_gap),fmax(0.,side_gap))+
                   fmin(0.,fmax(along_gap,side_gap))-opponent_radius(c);
}

static double match_axle_offset(const struct ChaseData *c)
{
 return c->pivot_weight>.01?penalty_clip(-c->pivot_offset,0.,12.):
                   .75*fmax(0.,c->marker_to_bar-PENALTY_BAR_REACH_CM);
}

static int match_dribble_arc(struct RoboAI *ai,double left,double right,int ms,MatchArcMode mode,bool already_mixed)
{
 const struct ChaseData *c=&ai->st.chase;
 if(!already_mixed)match_wheel_command(ai,left,right);
 const double axle=match_axle_offset(c);
 const double px=c->rx+axle*c->hx,py=c->ry+axle*c->hy;
 const double turn=(left-right)*(.01*CHASE_MAX_SPEED_CM_S/18.);
 const double speed=(left+right)*.005*CHASE_MAX_SPEED_CM_S;
 const double half=fmax(CHASE_WALL_BODY_HALF_CM,CHASE_WALL_TIP_HALF_CM);
 const double reach=mode==MATCH_CORNER_ENTRY?fmax(CHASE_WALL_BODY_FRONT_CM,
       c->marker_to_bar-PENALTY_BAR_REACH_CM+CHASE_FRONT_EDGE_TO_TIPS_CM-axle):
       fmax(c->marker_to_bar-axle,CHASE_WALL_TIP_CM);
 const int passing=ai->st.state==206 || ai->st.state==MATCH_DRIBBLE_CW || ai->st.state==MATCH_DRIBBLE_CCW ||
                   (ai->st.state==MATCH_AIM_AFTER_PASS || ai->st.state==MATCH_CARRY_IN);
 const int avoid_opponent=c->opponent && mode!=MATCH_CONTACT_ARC && mode!=MATCH_CORNER_ENTRY;
 const double clearance=(mode==MATCH_TIGHT_PASS || mode==MATCH_CORNER_RELEASE)?1.:CHASE_CLEARANCE_CM+1.+(passing?MATCH_PASS_EXTRA_CM:0.);
 const double board_room=CHASE_WALL_WOOD_GAP_CM+CHASE_WALL_ROD_RADIUS_CM+
                         (ai->st.state==214 || ai->st.state==MATCH_EDGE_SWEEP?0.:1.);
 const int sweep_mouth=ai->st.state==MATCH_EDGE_SWEEP && match_mouth_distance(c)<=22.;
 const int enter_mouth=mode==MATCH_GOAL_SPRINT_ARC || ai->st.state==MATCH_CARRY_IN ||
       (ai->st.state==206 && !c->match_clearance && match_open_goal_run(c));
 const double duration=ms*.001,runout=.08;
 double previous_edge=0.,previous_gap=0.,previous_boards[4]={};
 for(int k=0;k<=4;k++){
  const double t=(duration+runout)*k*.25,a=turn*t;
  const double dx=fabs(turn)<.001?speed*t:speed*sin(a)/turn;
  const double dy=fabs(turn)<.001?0.:speed*(1.-cos(a))/turn;
  const double x=px+dx*c->hx-dy*c->hy,y=py+dx*c->hy+dy*c->hx;
  const double hx=c->hx*cos(a)-c->hy*sin(a),hy=c->hy*cos(a)+c->hx*sin(a);
  const double ox=c->ox+t*c->match_opp_vx,oy=c->oy+t*c->match_opp_vy;
  /* Distance from the opposing center to an oriented enclosing rectangle. */
  const double gap=match_opponent_gap(c,x,y,hx,hy,ox,oy,reach,half);
  const int finishing=sweep_mouth || (enter_mouth && hx*c->goal_dir>0.);
  double boards[4]={INFINITY,INFINITY,INFINITY,INFINITY};
  double edge=finishing?match_post_clearance(c->goal_dir,x,y,hx,hy,reach,half,
       mode==MATCH_GOAL_SPRINT_ARC?MATCH_ATTACK_MOUTH_CM:CHASE_GOAL_WIDTH_CM):INFINITY;
  for(int end=0;end<2;end++)for(int sign=-1;sign<=1;sign+=2){
   const double along=end?reach:-CHASE_WALL_BODY_REAR_CM;
   const double corner_x=x+along*hx-sign*half*hy,corner_y=y+along*hy+sign*half*hx;
   /* Allow a side-on approach at the board holding the visible ball.
    * Taper the lateral allowance to zero as the nose faces that board. */
   double distances[]={corner_x,FIELD_LENGTH_CM-corner_x,corner_y,FIELD_WIDTH_CM-corner_y};
   if(ai->st.state==MATCH_EDGE_SWEEP && c->match_ball_seen_at==c->now && left+right>0.){
    const double ball_room[]={c->bx,FIELD_LENGTH_CM-c->bx,c->by,FIELD_WIDTH_CM-c->by};
    for(int b=0;b<4;b++){
     const double normal=b<2?fabs(hx):fabs(hy);
     if(ball_room[b]<=21.)distances[b]+=5.*fmax(0.,1.-2.*normal);
    }
   }
   const double end_room=finishing?distances[c->goal_dir>0.?0:1]:fmin(distances[0],distances[1]);
   const double room=fmin(end_room,fmin(distances[2],distances[3]));
   if(mode==MATCH_CORNER_ENTRY || mode==MATCH_CORNER_RELEASE){
    for(int b=0;b<4;b++)boards[b]=fmin(boards[b],distances[b]);
   }
   edge=fmin(edge,room);
  }
  /* A conservative box may already overlap a board or the modeled
   * defender. Only accept motion that strictly improves that clearance
   * at each sample until the whole footprint has cleared it. */
  if(mode==MATCH_CORNER_ENTRY || mode==MATCH_CORNER_RELEASE){
   /* A cropped marker can place the hull slightly through the side board.
    * Permit travel parallel to it, but never deeper into either board. */
   for(int b=0;b<4;b++){
    if(k && boards[b]<board_room && boards[b]<previous_boards[b]-1e-6)return 0;
    previous_boards[b]=boards[b];
   }
   if(mode==MATCH_CORNER_RELEASE && avoid_opponent && k && gap<clearance &&
      (gap<previous_gap-1e-6 || (gap<0. && gap<=previous_gap)))return 0;
   previous_gap=gap;
   continue;
  }
  if(k && ((edge<board_room && edge<previous_edge-1e-6) ||
     (avoid_opponent && gap<clearance && gap<previous_gap-1e-6) ||
     (edge<0. && edge<=previous_edge) || (avoid_opponent && gap<0. && gap<=previous_gap)))return 0;
  previous_edge=edge;previous_gap=gap;
 }
 return ms;
}

/* Renew a forward arc before the last command expires. Try gentler and
 * tighter arcs of the same sign before allowing the route planner to switch
 * sides. A close pass uses hull clearance over the complete timed command. */
static int match_forward_carry(struct RoboAI *ai,double outer,double diff,int *result)
{
 const double magnitude=fabs(diff),sign=copysign(1.,diff);
 const double turns[]={magnitude,.6*magnitude,fmin(outer-10.,magnitude+12.)};
 const int leases[]={250,210};
 const double paces[]={1.,.78};
 for(int ms:leases)for(double pace:paces)for(double turn:turns){
  const double fast=pace*outer,slow=pace*fmax(10.,outer-turn);
  const double l=sign>0.?fast:slow,r=sign>0.?slow:fast;
  if(!match_dribble_arc(ai,l,r,ms,MATCH_TIGHT_PASS))continue;
  *result=chase_pulse_command(ai,l,r,ms,1);
  return 1;
 }
 return 0;
}

/* Keep both wheels rolling. Try the desired curvature first, then a tighter
 * turn or an alternate forward exit if the fork would clip the defender. */
static int match_escape_turn(struct RoboAI *ai,double preferred)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double gap=dx*c->hx+dy*c->hy-c->marker_to_bar-BALL_RADIUS_CM;
 const int held=c->match_mode && c->match_ball_seen_at==c->now &&
      gap>=-8. && gap<=12. && fabs(c->hx*dy-c->hy*dx)<=MATCH_FORK_HALF_WINDOW_CM+2.;
 if(held){
  int result;
  if(match_forward_carry(ai,64.,preferred*40.,&result) ||
     match_forward_carry(ai,52.,-preferred*32.,&result))return result;
 }
 for(int k=0;k<2;k++){
  const double sign=k?-preferred:preferred;
  if(match_dribble_arc(ai,sign*45.,-sign*45.,125) &&
     hypot(c->rx-c->bx,c->ry-c->by)>=CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM)
   return chase_pulse_command(ai,sign*45.,-sign*45.,125,1);
 }
 if(match_wall_probe(ai))return ai->st.state==290?-1:0;
 return -2;
}

/* Establish curvature now. Let forward duty fall from the last acknowledged
 * command at 45 duty points per second. Test the mixed wheels, since adding
 * forward drive widens the arc. If it cannot fit, the caller tries its normal
 * slower alternatives. Never resume an expired or interrupted forward drive. */
static int match_turn_entry(struct RoboAI *ai,double left,double right,int ms,
                            double min_diff,double max_diff,int *result,double turn_rate_scale=1.)
{
 const struct ChaseData *c=&ai->st.chase;
 const double elapsed=c->now-c->match_drive_at;
 if(!c->match_mode || !c->pulse_active || c->brake_confirmed ||
    c->now>=c->pulse_until || elapsed<0. || left<0. || right<0. ||
    c->match_drive_mean<=.5*fabs(c->match_drive_diff))return 0;
 const double desired=left-right;
 if(fabs(desired)<1.)return 0;
 /* On reversal start a bend in the requested direction this frame, then
  * build differential. A wing already slipping out takes priority. */
 const double gain=MATCH_TURN_GAIN*(match_aiming_state(ai->st.state)?MATCH_GOAL_STEERING:1.);
 const double prior=desired*c->match_drive_diff>0.?c->match_drive_diff/gain:0.;
 const int finishing=ai->st.state==MATCH_CARRY_IN || ai->st.state==MATCH_AIM_AFTER_PASS;
 const double step=fmax(8.,(finishing?255.:200.)*turn_rate_scale*elapsed);
 const double target_mean=fmax(.5*(left+right),c->match_drive_mean-45.*elapsed);
 const double headroom=fmax(2.,2.*(100.-target_mean));
 const double turn=fmin(fabs(desired),fmin(fabs(prior)+step,headroom));
 const double diff=penalty_clip(copysign(turn,desired),min_diff,max_diff);
 const double mean=fmin(100.-.5*fabs(diff),target_mean);
 const double l=mean+.5*diff,r=mean-.5*diff;
 if(l<=0. || r<=0. || !match_dribble_arc(ai,l,r,ms))return 0;
 *result=chase_pulse_command(ai,l,r,ms,1);
 if(*result==0 && c->last_speed_report==c->now)
  fprintf(stderr,"Match: rolling turn, mean %.1f, wheel difference %+.1f, %d ms.\n",c->match_drive_mean,c->match_drive_diff,ms);
 return 1;
}

static int match_forward_arc(struct RoboAI *ai,double yaw,double power)
{
 struct ChaseData *c=&ai->st.chase;
 /* If one brief retreat was required to free the fork, finish opening
  * turning space before issuing another forward command into the board. */
 if(ai->st.state==214 && c->match_recollecting && c->now<c->match_hold_since &&
    match_dribble_arc(ai,-43.,-43.,110))return chase_pulse_command(ai,-43.,-43.,110,1);
 const int freed=c->match_recollecting;
 c->match_recollecting=0;
 const double range=hypot(c->bx-c->rx,c->by-c->ry);
 if(ai->st.state==214)power=fmin(power,match_pickup_limit(c,range));
 if((ai->st.state==214 || freed) && (fabs(yaw)>40. || (freed && fabs(yaw)>15.)) &&
    range>CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM){
  const double swing=copysign(48.,yaw);
  if(match_dribble_arc(ai,swing,-swing,145))
   return chase_pulse_command(ai,swing,-swing,145,1);
 }
 const double turn=penalty_clip(1.4*yaw-.75*c->heading_step,-.90*power,.90*power);
 const double preferred=fabs(yaw)>3.?copysign(1.,yaw):
              (c->hx*(c->oy-c->ry)-c->hy*(c->ox-c->rx)>0.?-1.:1.);
 const double trims[]={turn,preferred*.87*power,0.,-preferred*.87*power};
 for(int k=0;k<4;k++){
  const double left=power+fmin(0.,trims[k]),right=power-fmax(0.,trims[k]);
  int result;
  const int carrying=ai->st.state==MATCH_CARRY_IN || ai->st.state==MATCH_AIM_AFTER_PASS ||
                     ai->st.state==MATCH_DRIBBLE_CCW || ai->st.state==MATCH_DRIBBLE_CW || ai->st.state==215;
  if(carrying && match_turn_entry(ai,left,right,165,-100.,100.,&result))return result;
  const int ms=match_dribble_arc(ai,left,right,165);
  if(ms)return chase_pulse_command(ai,left,right,ms,1);
  /* Near a board, try a shorter step toward the ball before changing curvature. */
  if(k==0 && ai->st.state==214 && match_dribble_arc(ai,left,right,100))
   return chase_pulse_command(ai,left,right,100,1);
 }
 /* A short, tight bend can still fit where the faster curves do not. */
 for(int k=0;k<2;k++){
  const double sign=k?-preferred:preferred;
  const double outer=ai->st.state==214?fmin(power,42.):42.;
  const double left=sign>0.?outer:6.,right=sign>0.?6.:outer;
  if(match_dribble_arc(ai,left,right,100))return chase_pulse_command(ai,left,right,100,1);
 }
 return match_escape_turn(ai,preferred);
}

/* A ball beyond the fork, anywhere in the forward half of the field.
 * Use the live robot frame, so a mark from the earlier take never limits travel. */
static int match_needs_catch(const struct ChaseData *c)
{
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=c->hx*dx+c->hy*dy,side=c->hx*dy-c->hy*dx;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 return c->match_ball_seen_at==c->now && fore>0. &&
        (gap>5. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM);
}

static int match_pursue_forward(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=c->hx*dx+c->hy*dy,side=c->hx*dy-c->hy*dx;
 /* Limit the lateral lead from one camera velocity estimate. */
 const double lead=penalty_clip(.18*(c->hx*c->ball_vy-c->hy*c->ball_vx),-5.,5.);
 const double ball_bearing=atan2(side+lead,fore)/WHEEL_RAD;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double gy=c->planned_by+c->match_outlet_distance*c->kick_y;
 const double goal_bearing=chase_angle(c->hx,c->hy,gx-c->bx,gy-c->by);
 /* Aim toward the goal only within the angle still covered by the fork.
  * This lets the nose finish its turn as it overtakes the rolling ball. */
 const double width=.5*CHASE_CROSSBAR_WIDTH_CM-.5*BALL_RADIUS_CM;
 const double allowance=atan2(width,hypot(fore,side+lead))/WHEEL_RAD;
 const double bearing=ball_bearing+penalty_clip(remainder(goal_bearing-ball_bearing,360.),
                                                -allowance,allowance);
 const double steer=fabs(bearing)<2.?0.:penalty_clip(1.65*bearing-.6*c->heading_step,-90.,90.);
 const int lease=match_carry_lease(ai,200);
 if(!lease)return match_forward_arc(ai,bearing,75.);
 const int result=chase_pulse_command(ai,100.+fmin(0.,steer),100.-fmax(0.,steer),lease,1);
 if(result==0 && c->last_speed_report==c->now)
  fprintf(stderr,"Match 15: forward catch, steering target %+.1f deg, marker range %.1f cm.\n",
          bearing,hypot(c->bx-c->rx,c->by-c->ry));
 return result;
}

/* Test the ball lane and the part of the robot's run before its goal
 * standoff. Include the defender's current position and short motion lead. */
static int match_carry_screened(const struct ChaseData *c,double gy,double extra)
{
 if(!c->opponent)return 0;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double dx=gx-c->rx,dy=gy-c->ry,d=hypot(dx,dy);
 if(d<1.)return 0;
 const double run=fmax(0.,d-MATCH_GOAL_STANDOFF_CM);
 for(int k=0;k<=1;k++){
  const double ox=c->ox+k*.20*c->match_opp_vx,oy=c->oy+k*.20*c->match_opp_vy;
  if((ox-c->rx)*dx+(oy-c->ry)*dy<=0.)continue;
  if(chase_segment_distance(c->rx,c->ry,c->rx+run*dx/d,c->ry+run*dy/d,ox,oy)<
      match_pass_spacing(c)+extra ||
     chase_segment_distance(c->bx,c->by,gx,gy,ox,oy)<
      BALL_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM+MATCH_PASS_EXTRA_CM+extra)return 1;
 }
 return 0;
}

/* A defender approaching from the side may threaten the fork before it
 * screens the goal. Check relative motion while our robot moves ahead. */
static int match_closing_on_fork(const struct ChaseData *c)
{
 if(!c->opponent)return 0;
 const double dx=c->ox-c->rx,dy=c->oy-c->ry,dist=hypot(dx,dy);
 const double clearance=match_pass_spacing(c);
 if(dist<1. || dist>clearance+25. ||
    (dx*c->match_opp_vx+dy*c->match_opp_vy)/dist>=-3. ||
    dx*c->hx+dy*c->hy < -opponent_radius(c))return 0;
 const double forward=38.,look=.45;
 const double vx=c->match_opp_vx-forward*c->hx,vy=c->match_opp_vy-forward*c->hy;
 return chase_segment_distance(dx,dy,dx+look*vx,dy+look*vy,0.,0.)<clearance;
}

/* Replace the timed drive on each image. Choose a wheel differential that
 * limits the predicted sideways sweep over the command, even if the next image
 * arrives late. Positive differential rotates the fork toward its left. */
static int match_rolling_pass(struct RoboAI *ai,double yaw,int allow_escape=1,double turn_gain=1.)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=c->hx*dy-c->hy*dx;
 const double lateral_velocity=c->hx*c->ball_vy-c->hy*c->ball_vx;
 const int durations[]={230,165,110};
 const double half=.88*MATCH_FORK_HALF_WINDOW_CM;
 const bool bypass=ai->st.state==MATCH_DRIBBLE_CW || ai->st.state==MATCH_DRIBBLE_CCW;
 const double pace_gain=bypass?MATCH_BYPASS_PACE:1.;
 const double max_diff=42.*turn_gain;
 const double axle=match_axle_offset(c);
 const double lever=fmax(8.,fore-axle);
 for(unsigned int i=0;i<sizeof(durations)/sizeof(durations[0]);i++){
  const int ms=durations[i];
  const double dt=ms*.001;
  const double drift=penalty_clip(lateral_velocity*dt,-3.,3.);
  const double predicted=side+drift;
  const double gain=MATCH_TURN_GAIN*(match_aiming_state(ai->st.state)?MATCH_GOAL_STEERING:1.);
  const double scale=18./(.01*CHASE_MAX_SPEED_CM_S*dt*gain);
  /* If the ball is at a wing, even the straightest admissible candidate
   * should swing toward it. Centered balls leave room for the path turn. */
  const double lo=penalty_clip(scale*atan2(predicted-half,lever),-max_diff,max_diff);
  const double hi=penalty_clip(scale*atan2(predicted+half,lever),-max_diff,max_diff);
  const double request=penalty_clip(turn_gain*(1.35*yaw+.9*predicted-.7*c->heading_step),-max_diff,max_diff);
  const double preferred=penalty_clip(request,lo,hi);
  /* A shorter pulse allows more curvature inside the same fork window. */
  if(turn_gain>1. && i+1<sizeof(durations)/sizeof(durations[0]) &&
     fabs(preferred-request)>1.)continue;
  const double turns[]={preferred,penalty_clip(scale*atan2(predicted,lever),lo,hi),lo,hi};
  for(int pace=0;pace<2;pace++){
   double cruise=allow_escape?(pace?50.:65.):(pace?63.:88.);
   /* Ease into the bypass even if the last pickup pulse expired between
    * observations. entered is the time the fork first acquired this ball. */
   if(allow_escape && c->entered>0.)
    cruise=fmin(cruise,48.+18.*fmax(0.,c->now-c->entered));
   for(unsigned int j=0;j<sizeof(turns)/sizeof(turns[0]);j++){
    const double diff=turns[j];
    /* At contact, check shorter peeling arcs before accepting straight
     * travel. A ball on the outer wing still takes priority. */
    if(!allow_escape && fabs(yaw)>15. && fabs(predicted)<half && diff*yaw<4.*fabs(yaw))continue;
    /* During an inward bend try shorter inward arcs before accepting a
     * nearly straight or outward fallback for a centered ball. */
    if(turn_gain>1. && diff*copysign(1.,yaw)<fmin(.5*fabs(yaw),.5*max_diff))continue;
    // Increase the requested mean duty, retaining the fork-guided wheel difference.
    double outer=fmin(100.,pace_gain*(cruise-.5*fabs(diff))+.5*fabs(diff));
    /* Carry over the last pickup duty on a quick handoff. Limit the
     * increase in mean drive, leaving enough differential for the turn.
     * Apply this to straight passes too, before testing the swept arc. */
    const double elapsed=c->now-c->match_drive_at;
    if(allow_escape && c->pulse_active && !c->brake_confirmed &&
       elapsed>=0. && elapsed<=.30 && c->match_drive_at>0.){
     const double mean=fmax(0.,c->match_drive_mean)+pace_gain*44.*elapsed;
     outer=fmin(outer,fmax(12.+fabs(diff),mean+.5*fabs(diff)));
    }
    if(turn_gain>1. && outer-fabs(diff)<5.)continue;
    const double left=outer+fmin(0.,diff),right=outer-fmax(0.,diff);
    int entry_result;
    if(match_turn_entry(ai,left,right,ms,lo,hi,&entry_result,turn_gain))return entry_result;
    if(!match_dribble_arc(ai,left,right,ms))continue;
    const int result=chase_pulse_command(ai,left,right,ms,1);
    if(c->last_speed_report==c->now)
     fprintf(stderr,"Match: rolling pass, fork offset %+.1f cm, turn %+.1f, %d ms.\n",side,c->match_drive_diff,ms);
    return result;
   }
  }
 }
 /* No forward carry fits the swept footprint. Use the existing escape. */
 if(!allow_escape || turn_gain>1.)return -2;
 return match_escape_turn(ai,fabs(side)>half?copysign(1.,side):copysign(1.,yaw));
}

/* Commit to the goal while the ball is carried. A fresh observation can
 * change the radius without first reverting to the defender's shoulder. */
static int match_continue_to_goal(struct RoboAI *ai,double goal_y,int *result)
{
 struct ChaseData *c=&ai->st.chase;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=c->hx*dx+c->hy*dy,side=c->hx*dy-c->hy*dx;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 if(c->match_ball_seen_at!=c->now || !c->goal_dir || c->goal_dir*(gx-c->bx)<=0. ||
    fore<=0. || gap< -8. || gap>12. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM)return 0;
 const double yaw=chase_angle(c->hx,c->hy,gx-c->bx,goal_y-c->by);
 const double bearing=atan2(side,fore)/WHEEL_RAD;
 const double depth=c->goal_dir*(gx-c->bx);
 const double urgency=match_defender_trailing(c)?1.:penalty_clip((40.-depth)/25.,0.,1.);
 const double outer=69.+13.*urgency;
 /* If the bend would sweep away from a ball on the outer wing, open
  * the radius progressively while continuing in the goalward direction. */
 const double wing=yaw*side<0.?penalty_clip((fabs(side)-3.)/(MATCH_FORK_HALF_WINDOW_CM-3.),0.,1.):0.;
 const double limit=(outer-10.)*(1.-.65*wing);
 const double diff=penalty_clip((1.35+1.0*urgency)*yaw+.55*bearing,-limit,limit);
 const int open=fabs(yaw)<12. && gap<=7. && fabs(side)<.8*MATCH_FORK_HALF_WINDOW_CM &&
     match_goal_ray(c,c->hx,c->hy,goal_y) && !match_carry_screened(c,goal_y,0.);
 const int previous=ai->st.state;
 ai->st.state=MATCH_CARRY_IN;
 if(match_forward_carry(ai,open?86.:outer,diff,result)){
  if(previous!=MATCH_CARRY_IN || c->last_speed_report==c->now)
   fprintf(stderr,"Match 20: continuous %s, yaw %+.1f deg, fork offset %+.1f cm.\n",
           open?"goal run":"goal turn",yaw,side);
  c->match_recollecting=0;
  return 1;
 }
 ai->st.state=previous;
 return 0;
}

/* Start the inward bend while there is still room for the fork to sweep.
 * Project from the leading point (ball or fork), including the camera delay. */
static int match_inward_carry(struct RoboAI *ai,double goal_y,int *result)
{
 struct ChaseData *c=&ai->st.chase;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=c->hx*dy-c->hy*dx;
 if(fore<=0. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM+BALL_RADIUS_CM+2.)return 0;
 const double look=20.+.20*CHASE_MAX_SPEED_CM_S;
 const double tip_x=c->rx+c->marker_to_bar*c->hx,tip_y=c->ry+c->marker_to_bar*c->hy;
 const double y1=tip_y+look*c->hy,y2=c->by+look*c->hy;
 const double side_room=fmin(fmin(y1,y2),FIELD_WIDTH_CM-fmax(y1,y2))-CHASE_WALL_TIP_HALF_CM;
 const double end_room=fmin(c->goal_dir*(gx-tip_x),c->goal_dir*(gx-c->bx))-look*c->goal_dir*c->hx;
 const double mouth=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-2.;
 const int near_side=side_room<21. && (tip_y-.5*FIELD_WIDTH_CM)*c->hy>0.;
 const int near_end=end_room<23. && c->goal_dir*c->hx>0. &&
                    fabs(y2-.5*FIELD_WIDTH_CM)>mouth;
 if(!near_side && !near_end)return 0;
 const double yaw=chase_angle(c->hx,c->hy,gx-c->bx,goal_y-c->by);
 if(fabs(yaw)<12.)return 0;
 /* Keep the outside wheel driving and shorten the forward displacement.
  * Check the swept footprint before overriding the ordinary bypass. */
 const double old_inner=penalty_clip(37.-.45*fabs(yaw),9.,31.);
 const double extra=(MATCH_INWARD_TURN_GAIN-1.)*(69.-old_inner);
 const double inner=fmax(5.,old_inner-.5*extra);
 const double outer=69.+extra-(old_inner-inner);
 const double left=yaw>0.?outer:inner,right=yaw>0.?inner:outer;
 if(ai->st.state==MATCH_DRIBBLE_CW || ai->st.state==MATCH_DRIBBLE_CCW){
  if(match_continue_to_goal(ai,goal_y,result))return 1;
  *result=-2;
  if(fabs(side)<.88*MATCH_FORK_HALF_WINDOW_CM)
   *result=match_rolling_pass(ai,yaw,1,MATCH_INWARD_TURN_GAIN*MATCH_GOAL_STEERING);
  if(*result==-2)*result=match_rolling_pass(ai,yaw);
 }else{
  if(!match_dribble_arc(ai,left,right,150))return 0;
  *result=chase_pulse_command(ai,left,right,150,1);
 }
 if(c->last_speed_report==c->now)
  fprintf(stderr,"Match: early inward turn, yaw %+.1f deg, predicted side/end room %.1f/%.1f cm.\n",yaw,side_room,end_room);
 return 1;
}

/* Carry toward the open side of the defender until a shooting lane opens. Retain the chosen side across
 * images so motion of the blue marker cannot provoke alternating turns. */
static int match_dribble(struct RoboAI *ai,int closing)
{
 struct ChaseData *c=&ai->st.chase;
 const int active=ai->st.state==MATCH_DRIBBLE_CW || ai->st.state==MATCH_DRIBBLE_CCW;
 const double release_margin=active?2.:0.;
 double gy=c->planned_by+c->match_outlet_distance*c->kick_y;
 const double mid=.5*FIELD_WIDTH_CM,open_post=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-2.;
 if(active && match_carry_screened(c,gy,release_margin)){
  /* A keeper near the end line can cover the center even after the
   * dribble opens a post. Try the near post first, then the far one. */
  for(int n=0;n<2;n++){
   const double y=mid+(n?-1.:1.)*copysign(open_post,c->by-mid);
   if(match_carry_screened(c,y,release_margin))continue;
   const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
   const double dist=hypot(gx-c->bx,y-c->by);
   if(dist<1.)continue;
   c->planned_bx=c->bx;c->planned_by=c->by;
   c->match_outlet_distance=dist;c->kick_x=(gx-c->bx)/dist;c->kick_y=(y-c->by)/dist;
   gy=y;break;
  }
 }
 if(!closing && !match_carry_screened(c,gy,release_margin)){
  if(active){
   ai->st.state=MATCH_AIM_AFTER_PASS;c->frames=0;
   fprintf(stderr,"Match: defender cleared; aiming at goal.\n");
  }
  return 1;
 }
 const double ox=c->ox+.2*c->match_opp_vx,oy=c->oy+.2*c->match_opp_vy;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double gl=hypot(gx-c->rx,gy-c->ry);
 if(gl<1.)return -2;
 const double ux=(gx-c->rx)/gl,uy=(gy-c->ry)/gl;
 const double dx=ox-c->rx,dy=oy-c->ry;
 const double d=hypot(dx,dy);
 if(d<1.)return -2;
 const double radius=match_pass_spacing(c);
 const double wall=CHASE_WALL_BODY_HALF_CM+3.;
 int side=0;double best=-INFINITY,heading=0.;
 for(int sign=-1;sign<=1;sign+=2){
  /* Aim for the shoulder of the defender. A point beyond the shoulder
   * keeps the nose moving downfield instead of pointing at the side board. */
  const double vx=-sign*uy,vy=sign*ux;
  const int keeper=fabs(gx-ox)<35.;
  /* Start the lateral move earlier for a deep keeper, who covers a
   * larger fraction of the mouth from our current viewpoint. */
  const double lead=keeper?-fmin(25.,.55*gl):4.;
  const double wx=ox+radius*vx+lead*ux;
  const double wy=penalty_clip(oy+radius*vy+lead*uy,wall,FIELD_WIDTH_CM-wall);
  const double side_room=fmin(oy+radius*vy,FIELD_WIDTH_CM-oy-radius*vy);
  if(side_room<wall-5.)continue;
  const double a=atan2(wy-c->ry,wx-c->rx);
  const double yaw=fabs(chase_angle(c->hx,c->hy,wx-c->rx,wy-c->ry));
  double score=fmin(side_room,30.)-.22*yaw;
  const double look=fmin(hypot(wx-c->rx,wy-c->ry),c->marker_to_bar+20.);
  const double edge=penalty_edge_distance(c->rx+look*cos(a),c->ry+look*sin(a));
  score-=2.0*fmax(0.,CHASE_WALL_TIP_HALF_CM+6.-edge);
  if(active && sign==(ai->st.state==MATCH_DRIBBLE_CCW?1:-1))score+=penalty_clip(edge-CHASE_WALL_TIP_HALF_CM-8.,0.,16.);
  // When both markers are in the same outer third, take the infield
  // shoulder if it fits. Keep the previous side preference in midfield.
  const double third=FIELD_WIDTH_CM/3.;
  if((c->ry<third && oy<third && vy>0.) ||
     (c->ry>2.*third && oy>2.*third && vy<0.))score+=100.;
  if(score>best){side=sign;best=score;heading=a;}
 }
 if(!side){
  if(!active)ai->st.state=MATCH_AIM_AFTER_PASS;
  return match_rolling_pass(ai,chase_angle(c->hx,c->hy,gx-c->rx,mid-c->ry));
 }
 const int state=side>0?MATCH_DRIBBLE_CCW:MATCH_DRIBBLE_CW;
 if(ai->st.state!=state)fprintf(stderr,"Match: carrying around defender, side %+d, separation %.1f cm.\n",side,hypot(c->rx-c->ox,c->ry-c->oy));
 ai->st.state=state;
 const double bx=c->bx-c->rx,by=c->by-c->ry;
 const double fore=bx*c->hx+by*c->hy,lateral=c->hx*by-c->hy*bx;
 if(fore<=0.)return -2;
 int inward_result;
 if(match_inward_carry(ai,gy,&inward_result))return inward_result;
 double yaw=chase_angle(c->hx,c->hy,cos(heading),sin(heading));
 if(match_needs_catch(c)){
  /* Blend toward the rolling ball only as far as the defender permits. */
  const double bearing=atan2(lateral,fore)/WHEEL_RAD;
  const double adjust=penalty_clip(bearing-yaw,-18.,18.);
  double a=heading+adjust*WHEEL_RAD;
  if(chase_segment_distance(c->rx,c->ry,c->rx+20.*cos(a),c->ry+20.*sin(a),
      c->ox,c->oy)>=radius-3.)yaw+=adjust;
  if(fabs(bearing)>65. && hypot(bx,by)>c->marker_to_bar+12.)return -2;
 }
 /* Round the shoulder before the whole shooting lane opens. A short
  * clear segment is enough to start bending; shooting still requires the
  * full lane. Check the defender at both ends of the prediction window. */
 {
  const double goal_heading=atan2(gy-c->by,gx-c->bx);
  const double bend=penalty_clip(remainder(goal_heading-heading,2.*acos(-1.)),
                                 -24.*WHEEL_RAD,24.*WHEEL_RAD);
  const double candidate=heading+bend;
  const double reach=c->marker_to_bar+12.;
  const double ex=c->rx+reach*cos(candidate),ey=c->ry+reach*sin(candidate);
  if(chase_segment_distance(c->rx,c->ry,ex,ey,c->ox,c->oy)>=radius &&
     chase_segment_distance(c->rx,c->ry,ex,ey,ox,oy)>=radius){
   heading=candidate;
   yaw=remainder(yaw+bend/WHEEL_RAD,360.);
  }
 }
 /* Turn far enough upstream to pass the defender's shoulder. A direct
  * diagonal toward the shoulder can cut through its clearance circle. */
 const double toward=atan2(dy,dx);
 const double tangent=asin(penalty_clip(radius/d,0.,1.));
 const double rel=remainder(heading-toward,2.*acos(-1.));
 if(cos(rel)>0. && side*rel<tangent){
  const double delta=side*tangent-rel;
  yaw+=penalty_clip(delta/WHEEL_RAD,-25.,25.);
 }
 /* With the ball beside a wing, limit how far the next turn points away
  * from it. Once it rolls free, turn toward the ball to catch it again. */
 const double bearing=atan2(lateral,fore)/WHEEL_RAD;
 const double cone=atan2(.85*MATCH_FORK_HALF_WINDOW_CM,fmax(fore,1.))/WHEEL_RAD;
 if(match_needs_catch(c))yaw=bearing+penalty_clip(remainder(yaw-bearing,360.),-cone,cone);
 return match_rolling_pass(ai,yaw);
}

/* Try successively smaller turning radii, all toward the same goal point.
 * The last candidate still advances its axle but swings the fork faster. */
static int match_end_bend(struct RoboAI *ai,double yaw,double end_room,int *result)
{
 const struct ChaseData *c=&ai->st.chase;
 const double urgency=penalty_clip((40.-end_room)/30.,0.,1.);
 const double base_outer=(73.+10.*urgency)*penalty_clip(fabs(yaw)/14.,.55,1.);
 /* The trailing-defender branch can request a tight bend at midfield too.
  * Scale the extra curvature by the ball's actual distance to the end line. */
 const double depth=c->goal_dir>0?FIELD_LENGTH_CM-c->bx:c->bx;
 const double bend=penalty_clip((48.-depth)/28.,0.,1.)*
                   penalty_clip((fabs(yaw)-6.)/14.,0.,1.);
 const double base_inner=penalty_clip(39.-.78*fabs(yaw)-32.*urgency-7.*bend,0.,32.);
 const double gain=1.+(MATCH_INWARD_TURN_GAIN-1.)*penalty_clip((fabs(yaw)-6.)/8.,0.,1.);
 const double extra=(gain-1.)*(base_outer-base_inner);
 const double inner=fmax(0.,base_inner-.5*extra);
 const double outer=fmin(100.,base_outer+extra-(base_inner-inner));
 const double rate=(1.+.24*bend)*gain;
 const int ms=fabs(yaw)<14.?85:(fabs(yaw)<24.?110:145);
 /* Near a post the faster fork sweep can be blocked. Try the original
  * forward bend before the short pivot alternatives. */
 const double outside[]={outer,base_outer,.6*base_outer,base_outer,base_outer};
 const double inside[]={inner,base_inner,.6*base_inner,0.,-18.};
 for(int k=0;k<5;k++){
  if((k==1 && extra==0.) || (k==3 && base_inner==0.))continue;
  const double in=inside[k],out=outside[k];
  if(in<0. && hypot(c->bx-c->rx,c->by-c->ry)<
       CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM)continue;
  const double left=yaw>0.?out:in,right=yaw>0.?in:out;
  const int duration=k<2?ms:95;
  if(k<2){
   /* A large remaining turn can span a delayed image. Short corrections
    * keep their shorter timer so the fork cannot swing past a near post. */
   if(fabs(yaw)>30. && match_turn_entry(ai,left,right,210,-100.,100.,result,rate))return 1;
   if(match_turn_entry(ai,left,right,duration,-100.,100.,result,rate))return 1;
  }
  if(match_dribble_arc(ai,left,right,duration)){
   *result=chase_pulse_command(ai,left,right,duration,1);
   return 1;
  }
 }
 return 0;
}

/* Check the next turn before picking a straight catch or a new bypass.
 * A short roll can still be gathered during the bend. Limit this first
 * steering target to directions that keep a detached ball within fork reach. */
static int match_turn_before_catch(struct RoboAI *ai,double fore,double side,int *result)
{
 const struct ChaseData *c=&ai->st.chase;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.,mid=.5*FIELD_WIDTH_CM;
 const double depth=c->goal_dir*(gx-c->bx),gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 if(c->match_ball_seen_at!=c->now || depth<0. || fore<=0. || gap< -8. || gap>24. ||
    fabs(side)>MATCH_FORK_HALF_WINDOW_CM+6.)return 0;
 const double roll=penalty_clip(.4*c->goal_dir*c->ball_vx,0.,10.);
 const double tip_depth=c->goal_dir*(gx-c->rx-c->marker_to_bar*c->hx);
 const double room=fmin(depth-roll,tip_depth);
 if(room>=70.)return 0;
 const double goalward=c->goal_dir*c->hx;
 const double crossing=goalward>.1?c->by+depth*c->hy/goalward:INFINITY;
 const double mouth=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-2.;
 if(fabs(crossing-mid)<=(room<30.?.75:.90)*mouth)return 0;
 const double band=mouth*(.45-.13*penalty_clip((48.-depth)/28.,0.,1.));
 const double target=match_carry_screened(c,mid,0.)?penalty_clip(c->by,mid-band,mid+band):mid;
 double yaw=chase_angle(c->hx,c->hy,gx-c->bx,target-c->by);
 if(gap>16.){
  const double bearing=atan2(side,fore)/WHEEL_RAD;
  const double cone=atan2(MATCH_FORK_HALF_WINDOW_CM,fore)/WHEEL_RAD;
  const double gather=penalty_clip(yaw,bearing-cone,bearing+cone);
  if(gather*yaw<=0.)return 0;
  yaw=gather;
 }
 if(fabs(yaw)<=6.)return 0;
 const int previous=ai->st.state;
 if(previous==214 || previous==215)ai->st.state=MATCH_AIM_AFTER_PASS;
 const int accepted=match_end_bend(ai,yaw,room,result);
 ai->st.state=previous;
 if(!accepted)return 0;
 if(c->last_speed_report==c->now)
  fprintf(stderr,"Match: turn before catch, ball %.1f cm from line, bar gap %+.1f cm, yaw %+.1f deg.\n",depth,gap,yaw);
 return 1;
}

// Seat a midfield pickup with both wheels driving, then bend toward the
// selected goal target. A ball slipping toward a wing gets steering priority.
static bool match_midfield_carry(RoboAI *ai,int *result)
{
 ChaseData *c=&ai->st.chase;
 if(ai->st.state!=215 || !c->goal_dir || c->match_ball_seen_at!=c->now ||
    penalty_edge_distance(c->bx,c->by)<=21.)return false;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=dy*c->hx-dx*c->hy;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 if(fore<=0. || gap< -2.*BALL_RADIUS_CM || gap>7. ||
    fabs(side)>MATCH_FORK_HALF_WINDOW_CM+1.)return false;
 const double age=c->now-c->match_intake_at;
 const bool seating=c->match_intake_at>0. && age>=0. && age<.35;
 const double gy=c->planned_by+c->match_outlet_distance*c->kick_y;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double aim=chase_angle(c->hx,c->hy,gx-c->bx,gy-c->by);
 if(!seating && (fabs(aim)<7. || match_open_goal_run(c) ||
                 match_carry_screened(c,gy,0.)))return false;
 const double bearing=chase_angle(c->hx,c->hy,dx,dy);
 const double grip=penalty_clip(fabs(side)/MATCH_FORK_HALF_WINDOW_CM,0.,1.);
 const double steer=penalty_clip((seating?.22:.48)*(1.-grip)*aim+
                     1.2*bearing-.35*c->heading_step,-16.,16.);
 const double mean=seating?34.:41.;
 for(int ms:{210,145,90}){
  if(!match_dribble_arc(ai,mean+steer,mean-steer,ms))continue;
  *result=chase_send_pulse(ai,mean+steer,mean-steer,ms,1);
  return true;
 }
 return false;
}

static int match_face_release(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->match_ball_seen_at!=c->now){
  match_retry_or_hold(ai);return ai->st.state==290?-1:0;
 }
 int carry_result;
 if(match_midfield_carry(ai,&carry_result))return carry_result;
 double run_y;
 if(match_open_goal_run(c,&run_y)){
  const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
  c->planned_bx=c->bx;c->planned_by=c->by;c->kick_x=c->hx;c->kick_y=c->hy;
  c->match_outlet_distance=(gx-c->bx)/c->hx;c->match_clearance=0;
  fprintf(stderr,"Match: open goal run, fork offset %+.1f cm, crossing %.1f cm.\n",
          c->hx*(c->by-c->ry)-c->hy*(c->bx-c->rx),run_y);
  return 1;
 }
 const int loose=match_needs_catch(c);
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=c->hx*dy-c->hy*dx;
 const int bypass=ai->st.state==MATCH_DRIBBLE_CW || ai->st.state==MATCH_DRIBBLE_CCW;
 const int carrying=bypass || ai->st.state==MATCH_AIM_AFTER_PASS || ai->st.state==MATCH_CARRY_IN;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 const double gx_live=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double depth_left=c->goal_dir*(gx_live-c->bx);
 const double mid=.5*FIELD_WIDTH_CM;
 const int contested_carry=fore>0. && gap>=-8. && gap<=12. &&
      fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+2. && match_closing_on_fork(c);

 /* When the center lane is open, steer the ball toward the center of
  * the mouth before accepting a near-post ray. Check this before any
  * after-pass release or generic escape, including on the first take. */
 const int finishing_pass=ai->st.state==MATCH_AIM_AFTER_PASS || ai->st.state==MATCH_CARRY_IN;
 const int near_center_lane=depth_left>=0. && depth_left<=MATCH_FINISH_DEPTH_CM &&
     (!match_carry_screened(c,mid,0.) ||
      (finishing_pass && fabs(c->by-mid)<=.5*CHASE_GOAL_WIDTH_CM));
 const double goalward_heading=c->goal_dir*c->hx;
 const double crossing_y=goalward_heading>.1?c->by+depth_left*c->hy/goalward_heading:INFINITY;
 const int center_turn=near_center_lane && fabs(crossing_y-mid)>MATCH_FINISH_BAND_CM;
 int forward_result;
 /* An established full-power shot remains available after beating a keeper.
  * Otherwise keep the finishing turn alive across camera frames. */
 const int aligned_shot=match_defender_trailing(c) && !center_turn &&
     match_goal_ray(c,c->hx,c->hy,mid) && !match_carry_screened(c,mid,0.);
 const int direct_finish=depth_left>0. && depth_left<=40. && !center_turn &&
     match_goal_ray(c,c->hx,c->hy,mid) && !match_carry_screened(c,mid,0.);
 if(!aligned_shot && (ai->st.state==MATCH_CARRY_IN || direct_finish ||
     (bypass && depth_left<=55. && fabs(crossing_y-mid)>.5*CHASE_GOAL_WIDTH_CM)) &&
    match_continue_to_goal(ai,mid,&forward_result))return forward_result;
 if(center_turn && fore>0. && gap>=-8. && gap<=16. &&
    fabs(side)<=MATCH_FORK_HALF_WINDOW_CM){
  const double yaw=chase_angle(c->hx,c->hy,gx_live-c->bx,mid-c->by);
  if(fabs(yaw)>2.){
   const int prev=ai->st.state;
   ai->st.state=MATCH_CARRY_IN;
   int result;
   if(match_end_bend(ai,yaw,fmin(depth_left,14.),&result)){
    if(prev!=MATCH_CARRY_IN || c->last_speed_report==c->now)
     fprintf(stderr,"Match 20: turning to goal center, depth %.1f cm, crossing offset %+.1f cm, yaw %+.1f deg.\n",depth_left,crossing_y-mid,yaw);
    return result;
   }
   ai->st.state=prev;
  }
 }
 /* After passing, check the shot before near-goal carry or wing gathering
  * can consume this observation. An aligned loose ball can be caught in
  * the same run. Only turn away from its current bearing while it is close. */
 if((carrying || ai->st.state==215) && match_defender_trailing(c) &&
    fore>0. && gap>=-8. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM &&
    !match_carry_screened(c,mid,0.)){
  const double travel=c->goal_dir*c->hx>.05?(gx_live-c->bx)/c->hx:0.;
  const double hit=c->by+travel*c->hy;
  const double step=penalty_clip(c->heading_step,-12.,12.)*WHEEL_RAD;
  const double nx=c->hx*cos(step)-c->hy*sin(step),ny=c->hy*cos(step)+c->hx*sin(step);
  if(!center_turn && travel>0. && match_goal_ray(c,c->hx,c->hy,hit,MATCH_ATTACK_MOUTH_CM) &&
     match_goal_ray(c,nx,ny,hit) && !match_carry_screened(c,hit,0.)){
   c->planned_bx=c->bx;c->planned_by=c->by;c->kick_x=c->hx;c->kick_y=c->hy;
   c->match_outlet_distance=travel;c->match_clearance=0;
   fprintf(stderr,"Match: defender behind; open shot, crossing %.1f cm, bar gap %.1f cm.\n",hit,gap);
   return 1;
  }
  const double yaw=chase_angle(c->hx,c->hy,gx_live-c->bx,mid-c->by);
  if(gap<=12. && fabs(yaw)>4.){
   const int prev=ai->st.state;
   ai->st.state=MATCH_AIM_AFTER_PASS;
   int result;
   /* Use the tight near-line bend immediately once the pass is complete. */
   if(match_end_bend(ai,yaw,0.,&result)){
    if(prev!=MATCH_AIM_AFTER_PASS)
     fprintf(stderr,"Match: defender behind; turning to goal, yaw %+.1f deg.\n",yaw);
    c->frames=0;
    return result;
   }
   ai->st.state=prev;
  }
 }
 int bend_result;
 if(match_turn_before_catch(ai,fore,side,&bend_result)){
  if(bypass && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM && !contested_carry &&
     !match_carry_screened(c,c->planned_by+c->match_outlet_distance*c->kick_y,2.)){
   ai->st.state=MATCH_AIM_AFTER_PASS;c->frames=0;
  }
  return bend_result;
 }
 if(contested_carry)return match_dribble(ai,1);
 /* Gather a ball that rolled off one wing before turning farther away. */
 if(carrying && fore>0. && gap>=-7. && gap<=16. &&
    fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+10. &&
    (fabs(side)>MATCH_FORK_HALF_WINDOW_CM-1. || (gap>10. && c->opponent))){
  const double bearing=atan2(side,fore)/WHEEL_RAD;
  if(bypass)return match_rolling_pass(ai,bearing);
  return match_forward_arc(ai,bearing,58.);
 }
 const int screened=c->opponent && match_carry_screened(c,mid,0.);
 /* In the final few tens of centimetres, advance behind the ball while a
  * local arc fits. Reconsider the defender on every fresh observation. */
 if((carrying || screened) && fore>0. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM &&
    gap<=16. && depth_left>=-BALL_RADIUS_CM && depth_left<=40.){
  const double target_y=near_center_lane?mid:penalty_clip(c->by,mid-.5*CHASE_GOAL_WIDTH_CM+BALL_RADIUS_CM+3.,
                                          mid+.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-3.);
  const double aim=chase_angle(c->hx,c->hy,gx_live+c->goal_dir*(BALL_RADIUS_CM+2.)-c->bx,target_y-c->by);
  const double bearing=atan2(side,fore)/WHEEL_RAD;
  const double base=46.-penalty_clip(.24*fabs(aim),0.,15.);
  const double limit=fmin(26.*MATCH_INWARD_TURN_GAIN,base-1.);
  const double steer=penalty_clip(MATCH_INWARD_TURN_GAIN*(.7*aim+.3*bearing),-limit,limit);
  const int prev=ai->st.state;ai->st.state=MATCH_CARRY_IN;
  int entry_result;
  if(match_turn_entry(ai,base+steer,base-steer,210,-100.,100.,&entry_result,MATCH_INWARD_TURN_GAIN)){
   if(prev!=MATCH_CARRY_IN)fprintf(stderr,"Match 20: rolling into goal turn, %.1f cm to line.\n",depth_left);
   return entry_result;
  }
  if(match_dribble_arc(ai,base+steer,base-steer,145)){
   if(prev!=MATCH_CARRY_IN)fprintf(stderr,"Match 20: carrying ball into goal, %.1f cm to line.\n",depth_left);
   return chase_pulse_command(ai,base+steer,base-steer,145,1);
  }
  /* Before giving the ball up to the bypass planner, see whether a
   * tighter local turn fits with the full carry footprint and clearance. */
  int result;
  if(depth_left>0. && fabs(aim)>6. &&
     match_end_bend(ai,aim,depth_left,&result))return result;
  ai->st.state=prev;
 }
 if(ai->st.state==MATCH_CARRY_IN)ai->st.state=215;
 if(bypass && (fore<=0. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM+3. ||
               fore>c->marker_to_bar+BALL_RADIUS_CM+15.)){
  fprintf(stderr,"Match: ball clear of fork; retaking now (forward %.1f, lateral %+.1f cm).\n",fore,side);
  ai->st.state=214;c->route_count=c->route_index=c->match_acquiring=0;
  return match_collect_ball(ai);
 }
 /* Regain a distant loose ball along a clear approach before bypassing a
  * defender who is only blocking the eventual shot. */
 if(loose && c->opponent && match_carry_screened(c,c->planned_by+c->match_outlet_distance*c->kick_y,0.) &&
    hypot(c->bx-c->rx,c->by-c->ry)>c->marker_to_bar+30. &&
    chase_clear(ai,c->rx,c->ry,c->bx,c->by,0))return match_pursue_forward(ai);
 const int dribble=match_dribble(ai,0);
 if(dribble!=1)return dribble;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 double gy=c->planned_by+c->match_outlet_distance*c->kick_y;
 const double tx=gx-c->bx;
 double ty=gy-c->by,d=hypot(tx,ty);
 if(d<1. || tx*c->goal_dir<=0.)return -2;
 double yaw=chase_angle(c->hx,c->hy,tx,ty);
 const double ball_side=c->hx*(c->by-c->ry)-c->hy*(c->bx-c->rx);
 /* Keep the selected post while the front is swinging around. Change aim
  * only when nearly facing it and a defender is actually screening it. */
 if(ai->st.state==MATCH_AIM_AFTER_PASS){
  const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
  const int outside=fore<=0. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM+2.;
  if(!outside)c->frames=0;
  else if(c->frames<2)++c->frames;
  /* A near ball beside a wing can be gathered while retaining the chosen
   * goal. Re-enter collection only once it is genuinely out of reach. */
  const int beside_wing=fore>0. && fabs(gap)<=7. &&
                        fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+BALL_RADIUS_CM+2.;
  if(c->frames>=2 && !beside_wing){
   ai->st.state=214;c->route_count=c->route_index=c->match_acquiring=0;
   return 0; /* Next observation runs collection through match_attack. */
  }
  const double travel=c->hx*c->goal_dir>.05?tx/c->hx:-1.;
  const double hit_y=travel>0.?c->by+travel*c->hy:NAN;
  const double half_mouth=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-2.;
  if(!center_turn && !outside && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM && travel>0. &&
     fabs(hit_y-.5*FIELD_WIDTH_CM)<=half_mouth &&
     !match_carry_screened(c,hit_y,0.) && match_ball_lane(c,c->hx,c->hy,travel)){
   c->planned_bx=c->bx;c->planned_by=c->by;c->kick_x=c->hx;c->kick_y=c->hy;
   c->match_outlet_distance=travel;
   fprintf(stderr,"Match 19: open shot, gap %.1f cm, side %+.1f cm, goal crossing %.1f cm.\n",gap,side,hit_y);
   return 1;
  }
  int inward_result;
  if(match_inward_carry(ai,gy,&inward_result))return inward_result;
  /* If our next short advance would take the ball toward a side board,
   * bias the turn inward. Keep the selected goal point fixed. */
  const double margin=CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM+2.;
  const double look_y=c->by+12.*c->hy;
  const double inward=penalty_clip(look_y,margin,FIELD_WIDTH_CM-margin)-look_y;
  const double bearing=atan2(side,fmax(1.,fore))/WHEEL_RAD;
  const double aim=chase_angle(c->hx,c->hy,tx,ty+2.*inward);
  const double trim=beside_wing?penalty_clip(.55*bearing,-13.,13.):penalty_clip(.22*bearing,-5.,5.);
  const double power=penalty_clip(78.-.43*fabs(aim),49.,78.);
  if(c->last_speed_report!=c->now && c->now-c->last_speed_report>=.45)
   fprintf(stderr,"Match 19: goal turn %+.1f deg, gap %.1f cm, side %+.1f cm, goal crossing %.1f cm.\n",aim,gap,side,hit_y);
  return match_forward_arc(ai,aim+trim,power);
 }
 if(!loose && fabs(yaw)<=15. && !match_ball_lane(c,tx/d,ty/d,d)){
  if(!match_pick_release(ai,0)){
   fprintf(stderr,"Match 15: goal mouth covered; breaking off attack.\n");
   return match_forward_arc(ai,yaw,68.);
  }
  gy=c->planned_by+c->match_outlet_distance*c->kick_y;
  ty=gy-c->by;d=hypot(tx,ty);yaw=chase_angle(c->hx,c->hy,tx,ty);
 }
 /* Aim the ball at the chosen point. Look one observation ahead so a
  * nose swinging past that point cannot release on a fleeting alignment. */
 const double turn_step=penalty_clip(c->heading_step,-12.,12.);
 const double projected_yaw=yaw-turn_step;
 const double tolerance=penalty_clip(atan2(4.,d)/WHEEL_RAD,2.5,6.);
 if(fore<=0.)return -2;
 const double turn=penalty_clip(.8*turn_step,-7.,7.)*WHEEL_RAD;
 const double next_hx=c->hx*cos(turn)-c->hy*sin(turn);
 const double next_hy=c->hy*cos(turn)+c->hx*sin(turn);
 const int in_guides=fore>0. && fabs(ball_side)<=MATCH_FORK_HALF_WINDOW_CM;
 const int on_target=fabs(yaw)<=4.5 && fabs(projected_yaw)<=tolerance;
 const int rolling_aim=fabs(yaw)<=9. && fabs(turn_step)<=8. &&
                       match_goal_ray(c,next_hx,next_hy,gy);
 if(!center_turn && in_guides && (on_target || rolling_aim) &&
    match_ball_lane(c,tx/d,ty/d,d) && match_ball_lane(c,c->hx,c->hy,fmin(d,15.))){
  c->planned_bx=c->bx;c->planned_by=c->by;
  c->kick_x=tx/d;c->kick_y=ty/d;c->match_outlet_distance=d;
  fprintf(stderr,"Match 15: rolling launch at goal (%.1f, %.1f) cm, fork offset %+.1f cm, yaw %+.1f deg, projected %+.1f deg.\n",
          gx,gy,ball_side,yaw,projected_yaw);
  return 1;
 }
 if(loose)return match_pursue_forward(ai);
 const int lease=match_carry_lease(ai,fabs(yaw)>25.?180:130);
 if(!lease)return match_forward_arc(ai,yaw,68.);
 /* A larger wheel differential turns the nose promptly without reversing.
  * Taper the differential near the mouth to avoid swinging past the shot. */
 /* Ease off as the turn closes. Do not countersteer solely because the
  * last image reported a large turn while the target is still on this side. */
 const double closing=penalty_clip(copysign(1.,yaw)*turn_step,0.,12.);
 const double remaining=fmax(0.,fabs(yaw)-1.2*closing);
 const double steer=copysign(fmin(30.,1.28*remaining),yaw);
 /* On a large heading change keep the same wheel differential while
  * reducing forward travel, so the bar turns around the nearby ball. */
 const double forward=43.-11.*penalty_clip((fabs(yaw)-12.)/20.,0.,1.);
 return chase_pulse(ai,forward+steer,forward-steer,lease);
}

static void match_brake(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->brake_confirmed && !c->pulse_active)return;
 if(BT_chase_brake()!=0){chase_recover(ai,"competition brake not acknowledged");return;}
 c->pulse_active=0;c->brake_confirmed=1;
}

/* Return the path length to a legal blocking point. A clear perpendicular
 * needs no graph search; a screened lane uses the same visibility graph
 * as an attacking route around the ball and the other robot. */
static void match_guard_candidate(struct RoboAI *ai,double x,double y,double *best)
{
 struct ChaseData *c=&ai->st.chase;
 const double direct=hypot(x-c->rx,y-c->ry);
 const double clearance=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
 if(direct>=*best || !chase_inside(x,y) ||
    hypot(x-c->bx,y-c->by)<clearance+BALL_RADIUS_CM+.5 ||
    (c->opponent && hypot(x-c->ox,y-c->oy)<clearance+opponent_radius(c)+.5))return;
 double xs[CHASE_ROUTE_MAX],ys[CHASE_ROUTE_MAX];
 xs[0]=x;ys[0]=y;
 int count=1;
 xs[0]=x;ys[0]=y;
 if(!chase_clear(ai,c->rx,c->ry,x,y,1) &&
    !chase_route(ai,x,y,xs,ys,&count))return;
 double length=0.,px=c->rx,py=c->ry;
 for(int i=0;i<count;i++){
  length+=hypot(xs[i]-px,ys[i]-py);px=xs[i];py=ys[i];
 }
 if(length>=*best)return;
 *best=length;c->route_count=count;c->route_index=0;
 memcpy(c->route_x,xs,count*sizeof(*xs));memcpy(c->route_y,ys,count*sizeof(*ys));
 c->match_guard_x=x;c->match_guard_y=y;
}

static void match_plan_guard(struct RoboAI *ai,double bx,double by,double min_depth)
{
 struct ChaseData *c=&ai->st.chase;
 const double margin=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
 const double own=c->goal_dir>0?0.:FIELD_LENGTH_CM,mid=.5*FIELD_WIDTH_CM;
 const double dx=bx-own,dy=by-mid,length=hypot(dx,dy);
 const double ux=dx/fmax(length,.01),uy=dy/fmax(length,.01);
 const double foot=(c->rx-own)*ux+(c->ry-mid)*uy;
 /* Clip the segment to points at which the entire robot fits. Reserve
  * room at the ball end for an opponent in possession. */
 const double lo=min_depth/fmax(fabs(ux),.001);
 double hi=fmin(length-margin-BALL_RADIUS_CM-1.,
                (FIELD_LENGTH_CM-margin)/fmax(fabs(ux),.001));
 if(fabs(uy)>.001)hi=fmin(hi,(mid-margin)/fabs(uy));
 double best=INFINITY;
 c->route_count=0;c->route_index=0;c->match_guard_x=NAN;
 if(lo<=hi){
  const double t=penalty_clip(foot,lo,hi);
  const double x=own+t*ux,y=mid+t*uy;
  match_guard_candidate(ai,x,y,&best);
  if(c->route_count==1)return; // A straight segment to the perpendicular foot is shortest.
  /* The closest feasible point can be at the edge of the opponent's
   * exclusion circle. Try the exact intersections before other paths. */
  if(c->opponent){
   const double ox=c->ox-own,oy=c->oy-mid,along=ux*ox+uy*oy,lateral=ux*oy-uy*ox;
   const double radius=margin+opponent_radius(c)+1.;
   if(fabs(lateral)<radius){
    const double width=sqrt(radius*radius-lateral*lateral);
    for(int sign=-1;sign<=1;sign+=2){
     const double edge=penalty_clip(along+sign*width,lo,hi);
     match_guard_candidate(ai,own+edge*ux,mid+edge*uy,&best);
    }
   }
  }
  const int steps=(int)ceil((hi-lo)/5.);
  for(int i=0;i<=steps;i++){
   const double s=lo+(hi-lo)*i/(steps?steps:1);
   match_guard_candidate(ai,own+s*ux,mid+s*uy,&best);
  }
 }
 if(c->route_count)return;
 /* A ball deep against our end or a robot filling the entire shooting
  * lane leaves no on-line stance. Cover the nearest accessible flank. */
 const double x=own+c->goal_dir*min_depth;
 const double y=penalty_clip(mid+dy*penalty_clip(min_depth/fmax(.01,fabs(dx)),0.,1.),
                             margin,FIELD_WIDTH_CM-margin);
 for(int i=0;i<=8;i++){
  const double offset=((i+1)/2)*(i%2?1.:-1.)*.5*margin;
  match_guard_candidate(ai,x,penalty_clip(y+offset,margin,FIELD_WIDTH_CM-margin),&best);
 }
}

/* Hold the block when translation is screened. Rotate the fork toward
 * the ball only when the complete turn clears the boards and defender. */
static bool match_active_attempt(RoboAI *ai,bool release);
static void match_retry_or_hold(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 if(c->match_mode && c->heading_confirmed && c->goal_dir && c->match_ball_seen_at==c->now &&
    match_wall_probe(ai))return;
 match_brake(ai);
}

static void match_face_from_guard(struct RoboAI *ai,double bearing)
{
 if(fabs(bearing)>5.){
  const double swing=copysign(penalty_clip(30.+.45*fabs(bearing),34.,65.),bearing);
  const int ms=fabs(bearing)>30.?180:120;
  if(match_dribble_arc(ai,swing,-swing,ms)){
   const int result=chase_pulse_command(ai,swing,-swing,ms,1);
   if(result==0)return;
   if(result==-1){chase_recover(ai,"guard turn not acknowledged");return;}
  }
 }
 match_retry_or_hold(ai);
}

static void match_track_from_guard(struct RoboAI *ai)
{
 const struct ChaseData *c=&ai->st.chase;
 match_face_from_guard(ai,chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry));
}

/* Once between the ball and our goal, advance along that segment. A
 * moving carrier can shift the segment each image. Leave pressure mode
 * and intercept again if our body no longer covers the shooting lane. */
static int match_press_from_guard(struct RoboAI *ai,double bx,double by,double min_depth)
{
 struct ChaseData *c=&ai->st.chase;
 const double own=c->goal_dir>0?0.:FIELD_LENGTH_CM,mid=.5*FIELD_WIDTH_CM;
 const double dx=bx-own,dy=by-mid,length=hypot(dx,dy);
 if(length<1.)return 0;
 const double ux=dx/length,uy=dy/length;
 const double along=(c->rx-own)*ux+(c->ry-mid)*uy;
 const double offset=(c->ry-mid)*ux-(c->rx-own)*uy;
 if(along<=0. || along>=length || (c->rx-own)*c->goal_dir<min_depth-TARGET_ARRIVAL_CM ||
    fabs(offset)>(c->match_challenging?9.:7.))return 0;

 const double ball_range=hypot(c->bx-c->rx,c->by-c->ry);
 if(ball_range<1.)return 0;
 const double face=chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
 if(fabs(face)>12.){
  const double spin=copysign(100.,face);
  const int turn_ms=(int)penalty_clip(1000.*fabs(face)*WHEEL_RAD*9./CHASE_MAX_SPEED_CM_S,55.,180.);
  for(int ms:{turn_ms,turn_ms/2}){
   if(!match_dribble_arc(ai,spin,-spin,ms,MATCH_CONTACT_ARC,true))continue;
   if(chase_send_pulse(ai,spin,-spin,ms,1,1,false,false,true)<0)
    chase_recover(ai,"defensive face-ball pivot not acknowledged");
   return 1;
  }
 }
 const double contact=c->marker_to_bar+BALL_RADIUS_CM;
 const double fx=(c->bx-c->rx)/ball_range,fy=(c->by-c->ry)/ball_range;
 /* Is the ball exposed on our side of the carrier? Use the measured
  * ball for the take, and the predicted line only to close distance. */
 const int exposed=c->opponent && c->match_opp_seen==c->now &&
     (c->ox-c->bx)*fx+(c->oy-c->by)*fy>BALL_RADIUS_CM &&
     ball_range<=contact+17.;
 const int phase=exposed?2:1;
 if(c->match_challenging!=phase)
  fprintf(stderr,"Match 10: %s, line offset %+.1f cm, ball range %.1f cm.\n",
          exposed?"challenging exposed ball":"closing along ball-to-own-goal line",offset,ball_range);
 c->match_challenging=phase;c->route_count=0;c->plan_started=-1.;
 const double look=fmin(length,along+20.);
 const double tx=exposed?c->bx:own+look*ux,ty=exposed?c->by:mid+look*uy;
 const double bearing=chase_angle(c->hx,c->hy,tx-c->rx,ty-c->ry);
 /* A shielded ball leaves room for the fork to stay in the passing
  * lane. If it rolls out, use the same frame to close the last gap. */
 const double room=exposed?ball_range-contact+2.:length-along-contact-5.;
 if(room>1. && fabs(bearing)<48.){
  const double base=fmin(penalty_clip(42.+3.*room,42.,100.),
                         exposed?match_pickup_limit(c,ball_range):100.);
  const double steer=penalty_clip(1.45*bearing-.45*c->heading_step,-.75*base,.75*base);
  const double left=base+fmin(0.,steer),right=base-fmax(0.,steer);
  const int ms=(int)penalty_clip(1000.*room/(CHASE_MAX_SPEED_CM_S*base*.01),65.,220.);
  /* At fork range a long pulse can overshoot the ball. Try a shorter,
   * slower take before holding a lane that still has room to advance. */
  for(int pace=0;pace<2;pace++){
   const double scale=pace?fmin(1.,(exposed?22.:28.)/base):1.;
   for(int lease=pace?100:ms;lease>=60;lease-=40){
    if(!match_dribble_arc(ai,left*scale,right*scale,lease))continue;
    if(chase_pulse_command(ai,left*scale,right*scale,lease,1)==-1)
     chase_recover(ai,"guard pressure drive not acknowledged");
    return 1;
   }
  }
 }
 match_face_from_guard(ai,bearing);
 return 1;
}

// Probe physically feasible motions. At our goal, rank the velocity of the
// contact point on the chassis, including the tangential velocity of a fork.
static bool match_inside_own_mouth_zone(const ChaseData *c)
{
 const double own=c->goal_dir>0?0.:FIELD_LENGTH_CM;
 return c->goal_dir && fabs(c->bx-own)<=12. &&
        fabs(c->by-.5*FIELD_WIDTH_CM)<=.5*CHASE_GOAL_WIDTH_CM+BALL_RADIUS_CM;
}

// Last resort after a rejected route. A conservative board estimate may
// veto the route, but only observed lack of chassis motion warrants retreat.
static bool match_wall_probe(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 auto &w=wall_probe;
 if(!c->match_mode || !c->heading_confirmed || !c->goal_dir || ai->st.state==290 ||
    c->now<=0. || c->last_seen!=c->now || c->match_ball_seen_at!=c->now){
  w={};return false;
 }
 if(w.active && (c->now<w.last || c->now-w.last>.35 || hypot(c->bx-w.bx,c->by-w.by)>4. ||
    (w.release_until>0. ? c->now>=w.release_until :
     (hypot(c->rx-w.x,c->ry-w.y)>2. || c->hx*w.hx+c->hy*w.hy<cos(8.*WHEEL_RAD))))){
  w={};attempts={};return false; // Replan using this observation.
 }
 if(!w.active){
  w={};w.active=true;w.x=c->rx;w.y=c->ry;w.hx=c->hx;w.hy=c->hy;
  w.bx=c->bx;w.by=c->by;w.last=c->now;attempts={};
  fprintf(stderr,"Match: trying physical turn toward ball.\n");
 }
 w.driven+=fmax(0.,fmin(c->now,w.covered)-w.last);
 w.last=c->now;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=c->hx*dy-c->hy*dx;
 const double yaw=chase_angle(c->hx,c->hy,dx,dy);
 double sign=copysign(1.,yaw);
 const double arm=fore-match_axle_offset(c);
 const bool own_contact=match_inside_own_mouth_zone(c) &&
    hypot(arm,side)<=c->marker_to_bar+BALL_RADIUS_CM+6.;
 // Choose the swing whose contacting arm moves away from our goal.
 const double sweep_x=-side*c->hx-arm*c->hy;
 if(own_contact && sign*sweep_x*c->goal_dir<0.)sign=-sign;
 double l=36.*sign,r=-l;
 int ms=210;
 if(!w.release_until && w.driven+1e-6>=.8){
  w.release_until=c->now+MATCH_STALL_RELEASE_MS*.001;
  fprintf(stderr,"Match: physical turn stalled %.2f s; changing angle for %d ms.\n",
          w.driven,MATCH_STALL_RELEASE_MS);
 }
 if(w.release_until){
  const double mean=own_contact && (fore<0. || c->hx*c->goal_dir>0.)?32.:-32.;
  // If backing into the ball at our goal, move the nose away first.
  l=mean+sign*12.;r=mean-sign*12.;
  if(own_contact && fore<0.)l=r=32.;
  else if(own_contact && (mean*c->hx+sign*24./18.*sweep_x)*c->goal_dir<0.){
   l=36.*sign;r=-l;
  }
  ms=(int)fmin(ms,ceil(1000.*(w.release_until-c->now)));
 }
 match_boost_pivot(l,r); // This physical probe bypasses the normal wheel mixer.
 if(chase_send_pulse(ai,l,r,ms,1,1,false,false,true)<0){
  w={};chase_recover(ai,"physical wall probe not acknowledged");
 }else w.covered=c->pulse_until;
 return true;
}

// A straight forward translation separates the rear face from a ball
// behind it. Use camera-measured separation before allowing the fork to swing.
static bool match_clear_rear_at_goal(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 if(!match_inside_own_mouth_zone(c) || c->match_ball_seen_at!=c->now){
  rear_clear=REAR_IDLE;return false;
 }
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=c->hx*dx+c->hy*dy,side=c->hx*dy-c->hy*dx;
 const double axle=match_axle_offset(c);
 const double distance=hypot(fore-axle,side);
 const double front=c->marker_to_bar-PENALTY_BAR_REACH_CM+CHASE_FRONT_EDGE_TO_TIPS_CM-axle;
 const double radius=hypot(fmax(front,CHASE_WALL_BODY_REAR_CM),
                           fmax(CHASE_WALL_TIP_HALF_CM,CHASE_WALL_BODY_HALF_CM))+BALL_RADIUS_CM;
 if(rear_clear==REAR_IDLE){
  if(fore>=0. || fabs(side)>CHASE_WALL_BODY_HALF_CM+BALL_RADIUS_CM+2. ||
     distance>radius+1.)return false;
  rear_clear=REAR_ADVANCE;rear_clear_at=c->now;rear_clear_dist=distance;
  attempts={};side_retake=SIDE_IDLE;
  fprintf(stderr,"Match: ball behind at own goal; advancing to clear rear.\n");
 }
 if(distance>radius+18. || (rear_clear==REAR_ADVANCE && fore>=0.)){
  rear_clear=REAR_IDLE;return false;
 }
 if(distance>=radius+2.)rear_clear=REAR_FACE;
 if(rear_clear==REAR_FACE && distance<radius && fore<0.)rear_clear=REAR_ADVANCE;
 if(rear_clear==REAR_FACE){
  const double yaw=chase_angle(c->hx,c->hy,dx,dy);
  if(fabs(yaw)<=25. || distance<radius){rear_clear=REAR_IDLE;return false;}
  const double spin=copysign(22.,yaw);
  for(int ms:{120,70}){
   if(!match_dribble_arc(ai,spin,-spin,ms,MATCH_TIGHT_PASS))continue;
   if(chase_send_pulse(ai,spin,-spin,ms,1,1,false,false)<0)
    chase_recover(ai,"goal-line realignment not acknowledged");
   return true;
  }
 }else{
  if(distance>rear_clear_dist+2.){rear_clear_at=c->now;rear_clear_dist=distance;}
  if(c->now-rear_clear_at>=.8){
   // Give the regular escape planner a turn if forward travel really stalled.
   rear_clear_at=c->now;rear_clear_dist=distance;return false;
  }
  for(int ms:{150,90,55}){
   if(!match_dribble_arc(ai,40.,40.,ms,MATCH_TIGHT_PASS))continue;
   if(chase_send_pulse(ai,40.,40.,ms,1,1,false,false)<0)
    chase_recover(ai,"goal-line forward clearance not acknowledged");
   return true;
  }
 }
 return false;
}

static bool match_active_attempt(RoboAI *ai,bool release)
{
 ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry,range=hypot(dx,dy);
 const double fore=dx*c->hx+dy*c->hy,side=dy*c->hx-dx*c->hy;
 const double axle=match_axle_offset(c);
 const double bearing=chase_angle(c->hx,c->hy,dx,dy);
 const bool mouth=match_inside_own_mouth_zone(c);
 const double tip=c->marker_to_bar-PENALTY_BAR_REACH_CM+CHASE_FRONT_EDGE_TO_TIPS_CM;
 const bool contact=fore>=axle-CHASE_WALL_BODY_REAR_CM-BALL_RADIUS_CM-3. &&
     fore<=tip+BALL_RADIUS_CM+3. && fabs(side)<=CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM+3.;
 if(release && fore<0. && fabs(side)<CHASE_WALL_BODY_HALF_CM+BALL_RADIUS_CM &&
    range<CHASE_WALL_BODY_REAR_CM+BALL_RADIUS_CM+12.)return false;
 const double outward=c->by>=.5*FIELD_WIDTH_CM?1.:-1.;
 const double drives[][2]={{56,56},{52,24},{24,52},{50,5},{5,50},{27,-27},{-27,27}};
 const double retreats[][2]={{-35,-35},{-38,-20},{-20,-38}};
 const double (*choices)[2]=release?retreats:drives;
 const int count=release?3:7;
 for(int horizon:{150,90}){
  const int ms=release?4*horizon:horizon;
  double best=-INFINITY,left=0.,right=0.;
  for(int i=0;i<count;i++){
   double l=choices[i][0],r=choices[i][1];
   if(!match_dribble_arc(ai,l,r,ms,MATCH_CORNER_ENTRY))continue;
   match_wheel_command(ai,l,r);
   double speed=.5*(l+r),omega=(l-r)/18.;
   double vx=(speed-omega*side)*c->hx-omega*(fore-axle)*c->hy;
   double vy=(speed-omega*side)*c->hy+omega*(fore-axle)*c->hx;
   double score=speed*cos(bearing*WHEEL_RAD)+
                (l-r)*penalty_clip(bearing/60.,-1.,1.);
   if(!release && attempts.failures)score+=.3*fabs(l-r);
   if(release)score=-speed;
   if(mouth && contact){
    const double away=c->goal_dir*vx;
    if(away < -0.01)continue;
    if(!release)score=away+.85*outward*vy+(attempts.failures?.15*fabs(l-r):0.);
   }
   if(score>best){best=score;left=choices[i][0];right=choices[i][1];}
  }
  if(isfinite(best)){
   if(chase_send_pulse(ai,left,right,ms,1,1,false,false)<0)
    chase_recover(ai,"active match attempt not acknowledged");
   return true;
  }
 }
 return false;
}

// Two observation windows without translation, rotation or ball movement.
// Keep sampling across tactic changes, but never across tracking loss.
static bool match_rush_open_ball(RoboAI *ai,double gap,double bearing);
static bool match_retry_stall(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 if(attempts.awaiting_retry){
  if(c->now<attempts.release_until)return true;
  // Replan from this image. Give a clear, aligned loose ball a direct run.
  if(ai->st.state==214 && c->match_ball_seen_at==c->now && c->last_seen==c->now){
   const double dx=c->bx-c->rx,dy=c->by-c->ry;
   const double yaw=chase_angle(c->hx,c->hy,dx,dy);
   const double gap=dx*c->hx+dy*c->hy-c->marker_to_bar-BALL_RADIUS_CM;
   if(fabs(yaw)<=16. && match_rush_open_ball(ai,gap,yaw))return true;
  }
  return false;
 }
 if(!attempts.last || c->now-attempts.last>.35 || c->now<attempts.last)attempts={};
 attempts.last=c->now;
 // Measure alignment against the same ball position for both headings.
 // A moving ball alone must not earn credit for a steering correction.
 const double ref_x=attempts.bx-attempts.rx,ref_y=attempts.by-attempts.ry;
 const double initial=fabs(chase_angle(attempts.hx,attempts.hy,ref_x,ref_y));
 const bool aimed_closer=(ai->st.state==214 || ball_pivot.last>0.) &&
     attempts.since && initial<=20. &&
     initial-fabs(chase_angle(c->hx,c->hy,ref_x,ref_y))>=4.;
 if(!attempts.since || aimed_closer || hypot(c->rx-attempts.rx,c->ry-attempts.ry)>2. ||
    hypot(c->bx-attempts.bx,c->by-attempts.by)>2. ||
    c->hx*attempts.hx+c->hy*attempts.hy<cos(12.*WHEEL_RAD)){
  match_start_attempt_window(c);
 }else if(c->now-attempts.since>=.8){
  attempts.since=c->now;
  if(++attempts.failures==1)return match_active_attempt(ai,false);
  if(attempts.failures>=2){
   attempts.failures=0;
   if(match_active_attempt(ai,true)){
    if(ai->st.state==290)return true;
    attempts.awaiting_retry=true;
    attempts.release_until=c->pulse_until;
    ball_pivot={};
    c->match_pivoting=0;
    fprintf(stderr,"Match: repeated stationary attempts; short retreat and retry.\n");
    return true;
   }
  }
 }
 return false;
}

// Already goal-side with the ball trapped between the two robots. Hold the
// shot line with forward pressure rather than chasing a nearby guard waypoint.
static bool match_hold_block(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 if(!c->opponent || c->match_ball_seen_at!=c->now || match_inside_own_mouth_zone(c))
  return false;
 const double own=c->goal_dir>0?0.:FIELD_LENGTH_CM;
 const double gx=c->bx-own,gy=c->by-.5*FIELD_WIDTH_CM,length=hypot(gx,gy);
 if(length<1.)return false;
 const double ux=gx/length,uy=gy/length;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double ahead=dx*ux+dy*uy,offset=dx*uy-dy*ux;
 const double ox=c->ox-c->bx,oy=c->oy-c->by;
 const double radius=opponent_radius(c);
 if(ahead<=0. || ahead>=length || fabs(offset)>8. ||
    c->hx*ux+c->hy*uy<.85 || hypot(dx,dy)>c->marker_to_bar+BALL_RADIUS_CM+8. ||
    ox*ux+oy*uy<0. || hypot(ox,oy)>radius+BALL_RADIUS_CM+6.)return false;
 if(fabs(chase_angle(c->hx,c->hy,dx,dy))>12.)return false;
 const double side=c->hx*dy-c->hy*dx;
 const double trim=penalty_clip(1.4*side,-12.,12.);
 for(int ms:{180,100}){
  const double left=64.+trim,right=64.-trim;
  if(!match_dribble_arc(ai,left,right,ms,MATCH_CONTACT_ARC))continue;
  if(c->match_challenging!=3)
   fprintf(stderr,"Match: holding shot line; forward pressure.\n");
  attempts={};field_sweep_active=0;field_sweep={};
  c->route_count=0;c->match_challenging=3;c->plan_started=-1.;
  if(chase_send_pulse(ai,left,right,ms,1,1,false,false)<0)
   chase_recover(ai,"blocking pressure not acknowledged");
  return true;
 }
 return false;
}

// A jersey-side ball can be moved by the rear corner. In body coordinates
// the tangential velocity of the contact point is proportional to (-side, arm).
static bool match_defensive_tail(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=dy*c->hx-dx*c->hy;
 const double half_marker=fmax(0.,c->marker_to_bar-PENALTY_BAR_REACH_CM);
 const bool threatened=c->opponent && hypot(c->ox-c->bx,c->oy-c->by)<35. &&
                       c->goal_dir*(c->bx-.5*FIELD_LENGTH_CM)<=0.;
 if(c->match_ball_seen_at!=c->now || c->last_seen!=c->now ||
    !(ai->st.state==210 || c->match_defending || threatened) ||
    fore<0. || fore>half_marker || fabs(side)<CHASE_WALL_BODY_HALF_CM-BALL_RADIUS_CM ||
    fabs(side)>CHASE_WALL_BODY_HALF_CM+BALL_RADIUS_CM+2.){
  defensive_tail={};return false;
 }
 auto &w=defensive_tail;
 const double axle=match_axle_offset(c),arm=fore-axle;
 const double tx=-side*c->hx-arm*c->hy,ty=-side*c->hy+arm*c->hx;
 const double sign=copysign(1.,tx*c->goal_dir);
 if(!w.last || c->now-w.last>.3 || c->now<w.last ||
    c->goal_dir*(c->bx-w.x)>2.){
  w={c->now,c->now,c->bx,0.};
  fprintf(stderr,"Match: defensive jersey-side ball; clearing upfield.\n");
 }
 w.last=c->now;
 if(w.release_until && c->now>=w.release_until){
  w.started=c->now;w.release_until=0.;
 }
 if(!w.release_until && c->now-w.started+1e-6>=.8){
  w.release_until=c->now+.28;
  fprintf(stderr,"Match: defensive side ball stalled; attempting straight backoff.\n");
 }
 // Check the contact velocity throughout the pulse. A near-zero upfield
 // component is too ambiguous for a tail stroke; translate to change angle.
 const double left_spin=34.*sign;
 const double angle=(2.*left_spin/18.)*(.01*CHASE_MAX_SPEED_CM_S)*.20;
 const double end_tx=cos(angle)*tx-sin(angle)*ty;
 if(!w.release_until && fmin(sign*c->goal_dir*tx,sign*c->goal_dir*end_tx)>2.){
  if(match_dribble_arc(ai,left_spin,-left_spin,120,MATCH_CONTACT_ARC,true)){
   wall_probe={};side_retake=SIDE_IDLE;
   if(chase_send_pulse(ai,left_spin,-left_spin,120,1,1,false,false,true)<0)
    chase_recover(ai,"defensive tail stroke not acknowledged");
   return true;
  }
 }
 // Preserve the block: release backwards along the chassis only. Keep
 // the brick timer inside the release window even on its final frame.
 if(w.release_until>c->now){
  const int remaining=(int)ceil(1000.*(w.release_until-c->now));
  for(int lease:{140,80,40}){
   const int ms=remaining<lease?remaining:lease;
   if(!match_dribble_arc(ai,-38.,-38.,ms,MATCH_CORNER_ENTRY,true))continue;
   wall_probe={};side_retake=SIDE_IDLE;
   if(chase_send_pulse(ai,-38.,-38.,ms,1,1,false,false,true)<0)
    chase_recover(ai,"defensive backoff not acknowledged");
   return true;
  }
 }
 // A rejected reverse must not fall through into a forward chase or probe.
 match_brake(ai);
 return true;
}

static void match_defend(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double own=c->goal_dir>0?0.:FIELD_LENGTH_CM;
 const double margin=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
 if(ai->st.state!=210){
  /* Replace the previous motor lease in this frame. Every branch below
   * supplies a checked movement or an acknowledged hold. */
  ai->st.state=210;c->entered=c->now;c->frames=0;c->kick_started=0;
  c->match_challenging=c->match_acquiring=c->match_recollecting=0;
  c->route_count=0;c->match_driving=0;c->plan_started=-1.;c->match_guard_near_since=0.;c->match_guard_step_out=0;
  fprintf(stderr,"Match: taking the shortest route to the ball-to-own-goal line.\n");
 }
 if(match_defensive_tail(ai))return;
 if(match_hold_block(ai))return;
 if(match_inside_own_mouth_zone(c) && hypot(c->bx-c->rx,c->by-c->ry)<=c->marker_to_bar+18.){
  if(match_active_attempt(ai,false))return;
  // Do not substitute a goalward push when no outward clearance fits.
  if(c->pulse_active)match_brake(ai);
  return;
 }
 const int in_front=fabs(c->rx-own)<2.*margin && fabs(c->ry-.5*FIELD_WIDTH_CM)<.5*CHASE_GOAL_WIDTH_CM+margin;
 if(!in_front)c->match_guard_near_since=0.;
 else if(c->match_guard_near_since<=0.)c->match_guard_near_since=c->now;
 /* Permit a close interception, then give up that position well before
  * ten seconds at the goal mouth. Stay outside until the attack changes. */
 if(c->match_guard_near_since>0. && c->now-c->match_guard_near_since>5.){
  if(!c->match_guard_step_out)c->plan_started=-1.;
  c->match_guard_step_out=1;
 }
 const double depth=c->match_guard_step_out?2.*margin+2.*TARGET_ARRIVAL_CM:margin+.5;
 const double bx=penalty_clip(c->bx+penalty_clip(.18*c->ball_vx,-5.,5.),0.,FIELD_LENGTH_CM);
 const double by=penalty_clip(c->by+penalty_clip(.18*c->ball_vy,-5.,5.),0.,FIELD_WIDTH_CM);
 /* Rush to the nearest playable point on the shot line. Reverse when
  * that reaches it sooner. Check the actual curved motion in either gear. */
 const double gx=bx-own,gy=by-.5*FIELD_WIDTH_CM,length=hypot(gx,gy);
 if(length>1. && fabs(gx)>1.){
  const double ux=gx/length,uy=gy/length;
  const double far=length-margin-BALL_RADIUS_CM;
  const double near=depth/fabs(ux);
  if(far>=near){
   const double foot=penalty_clip((c->rx-own)*ux+(c->ry-.5*FIELD_WIDTH_CM)*uy,near,far);
   const double dx=own+foot*ux-c->rx,dy=.5*FIELD_WIDTH_CM+foot*uy-c->ry;
   const double dist=hypot(dx,dy);
   if(dist>7.){
    const int gear=c->hx*dx+c->hy*dy>=0.?1:-1;
    const double yaw=chase_angle(gear*c->hx,gear*c->hy,dx,dy);
    const double power=dist>=16.?100.:62.;
    const double trim=penalty_clip(1.35*yaw,-power,power);
    const int lease=(int)penalty_clip(1000.*dist/CHASE_MAX_SPEED_CM_S,80.,210.);
    /* If the carrier cuts across the intercept, test both flanks. */
    const double bends[]={trim,copysign(power,trim),-copysign(power,trim)};
    for(double bend:bends){
     const double left=gear*power+gear*fmin(0.,gear*bend);
     const double right=gear*power-gear*fmax(0.,gear*bend);
     for(int ms=lease;ms>=65;ms-=40){
      if(!match_dribble_arc(ai,left,right,ms,MATCH_TIGHT_PASS))continue;
      if(chase_send_pulse(ai,left,right,ms,1)==-1)chase_recover(ai,"intercept drive not acknowledged");
      c->route_count=0;c->plan_started=-1.;return;
     }
    }
   }
  }
 }
 if(match_press_from_guard(ai,bx,by,depth))return;
 if(c->match_challenging){
  c->match_challenging=0;c->plan_started=-1.;c->route_count=0;
 }
 const int moved=hypot(bx-c->planned_bx,by-c->planned_by)>CHASE_REPLAN_CM ||
                 (c->opponent && hypot(c->ox-c->match_guard_ox,c->oy-c->match_guard_oy)>CHASE_REPLAN_CM);
 const int blocked=c->route_count>0 && !chase_clear(ai,c->rx,c->ry,c->route_x[c->route_index],c->route_y[c->route_index],1);
 if(c->plan_started<0. || moved || blocked || (!c->route_count && c->now-c->plan_started>=.35)){
  match_plan_guard(ai,bx,by,depth);
  c->planned_bx=bx;c->planned_by=by;c->match_guard_ox=c->ox;c->match_guard_oy=c->oy;c->plan_started=c->now;
 }
 if(!c->route_count){match_track_from_guard(ai);return;}
 int index=c->route_index;
 double dx=c->route_x[index]-c->rx,dy=c->route_y[index]-c->ry;
 if(chase_waypoint_ready(ai,hypot(dx,dy))){
  if(index+1>=c->route_count){c->match_driving=0;match_track_from_guard(ai);return;}
  c->route_index=++index;
  dx=c->route_x[index]-c->rx;dy=c->route_y[index]-c->ry;
 }
 /* Prefer a forward intercept. Reverse only for a waypoint well behind us. */
 c->route_reverse=c->hx*dx+c->hy*dy<-.6*hypot(dx,dy);
 const int sign=c->route_reverse?-1:1;
 const double err=chase_angle(sign*c->hx,sign*c->hy,dx,dy),distance=hypot(dx,dy);
 const int wait_ms=(int)fmin(CHASE_ROUTE_LEASE_MS,1000.*distance/CHASE_MAX_SPEED_CM_S);
 int ms=fabs(err)<=24.?chase_lease(ai,wait_ms,1):0;
 /* A carrier may already be inside the planning clearance. A short leg
  * away from it is legal if the ball and both moving bodies stay clear. */
 if(!ms && fabs(err)<=24. && c->opponent &&
    hypot(c->rx-c->ox,c->ry-c->oy)<margin+opponent_radius(c)){
  const int escape_ms=wait_ms<140?wait_ms:140;
  const double step=sign*(CHASE_MAX_SPEED_CM_S*escape_ms*.001+CHASE_STOP_MARGIN_CM);
  if(chase_clear(ai,c->rx,c->ry,c->rx+step*c->hx,c->ry+step*c->hy,1))ms=escape_ms;
 }
 int result;
 /* A shallow approach to an obstacle can allow only a few milliseconds
  * of forward motion. Turn onto the clear leg before attempting it. */
 if(!ms || (ms<80 && ms<wait_ms && fabs(err)>2.)){
  c->match_driving=0;
  if(fabs(err)<=1.){c->route_count=0;match_track_from_guard(ai);return;}
  match_face_from_guard(ai,err);return;
 }else{
  c->match_driving=1;
  const double speed=fmin(100.,40.+6.*distance);
  const double turn=penalty_clip(1.1*err,-21.,21.);
  const double left=penalty_clip(sign*speed+turn,-100.,100.);
  const double right=penalty_clip(sign*speed-turn,-100.,100.);
  while(ms>0 && !match_dribble_arc(ai,left,right,ms))ms-=40;
  if(ms<=0){match_face_from_guard(ai,err);return;}
  result=chase_send_pulse(ai,left,right,ms,1);
 }
 if(result==-1)chase_recover(ai,"competition guard command not acknowledged");
 else if(result==-2){c->route_count=0;match_track_from_guard(ai);}
}

/* Start the next command in the current camera frame. There is no
 * intermediate brake between collecting, turning and the wheel strike. */
static int match_attack(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(ai->st.state==201){
  ai->st.state=214;c->entered=c->now;c->frames=0;
  c->match_acquiring=0;c->match_pivoting=0;
 }
 if(ai->st.state==214){
  /* A recent loss may already have put us back in collection. Replace
   * the next chase pulse with the same inward bend while the ball is ahead. */
  if(c->last_fork_at>0. && c->now>=c->last_fork_at && c->now-c->last_fork_at<=.65){
   const double dx=c->bx-c->rx,dy=c->by-c->ry;
   const double fore=dx*c->hx+dy*c->hy,side=c->hx*dy-c->hy*dx;
   int result;
   if(fore-c->marker_to_bar-BALL_RADIUS_CM>5. &&
      match_turn_before_catch(ai,fore,side,&result))return result;
  }
  const int take=match_collect_ball(ai);
  if(take!=1)return take;
  ai->st.state=215;c->frames=0;c->entered=c->now;match_begin_intake(c);
  if(!match_pick_release(ai,1)){
   return -2;
  }
 }
 const int aligned=match_face_release(ai);
 if(aligned!=1)return aligned;
 ai->st.state=206;c->frames=0;c->kick_started=0;
 fprintf(stderr,"Match 15: aligned %.2f s after take; driving forward with ball.\n",c->now-c->entered);
 c->entered=c->now;
 const int result=execute_safe_push(ai);
 if(result==1){c->kick_started=0;ai->st.state=214;c->match_acquiring=0;
  return match_forward_arc(ai,chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry),58.);}
 return result;
}

/* A blocked pass is a possession contest. Use observed hull clearance, not the
 * larger route-planning margin. A nearby opponent alone is not possession. */
static int match_collision_play(struct RoboAI *ai,int observed,int at_fork,int reachable,int theirs,
                                int carrying,double fore,double side)
{
 struct ChaseData *c=&ai->st.chase;
 if(at_fork)c->last_fork_at=c->now;
 if(!theirs)c->collision_defending=0;
 const int active=ai->st.state==MATCH_COLLISION;
 if(!active && (!observed || !carrying ||
     !(reachable || at_fork || (c->last_fork_at>0. && c->now-c->last_fork_at<=.45))))return 0;
 const double axle=match_axle_offset(c);
 const double gap=match_opponent_gap(c,c->rx+axle*c->hx,c->ry+axle*c->hy,c->hx,c->hy,
      c->ox,c->oy,fmax(c->marker_to_bar-axle,CHASE_WALL_TIP_CM),
      fmax(CHASE_WALL_BODY_HALF_CM,CHASE_WALL_TIP_HALF_CM));
 const double ahead=(c->ox-c->rx)*c->hx+(c->oy-c->ry)*c->hy;
 const int close=observed && ahead>=(active?-3.:0.) && gap<=(active?8.:4.);
 if(!active && !close)return 0;
 if(close)c->collision_seen_at=c->now;
 if(!active){
  if(ai->st.state==214 && (at_fork || reachable))match_begin_intake(c);
  contest_exit={};
  const double opponent_side=c->hx*(c->oy-c->ry)-c->hy*(c->ox-c->rx);
  const double goal_yaw=chase_angle(c->hx,c->hy,(c->goal_dir>0?FIELD_LENGTH_CM:0.)-c->rx,
                                    .5*FIELD_WIDTH_CM-c->ry);
  c->collision_turn=fabs(opponent_side)>2.?(opponent_side>0.?-1:1):(goal_yaw>=0.?1:-1);
  c->collision_progress_at=c->now;c->collision_x=c->rx;c->collision_y=c->ry;
  c->collision_heading=atan2(c->hy,c->hx);
  c->collision_released=0;c->collision_reverse_until=0.;
  c->kick_started=c->match_contact=c->match_acquiring=c->match_recollecting=0;
  c->match_driving=c->match_defending=c->route_count=0;
  ai->st.state=MATCH_COLLISION;c->entered=c->now;c->frames=0;
  fprintf(stderr,"Match 21: close contest, estimated hull gap %.1f cm, fork offset %+.1f cm.\n",gap,side);
 }
 if(c->match_ball_seen_at!=c->now){
  c->collision_theirs_since=0.;match_brake(ai);return 1;
 }
 const int playable=at_fork || (close && reachable);

 if(theirs && !playable){
  fprintf(stderr,"Match 21: opponent possession confirmed; intercepting goal line.\n");
  c->collision_defending=c->match_defending=1;c->match_challenging=0;
  match_defend(ai);return 1;
 }
 if(!close && !theirs && (observed || c->now-c->collision_seen_at>.35) &&
    (at_fork || c->now-c->collision_seen_at>.50)){
  ai->st.state=214;c->entered=c->now;c->frames=0;c->match_acquiring=0;
  contest_exit={at_fork!=0,0};
  if(at_fork){
   edge_strike={};corner_sweep={};ball_pivot={};field_sweep_active=0;field_sweep={};
   fprintf(stderr,"Match 21: separated with ball in fork; keeping goal priority.\n");
  }else fprintf(stderr,"Match 21: separated; resuming attack.\n");
  return 0;
 }
 /* One short release per encounter. A timed reverse must never be renewed
  * by each new image, and the next image can veto it if the space closes. */
 if(playable)c->collision_reverse_until=0.;
 if(c->now<c->collision_reverse_until){
  const int remaining=(int)ceil(1000.*(c->collision_reverse_until-c->now));
  if(match_dribble_arc(ai,c->match_drive_mean+.5*c->match_drive_diff,
                         c->match_drive_mean-.5*c->match_drive_diff,remaining,MATCH_NORMAL_ARC,true))return 1;
  c->collision_reverse_until=0.;match_brake(ai);
  if(ai->st.state==290)return 1;
 }
 int result=-2;
 /* Motor duty can be high while the two bodies are wedged. Give a new
  * arc time to work, then try a tighter shoulder turn before backing off. */
 const double heading=atan2(c->hy,c->hx);
 const int progressed=hypot(c->rx-c->collision_x,c->ry-c->collision_y)>2. ||
     fabs(remainder(heading-c->collision_heading,2.*M_PI))>.16;
 const int stalled=!progressed && c->now-c->collision_progress_at>=.45;
 if(progressed || stalled){
  c->collision_progress_at=c->now;c->collision_x=c->rx;c->collision_y=c->ry;
  c->collision_heading=heading;
 }
 /* A loose ball just outside a fork wing is still reachable by turning.
  * In a close contest the route planner's opponent buffer hides that turn. */
 const int beside_wing=fore>0. && fabs(fore-c->marker_to_bar-BALL_RADIUS_CM)<=15. &&
                       fabs(side)<=CHASE_WALL_TIP_HALF_CM+2.*BALL_RADIUS_CM;
 if(progressed)c->frames=0;
 if(stalled)c->frames=1;
 if(close && !theirs && (beside_wing || playable) &&
    (c->frames || (!playable && fabs(side)>MATCH_FORK_HALF_WINDOW_CM))){
  const double sign=fabs(side)>3.?copysign(1.,side):c->collision_turn;
  /* Bring the near wing to the ball. A pivot also fits when the forward
   * arc would run into the boards. Actual hull-to-board checks still apply. */
  const double wheels[][2]={{68.,12.},{54.,0.},{38.,-38.}};
  for(int lease:{150,95})for(const auto &w:wheels){
   const double l=sign>0.?w[0]:w[1],r=sign>0.?w[1]:w[0];
   if(!match_dribble_arc(ai,l,r,lease,MATCH_CONTACT_ARC))continue;
   result=chase_pulse_command(ai,l,r,lease,1);
   if(result==-2)continue;
   if(result==-1)chase_recover(ai,"contest retake not acknowledged");
   else if(c->last_speed_report==c->now)
    fprintf(stderr,"Match 21: turning fork to contested ball, lateral %+.1f cm.\n",side);
   return 1;
  }
 }
 /* At an observed contest, drive through the playable ball with a rolling
  * turn. The two estimated hulls already touch, so only the board constrains
  * these short pressure arcs. Renew on every image, including a stalled pose. */
 if(close && playable){
  if(stalled)c->collision_turn=-c->collision_turn;
  const double turn=fabs(side)>.75*MATCH_FORK_HALF_WINDOW_CM?
        penalty_clip(3.*side,-40.,40.):34.*c->collision_turn;
  const double turns[]={turn,.5*turn,-turn};
  const int leases[]={230,145};
  for(int lease:leases)for(double bend:turns){
   const double l=62.+.5*bend,r=62.-.5*bend;
   if(!match_dribble_arc(ai,l,r,lease,MATCH_CONTACT_ARC))continue;
   result=chase_pulse_command(ai,l,r,lease,1);
   if(result==-1)chase_recover(ai,"contest drive not acknowledged");
   return 1;
  }
 }
 if(stalled && at_fork){
  const double l=c->collision_turn>0?62.:8.,r=70.-l;
  if(match_dribble_arc(ai,l,r,165))result=chase_pulse_command(ai,l,r,165,1);
  else c->collision_turn=-c->collision_turn;
 }
 if(!stalled && (at_fork || (reachable && !theirs))){
  const double yaw=at_fork?38.*c->collision_turn:chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
  result=match_rolling_pass(ai,yaw,0);
  if(result==-2 && fabs(side)<MATCH_FORK_HALF_WINDOW_CM && match_dribble_arc(ai,72.,72.,165))
   result=chase_pulse_command(ai,72.,72.,165,1);
 }
 if(result==-2 && at_fork){
  /* Keep a playable shoulder at real contact instead of releasing the ball
   * just because the wider planning buffer is occupied. */
  match_forward_carry(ai,64.,42.*c->collision_turn,&result);
 }
 if(result==-2){
  /* Swing back to a loose ball, or peel out on the chosen side when held.
   * A rearward ball needs rotation before any forward chase. */
  const double bearing=chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
  double diff=at_fork?55.*c->collision_turn:penalty_clip(1.4*bearing,-64.,64.);
  const double outer=at_fork || fabs(bearing)>45.?62.:82.;
  const double left=outer+fmin(0.,diff),right=outer-fmax(0.,diff);
  if(!at_fork && fabs(bearing)>75. && match_dribble_arc(ai,diff,-diff,130))
   result=chase_pulse_command(ai,diff,-diff,130,1);
  if(result==-2 && match_dribble_arc(ai,left,right,180))
   result=chase_pulse_command(ai,left,right,180,1);
  if(result==-2 && fabs(bearing)<50. && match_dribble_arc(ai,60.,60.,140))
   result=chase_pulse_command(ai,60.,60.,140,1);
  if(result==-2){
   const double sign=diff>=0.?1.:-1.;
   for(int i=0;i<2 && result==-2;i++){
    const double l=(i?-sign:sign)>0.?58.:0.,r=58.-l;
    if(match_dribble_arc(ai,l,r,120))result=chase_pulse_command(ai,l,r,120,1);
   }
  }
 }
 if(result==-2)result=match_start_field_sweep(ai);
 if(result==-1)chase_recover(ai,"collision recovery drive not acknowledged");
 return 1;
}

/* Aim the contacted part of the fork along a board and back into play.
 * Coordinates here are the measured ball centre, not the robot marker. */
/* Predict where a straight push from the ball would cross the goal line. */
static double match_mouth_distance(const struct ChaseData *c)
{
 const double depth=c->bx-(c->goal_dir>0?FIELD_LENGTH_CM:0.);
 const double outside=fmax(0.,fabs(c->by-.5*FIELD_WIDTH_CM)-.5*CHASE_GOAL_WIDTH_CM);
 return hypot(depth,outside);
}

static int match_near_goal_miss(const struct ChaseData *c,double fore,double side)
{
 const double depth=c->goal_dir>0?FIELD_LENGTH_CM-c->bx:c->bx;
 const double mid=.5*FIELD_WIDTH_CM;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 if(c->match_ball_seen_at!=c->now || match_mouth_distance(c)>22. ||
    fabs(c->by-mid)>.5*CHASE_GOAL_WIDTH_CM+10. || fore<=0. ||
    gap< -8. || gap>8. || fabs(side)>CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM)return 0;
 const double toward=c->goal_dir*c->hx;
 if(toward<=.05)return 1;
 const double crossing=c->by+fmax(depth,0.)*c->hy/toward;
 return fabs(crossing-mid)>.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM-1.;
}

static int match_corner_ball_near(const struct ChaseData *c)
{
 const double hold=corner_sweep.last>0. || corner_sweep.reverse_until>c->now?4.:0.;
 const double end=fmin(c->bx,FIELD_LENGTH_CM-c->bx);
 const double side=fmin(c->by,FIELD_WIDTH_CM-c->by);
 // A ball can roll along one board beyond the central corner square.
 // Keep using measured wing clearance along that strip.
 const bool corner=(end<=16.+hold && side<=16.+hold) ||
     (fmin(end,side)<=8.+hold && fmax(end,side)<=22.+hold);
 return c->heading_confirmed && c->goal_dir && c->match_ball_seen_at==c->now &&
    corner && hypot(c->bx-c->rx,c->by-c->ry)<=c->marker_to_bar+19.+hold;
}

// Follow a nearby touchline ball through collection, contact and release.
static bool match_touchline_ball_near(const RoboAI *ai)
{
 const ChaseData *c=&ai->st.chase;
 const bool active=ai->st.state==MATCH_EDGE_SWEEP;
 return c->heading_confirmed && c->goal_dir && c->match_ball_seen_at==c->now &&
        fmin(c->by,FIELD_WIDTH_CM-c->by)<=(active?21.:15.) &&
        hypot(c->bx-c->rx,c->by-c->ry)<=c->marker_to_bar+(active?23.:19.);
}

/* Measure only time covered by acknowledged sweep commands on consecutive
 * camera frames. Translating or rotating enough starts a new stationary window. */
/* Locate the visible ball relative to the crossbar and the nearer sloping
 * arm. Translate the measured fork geometry with the current marker length. */
static double match_fork_clearance(const ChaseData *c,double fore,double side)
{
 const double shift=c->marker_to_bar-PENALTY_BAR_REACH_CM-CHASE_MARKER_TO_FRONT_EDGE_CM;
 const double base=shift+PENALTY_MARKER_TO_AXLE_FORWARD_CM+CHASE_WALL_BASE_CM;
 const double tip=shift+CHASE_MARKER_TO_FRONT_EDGE_CM+CHASE_FRONT_EDGE_TO_TIPS_CM;
 const double y=fabs(side);
 const double bar=hypot(fore-base,fmax(0.,y-CHASE_WALL_BASE_HALF_CM));
 const double arm=chase_segment_distance(base,CHASE_WALL_BASE_HALF_CM,tip,CHASE_WALL_TIP_HALF_CM,fore,y);
 return fmin(bar,arm)-BALL_RADIUS_CM-CHASE_WALL_ROD_RADIUS_CM;
}

/* Choose a checked forward arc by the distance the physical fork closes
 * in one lease. Include a straight entry for a ball aligned with the bar. */
// Signed clearance includes the ball and rod radii. Require estimated
// overlap before the first stroke to allow for camera-to-fork error.
static constexpr double MATCH_SWEEP_ENTRY_CM=-1.25;

static int match_corner_approach(RoboAI *ai,double fore,double side,double room,
                                 double *left,double *right,int *ms)
{
 const ChaseData *c=&ai->st.chase;
 const double axle=match_axle_offset(c);
 const double power=penalty_clip(15.+1.5*room,15.,60.);
 const double trims[]={0.,.35,-.35,.75,-.75,1.,-1.};
 double best=0.;
 for(double duty:{power,14.})for(int lease:{150,90,55})for(double trim:trims){
  if(room<=6. && lease>90)continue;
  const double l=duty*(1.+fmin(0.,trim)),r=duty*(1.-fmax(0.,trim));
  if(!match_dribble_arc(ai,l,r,lease,MATCH_CORNER_ENTRY))continue;
  double ml=l,mr=r;match_wheel_command(ai,ml,mr);
  const double k=.01*CHASE_MAX_SPEED_CM_S*lease*.001;
  const double a=k*(ml-mr)/18.,cs=cos(a),sn=sin(a),d=k*(ml+mr)*.5;
  const double x=fore-axle-(fabs(a)<1e-6?d:d*sn/a);
  const double y=side-(fabs(a)<1e-6?0.:d*(1.-cs)/a);
  const double after=match_fork_clearance(c,axle+x*cs+y*sn,y*cs-x*sn);
  const double score=room-fmax(MATCH_SWEEP_ENTRY_CM,after)-.15*fabs(trim);
  if(trim==0. && fore>0. && fabs(side)<=CHASE_WALL_BASE_HALF_CM && score>.25){
   *left=l;*right=r;*ms=lease;return 1;
  }
  if(score>best){best=score;*left=l;*right=r;*ms=lease;}
 }
 return best>0.;
}

/* Positive x is the attacking direction only when defending the left end.
 * Use the ball position, not jersey colour, to choose the nearer touchline. */
static bool match_own_end_ball(const ChaseData *c)
{
 return c->goal_dir && (c->goal_dir>0.?c->bx:FIELD_LENGTH_CM-c->bx)<=21.;
}

/* Once a wing makes contact, finish a short stroke through small changes
 * in the measured gap. A clearly separated ball needs a new approach. */
static bool match_corner_contact(const CornerSweepWatch &w,double room,double now)
{
 return room<=MATCH_SWEEP_ENTRY_CM ||
        (w.stroke_sign!=0. && now>=w.last && now-w.last<=.35 && room<=.5);
}



static int match_try_sweep(struct RoboAI *ai,double fore,double side,int corner,bool align=false)
{
 struct ChaseData *c=&ai->st.chase;
 CornerSweepWatch &w=align?ball_pivot:(corner?corner_sweep:field_sweep);
 const MatchArcMode mode=MATCH_CONTACT_ARC;
 if(w.reverse_until>c->now){
  int ms=(int)ceil(1000.*(w.reverse_until-c->now));
  if(match_dribble_arc(ai,w.left,w.right,ms,w.corner_release?MATCH_CORNER_RELEASE:MATCH_TIGHT_PASS))return 1;
  match_brake(ai);
  if(ai->st.state==290){w={};return 1;}
 }
 if(w.reverse_until>0.){
  /* Use the angle gained by the short retreat before collection can request
   * another release. Stop this follow-through if the ball actually escapes. */
  if(!corner && !align && c->now>=w.reverse_until && c->match_ball_seen_at==c->now && fore>0. &&
     fabs(side)<=CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM &&
     fore<=c->marker_to_bar+BALL_RADIUS_CM+10.){
   const int remaining=(int)floor(1000.*(w.reverse_until+.35-c->now));
   const int ms=remaining<150?remaining:150;
   const double l=w.turn_sign>0.?48.:24.,r=72.-l;
   if(ms>=40 && match_dribble_arc(ai,l,r,ms,MATCH_TIGHT_PASS)){
    if(chase_send_pulse(ai,l,r,ms,1,1)!=0){w={};chase_recover(ai,"retake not acknowledged");}
    return 1;
   }
  }
  w={};
  if(!corner && !align)return 0;
 }
 const double fork_room=match_fork_clearance(c,fore,side);
 const bool corner_contact=corner && !align && fore>0. && fork_room<=3. && match_corner_ball_near(c);
 const double dt=c->now-w.last;
 // With a wing on a corner ball, the chassis can rock around a stationary ball.
 // Credit only powered time; start a fresh attempt when the ball actually moves.
 if(!w.last || dt<=0. || dt>.35 || (!corner_contact && c->now>w.covered_until+.10) ||
    (!corner_contact && (hypot(c->rx-w.x,c->ry-w.y)>2.5 || w.hx*c->hx+w.hy*c->hy<cos(12.*WHEEL_RAD))) ||
    hypot(c->bx-w.bx,c->by-w.by)>2.5){
  if(!corner && !align && w.last){w={};return 0;}
  const bool keep_stroke=!align && !edge_strike.chasing && dt>0. && dt<=.35;
  const double started=w.stroke_started,sign=w.stroke_sign;
  w={};
  if(keep_stroke){w.stroke_started=started;w.stroke_sign=sign;}
  w.x=c->rx;w.y=c->ry;w.hx=c->hx;w.hy=c->hy;w.bx=c->bx;w.by=c->by;
 }else{
  const double driven=fmax(0.,fmin(c->now,w.covered_until)-w.last);
  if(w.approaching)w.approach_time+=driven;
  else w.tried+=driven;
 }
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 const int wing_contact=corner?(!edge_strike.chasing && match_corner_contact(w,fork_room,c->now)):(fore>0. && fabs(gap)<=6. && fabs(side)<=CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM &&
      match_corner_contact(w,fork_room,c->now));
 const double end_in=c->bx<.5*FIELD_LENGTH_CM?1.:-1.;
 const double side_in=c->by<.5*FIELD_WIDTH_CM?1.:-1.;
 const double yaw=wing_contact && !align?chase_angle(c->hx,c->hy,corner?.55*end_in:(c->goal_dir>0?FIELD_LENGTH_CM:0.)-c->bx,
                                           corner?side_in:.5*FIELD_WIDTH_CM-c->by):
                             chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
 double turn=copysign(1.,yaw);
 if(align && fabs(yaw)>170. && w.turn_sign!=0.)turn=w.turn_sign;
 if(align)w.turn_sign=turn;
 if(!corner && !align){
  /* Near the centerline a few degrees of bearing noise can swap wheels
   * every frame. Choose a goalward sweep and hold it across that band. */
  if(fabs(yaw)<=15.){
   const double goal_yaw=chase_angle(c->hx,c->hy,(c->goal_dir>0?FIELD_LENGTH_CM:0.)-c->bx,
                                      .5*FIELD_WIDTH_CM-c->by);
   turn=w.turn_sign!=0.?w.turn_sign:copysign(1.,goal_yaw);
  }
  w.turn_sign=turn;
 }
 const bool clear_own_end=!align && match_own_end_ball(c) && (corner?wing_contact:match_fork_clearance(c,fore,side)<=.5);
 if(clear_own_end){
  // For a positive pivot the contact point moves perpendicular to its
  // axle-to-ball radius. Choose the sign using that wing's motion.
  const double arm=fore-match_axle_offset(c);
  const double vx=-side*c->hx-arm*c->hy,vy=-side*c->hy+arm*c->hx;
  turn=copysign(1.,fabs(vy)>1e-6?-side_in*vy:c->goal_dir*vx);
  w.turn_sign=turn;
 }
 if(corner && wing_contact && !match_corner_ball_near(c) && !clear_own_end && w.stroke_sign==0.){
  // At the touchline choose the pivot that moves the contacting wing upfield.
  const double wing_vx=-side*c->hx-(fore-match_axle_offset(c))*c->hy;
  if(fabs(wing_vx)>1.)turn=copysign(1.,c->goal_dir*wing_vx);
 }
 if(!align && wing_contact){
  if(w.stroke_sign==0.){w.stroke_started=c->now;w.stroke_sign=turn;}
  if(clear_own_end)w.stroke_sign=turn; // Continue to clear away from our goal.
  turn=w.stroke_sign;
 }else w.stroke_sign=0.;
 if(!align && (corner || fork_room<=6.) && w.tried>0. && w.tried+w.approach_time+1e-6>=.8){
  for(int release_ms:{MATCH_STALL_RELEASE_MS,280,140}){
   if(release_ms!=MATCH_STALL_RELEASE_MS && !corner_contact)break;
   for(double bend:{16.*turn,-16.*turn,0.}){
    const double l=-40.+bend,r=-40.-bend;
    const double ahead=(c->ox-c->rx)*c->hx+(c->oy-c->ry)*c->hy-match_axle_offset(c);
    const int separating=!corner && bend==0. && c->opponent && ahead>0. &&
       hypot(c->match_opp_vx,c->match_opp_vy)<3.;
    if(!match_dribble_arc(ai,l,r,release_ms,corner_contact?MATCH_CORNER_RELEASE:(separating?MATCH_CONTACT_ARC:MATCH_TIGHT_PASS)))continue;
    if(chase_send_pulse(ai,l,r,release_ms,1)<0){w={};chase_recover(ai,"sweep release not acknowledged");return 1;}
    w.corner_release=corner_contact;w.left=l;w.right=r;w.reverse_until=c->pulse_until;
    fprintf(stderr,"Match: %s sweep stalled %.2f s; short release %d ms.\n",corner?"corner":"field",w.tried+w.approach_time,release_ms);
    return 1;
   }
  }
 }
 const double outer=48.,inner=penalty_clip(32.-.5*fabs(yaw),0.,25.);
 double l=turn>0.?outer:inner,r=turn>0.?inner:outer;
 int ms=150;
 /* When an approach is physically stalled, give an actual steering probe
  * time to work before allowing the existing short release. */
 const bool near_fork=fork_room<=6.;
 const bool approach_heading=!match_own_end_ball(c) || c->hx*c->goal_dir>=0.;
 const int approaching=!align && (corner || near_fork) && fore>0. && !wing_contact &&
     (corner || approach_heading) && w.approach_time<.40 &&
     match_corner_approach(ai,fore,side,fork_room,&l,&r,&ms);
 if(corner && (!w.last || approaching!=w.approaching))
  fprintf(stderr,"Match 22: %s, estimated fork clearance %.1f cm.\n",
          wing_contact?"sweeping ball":approaching?"closing on ball":"turning to reach ball",fork_room);
 w.approaching=approaching;
 if(align){
  // Taper near the pickup centerline so a single camera interval
  // cannot demand the same large pivot as a coarse reorientation.
  l=turn*penalty_clip(.55*fabs(yaw),8.,45.);
  r=-l;ms=100;
 }else if(wing_contact){
  // Carry the ball through the stroke with the inside wheel still advancing.
  l=turn>0.?40.:16.;r=56.-l;ms=150;
 }else if(!approaching && !match_dribble_arc(ai,l,r,ms,mode)){
  /* Probe at low duty about the axle instead of translating into the corner. */
  l=turn*28.;r=-l;
 }
 if(chase_send_pulse(ai,l,r,ms,1,1,approaching && fork_room<=6.)!=0){w={};chase_recover(ai,"turn probe not acknowledged");return 1;}
 if(!align && wing_contact && !edge_strike.armed && match_fork_clearance(c,fore,side)<=.5)
  edge_strike={true,false,c->bx,c->by};
 w.last=c->now;w.covered_until=c->pulse_until;
 return 1;
}

/* A requested retreat starts a real turning attempt immediately. Its timer
 * survives planner state changes. Control returns as soon as the pose or
 * the ball moves, or when the single short release expires. */
static int match_continue_field_sweep(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const int handled=match_try_sweep(ai,c->hx*dx+c->hy*dy,c->hx*dy-c->hy*dx,0);
 if(!handled){
  field_sweep_active=0;contest_watch={};forward_stall={};corner_pose={};
  c->collision_reverse_until=0.;c->match_recollecting=0;c->match_hold_since=0.;
  c->route_count=c->match_acquiring=c->kick_started=0;
  if(ai->st.state!=210)ai->st.state=214;
  c->entered=c->now;c->frames=0;
 }
 return handled;
}
static int match_start_field_sweep(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(!c->heading_confirmed || c->match_ball_seen_at!=c->now)return -2;
 if(!field_sweep_active){field_sweep={};field_sweep_active=1;}
 match_continue_field_sweep(ai);
 return ai->st.state==290?-1:0;
}

static int match_edge_sweep(struct RoboAI *ai,int observed,int controlled,int reachable,
                            double fore,double side)
{
 struct ChaseData *c=&ai->st.chase;
 if(contest_exit.active)return 0;
 const int active=ai->st.state==MATCH_EDGE_SWEEP;
 const double end=fmin(c->bx,FIELD_LENGTH_CM-c->bx);
 const double touch=fmin(c->by,FIELD_WIDTH_CM-c->by);
 const double band=active?21.:15.;
 const double mid=.5*FIELD_WIDTH_CM;
 const int their_end=c->goal_dir*(c->bx-.5*FIELD_LENGTH_CM)>0.;
 const int mouth=their_end && fabs(c->by-mid)<.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 const int finish=match_near_goal_miss(c,fore,side);
 const int parallel=fabs(c->hx)<.50 && (c->bx-c->rx)*c->goal_dir>0.;
 const int setup=!finish && parallel && match_mouth_distance(c)<=22. &&
     hypot(fore,side)<=c->marker_to_bar+20. && fore>=-8.;
 /* Acquire a corner ball with either wing even if the marker is close
  * but the ball is still outside the ordinary board-sweep window. */
 const int corner=match_corner_ball_near(c);
 const bool touchline=match_touchline_ball_near(ai) && !finish && !setup;
 const int in_range=setup || finish || (fore>0. && gap>=-8. && gap<=(active?10.:6.) &&
                    fabs(side)<=CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM+(active?2.:0.));
 /* A ball beside the fork can be caught by swinging the nearer wing. */
 const double wing_error=side-penalty_clip(side,-CHASE_WALL_TIP_HALF_CM,CHASE_WALL_TIP_HALF_CM);
 const int retake=!in_range && fore>0. && gap>=-12. && gap<=12. &&
                  fabs(wing_error)<=BALL_RADIUS_CM+(active?9.:6.);
 if(c->match_ball_seen_at!=c->now || (!finish && !setup && touch>band && (end>band || mouth)) ||
    (!in_range && !retake && !corner && !touchline) || (controlled && !reachable)){
  if(active){
   ai->st.state=214;c->frames=c->match_acquiring=c->route_count=0;
   fprintf(stderr,"Match 22: leaving edge play, gap %+.1f cm, lateral %+.1f cm.\n",gap,side);
  }
  return 0;
 }
 if(!active){
  if(ai->st.state==214 || ai->st.state==201)match_begin_intake(c);
  ai->st.state=MATCH_EDGE_SWEEP;c->entered=c->now;c->frames=0;
  c->kick_started=c->match_acquiring=c->route_count=c->match_driving=0;
  c->collision_reverse_until=0.;
  c->planned_bx=c->bx;c->planned_by=c->by;c->plan_started=c->now;
  fprintf(stderr,"Match 22: %s sweep, ball %.1f cm from side, %.1f cm from end.\n",
          setup?"positioning near wing":finish?"goal-mouth fork":corner?"corner":"board",touch,end);
 }

 if(hypot(c->bx-c->planned_bx,c->by-c->planned_by)>2.){
  c->planned_bx=c->bx;c->planned_by=c->by;c->plan_started=c->now;c->frames=0;
 }
 if(corner || touchline)return match_try_sweep(ai,fore,side,1);
 const double room=match_fork_clearance(c,fore,side);
 if(fore>0. && room>MATCH_SWEEP_ENTRY_CM && (!match_own_end_ball(c) || c->hx*c->goal_dir>=0.)){
  double left,right;int ms;
  if(match_corner_approach(ai,fore,side,room,&left,&right,&ms)){
   if(chase_send_pulse(ai,left,right,ms,1,1,room<=6.)<0)
    chase_recover(ai,"board approach not acknowledged");
   return 1;
  }
 }
 /* Along the touchline, gain ground. At the attacking end, sweep across
  * toward the mouth. At our end, carry away from the goal line. Blend the
  * directions in corners so the nearer solid board is never the target. */
 const double side_in=c->by<mid?1.:-1.;
 const double end_in=c->bx<.5*FIELD_LENGTH_CM?1.:-1.;
 const double out_x=end<=band?end_in*(their_end?.55:1.):c->goal_dir;
 const bool own_end=match_own_end_ball(c);
 const double out_y=own_end?-side_in:(touch<=band || (end<=band && their_end))?side_in:
                      penalty_clip((c->by-mid)/24.,-.6,.6);
 const double axle=match_axle_offset(c);
 const double arm=fmax(1.,c->marker_to_bar-axle);
 const double wing=penalty_clip(side,-CHASE_WALL_TIP_HALF_CM,CHASE_WALL_TIP_HALF_CM);
 const double hull_gap=match_opponent_gap(c,c->rx+axle*c->hx,c->ry+axle*c->hy,c->hx,c->hy,
       c->ox,c->oy,fmax(arm,CHASE_WALL_TIP_CM),fmax(CHASE_WALL_TIP_HALF_CM,CHASE_WALL_BODY_HALF_CM));
 const MatchArcMode mode=observed && hull_gap<=6.?MATCH_CONTACT_ARC:MATCH_TIGHT_PASS;
 const int pinned=c->now-c->plan_started>.50;
 const double wheels[][2]={{52.,32.},{32.,52.},{56.,10.},{10.,56.},
                            {50.,0.},{0.,50.},{36.,-20.},{-20.,36.},{42.,42.},
                            {26.,-26.},{-26.,26.},{18.,-34.},{-34.,18.},
                            {10.,-40.},{-40.,10.},
                            {5.,-24.},{-24.,5.},{0.,-38.},{-38.,0.},
                            {-10.,-40.},{-40.,-10.}};
 const int leases[]={180,125,90};
 int ms=0,backing=0;
 double best=-INFINITY,left=0.,right=0.;
 for(int lease:leases)for(const auto &w:wheels){
  /* If the nose is flush, let one wheel peel back harder while the
   * fork brushes sideways. Prefer every feasible one-wheel/forward sweep. */
  const int peel=w[0]<0. && w[1]<0.;
  if(!setup && peel && (gap>4. || (ms && !backing)))continue;
  if(!match_dribble_arc(ai,w[0],w[1],lease,mode))continue;
  /* Velocity of the fork point nearest the ball: axle translation plus
   * rotation at that wing. Compare outlet and ball approach in body axes. */
  double ml=w[0],mr=w[1];match_wheel_command(ai,ml,mr);
  if(!setup && !retake && (ml<1. || mr<1. || ml==mr))continue;
  const double angular=(ml-mr)/18.;
  const double along=.5*(ml+mr)-angular*wing,across=angular*arm;
  const double vx=along*c->hx-across*c->hy,vy=along*c->hy+across*c->hx;
  if(own_end && vy*side_in>1e-6)continue;
  double score=vx*out_x+vy*out_y+fmin(0.,ml+mr);
  if(end<=band)score-=2.*fmax(0.,-end_in*vx);
  if(!own_end && touch<=band)score-=2.*fmax(0.,-side_in*vy);
  score+=penalty_clip(gap/7.,0.,1.)*along+
         penalty_clip((side-wing)/BALL_RADIUS_CM,-1.,1.)*across;
  if(pinned)score+=.32*fabs(ml-mr);
  if(c->match_drive_at>0. && c->now-c->match_drive_at<.25)
   score-=.05*fabs(ml-mr-c->match_drive_diff);
  if(retake){
   /* Rank the fork velocity by how fast it closes on the loose ball. */
   const double closure=(along*gap+across*wing_error)/fmax(1.,hypot(gap,wing_error));
   if(closure<=0. || (fabs(wing_error)>BALL_RADIUS_CM && across*wing_error<=0.))continue;
   score=closure+.05*score;
  }
  if(setup){
   /* Compare the predicted position of the near wing with the ball.
    * Reversing along the line can bring a ball alongside onto the fork. */
   const double t=.001*lease,scale=.01*CHASE_MAX_SPEED_CM_S;
   const double angle=angular*scale*t,cs=cos(angle),sn=sin(angle);
   const double travel=.5*(ml+mr)*scale*t;
   const double ax=fabs(angle)<1e-6?travel:travel*sn/angle;
   const double ay=fabs(angle)<1e-6?0.:travel*(1.-cs)/angle;
   const double tip=arm+BALL_RADIUS_CM,near_wing=copysign(CHASE_WALL_TIP_HALF_CM,side);
   const double old=hypot(fore-axle-tip,side-near_wing);
   const double after=hypot(fore-axle-ax-tip*cs+near_wing*sn,side-ay-tip*sn-near_wing*cs);
   if(after>=old-.05)continue;
   score=old-after;
  }
  if(finish){
   if(ml==mr || vx*c->goal_dir<=0.)continue;
   const double depth=c->goal_dir>0?FIELD_LENGTH_CM-c->bx:c->bx;
   const double target_x=c->goal_dir*(fmax(0.,depth)+BALL_RADIUS_CM);
   const double target_y=mid-c->by;
   const double speed=hypot(vx,vy);
   const double cosine=(vx*target_x+vy*target_y)/(speed*hypot(target_x,target_y));
   if(cosine<=0. || (fabs(side)>CHASE_WALL_TIP_HALF_CM && side*across<0.))continue;
   score=100.*cosine+.08*speed;
  }
  if((!setup && backing && !peel) || score>best){best=score;left=w[0];right=w[1];ms=lease;backing=peel;}
 }
 int result=0;
 if(setup && !isfinite(best)){ai->st.state=214;c->match_acquiring=0;return 0;}
 if(isfinite(best)){
  c->collision_reverse_until=0.;
  result=chase_pulse_command(ai,left,right,ms,1);
  if(result==0 && left+right>=0. && !edge_strike.armed && match_fork_clearance(c,fore,side)<=.5)
   edge_strike={true,false,c->bx,c->by};
 }else if(!c->frames && match_dribble_arc(ai,-32.,-32.,110,mode)){
  /* A fork facing flush against a board can need a few centimetres
   * before either wing can swing. Release once per encounter. */
  result=chase_pulse_command(ai,-32.,-32.,110,1);
  c->frames=1;c->collision_reverse_until=c->pulse_until;
 }else if(c->now>=c->collision_reverse_until || c->match_drive_mean>=0. ||
          !match_dribble_arc(ai,-32.,-32.,(int)ceil((c->pulse_until-c->now)*1000.),mode)){
  result=match_start_field_sweep(ai);
 }
 if(result==-1)chase_recover(ai,"board sweep not acknowledged");
 return 1;
}

/* For an exposed ball just beyond a wing, aim the bar at it over the
 * remaining gap. Using marker-to-ball bearing here would understeer. */
static double match_steal_trim(double gap,double side)
{
 const double miss=copysign(fmax(0.,fabs(side)-2.),side);
 const double bearing=atan2(miss,fmax(6.,gap+BALL_RADIUS_CM))/WHEEL_RAD;
 return penalty_clip(1.5*bearing,-76.,76.);
}

static double match_kickoff_sweep_duty(const struct ChaseData *c,double fore,double side,
                                       double gap,double yaw,int early,int strong=0)
{
 /* Aim the velocity of the point on the fork touching the ball.
  * Axle translation plus rotation gives (mean - omega*side, omega*arm). */
 const double arm=fmax(8.,fore-match_axle_offset(c));
 /* Allow a small angular lead while making a large same-side goal turn. */
 const double lead=strong?penalty_clip(.20*yaw,-6.*WHEEL_RAD,6.*WHEEL_RAD):0.;
 const double slope=tan(penalty_clip(yaw+lead,-78.*WHEEL_RAD,78.*WHEEL_RAD));
 double diff=penalty_clip(1800.*slope/fmax(4.,arm+side*slope+9.*fabs(slope)),-92.,92.);
 if(early && gap>0.){
  /* While closing, limit how far the fork sweeps sideways before
   * contact. Open up the turn as the remaining run shrinks. */
  const double lever=fmax(8.,arm-.5*gap),half=MATCH_FORK_HALF_WINDOW_CM-1.;
  const double lo=atan2(side-half,lever),hi=atan2(side+half,lever);
  diff=penalty_clip(diff,1800.*lo/(gap+9.*fabs(lo)),1800.*hi/(gap+9.*fabs(hi)));
  diff=penalty_clip(diff,-92.,92.);
 }
 return diff;
}

/* All phase changes replace the motor lease in the current camera frame.
 * The placed start fixes the opponent's corner before either robot moves. */
// One opening turn per placement. Both wheel duties are checked and sent
// unchanged so the ordinary loose-ball mixer cannot convert this to a pivot.
static bool match_kickoff_arc(RoboAI *ai,double fore,double side)
{
 ChaseData *c=&ai->st.chase;
 if(kickoff_arc_until<=0.)return false;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 const double yaw=atan2(side,fore)/WHEEL_RAD;
 if(ai->st.state<MATCH_RUSH_UNKNOWN || ai->st.state>MATCH_RUSH_SAME ||
    c->now>=kickoff_arc_until || c->last_seen!=c->now || c->match_ball_seen_at!=c->now ||
    fabs(yaw)<=8. || (fore>0. && gap<=24. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+2.)){
  kickoff_arc_until=0.;return false;
 }
 const double inner=penalty_clip(100.-1.15*fabs(yaw),12.,100.);
 for(double pace:{1.,.72})for(int lease:{180,110,65}){
  const int ms=(int)fmin(lease,ceil(1000.*(kickoff_arc_until-c->now)));
  const double left=pace*(yaw>0.?100.:inner),right=pace*(yaw>0.?inner:100.);
  if(!match_dribble_arc(ai,left,right,ms,MATCH_TIGHT_PASS,true))continue;
  if(chase_send_pulse(ai,left,right,ms,1,0,false,false,true)<0)
   chase_recover(ai,"rolling kickoff not acknowledged");
  return true;
 }
 kickoff_arc_until=0.;
 return false;
}

static int match_kickoff_play(struct RoboAI *ai,int controlled,int reachable,int can_steal,
                              double fore,double side)
{
 struct ChaseData *c=&ai->st.chase;
 int phase=ai->st.state;
 if(phase<MATCH_RUSH_UNKNOWN || phase>MATCH_SAME_FINISH)return 0;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 const double age=c->now-c->entered;
 const int near_fork=fore>0. && gap>=-7. && gap<=6. &&
                     fabs(side)<=MATCH_FORK_HALF_WINDOW_CM;
 const double dt=c->now-c->speed_sample_time;
 const double closing=c->speed_sample_time>0. && dt>.01 && dt<=.35?
      c->hx*((c->rx-c->speed_x)/dt-c->ball_vx)+c->hy*((c->ry-c->speed_y)/dt-c->ball_vy):0.;
 const double sweep_gap=penalty_clip(15.+.18*closing,15.,24.);
 if((phase==MATCH_CHASE_PUSH || phase==MATCH_SAME_FINISH || phase==MATCH_KICKOFF_SWIPE) &&
    !controlled && !can_steal && match_open_goal_run(c)){
  ai->st.state=215;c->entered=c->now;c->frames=c->match_acquiring=0;
  return 0;
 }
 /* A ball down the touchline from our starting corner may be well
  * outside the fork even when the longitudinal gap is already small. */
 const double edge=fmin(c->by,FIELD_WIDTH_CM-c->by);
 const double bearing=chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
 const int down_line=phase==MATCH_RUSH_DIAGONAL && edge<=22. &&
     (c->ry-.5*FIELD_WIDTH_CM)*(c->by-.5*FIELD_WIDTH_CM)>0. &&
     !controlled && !can_steal && c->match_ball_seen_at==c->now && age<3.5 &&
     (gap>6. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM+2.);
 if(down_line && fabs(bearing)>18. && fabs(side)>MATCH_FORK_HALF_WINDOW_CM+2.){
  /* Steer before committing to the rush. If the rolling arc does not
   * fit, shorten the translation and finally try an in-place turn. */
  const double inner=penalty_clip(62.-1.3*fabs(bearing),0.,38.);
  const double wheels[][2]={{68.,inner},{48.,0.},{38.,-38.}};
  for(const auto &w:wheels){
   const double l=bearing>0.?w[0]:w[1],r=bearing>0.?w[1]:w[0];
   if(!match_dribble_arc(ai,l,r,110,MATCH_TIGHT_PASS))continue;
   const int rc=chase_pulse_command(ai,l,r,110,1);
   if(rc==-2)continue;
   if(rc==-1)chase_recover(ai,"touchline kickoff turn not acknowledged");
   else if(c->last_speed_report==c->now || age<.001)
    fprintf(stderr,"Match kickoff: turning to touchline ball, bearing %+.1f deg.\n",bearing);
   return 1;
  }
 }
 const int kickoff_lost=c->match_ball_seen_at!=c->now || (controlled && !reachable && !can_steal) ||
      (penalty_edge_distance(c->bx,c->by)<=12. && !(down_line && gap>24. &&
       fmin(c->bx,FIELD_LENGTH_CM-c->bx)>12.)) || fore<=0. ||
      age>=(phase==MATCH_SAME_FINISH?.32:phase==MATCH_KICKOFF_SWIPE?.20:
           phase==MATCH_DIAGONAL_SWEEP_IN?1.6:phase==MATCH_CHASE_PUSH?1.5:3.5);
 double left=100.,right=100.;
 int ms=210;
 double push_turn=0.;
 if(!kickoff_lost){
  if(phase==MATCH_RUSH_SAME && near_fork){
   phase=MATCH_PUSH_AHEAD;c->entered=c->now;
   /* Count the extra push from the estimated contact plane. */
   c->opening_x=c->rx+fmax(0.,gap)*c->hx;c->opening_y=c->ry+fmax(0.,gap)*c->hy;
   c->opening_hx=c->hx;c->opening_hy=c->hy;
   fprintf(stderr,"Match kickoff: same side, pushing up to 30 cm.\n");
  }else if(phase==MATCH_RUSH_DIAGONAL && gap<=sweep_gap && gap>=-7. &&
           fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+2.){
   phase=MATCH_DIAGONAL_SWEEP_IN;c->entered=c->now;
   fprintf(stderr,"Match kickoff: diagonal sweep-in, bar gap %.1f cm, trigger %.1f cm.\n",gap,sweep_gap);
  }else if(phase==MATCH_RUSH_UNKNOWN && near_fork){
   phase=214;
  }
  if(phase==MATCH_PUSH_AHEAD){
   const double pushed=(c->rx-c->opening_x)*c->opening_hx+(c->ry-c->opening_y)*c->opening_hy;
   if(pushed>=30. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM+3. || gap< -7. ||
      c->now-c->entered>=1.8){
    phase=MATCH_CHASE_PUSH;c->entered=c->now;
    fprintf(stderr,"Match kickoff: chasing pushed ball (advance %.1f cm).\n",pushed);
   }else{
    ms=(int)fmin(210.,fmin(1000.*(1.8-(c->now-c->entered)),
                            1000.*(30.-pushed)/CHASE_MAX_SPEED_CM_S));
    if(ms<10)ms=10;
    if(near_fork)push_turn=.65*penalty_clip((pushed-22.)/8.,0.,1.);
   }
  }
  if((phase==MATCH_CHASE_PUSH || phase==MATCH_DIAGONAL_SWEEP_IN) && near_fork){
   phase=phase==MATCH_CHASE_PUSH?MATCH_SAME_FINISH:MATCH_KICKOFF_SWIPE;c->entered=c->now;
  }
  const int approaching_goal=phase==MATCH_CHASE_PUSH && gap>=0. && gap<=34. &&
          fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+2. && (!can_steal || reachable);
  const int same_turn=phase==MATCH_SAME_FINISH || approaching_goal || push_turn>0.;
  if(phase==MATCH_KICKOFF_SWIPE || phase==MATCH_DIAGONAL_SWEEP_IN || same_turn){
   const int early=phase==MATCH_DIAGONAL_SWEEP_IN || approaching_goal;
   const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
   const double yaw=chase_angle(c->hx,c->hy,gx-c->bx,.5*FIELD_WIDTH_CM-c->by)*WHEEL_RAD;
   if(gap>(approaching_goal?34.:early?31.:8.) || gap< -8. || fabs(side)>MATCH_FORK_HALF_WINDOW_CM+2. ||
      (!same_turn && fabs(yaw)>75.*WHEEL_RAD))phase=214;
   else{
    const double diff=match_kickoff_sweep_duty(c,fore,side,gap,yaw,early,same_turn)*
                      (push_turn>0.?push_turn:1.);
    left+=fmin(0.,diff);right-=fmax(0.,diff);
    if(!push_turn)ms=early?180:(int)penalty_clip(1000.*((same_turn?.32:.20)-(c->now-c->entered)),1.,150.);
   }
  }else if(phase!=214){
   const double bearing=chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
   if(fabs(bearing)>60.)phase=214;
   else{
    const double diff=can_steal?match_steal_trim(gap,side):match_ball_trim(c,bearing);
    left+=fmin(0.,diff);right-=fmax(0.,diff);
   }
  }
  if(phase!=214){
   const int first_swipe=(phase==MATCH_KICKOFF_SWIPE || phase==MATCH_SAME_FINISH) && ai->st.state!=phase;
   ai->st.state=phase;
   /* A defender in the fork sweep does not veto a ball-directed strike.
    * The swept body and fork still use the normal board check. */
   const MatchArcMode mode=(phase==MATCH_DIAGONAL_SWEEP_IN || phase==MATCH_KICKOFF_SWIPE ||
                            same_turn || can_steal)?
                           MATCH_CONTACT_ARC:MATCH_TIGHT_PASS;
   for(int lease=ms;lease>0;lease-=40){
    if(!match_dribble_arc(ai,left,right,lease,mode))continue;
    if(chase_pulse_command(ai,left,right,lease,1)==-1)
     chase_recover(ai,"kickoff drive not acknowledged");
    else if(first_swipe){
     edge_strike={true,false,c->bx,c->by};
     fprintf(stderr,"Match kickoff: goalward swipe B=%+d C=%+d, gap %+.1f cm.\n",
             robot_wheel_power(left),robot_wheel_power(right),gap);
    }
    return 1;
   }
  }
 }
 /* Finish this kickoff once. Immediately let normal possession, contest,
  * edge play or defense choose the next command from the same image. */
 ai->st.state=214;c->entered=c->now;c->match_acquiring=c->route_count=0;
 return 0;
}

static int match_release_pinned_ball(struct RoboAI *ai,int contested,double fore,double side)
{
 struct ChaseData *c=&ai->st.chase;
 ContestWatch &w=contest_watch;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 const int pinned=contested && fore>0. && gap>=-9. && gap<=10. &&
       fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+6. &&
       hypot(c->ox-c->bx,c->oy-c->by)<=opponent_radius(c)+BALL_RADIUS_CM+5.;
 if(!pinned){w.last=0.;return 0;}
 if(w.last==0. || c->now-w.last>.35 || c->now<w.last ||
    hypot(c->rx-w.rx,c->ry-w.ry)>3. || hypot(c->bx-w.bx,c->by-w.by)>2.5){
  w.since=c->now;w.rx=c->rx;w.ry=c->ry;w.bx=c->bx;w.by=c->by;
 }
 w.last=c->now;
 if(c->now-w.since<.45)return 0;
 w={};match_start_field_sweep(ai);return 1;
}

struct MatchWallWatch {
 struct RoboAI *owner;
 int colour,goal;
 double x,y,hx,hy,since,last,release_until;
};
static MatchWallWatch wall_watch={};
static int match_corner_exit(RoboAI *ai);
static int match_wall_release(RoboAI *ai);
static int match_forward_escape(RoboAI *ai);

// Before swinging back, put the ball outside the circle swept by either tip.
static bool match_side_retake(RoboAI *ai,double fore,double side)
{
 ChaseData *c=&ai->st.chase;
 const double axle=match_axle_offset(c);
 const double tip=c->marker_to_bar-PENALTY_BAR_REACH_CM+CHASE_FRONT_EDGE_TO_TIPS_CM;
 const double radius=hypot(tip-axle,CHASE_WALL_TIP_HALF_CM)+BALL_RADIUS_CM+CHASE_WALL_ROD_RADIUS_CM;
 const double range=hypot(fore-axle,side);
 const bool alongside=fabs(side)>CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM &&
     fore>=axle-2. && fore<tip && range<radius+3.;
 const double end=fmin(c->bx,FIELD_LENGTH_CM-c->bx),touch=fmin(c->by,FIELD_WIDTH_CM-c->by);
 const double in_x=c->bx<FIELD_LENGTH_CM*.5?1.:-1.,in_y=c->by<FIELD_WIDTH_CM*.5?1.:-1.;
 const double outside_x=(c->rx-c->bx)*in_x,outside_y=(c->ry-c->by)*in_y;
 const bool outside_corner=end<=22. && touch<=22. && outside_x>=-1. && outside_y>=-1. &&
                           outside_x+outside_y>=4.;
 const double half_mark=c->marker_to_bar-PENALTY_BAR_REACH_CM;
 const bool beside_body=fabs(side)<=CHASE_WALL_BODY_HALF_CM+BALL_RADIUS_CM+2.;
 const bool front_half=fore>=0. && fore<=half_mark &&
      fabs(side)>=CHASE_WALL_BODY_HALF_CM-BALL_RADIUS_CM && beside_body;
 const bool attacking=c->goal_dir*(c->bx-.5*FIELD_LENGTH_CM)>0.;
 const double gx=c->goal_dir>0.?FIELD_LENGTH_CM:0.;
 // Tangent at the ball about the axle, in field coordinates.
 const double vx=-side*c->hx-(fore-axle)*c->hy,vy=-side*c->hy+(fore-axle)*c->hx;
 if(side_retake==SIDE_IDLE && attacking && front_half && fabs(vx)>1. &&
    (!outside_corner || fabs(c->hx)>=cos(30.*WHEEL_RAD))){
  const double sign=copysign(1.,vx*c->goal_dir);
  const double crossing=c->by+(gx-c->bx)*vy/vx;
  if(fabs(crossing-.5*FIELD_WIDTH_CM)<.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM &&
     match_dribble_arc(ai,sign*26.,-sign*26.,100,MATCH_CONTACT_ARC)){
   if(chase_send_pulse(ai,sign*26.,-sign*26.,100,1,1)<0)chase_recover(ai,"tail shot not acknowledged");
   return true;
  }
 }
 const bool behind=attacking && fore<0. && fore>=-half_mark-BALL_RADIUS_CM-12. && beside_body;
 if((alongside || behind) && (side_retake==SIDE_IDLE || side_retake==SIDE_APPROACH)){
  side_retake=SIDE_BACK;side_probe_at=0.;edge_strike={};corner_sweep={};field_sweep_active=0;
  ball_pivot={};contest_exit={};ai->st.state=214;c->match_acquiring=c->kick_started=c->route_count=0;
  fprintf(stderr,"Match: side/rear ball, making room for fork.\n");
 }
 if(side_retake==SIDE_IDLE)return false;
 const double yaw=atan2(side,fore-axle)/WHEEL_RAD;
 if(side_retake==SIDE_ALIGN && range<=radius+1.){side_retake=SIDE_BACK;side_probe_at=0.;}
 if(side_retake==SIDE_BACK){
  if(range>=radius+4.)side_retake=SIDE_ALIGN;
  else{
   if(!side_probe_at || hypot(c->rx-side_probe_x,c->ry-side_probe_y)>2.){
    side_probe_at=c->now;side_probe_x=c->rx;side_probe_y=c->ry;
   }
   // A ball directly behind the rear face must not be driven over.
   const bool rear_path=fore<0. && fabs(side)<CHASE_WALL_BODY_HALF_CM+BALL_RADIUS_CM;
   if(!rear_path && !(outside_corner && c->now-side_probe_at>=.8)){
    for(int ms:{140,90,55}){
     if(!match_dribble_arc(ai,-32.,-32.,ms,MATCH_TIGHT_PASS))continue;
     if(chase_send_pulse(ai,-32.,-32.,ms,1)<0)chase_recover(ai,"side retreat not acknowledged");
     return true;
    }
   }
   if(!outside_corner && !rear_path){match_retry_or_hold(ai);return true;}
   const bool parallel_side=fabs(c->hx)>=cos(30.*WHEEL_RAD);
   side_retake=outside_corner && parallel_side && !rear_path?SIDE_TAIL_ESCAPE:SIDE_FRONT_ESCAPE;
   side_probe_at=c->now;side_probe_x=c->rx;side_probe_y=c->ry;
   side_escape_heading=atan2(c->hy,c->hx);
   // Move the rear inward from the touchline. Near our goal also check
   // the direction of an incidental contact with the ball.
   side_escape_sign=copysign(1.,-c->hx*in_y);
   if(side_retake==SIDE_TAIL_ESCAPE && !attacking && side_escape_sign*vx*c->goal_dir<0.)
    side_escape_sign=-side_escape_sign;
   fprintf(stderr,"Match: blocked retreat; %s.\n",side_retake==SIDE_TAIL_ESCAPE?"corner tail pivot":"front clearance");
  }
 }
 if(side_retake==SIDE_TAIL_ESCAPE || side_retake==SIDE_FRONT_ESCAPE){
  const bool pivot=side_retake==SIDE_TAIL_ESCAPE;
  const double rotation=fabs(remainder(atan2(c->hy,c->hx)-side_escape_heading,2.*M_PI));
  if(range>=radius+4. || (pivot && rotation>=32.*WHEEL_RAD) ||
     c->now-side_probe_at>=.8){
   side_retake=range>=radius+2.?SIDE_ALIGN:SIDE_BACK;side_probe_at=0.;
   match_brake(ai);return true;
  }
  const double left=pivot?side_escape_sign*23.:30.,right=pivot?-left:left;
  if(match_dribble_arc(ai,left,right,100,MATCH_CORNER_ENTRY)){
   if(chase_send_pulse(ai,left,right,100,1,1)<0)chase_recover(ai,"corner escape not acknowledged");
  }else match_retry_or_hold(ai);
  return true;
 }
 if(side_retake==SIDE_ALIGN){
  if(fabs(yaw)>9.){
   const double turn=copysign(penalty_clip(.55*fabs(yaw),10.,32.),yaw);
   if(chase_send_pulse(ai,turn,-turn,100,1,1)<0)chase_recover(ai,"side alignment not acknowledged");
   return true;
  }
  side_retake=SIDE_APPROACH;
 }
 if(fore>axle && fabs(yaw)<=22. && match_fork_clearance(c,fore,side)>MATCH_SWEEP_ENTRY_CM){
  double l,r;int ms;
  const double room=match_fork_clearance(c,fore,side);
  if(match_corner_approach(ai,fore,side,room,&l,&r,&ms)){
   if(chase_send_pulse(ai,l,r,ms,1,1,room<=6.)<0)chase_recover(ai,"side approach not acknowledged");
   return true;
  }
 }
 side_retake=SIDE_IDLE;
 return false;
}

// Take the first forward step immediately in an open acquisition lane.
// Use the same wheel duties for footprint prediction and the actual drive.
static bool match_rush_open_ball(RoboAI *ai,double gap,double bearing)
{
 ChaseData *c=&ai->st.chase;
 if(gap<=24. || fabs(bearing)>45. || c->match_ball_seen_at!=c->now)return false;
 const double corridor=CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM;
 if(c->opponent){
  const double ex=c->ox+.2*c->match_opp_vx,ey=c->oy+.2*c->match_opp_vy;
  // Check both the current and approaching defender across this camera interval.
  for(double t:{0.,.5,1.})
   if(chase_segment_distance(c->rx,c->ry,c->bx,c->by,
      c->ox+t*(ex-c->ox),c->oy+t*(ey-c->oy))<=corridor)return false;
 }
 const double trim=penalty_clip(1.25*bearing,-50.,50.);
 const double left=100.+fmin(0.,trim),right=100.-fmax(0.,trim);
 for(int ms:{180,120,80}){
  if(!match_dribble_arc(ai,left,right,ms,MATCH_TIGHT_PASS,true))continue;
  ball_pivot={};c->match_pivoting=0;c->route_count=0;
  if(chase_send_pulse(ai,left,right,ms,1,0,false,false,true)<0)
   chase_recover(ai,"open ball rush not acknowledged");
  return true;
 }
 return false;
}

// A carrier can take a short touch and catch up while we travel to the
// shot line. Only bridge a recent confirmed possession, outside fork reach.
static bool match_cover_short_touch(const RoboAI *ai)
{
 const ChaseData *c=&ai->st.chase;
 if(ai->st.state!=210 || !c->match_defending || !c->opponent ||
    c->match_ball_seen_at!=c->now || c->last_seen!=c->now ||
    c->match_contested_at<=0. || c->now<c->match_contested_at ||
    c->now-c->match_contested_at>.35)return false;

 const double our_range=hypot(c->rx-c->bx,c->ry-c->by);
 const double their_range=hypot(c->ox-c->bx,c->oy-c->by);
 return our_range>c->marker_to_bar+BALL_RADIUS_CM+24. &&
        their_range+10.<our_range &&
        their_range<=opponent_radius(c)+BALL_RADIUS_CM+16.;
}

// On the first fresh loose-ball image, discard the contact manoeuvre.
// Leave dispatch to the normal planner in this same frame so obstacles,
// the goal direction and a newly established opponent possession still count.
static bool match_leave_contact_for_loose_ball(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 const int state=ai->st.state;
 if(c->match_ball_seen_at!=c->now || c->last_seen!=c->now ||
    !(state==210 || state==215 || state==206 || state==MATCH_LOOSE_CHALLENGE ||
      (state>=MATCH_DRIBBLE_CW && state<=MATCH_EDGE_SWEEP) ||
      (state==214 && (field_sweep_active || contest_exit.active))))return false;
 if(match_cover_short_touch(ai))return false;
 if(hypot(c->bx-c->rx,c->by-c->ry)<=c->marker_to_bar+BALL_RADIUS_CM+24.)return false;
 if((c->opponent || (c->match_opp_seen>0. && c->now-c->match_opp_seen<=.35)) &&
    hypot(c->ox-c->bx,c->oy-c->by)<=opponent_radius(c)+BALL_RADIUS_CM+7.)return false;
 ai->st.state=214;c->entered=c->now;c->frames=0;
 c->collision_reverse_until=c->last_fork_at=c->match_intake_at=0.;
 c->match_defending=c->collision_defending=c->match_challenging=0;
 c->kick_started=c->match_contact=c->match_recollecting=c->match_acquiring=0;
 c->match_pivoting=c->match_driving=c->route_count=0;
 attempts={};corner_sweep={};field_sweep={};field_sweep_active=0;
 contest_exit={};edge_strike={};ball_pivot={};contest_watch={};
 corner_pose={};wall_watch={};forward_stall={};side_retake=SIDE_IDLE;
 fprintf(stderr,"Match: ball clear of both robots; chasing now.\n");
 return true;
}

// Recover the ball on its newly observed bearing after a brief sideline loss.
static bool match_rebound_chase(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 const bool first=rebound.missing;
 if(first){
  const double inward=(c->by-rebound.y)*(rebound.y<FIELD_WIDTH_CM*.5?1.:-1.);
  if(c->now-rebound.lost_at>1.5){rebound={};return false;}
  // The first visible frame may still be on the line. Retain the last
  // sideline position while subsequent images show which way it rolled.
  if(inward<3.)return false;
  rebound.missing=false;
  rebound.chase_until=c->now+.65;
 }
 if(c->now>=rebound.chase_until)return false;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=dy*c->hx-dx*c->hy;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 if((fore>0. && fabs(gap)<=7. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM) ||
    (c->opponent && hypot(c->bx-c->ox,c->by-c->oy)<=opponent_radius(c)+BALL_RADIUS_CM+7.) ||
    match_inside_own_mouth_zone(c)){
  rebound={};return false;
 }
 if(first){
  fprintf(stderr,"Match: touchline rebound; tracking new ball position.\n");
  side_retake=SIDE_IDLE;wall_probe={};corner_sweep={};field_sweep={};field_sweep_active=0;
  edge_strike={};contest_exit={};ball_pivot={};attempts={};
  c->last_fork_at=c->match_intake_at=c->collision_reverse_until=0.;
  c->match_acquiring=c->match_pivoting=c->route_count=c->kick_started=c->match_recollecting=0;
  ai->st.state=214;
 }
 const double yaw=chase_angle(c->hx,c->hy,dx,dy);
 if(match_rush_open_ball(ai,gap,yaw))return true;
 int rc;
 if(fabs(yaw)>20.){
  const double spin=copysign(40.,yaw);
  rc=chase_send_pulse(ai,spin,-spin,120,1,1);
 }else rc=match_collect_ball(ai);
 if(rc==-1)chase_recover(ai,"rebound pursuit not acknowledged");
 if(rc==-2)match_wall_probe(ai);
 return rc!=1;
}

// Approach an exposed touchline ball faster when aligned upfield, then
// accelerate into a goalward arc once it actually reaches the fork.
static bool match_open_touchline(RoboAI *ai,double gap,double side,bool held)
{
 ChaseData *c=&ai->st.chase;
 if(fmin(c->by,FIELD_WIDTH_CM-c->by)>21. || fmin(c->bx,FIELD_LENGTH_CM-c->bx)<25. ||
    c->goal_dir*c->hx<.80 || fabs(side)>MATCH_FORK_HALF_WINDOW_CM ||
    gap< -7. || gap>23. || (!held && gap<6.) ||
    (c->opponent && hypot(c->bx-c->ox,c->by-c->oy)<40.))return false;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.,gy=.5*FIELD_WIDTH_CM;
 const double yaw=held?chase_angle(c->hx,c->hy,gx-c->bx,gy-c->by):
                      chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
 if(!held && fabs(yaw)>12.)return false;
 const double trim=penalty_clip(yaw*(held?1.1:1.4),-44.,44.)*(held?MATCH_GOAL_STEERING:1.);
 const double power=held?78.:penalty_clip(25.+2.3*gap,38.,74.);
 const double left=power+fmin(0.,trim),right=power-fmax(0.,trim);
 for(int ms:{180,120,80}){
  if(!match_dribble_arc(ai,left,right,ms,MATCH_TIGHT_PASS,true))continue;
  if(ai->st.state!=MATCH_CARRY_IN && held)
   fprintf(stderr,"Match: open touchline; carrying toward goal center.\n");
  ai->st.state=held?MATCH_CARRY_IN:214;
  if(held){c->planned_bx=gx;c->planned_by=gy;c->last_fork_at=c->now;}
  c->match_acquiring=c->match_recollecting=c->route_count=0;
  side_retake=SIDE_IDLE;edge_strike={};corner_sweep={};field_sweep_active=0;ball_pivot={};
  if(chase_send_pulse(ai,left,right,ms,1,0,false,false,true)<0)
   chase_recover(ai,"touchline advance not acknowledged");
  return true;
 }
 return false;
}

// At the attacking end the projected ball can sit just outside a rod even
// while the rod is carrying it. Use clearance to either arm, not just the
// narrower acquisition window. A detached or rearward ball returns to chase.
static bool match_endline_contact_turn(RoboAI *ai,double fore,double side)
{
 ChaseData *c=&ai->st.chase;
 const double gx=c->goal_dir>0?FIELD_LENGTH_CM:0.;
 const double depth=c->goal_dir*(gx-c->bx);
 const bool carrying=ai->st.state==MATCH_CARRY_IN;
 if(!c->heading_confirmed || !c->goal_dir || c->match_ball_seen_at!=c->now ||
    c->last_seen!=c->now || depth<0. || depth>(carrying?32.:28.) ||
    fore<fmax(match_axle_offset(c)+2.,c->marker_to_bar-8.) ||
    match_fork_clearance(c,fore,side)>(carrying?8.:6.) ||
    fabs(side)>CHASE_WALL_TIP_HALF_CM+BALL_RADIUS_CM+(carrying?3.:2.))return false;
 const double gy=.5*FIELD_WIDTH_CM;
 const double yaw=chase_angle(c->hx,c->hy,gx-c->bx,gy-c->by);
 if(fabs(yaw)<5.)return false;
 const double outer=penalty_clip(44.+.42*fabs(yaw),44.,74.);
 const double diff=penalty_clip(.86*fabs(yaw),8.,outer-7.);
 for(double pace:{1.,.68})for(int ms:{180,120,75}){
  const double fast=pace*outer,slow=pace*(outer-diff);
  double left=yaw>0.?fast:slow,right=yaw>0.?slow:fast;
  if(pace==1.)match_fast_carry(c,left,right);
  if(!match_dribble_arc(ai,left,right,ms,MATCH_GOAL_SPRINT_ARC,true))continue;
  if(!carrying || c->now-c->last_speed_report>=.5)
   fprintf(stderr,"Match: end-line fork contact, turning to goal; clearance %.1f cm, yaw %+.1f deg.\n",
           match_fork_clearance(c,fore,side),yaw);
  ai->st.state=MATCH_CARRY_IN;c->last_fork_at=c->now;c->planned_bx=gx;c->planned_by=gy;
  c->match_recollecting=c->match_acquiring=c->route_count=0;
  contest_exit={};edge_strike={};ball_pivot={};side_retake=SIDE_IDLE;field_sweep_active=0;
  if(chase_send_pulse(ai,left,right,ms,1,0,false,false,true)<0)
   chase_recover(ai,"end-line contact turn not acknowledged");
  return true;
 }
 return false;
}

// Give a verified shot the same priority from collection, a sweep, or a contest.
static bool match_goal_sprint(RoboAI *ai)
{
 ChaseData *c=&ai->st.chase;
 const bool active=ai->st.state==MATCH_GOAL_SPRINT;
 double crossing;
 if(match_open_goal_run(c,&crossing)){
  if(active && match_retry_stall(ai))return true;
  const double depth=c->goal_dir*((c->goal_dir>0?FIELD_LENGTH_CM:0.)-c->bx);
  // Close to the line, try a short full-power pulse before turning away.
  // Validate the issued duration plus stopping distance, with the actual
  // opening between the posts instead of a closed rectangular end board.
  const int stop_ms=(int)ceil(1000.*CHASE_STOP_MARGIN_CM/CHASE_MAX_SPEED_CM_S);
  for(int ms:{250,160,100,65,40}){
   if(depth<14. && ms>100)continue;
   if(!match_dribble_arc(ai,100.,100.,ms+stop_ms,MATCH_GOAL_SPRINT_ARC,true))continue;
   if(!active){
    attempts={};field_sweep_active=0;field_sweep={};corner_sweep={};ball_pivot={};
    side_retake=SIDE_IDLE;rear_clear=REAR_IDLE;edge_strike={};wall_probe={};contest_exit={};
    rebound={};c->kick_started=c->match_clearance=c->match_contact=c->match_recollecting=0;
    c->route_count=c->match_acquiring=c->match_defending=0;
    c->last_fork_at=c->collision_reverse_until=0.;
   }
   ai->st.state=MATCH_GOAL_SPRINT;
   if(chase_send_pulse(ai,100.,100.,ms,1,0,false,false,true)<0)
    chase_recover(ai,"goal sprint not acknowledged");
   else if(!active)fprintf(stderr,"Match: goal sprint B=-100 C=-100, crossing %.1f cm, %d ms.\n",crossing,ms);
   return true;
  }
  if(active || c->now-c->last_speed_report>=.5){
   fprintf(stderr,"Match: shot aligned, no full-power body clearance even at 40 ms.\n");
   c->last_speed_report=c->now;
  }
 }
 if(active){
  match_brake(ai);
  if(ai->st.state==290)return true;
  ai->st.state=214;c->entered=c->now;c->frames=0;
 }
 return false;
}

static int match_handle_play(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 /* Keep a briefly occluded opponent's last obstacle; a missing opponent
  * at startup or a prolonged disappearance must not prevent play. */
 const int observed_opponent=c->opponent;
 if(c->opponent)c->match_opp_seen=c->now;
 else if(c->match_opp_seen>0. && c->now>=c->match_opp_seen && c->now-c->match_opp_seen<=.35)c->opponent=1;

 const double spacing=CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM;
 const double separation=hypot(c->rx-c->ox,c->ry-c->oy);
 if(!c->heading_confirmed){
  /* For the unsigned opening probe, check both possible directions.
   * Only roll if neither direction could carry us into the opponent. */
  const double reach=CHASE_MAX_SPEED_CM_S*.240+CHASE_STOP_MARGIN_CM;
  if(c->opponent && chase_segment_distance(c->rx-reach*c->hx,c->ry-reach*c->hy,
              c->rx+reach*c->hx,c->ry+reach*c->hy,c->ox,c->oy)<spacing){
   if(c->opening_active || ai->st.state!=211){
    match_brake(ai);
    if(ai->st.state==290)return 1;
    c->opening_active=0;ai->st.state=211;
   }
   if(separation>spacing){
    /* Turn the unsigned axis tangent to the opponent so either sign of the
     * next short forward motion leaves room to measure the nose. */
    double error=chase_angle(c->hx,c->hy,c->ry-c->oy,c->ox-c->rx);
    if(fabs(error)>90.)error=remainder(error+180.,360.);
    const int result=chase_turn(ai,error,3.);
    if(result==-1)chase_recover(ai,"opening clearance turn not acknowledged");
    else if(result!=0)match_brake(ai);
   }else{
    // The jersey axis is unsigned here. Probe only a rotation that fits
    // the field in both possible orientations.
    for(int lease:{180,100})for(double spin:{18.,-18.}){
     if(!match_dribble_arc(ai,spin,-spin,lease,MATCH_CORNER_ENTRY))continue;
     c->hx=-c->hx;c->hy=-c->hy;
     bool fits=match_dribble_arc(ai,spin,-spin,lease,MATCH_CORNER_ENTRY);
     c->hx=-c->hx;c->hy=-c->hy;
     if(!fits || hypot(c->bx-c->rx,c->by-c->ry)<c->marker_to_bar+BALL_RADIUS_CM)continue;
     if(chase_send_pulse(ai,spin,-spin,lease,1,1,false,false)<0)
      chase_recover(ai,"opening probe not acknowledged");
     return 1;
    }
    match_brake(ai);
   }
   return 1;
  }
  if(ai->st.state==211){chase_enter(ai,200);return 1;}
  return 0;
 }
 if(ai->st.state==290)return 0;  /* Let the shared engine restore its acknowledged state. */
 if(!c->goal_dir)return 0;
 const int striking=ai->st.state==206 && c->kick_started;
 const int bypass=ai->st.state==MATCH_DRIBBLE_CW || ai->st.state==MATCH_DRIBBLE_CCW;
 const int pursuing=(ai->st.state==MATCH_CARRY_IN || ai->st.state==215 || ai->st.state==MATCH_AIM_AFTER_PASS || bypass || striking) && match_needs_catch(c);
 const double rb=hypot(c->rx-c->bx,c->ry-c->by);
 const double ob=hypot(c->ox-c->bx,c->oy-c->by);
 /* Evaluate possession even while the last kick is still running. An
  * intercept can turn an attacking follow-through into a defensive run. */
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double fore=dx*c->hx+dy*c->hy,side=c->hx*dy-c->hy*dx;
 const int at_fork=c->match_ball_seen_at==c->now && fore>0. &&
       fabs(fore-c->marker_to_bar-BALL_RADIUS_CM)<=7. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM;
 const double gap=fore-c->marker_to_bar-BALL_RADIUS_CM;
 const int reachable=c->match_ball_seen_at==c->now && fore>0. && gap>=-7. && gap<=13. &&
                     fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+2.;
 const int corner=fmin(c->bx,FIELD_LENGTH_CM-c->bx)<22. &&
                  fmin(c->by,FIELD_WIDTH_CM-c->by)<22.;
 const double opp_speed=hypot(c->match_opp_vx,c->match_opp_vy);
 const double ball_speed=hypot(c->ball_vx,c->ball_vy);
 const int moving_together=opp_speed>4. && ball_speed>3. &&
     c->match_opp_vx*c->ball_vx+c->match_opp_vy*c->ball_vy>.65*opp_speed*ball_speed &&
     hypot(c->match_opp_vx-c->ball_vx,c->match_opp_vy-c->ball_vy)<18.;
 /* A dribbled ball can briefly roll faster than its carrier. If it is
  * between that carrier and our goal, start covering the counterattack. */
 const double goalward=-c->goal_dir*c->ball_vx;
 const double carrier_behind=c->goal_dir*(c->ox-c->bx);
 const int counterattack=goalward>=6. && carrier_behind>=0. &&
     ob<=opponent_radius(c)+BALL_RADIUS_CM+2. && ob+10.<rb &&
     -c->goal_dir*c->match_opp_vx>=1.;
 const int evidence=(moving_together || counterattack) && (!reachable || (counterattack && moving_together && gap>7.)) && observed_opponent && c->match_ball_seen_at==c->now && !at_fork &&
     ob<opponent_radius(c)+BALL_RADIUS_CM+(c->match_defending?5.:2.) &&
     ob+(c->match_defending?2.:6.)<rb;
 const double carrier_along=((c->ox-c->bx)*dx+(c->oy-c->by)*dy)/fmax(1.,rb);
 const double carrier_side=fabs((c->ox-c->bx)*dy-(c->oy-c->by)*dx)/fmax(1.,rb);
 const double radius=opponent_radius(c);
 const int can_steal=observed_opponent && c->match_ball_seen_at==c->now && !at_fork &&
       fore>0. && gap>=-5. && hypot(fmax(0.,gap),side)<=24. &&
       fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+12. && ob<=radius+BALL_RADIUS_CM+6. &&
       ob>=.45*radius && (carrier_along>=2. || carrier_side>=.85*radius);
 if(evidence){
  if(!c->collision_theirs_since || c->now-c->match_contested_at>.40)
   c->collision_theirs_since=c->now;
  c->match_contested_at=c->now;
 }else c->collision_theirs_since=0.;
 const int controlled=evidence && (ai->st.state==210 || c->now-c->collision_theirs_since>=(counterattack?.16:.30));
 const bool pinned_at_mouth=observed_opponent && c->match_ball_seen_at==c->now &&
      match_inside_own_mouth_zone(c) && ob<=radius+BALL_RADIUS_CM+4. &&
      rb<=c->marker_to_bar+18.;
 if(controlled || pinned_at_mouth || (observed_opponent && match_cover_short_touch(ai))){
  edge_strike={};ball_pivot={};contest_exit={};side_retake=SIDE_IDLE;
  if(!match_inside_own_mouth_zone(c) && ai->st.state==210 && field_sweep_active && match_continue_field_sweep(ai))return 1;
  field_sweep_active=0;field_sweep={};corner_sweep={};contest_watch={};c->match_defending=1;
  match_defend(ai);
  return 1;
 }
 // Finish a live corner stroke or its release before the end-line turn
 // can claim the same stationary ball on alternate camera frames.
 if(ai->st.state==MATCH_EDGE_SWEEP && match_corner_ball_near(c) &&
    (corner_sweep.reverse_until>c->now ||
     (corner_sweep.last>0. && c->now-corner_sweep.last<=.35 && fore>0. &&
      match_fork_clearance(c,fore,side)<=3. && !edge_strike.chasing &&
      hypot(c->bx-corner_sweep.bx,c->by-corner_sweep.by)<=2.5)))
  return match_try_sweep(ai,fore,side,1);
 if(match_kickoff_arc(ai,fore,side))return 1;
 if(!evidence && (ai->st.state==201 || ai->st.state==214 || ai->st.state==215 ||
    ai->st.state==MATCH_CARRY_IN || ai->st.state==MATCH_AIM_AFTER_PASS ||
    ai->st.state==MATCH_EDGE_SWEEP || bypass) && match_endline_contact_turn(ai,fore,side))return 1;
 if(c->match_ball_seen_at==c->now &&
    (ai->st.state==214 || ai->st.state==215 || ai->st.state==MATCH_CARRY_IN || ai->st.state==MATCH_EDGE_SWEEP) &&
    match_open_touchline(ai,gap,side,at_fork))return 1;
 if(c->match_ball_seen_at==c->now && match_side_retake(ai,fore,side))return 1;
 // Resolve a contested fork before the touchline planner can claim it.
 if(ai->st.state==MATCH_COLLISION && at_fork){
  if(match_collision_play(ai,observed_opponent,at_fork,reachable,controlled,1,fore,side))return 1;
 }
 if(contest_exit.active && c->match_ball_seen_at==c->now){
  if(at_fork)contest_exit.loose_frames=0;
  else if(++contest_exit.loose_frames>=3){
   contest_exit={};
   fprintf(stderr,"Match: ball outside fork for three frames; reassessing play.\n");
  }
 }
 const int near_corner=match_corner_ball_near(c);
 if(!contest_exit.active && edge_strike.armed && c->match_ball_seen_at==c->now){
  const double room=match_fork_clearance(c,fore,side);
  if(penalty_edge_distance(c->bx,c->by)>21.)edge_strike={};
  else if(edge_strike.chasing && room<=MATCH_SWEEP_ENTRY_CM){
   edge_strike={};corner_sweep={};ball_pivot={};
  }else if(room<=MATCH_SWEEP_ENTRY_CM){
   edge_strike.x=c->bx;edge_strike.y=c->by;
  }else if(!edge_strike.chasing && room>3. && hypot(c->bx-edge_strike.x,c->by-edge_strike.y)>=4.){
   edge_strike.chasing=true;
   corner_sweep={};field_sweep={};field_sweep_active=0;ball_pivot={};
   ai->st.state=214;c->match_acquiring=c->route_count=c->kick_started=0;
   fprintf(stderr,"Match: chasing swept ball along board, fork clearance %.1f cm.\n",room);
  }
  if(edge_strike.chasing){
   const double yaw=fabs(chase_angle(c->hx,c->hy,dx,dy));
   if(yaw>(ball_pivot.last?25.:55.))return match_try_sweep(ai,fore,side,0,true);
   ball_pivot={};
   return match_try_sweep(ai,fore,side,1);
  }
 }
 const bool edge_follow=!contest_exit.active && (near_corner || (match_touchline_ball_near(ai) &&
     !(ai->st.state>=MATCH_RUSH_UNKNOWN && ai->st.state<=MATCH_SAME_FINISH)));
 const bool wing_ready=edge_follow && match_corner_contact(corner_sweep,match_fork_clearance(c,fore,side),c->now);
 const double bearing=fabs(chase_angle(c->hx,c->hy,dx,dy));
 // Before a loose-ball rush, leave room for the whole ball between the
 // rods. During alignment use a tighter release window to avoid hunting.
 const bool collecting=ai->st.state==201 || ai->st.state==214 || ai->st.state==MATCH_LOOSE_CHALLENGE ||
     (ai->st.state>=MATCH_RUSH_UNKNOWN && ai->st.state<=MATCH_RUSH_SAME) || ai->st.state==MATCH_CHASE_PUSH;
 const bool kickoff_rush=ai->st.state>=MATCH_RUSH_UNKNOWN && ai->st.state<=MATCH_RUSH_SAME;
 if(collecting && !contest_exit.active && !field_sweep_active && !at_fork &&
    (!kickoff_rush || c->now-c->entered<3.5) &&
    (!edge_follow || kickoff_rush || rb>c->marker_to_bar+35.) &&
    match_rush_open_ball(ai,gap,chase_angle(c->hx,c->hy,dx,dy)))return 1;
 const double window=(ball_pivot.last>0.?CHASE_CROSSBAR_WIDTH_CM:CHASE_TIP_SPAN_CM)*.5
                      -BALL_RADIUS_CM-CHASE_WALL_ROD_RADIUS_CM;
 const bool center_first=collecting && !edge_follow && fore>0. && gap>1. && gap<=26. &&
       fabs(side)>window && match_fork_clearance(c,fore,side)>1.;
 // Replace a small centering pivot with a rolling pickup while there is
 // still room before contact. Check exactly the wheel duties we will send.
 if(collecting && !at_fork && !edge_follow && !contest_exit.active &&
    !field_sweep_active && !evidence && !can_steal &&
    c->last_seen==c->now && c->match_ball_seen_at==c->now &&
    gap>7. && gap<=24. && bearing<=16. && (center_first || ball_pivot.last)){
  const double yaw=chase_angle(c->hx,c->hy,dx,dy);
  const double power=fmin(60.,match_pickup_limit(c,rb));
  const double steer=penalty_clip(1.6*yaw,-.5*power,.5*power);
  const double left=power+fmin(0.,steer),right=power-fmax(0.,steer);
  for(int ms:{150,100,65}){
   if(!match_dribble_arc(ai,left,right,ms,MATCH_TIGHT_PASS,true))continue;
   ball_pivot={};c->match_pivoting=0;c->route_count=0;
   if(chase_send_pulse(ai,left,right,ms,1,0,false,false,true)<0)
    chase_recover(ai,"rolling pickup not acknowledged");
   return 1;
  }
 }
 const bool far_align=match_ball_turn_mode(ai)==CHASE_PIVOT;
 const double pivot_threshold=far_align?(ball_pivot.last>0.?7.:16.):(ball_pivot.last>0.?30.:70.);
 if(!contest_exit.active && !wing_ready && ((!at_fork && bearing>pivot_threshold) || center_first)){
  if(!ball_pivot.last){
   fprintf(stderr,"Match: pivot to loose ball, bearing %.1f deg.\n",bearing);
   field_sweep_active=0;field_sweep={};corner_sweep={};corner_pose={};forward_stall={};wall_watch={};
   c->route_count=c->match_acquiring=c->kick_started=0;
   if(ai->st.state<MATCH_RUSH_UNKNOWN || ai->st.state>MATCH_SAME_FINISH)ai->st.state=214;
  }
  return match_try_sweep(ai,fore,side,0,true);
 }
 if(ball_pivot.last){
  ball_pivot={}; // The next tactic can replace this live turn in the same frame.
 }
 if(edge_follow){
  wall_watch={};corner_pose={};forward_stall={};field_sweep_active=0;field_sweep={};
 }else{
  corner_sweep={};
  if(!field_sweep_active && match_corner_exit(ai))return 1;
  if(!field_sweep_active && match_wall_release(ai)){forward_stall={};return 1;}
  if(!field_sweep_active && match_forward_escape(ai))return 1;
 }
 if(edge_follow){
  contest_watch={};
  if(match_edge_sweep(ai,observed_opponent,controlled,reachable,fore,side))return 1;
 }
 if(field_sweep_active && match_continue_field_sweep(ai))return 1;
 if(match_release_pinned_ball(ai,observed_opponent && !evidence && c->match_ball_seen_at==c->now,fore,side))return 1;
 if(match_mouth_distance(c)<=22. &&
    match_edge_sweep(ai,observed_opponent,controlled,reachable,fore,side))return 1;
 if(match_kickoff_play(ai,controlled,reachable,can_steal,fore,side))return 1;
 if(match_edge_sweep(ai,observed_opponent,controlled,reachable,fore,side))return 1;
 const int loose_corner=corner && !controlled && !at_fork && c->match_ball_seen_at==c->now &&
      fore>0. && gap>=-7. && gap<=28. && fabs(side)<=MATCH_FORK_HALF_WINDOW_CM+13.;
 if(!contest_exit.active && (can_steal || loose_corner) && (ai->st.state!=MATCH_COLLISION || !reachable)){
  const double yaw=chase_angle(c->hx,c->hy,dx,dy);
  const double diff=match_steal_trim(gap,side);
  const double power=loose_corner?penalty_clip(38.+1.7*fmax(0.,gap),38.,80.):100.;
   const double left=power+fmin(0.,diff),right=power-fmax(0.,diff);
  for(int lease=170;lease>=90;lease-=40){
   if(!match_dribble_arc(ai,left,right,lease,MATCH_CONTACT_ARC))continue;
   if(ai->st.state!=MATCH_LOOSE_CHALLENGE)
    fprintf(stderr,"Match: challenging near ball, fork gap %+.1f cm, bearing %+.1f deg.\n",gap,yaw);
   ai->st.state=MATCH_LOOSE_CHALLENGE;c->kick_started=c->match_acquiring=c->route_count=0;
   c->match_defending=c->collision_defending=0;
   if(chase_pulse_command(ai,left,right,lease,1)==-1)chase_recover(ai,"close challenge not acknowledged");
   return 1;
  }
 }
 if(ai->st.state==MATCH_LOOSE_CHALLENGE){ai->st.state=214;c->entered=c->now;}
 const int carrying=bypass || striking || ai->st.state==215 || ai->st.state==MATCH_AIM_AFTER_PASS ||
                    ai->st.state==MATCH_CARRY_IN || (ai->st.state==214 && (at_fork || reachable));
 if(match_collision_play(ai,observed_opponent,at_fork,reachable,controlled,carrying,fore,side))return 1;
 /* Give the block priority immediately, including when a close carrier
  * intercepts a shot. Brief measurement jitter may keep an established
  * block, but never override a fork take or a ball we can reach first. */
 const int keep_block=ai->st.state==210 && c->opponent && !at_fork &&
      c->now-c->match_contested_at<=.22 && rb>ob+3. &&
      ob<opponent_radius(c)+BALL_RADIUS_CM+7.;
 if(keep_block){c->match_defending=1;match_defend(ai);return 1;}
 c->match_defending=0;c->match_challenging=0;
 if(ai->st.state==210){
  ai->st.state=201;c->match_acquiring=c->match_driving=c->route_count=0;
  fprintf(stderr,"Match 10: ball available; resuming attack.\n");
  return 0;
 }
 if(ai->st.state==211){
  chase_enter(ai,201);
  if(ai->st.state!=201)return 1;
 }
 if(striking || ai->st.state==207){
  const int open_run=striking && !c->match_clearance && match_open_goal_run(c);
  if(striking && !open_run && c->match_ball_seen_at==c->now && match_goal_range(c)>MATCH_GOAL_STANDOFF_CM &&
     match_carry_screened(c,c->match_line_by+c->match_outlet_distance*c->kick_y,0.)){
   ai->st.state=215;c->entered=c->now;c->kick_started=c->match_contact=0;
   return 0;
  }
  const double ball_side=c->hx*(c->by-c->ry)-c->hy*(c->bx-c->rx);
  const int screened=striking && !open_run && c->opponent &&
      !match_ball_lane(c,c->kick_x,c->kick_y,fmin(c->match_outlet_distance,38.));
  if(striking && !open_run && pursuing && (fabs(ball_side)>MATCH_FORK_HALF_WINDOW_CM || screened) &&
     match_goal_range(c)>MATCH_GOAL_STANDOFF_CM){
   /* The ball left the fork during the run. Replace the old line command
    * in this frame, retaining the selected point for the next release. */
   ai->st.state=215;c->entered=c->now;c->kick_started=0;c->match_contact=0;
   return 0;
  }
  if(striking && c->opponent &&
     ((c->pulse_active && c->pulse_until>c->now && !open_run && !match_defender_trailing(c) &&
       !chase_forward_clear(ai,(int)ceil((c->pulse_until-c->now)*1000.),0)) ||
      screened)){
   fprintf(stderr,"Match 6: defender closed the lane; repositioning.\n");
   ai->st.state=215;c->entered=c->now;c->kick_started=c->match_contact=0;
   return 0;
  }
  return 0;
 }
 return 0;
}

/* The roof marker has no unique front. Start with a normal forward drive
 * and use the first clear displacement along its axis to choose the sign. */
static void chase_opening_drive(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->opening_active){
  const double dx=c->rx-c->opening_x,dy=c->ry-c->opening_y;
  const double along=dx*c->opening_hx+dy*c->opening_hy;
  const double side=dx*c->opening_hy-dy*c->opening_hx;
  if(fabs(along)>=1.5 && fabs(side)<=.5*fabs(along) &&
     c->hx*c->opening_hx+c->hy*c->opening_hy>.90){
   if(along*c->opening_gear<0){c->hx=-c->hx;c->hy=-c->hy;}
   c->heading_confirmed=1;c->opening_active=0;
   fprintf(stderr,"%s: forward direction measured during %.1f cm opening drive.\n",c->match_mode?"Match 13":"Chase 200",fabs(along));
   chase_enter(ai,201);return;
  }
  if(c->now<c->pulse_until)return;
 }
 c->opening_x=c->rx;c->opening_y=c->ry;c->opening_hx=c->hx;c->opening_hy=c->hy;
 // If the ball is already at the fork, open a run-up instead of nudging
 // it with an unidentified front. The displacement still signs the roof.
 const double edge=penalty_edge_distance(c->rx,c->ry);
 // At a board the robot is placed facing the field. Move the nose into
 // view even if the ball is close; backing up would move toward the board.
 c->opening_gear=(!c->match_mode && edge>=FIELD_EDGE_MARGIN_CM &&
                  hypot(c->bx-c->rx,c->by-c->ry)<=CHASE_OPENING_REVERSE_RANGE_CM)?-1:1;
 if(chase_pulse(ai,c->opening_gear*65,c->opening_gear*65,240)!=0){
  chase_recover(ai,"opening drive not acknowledged");return;
 }
 if(!c->opening_active)
  fprintf(stderr,"%s: opening %s drive acknowledged, marker %.1f cm from nearest board.\n",c->match_mode?"Match 13":"Chase 200",
          c->opening_gear>0?"forward":"reverse",edge);
 c->opening_active=1;
}

/* A ball can leave the rectified image before its trailing edge is visible.
 * Keep a separate goal-line history so the scoring observation works even
 * when normal in-field tracking rejects a ball beyond the end line. */
static int chase_goal_observation(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(!c->shot_taken || !c->shot_goal_dir || sx<=2 || sy<=2)return 0;
 const double now=c->now;
 const struct PistonCameraFrame *f=penalty_camera_frame;
 const double gx=c->shot_goal_dir>0?FIELD_LENGTH_CM:0.;
 double bx=NAN,by=NAN;
 const int field_ball=penalty_ball_position(ai,&bx,&by);
 /* Near the edge the ordinary blob's centroid is pulled back into the
  * rectangle as its leading pixels are cropped. Use the uncropped patch
  * only when it agrees with that blob or with a recent ball trajectory. */
 if(f && f->goal_ball_seen && c->goal_sample_at>0. &&
    (!field_ball || hypot(bx-f->goal_ball_x,by-f->goal_ball_y)<=2.*BALL_RADIUS_CM+2.)){
  bx=f->goal_ball_x;by=f->goal_ball_y;
 }
 if((!ai->st.selfID || !ai->st.self) && (!isfinite(bx) || !isfinite(by))){
  c->goal_steps=c->goal_missing=0;c->goal_sample_at=c->goal_exit_at=0.;
  return 0;
 }
 if(!isfinite(bx) || !isfinite(by)){
  if(c->goal_missing<3)++c->goal_missing;
  double rx=(ai->st.self->cx-1.)*FIELD_LENGTH_CM/(sx-2.);
  double ry=(ai->st.self->cy-1.)*FIELD_WIDTH_CM/(sy-2.);
  if(f && f->calibrated){
   rx=rx*f->marker_scale[0]+f->marker_shift[0];
   ry=ry*f->marker_scale[1]+f->marker_shift[1];
  }
  const int covered=hypot(rx-c->goal_ball_x,ry-c->goal_ball_y)<=
                    CHASE_MARKER_TO_BAR_FACE_CM+BALL_RADIUS_CM+3.;
  return (!f || !f->goal_view_complete) && !covered &&
         c->shot_goal_dir*(c->goal_ball_x-gx)>=-BALL_RADIUS_CM &&
         c->goal_exit_at>0. && c->goal_missing>=3 && now>=c->goal_exit_at &&
         now-c->goal_sample_at<=.6 ? 2:0;
 }
 const double depth=c->shot_goal_dir*(bx-gx),old_depth=c->shot_goal_dir*(c->goal_ball_x-gx);
 const double step=depth-old_depth,dt=now-c->goal_sample_at;
 const double mouth=.5*CHASE_GOAL_WIDTH_CM-BALL_RADIUS_CM;
 const int continuous=c->goal_sample_at>0. && dt>0. && dt<=.30 &&
                      hypot(bx-c->goal_ball_x,by-c->goal_ball_y)<=250.*dt+2.;
 int result=0;
 const double previous_exit=c->goal_exit_at;
 c->goal_exit_at=0.;
 if(continuous && step>.15 && depth>=-18. && fabs(by-.5*FIELD_WIDTH_CM)<=mouth){
  const double line_y=by-depth*(by-c->goal_ball_y)/step;
  if(fabs(line_y-.5*FIELD_WIDTH_CM)<=mouth){
   if(c->goal_missing)c->goal_steps=0;
   if(!c->goal_steps){
    c->goal_ref_speed=step/dt;c->goal_ref_mid=now-.5*dt;
   }
   if(c->goal_steps<3)++c->goal_steps;
   if(old_depth<BALL_RADIUS_CM && depth>=BALL_RADIUS_CM &&
      (old_depth<=0. || c->goal_steps>=2) &&
      fabs(line_y+BALL_RADIUS_CM*(by-c->goal_ball_y)/step-.5*FIELD_WIDTH_CM)<=mouth)
    result=1;
   else if(c->goal_steps>=2 && depth>=-2.*BALL_RADIUS_CM-1. && step/dt>=10. &&
           fabs(line_y+BALL_RADIUS_CM*(by-c->goal_ball_y)/step-.5*FIELD_WIDTH_CM)<=mouth){
    // Use a conservative rolling deceleration and the slower endpoint
    // speed. A ball that can stop just past the crop must not end the round.
    const double span=now-.5*dt-c->goal_ref_mid;
    double decel=150.;
    if(c->goal_steps>=3 && span>=.11)
     decel=penalty_clip((c->goal_ref_speed-step/dt)/span+15.,45.,200.);
    const double distance=BALL_RADIUS_CM-depth+.8;
    const double speed=step/dt-.5*decel*dt;
    const double residual=speed*speed-2.*decel*distance;
    if(speed>0. && distance>0. && residual>=0.){
     const double travel_time=2.*distance/(speed+sqrt(residual));
     if(travel_time<=.35)c->goal_exit_at=now+travel_time+dt;
    }
   }
   /* A final partly visible ball slows on screen because its leading
    * pixels have left the image. Retain the preceding viable trajectory
    * only while it still moves into the mouth of a genuinely cropped goal. */
   if(!result && !c->goal_exit_at && previous_exit>0. && !c->goal_missing &&
      (!f || !f->goal_view_complete) && depth>=-2.*BALL_RADIUS_CM && depth<=0. &&
      now<=previous_exit+.15)c->goal_exit_at=previous_exit;
  }else c->goal_steps=0;
 }else c->goal_steps=0;
 c->goal_missing=0;c->goal_ball_x=bx;c->goal_ball_y=by;c->goal_sample_at=now;
 return result;
}

static void chase_goal_hold(struct RoboAI *ai,double now)
{
 struct ChaseData *c=&ai->st.chase;
 if(!c->brake_confirmed && (now<0. || now>=c->retry_at)){
  c->brake_confirmed=BT_chase_brake()==0;
  c->retry_at=now+CHASE_RETRY_SEC;
 }
}

/* Remember a stationary, wall-facing pose across a manual match reset. */


static int match_wall_facing(const struct ChaseData *c)
{
 return (c->rx<26. && c->hx<-.45) || (FIELD_LENGTH_CM-c->rx<26. && c->hx>.45) ||
        (c->ry<26. && c->hy<-.45) || (FIELD_WIDTH_CM-c->ry<26. && c->hy>.45);
}

static int match_wall_release(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(!c->heading_confirmed || !c->goal_dir || !match_wall_facing(c) ||
    c->match_ball_seen_at!=c->now || ai->st.state==290){
  wall_watch={};return 0;
 }
 const int releasing=wall_watch.owner==ai && c->now<wall_watch.release_until;
 if(!releasing && (wall_watch.owner!=ai || c->now-wall_watch.last>.4 ||
    hypot(c->rx-wall_watch.x,c->ry-wall_watch.y)>1.8 ||
    c->hx*wall_watch.hx+c->hy*wall_watch.hy<.985)){
  wall_watch={ai,ai->st.botCol,c->goal_dir,c->rx,c->ry,c->hx,c->hy,c->now,c->now,0.};
 }
 wall_watch.last=c->now;
 if(!releasing && c->now-wall_watch.since<.50)return 0;
 wall_watch.release_until=c->now+.15;
 return match_wall_probe(ai);
}

/* Count only the portion of each camera interval covered by the previous
 * acknowledged forward lease. A brake, a pivot, or tracking loss starts over. */
static int match_forward_escape(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 ForwardStallWatch &w=forward_stall;
 if(!c->heading_confirmed || !c->goal_dir || c->match_ball_seen_at!=c->now){
  w={};return 0;
 }
 const double dt=c->now-w.last;
 if(!c->pulse_active || c->brake_confirmed || c->match_drive_mean<=0. ||
    c->match_drive_mean+.01<.5*fabs(c->match_drive_diff) ||
    c->now>c->pulse_until+.10){
  w={};return 0;
 }
 if(w.last<=0. || dt<=0. || dt>.35 || hypot(c->rx-w.x,c->ry-w.y)>2.5 ||
    c->hx*w.hx+c->hy*w.hy<cos(12.*WHEEL_RAD)){
  w.x=c->rx;w.y=c->ry;w.hx=c->hx;w.hy=c->hy;w.driven=0.;
 }else{
  w.driven+=fmax(0.,fmin(c->now,c->pulse_until)-fmax(w.last,c->match_drive_at));
 }
 w.last=c->now;
 if(w.driven<.45)return 0;
 w={};match_start_field_sweep(ai);return 1;
}

/* A repeated hold produces no drive lease. Observe the robot pose even
 * after the opponent has carried the ball away from this corner. */
static int match_corner_exit(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 CornerPoseWatch &w=corner_pose;
 if(!c->heading_confirmed || !c->goal_dir || c->match_ball_seen_at!=c->now ||
    fmin(c->rx,FIELD_LENGTH_CM-c->rx)>25. || fmin(c->ry,FIELD_WIDTH_CM-c->ry)>25.){
  w={};return 0;
 }
 if(w.last==0. || c->now<w.last || c->now-w.last>.35 ||
    hypot(c->rx-w.x,c->ry-w.y)>2.5 || w.hx*c->hx+w.hy*c->hy<cos(12.*WHEEL_RAD)){
  w.since=c->now;w.x=c->rx;w.y=c->ry;w.hx=c->hx;w.hy=c->hy;
 }
 w.last=c->now;
 if(c->now-w.since<.45)return 0;
 w={};match_start_field_sweep(ai);return 1;
}

/* The placement assumption applies only at kickoff, never on tracking recovery. */
static void match_start_placed(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double inward_x=.5*FIELD_LENGTH_CM-c->rx,inward_y=.5*FIELD_WIDTH_CM-c->ry;
 const double dot=c->hx*wall_watch.hx+c->hy*wall_watch.hy;
 if(wall_watch.owner==ai && wall_watch.colour==ai->st.botCol &&
    c->now-wall_watch.last>=0. && c->now-wall_watch.last<=3. &&
    hypot(c->rx-wall_watch.x,c->ry-wall_watch.y)<=3. && fabs(dot)>.96 &&
    (wall_watch.last-wall_watch.since>=.49 || wall_watch.release_until>0.)){
  if(dot<0.){c->hx=-c->hx;c->hy=-c->hy;}
  c->goal_dir=wall_watch.goal;c->heading_confirmed=1;c->heading_step=0.;
  ai->st.side=c->goal_dir<0;ai->st.state=214;c->entered=c->now;
  wall_watch.last=c->now;
  fprintf(stderr,"Match: resuming tracked wall heading.\n");return;
 }
 wall_watch={};
 if(c->hx*inward_x+c->hy*inward_y<0.){c->hx=-c->hx;c->hy=-c->hy;}
 c->heading_confirmed=1;c->heading_step=0.;
 if(!c->goal_dir)c->goal_dir=inward_x<=0.?-1:1;
 ai->st.side=c->goal_dir<0;
 const double ox=c->ox-.5*FIELD_LENGTH_CM,oy=c->oy-.5*FIELD_WIDTH_CM;
 const int corner=c->opponent && fabs(ox)>.12*FIELD_LENGTH_CM && fabs(oy)>.12*FIELD_WIDTH_CM &&
                  fabs(inward_x)>.12*FIELD_LENGTH_CM && fabs(inward_y)>.12*FIELD_WIDTH_CM;
 const int diagonal=ox*inward_x>0. && oy*inward_y>0.;
 const int adjacent=(ox*inward_x>0.)!=(oy*inward_y>0.);
 ai->st.state=corner && diagonal?MATCH_RUSH_DIAGONAL:
              corner && adjacent?MATCH_RUSH_SAME:MATCH_RUSH_UNKNOWN;
 kickoff_arc_until=c->now+1.2;
 c->entered=c->now;
 fprintf(stderr,"Match kickoff: %s start, attacking %s.\n",
    ai->st.state==MATCH_RUSH_UNKNOWN?"unclassified":(diagonal?"diagonal":"same-side"),
    c->goal_dir<0?"left":"right");
}

/* End stale tactics while retaining the signed heading and the attacking goal.
 * During brief gaps the brick finishes its existing timed command. */
static void match_wait_for_tracking(struct RoboAI *ai)
{
 defensive_tail={};
 struct ChaseData *c=&ai->st.chase;
 wall_probe={};attempts={};rear_clear=REAR_IDLE;kickoff_arc_until=0.;
 if(c->last_seen>0.)fprintf(stderr,"Match: waiting for robot and ball tracking.\n");
 c->last_seen=0.;c->match_ball_seen_at=-1.;c->ball_vx=c->ball_vy=0.;
 c->opening_active=c->route_count=c->match_contact=c->match_defending=0;
 wall_watch={};contest_watch={};forward_stall={};corner_pose={};corner_sweep={};field_sweep={};ball_pivot={};edge_strike={};contest_exit={};side_retake=SIDE_IDLE;side_probe_at=0.;field_sweep_active=0;
 c->last_fork_at=0.;c->match_intake_at=0.;c->collision_defending=0;c->collision_theirs_since=0.;
 c->match_recollecting=0;c->kick_started=0;c->match_acquiring=0;
 if(ai->st.state!=MATCH_PLACED_KICKOFF && ai->st.state!=290)ai->st.state=c->heading_confirmed?214:200;
 c->match_driving=c->match_pivoting=0;c->frames=0;c->pulse_until=0.;
 match_brake(ai);
}

static void run_chase_frame(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double now=controller_clock();
 if(!c->match_mode && ai->st.state==208){chase_goal_hold(ai,now);return;}
 if(!isfinite(now)||now<0 || (c->last_frame>0 && now<c->last_frame)){
  if(ai->st.state==209 || (c->match_mode && (ai->st.state==208 || ai->st.state==212))){chase_goal_hold(ai,-1.);return;}
  c->now=0;c->last_frame=0;
  chase_recover(ai,"monotonic clock unavailable");return;
 }
 const double frame_gap=c->last_frame>0?now-c->last_frame:0;
 c->now=now;c->last_frame=now;
 if(c->match_mode && frame_gap>CHASE_FRAME_GAP_SEC){
  match_wait_for_tracking(ai);
 }else if(frame_gap>CHASE_FRAME_GAP_SEC){
  forward_stall={};corner_pose={};corner_sweep={};field_sweep={};ball_pivot={};edge_strike={};contest_exit={};side_retake=SIDE_IDLE;side_probe_at=0.;field_sweep_active=0;
  c->goal_sample_at=c->goal_exit_at=0.;c->goal_steps=c->goal_missing=0;
  c->heading_confirmed=0;
  if(c->match_mode){
   c->match_ball_at=0.;c->match_goal_entry=0;c->match_center_frames=0;
  }
  if(ai->st.state!=209 && !(c->match_mode && (ai->st.state==208 || ai->st.state==212 || ai->st.state==MATCH_PLACED_KICKOFF))){
   chase_recover(ai,"camera updates interrupted");return;
  }
 }

 const int goal=c->match_mode?0:chase_goal_observation(ai);
 if(goal==1 || (goal==2 && ai->st.state!=209)){
  ai->st.state=goal==1?208:209;
  c->frames=0;c->brake_confirmed=0;c->retry_at=0.;c->pulse_active=c->opening_active=0;
  chase_goal_hold(ai,now);
  ai->DPhead=clearDP(ai->DPhead);
  if(goal==1)
   fprintf(stderr,"Chase 208: whole ball crossed inside the goal opening. Place the robot and ball, then press r and t.\n");
  else
   fprintf(stderr,"Chase 209: likely goal beyond the camera crop; holding. Chase resumes if the ball returns to the field.\n");
  return;
 }
 if(ai->st.state==209){
  chase_goal_hold(ai,now);
  const double gx=c->shot_goal_dir>0?FIELD_LENGTH_CM:0.;
  const double depth=c->shot_goal_dir*(c->goal_ball_x-gx);
  if(c->brake_confirmed && ai->st.ballID && ai->st.ball && c->goal_sample_at==now &&
     depth< -BALL_RADIUS_CM && c->goal_ball_y>=0. && c->goal_ball_y<=FIELD_WIDTH_CM){
   if(++c->frames>=CONFIRM_FRAMES){
    c->goal_sample_at=c->goal_exit_at=0.;c->goal_steps=c->goal_missing=c->shot_goal_dir=c->shot_taken=0;
    chase_enter(ai,201);
   }
  }else c->frames=0;
  return;
 }
 if(ai->st.state==290 || (ai->st.state==200 && !c->opening_active)){
  if(!c->brake_confirmed){
   if(now<c->retry_at)return;
   c->brake_confirmed=BT_chase_brake()==0;
   if(!c->brake_confirmed){
    c->retry_at=now+CHASE_RETRY_SEC;return;
   }
  }
 }
 const double saved_x=c->rx,saved_y=c->ry,saved_bar=c->marker_to_bar;
 if(!chase_observe(ai)){
  defensive_tail={};wall_probe={};
  if(c->match_mode && c->heading_confirmed && c->last_seen>0. && !rebound.previous_frame_missing &&
     fmin(c->last_by,FIELD_WIDTH_CM-c->last_by)<=21.){
   rebound={true,c->last_by,now,0.,true};
   match_brake(ai);
   if(ai->st.state==290)return;
  }
  if(c->match_mode){
   if(ai->st.state==MATCH_GOAL_SPRINT){match_wait_for_tracking(ai);return;}
   // An invalid marker can fail validation after its coordinates were assigned.
   c->rx=saved_x;c->ry=saved_y;c->marker_to_bar=saved_bar;
   if(c->last_seen>0. && now-c->last_seen<=.25)return;
   match_wait_for_tracking(ai);
   return;
  }
  forward_stall={};corner_pose={};corner_sweep={};field_sweep={};ball_pivot={};edge_strike={};contest_exit={};side_retake=SIDE_IDLE;side_probe_at=0.;field_sweep_active=0;
  contest_watch={};
  if(ai->st.state==MATCH_PLACED_KICKOFF){match_brake(ai);return;}
  if(!c->kick_started)c->heading_confirmed=0;
  chase_recover(ai,"missing or invalid robot/ball tracking");return;
 }
 rebound.previous_frame_missing=false;
 if(c->match_ball_seen_at!=now)wall_probe={};
 // chase_observe has already validated the measured marker on the pitch.
 // The waypoint margin applies when planning travel, not to a starting pose.
 if(!c->match_mode && c->opponent && hypot(c->rx-c->ox,c->ry-c->oy)<
    CHASE_BODY_RADIUS_CM+opponent_radius(c)+CHASE_CLEARANCE_CM){
  chase_recover(ai,"opponent inside robot clearance");return;
 }
 if(ai->st.state==290){
  forward_stall={};corner_pose={};corner_sweep={};field_sweep={};ball_pivot={};edge_strike={};contest_exit={};side_retake=SIDE_IDLE;side_probe_at=0.;field_sweep_active=0;
  // If contact might already have happened, watch the ball before rearming.
  chase_enter(ai,c->resume_state==207?207:(c->heading_confirmed?201:200));
  if(ai->st.state!=200)return;
 }
 if(c->match_mode && ai->st.state==MATCH_PLACED_KICKOFF){
  match_start_placed(ai);
 }
 if(c->match_mode && c->heading_confirmed && c->goal_dir && c->match_ball_seen_at==now){
  if(match_goal_sprint(ai))return;
  if(match_defensive_tail(ai))return;
  if(match_rebound_chase(ai))return;
  if(wall_probe.active && match_wall_probe(ai))return;
  if(match_clear_rear_at_goal(ai))return;
  if((ai->st.state==210 || ai->st.state==MATCH_COLLISION) && match_hold_block(ai))return;
  if(!match_leave_contact_for_loose_ball(ai) && match_retry_stall(ai))return;
 }
 if(c->match_mode && match_handle_play(ai))return;
 if(!c->heading_confirmed && ai->st.state!=207){
  ai->st.state=200;chase_opening_drive(ai);return;
 }
 if(ai->st.state==200){chase_enter(ai,201);return;}
 if(ai->st.state==201 && !c->match_mode)chase_select_goal(c);
 if(ai->st.state>=202 && ai->st.state<=206 && !(ai->st.state==206 && c->kick_started)){
  if(c->route_count<=0 || c->route_count>CHASE_ROUTE_MAX || c->route_index<0 ||
     c->route_index>=c->route_count || !isfinite(c->route_x[c->route_index]) ||
     !isfinite(c->route_y[c->route_index]) || !isfinite(c->plan_started)){
   chase_recover(ai,"invalid waypoint or plan");return;
  }
  if(c->plan_started>now ||
     hypot(c->bx-c->planned_bx,c->by-c->planned_by)>CHASE_REPLAN_CM ||
     (ai->st.state<=203 && !chase_clear(ai,c->rx,c->ry,c->route_x[c->route_index],c->route_y[c->route_index],1))){
   chase_enter(ai,201);return;
  }
 }
 if(c->pulse_active && ai->st.state==203){
  const double remaining=c->pulse_until-now;
  if(remaining>0 && !chase_forward_clear(ai,(int)ceil(remaining*1000),1)){
   chase_enter(ai,201);return;
  }
 }
 int result=0;
 switch(ai->st.state){
  case 201:
   if(c->match_mode){result=match_attack(ai);break;}
   result=plan_chase_kick(ai);
   if(result>0)chase_enter(ai,result==2?204:202);
   else if(!c->frames){
    fprintf(stderr,"%s: no clear setup yet; robot (%.1f, %.1f), ball (%.1f, %.1f) cm; retrying.\n",c->match_mode?"Match 1":"Chase 201",
            c->rx,c->ry,c->bx,c->by);
    c->frames=1;
   }
   break;
  case 202: result=turn_to_waypoint(ai);if(result==1)chase_enter(ai,203);break;
  case 203: result=drive_to_waypoint(ai);if(result==1)chase_enter(ai,204);else if(result==2)chase_enter(ai,202);break;
  case 204: result=align_to_ball(ai);if(result==1)chase_enter(ai,205);break;
  case 205:
   result=approach_for_kick(ai);
   if(result==1){
    /* Replace the active forward approach lease immediately. */
    ai->st.state=206;c->frames=0;c->entered=now;
    result=execute_safe_push(ai);
    if(result==1)chase_enter(ai,207);
   }else if(result==2)chase_enter(ai,204);
   break;
  case 214: case 215: case MATCH_AIM_AFTER_PASS: case MATCH_CARRY_IN: case MATCH_DRIBBLE_CW: case MATCH_DRIBBLE_CCW:
   if(!c->match_mode){chase_recover(ai,"unknown chase state");return;}
   result=match_attack(ai);break;
  case 206:
   result=execute_safe_push(ai);
   if(c->match_mode && result==1){
    c->kick_started=0;c->match_acquiring=0;ai->st.state=214;
    result=match_attack(ai);
   }else if(result==1)chase_enter(ai,207);
   break;
  case 207:
   if(c->match_mode){ai->st.state=201;result=match_attack(ai);}
   else{result=observe_ball_motion(ai);if(result==1)chase_enter(ai,201);}
   break;
  default: chase_recover(ai,"unknown chase state");return;
 }
 if(result==-1)chase_recover(ai,"motor command not acknowledged");
 else if(result==-2 && c->match_mode && c->match_ball_seen_at==c->now){
  ai->st.state=214;c->route_count=c->route_index=c->match_acquiring=c->kick_started=0;
  const double yaw=chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
  if(match_forward_arc(ai,yaw,62.)==-1)chase_recover(ai,"ball recovery drive not acknowledged");
 }else if(result==-2)chase_enter(ai,201);
}

void run_chase(struct RoboAI *ai)
{
 const bool pivoting=ai->st.chase.match_mode && ball_pivot.last>0.;
 run_chase_frame(ai);
 ChaseData *c=&ai->st.chase;
 // If the planner issued a replacement this frame, hand over directly.
 // If it had no command, cancel the remaining portion of the old pivot.
 if(pivoting && !ball_pivot.last && c->pulse_active && c->match_drive_mean==0. && c->match_drive_at!=c->now)
  match_brake(ai);
 // Some tactics return after a transition, a rejected path, or a guard hold.
 // Renew play on the same valid image if there is no live wheel command.
 if(c->match_mode && c->now>0. && ai->st.state!=290 && c->heading_confirmed &&
    c->goal_dir && c->last_seen==c->now && c->match_ball_seen_at==c->now &&
    defensive_tail.last!=c->now &&
    (!c->pulse_active || c->pulse_until<=c->now || c->brake_confirmed))
  match_wall_probe(ai);
}

