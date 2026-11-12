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
#include <time.h>
#include "roboAI.h"			// <--- Look at this header file!
extern int sx;              // Get access to the image size from the imageCapture module
extern int sy;
int laggy=0;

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

 BT_drive(LEFT_MOTOR, RIGHT_MOTOR, 30);			// Start forward motion to establish heading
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

 switch (mode) {
 case AI_SOCCER:
	fprintf(stderr,"Standard Robo-Soccer mode requested\n");
        ai->st.state=0;		// <-- Set AI initial state to 0
        break;
 case AI_PENALTY:
// 	fprintf(stderr,"Penalty mode! let's kick it!\n");
	ai->st.state=100;	// <-- Set AI initial state to 100
        break;
 case AI_CHASE:
	fprintf(stderr,"Chasing the ball...\n");
	ai->st.state=200;	// <-- Set AI initial state to 200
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
  static double old_dx=0, old_dy=0;
      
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
 if (ai->st.state==0||ai->st.state==100||ai->st.state==200)  	// Initial set up - find own, ball, and opponent blobs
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
       if (((ai->st.smx*ai->st.sdx)+(ai->st.smy*ai->st.sdy))<0)
       {
           ai->st.self->dx*=-1.0;
           ai->st.self->dy*=-1.0;
           ai->st.sdx*=-1;
           ai->st.sdy*=-1;
       }
       old_dx=ai->st.sdx;
       old_dy=ai->st.sdy;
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
  
  // Initialize BotInfo structures
   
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
  switch (ai->st.state)
  {
   case 101:
    BT_all_stop(0);
    if (choose_shot_point(ai))
    {
     ai->st.turn_heading_x=old_dx;
     ai->st.turn_heading_y=old_dy;
     ai->st.turn_started_at=0;
     ai->st.turn_aligned_frames=0;
     ai->st.turn_fault=0;
     ai->st.drive_started_at=0;
     ai->st.drive_fault=0;
     ai->st.arrival_until=0;
     ai->st.arrival_frames=0;
     ai->st.state=102;
    }
    break;
   case 102:
    if (turn_to_shot_point(ai)==1) ai->st.state=103;
    break;
   case 103:
   {
    const int result=drive_to_shot_point(ai);
    if (result==1)
    {
     ai->st.turn_started_at=0;
     ai->st.turn_aligned_frames=0;
     ai->st.turn_fault=0;
     ai->st.state=104;
    }
    else if (result==2)
    {
     ai->st.turn_started_at=0;
     ai->st.turn_aligned_frames=0;
     ai->st.turn_fault=0;
     ai->st.state=102;
    }
    break;
   }
   case 104:
    if (align_shot(ai)==1)
    {
     ai->st.approach_phase=0;
     ai->st.approach_frames=0;
     ai->st.approach_fault=0;
     ai->st.approach_until=0;
     ai->st.state=105;
    }
    break;
   case 105:
   {
    const int result=approach_ball(ai);
    if (result==1)
    {
     ai->st.shot_started=0;
     ai->st.shot_fault=0;
     ai->st.shot_until=0;
     ai->st.state=106;
    }
    else if (result==2)
    {
     ai->st.turn_started_at=0;
     ai->st.turn_aligned_frames=0;
     ai->st.turn_fault=0;
     ai->st.state=104;
    }
    break;
   }
   case 106:
    if (execute_shot(ai)==1) ai->st.state=107;
    break;
   case 107:
    // Result assessment is the next implementation step. Do not retry yet.
    BT_all_stop(1);
    break;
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



/* Compare robot-to-ball with ball-to-opponent-goal in physical coordinates.
 * This checks position on the shooting line, independently of marker heading.
 * Return 1 within tolerance, 0 misaligned, -1 unavailable geometry.
 */
int check_shot_line(struct RoboAI *ai, const char *stage)
{
 if (!ai || !ai->st.selfID || !ai->st.ballID || !ai->st.self ||
     !ai->st.ball || sx<=2 || sy<=2 || (ai->st.side!=0 && ai->st.side!=1)) return -1;
 const double kx=FIELD_LENGTH_CM/(sx-2.0), ky=FIELD_WIDTH_CM/(sy-2.0);
 const double bx=(ai->st.ball->cx-1)*kx, by=(ai->st.ball->cy-1)*ky;
 const double rx=(ai->st.self->cx-1)*kx, ry=(ai->st.self->cy-1)*ky;
 const double ux=bx-rx, uy=by-ry;
 const double vx=(ai->st.side==0 ? FIELD_LENGTH_CM : 0)-bx;
 const double vy=FIELD_WIDTH_CM/2.0-by;
 const double a=hypot(ux,uy), b=hypot(vx,vy);
 if (!isfinite(a) || !isfinite(b) || a<1e-6 || b<1e-6) return -1;
 const double error=atan2(ux*vy-uy*vx,ux*vx+uy*vy)*180.0/3.141592653589793;
 const double offset=fabs(ux*vy-uy*vx)/b;
 fprintf(stderr,"Shot line [%s]: angle %.2f deg, lateral offset %.2f cm.\n",stage,error,offset);
 return fabs(error)<=SHOT_LINE_TOLERANCE_DEG ? 1 : 0;
}

/* State 101: choose a point SHOT_DISTANCE_CM behind the ball, away from goal centre.
 * Requires the field corners to have been calibrated. getH() maps those
 * corners to (1,1)..(sx-1,sy-1), so the physical spans are sx-2 and sy-2.
 * Normalize in centimetres, not pixels: the two image scales can differ.
 * This selects a destination only; it does not plan an obstacle-free route.
 */
int choose_shot_point(struct RoboAI *ai)
{
 if (ai==NULL) return 0;
 ai->st.shot_point_valid=0;
 ai->DPhead=clearDP(ai->DPhead);
 if (!ai->st.selfID || ai->st.self==NULL ||
     !ai->st.ballID || ai->st.ball==NULL || sx<=2 || sy<=2 ||
     (ai->st.side!=0 && ai->st.side!=1)) return 0;

 const double cm_per_x=FIELD_LENGTH_CM/(sx-2.0);
 const double cm_per_y=FIELD_WIDTH_CM/(sy-2.0);
 const double ball_x=(ai->st.ball->cx-1.0)*cm_per_x;
 const double ball_y=(ai->st.ball->cy-1.0)*cm_per_y;
 const double goal_x=(ai->st.side==0) ? FIELD_LENGTH_CM : 0.0;
 const double goal_y=FIELD_WIDTH_CM/2.0;
 const double dx=goal_x-ball_x;
 const double dy=goal_y-ball_y;
 const double distance=hypot(dx,dy);
 if (!isfinite(distance) || distance<1e-6 ||
     ball_x<0 || ball_x>FIELD_LENGTH_CM ||
     ball_y<0 || ball_y>FIELD_WIDTH_CM) return 0;

 const double target_x=ball_x-SHOT_DISTANCE_CM*dx/distance;
 const double target_y=ball_y-SHOT_DISTANCE_CM*dy/distance;
 // Do not silently move an out-of-field target: that would change shot alignment.
 // Robot-body clearance and route checks belong to the later movement step.
 if (target_x<0 || target_x>FIELD_LENGTH_CM ||
     target_y<0 || target_y>FIELD_WIDTH_CM) return 0;

 ai->st.shot_point_x=1.0+target_x/cm_per_x;
 ai->st.shot_point_y=1.0+target_y/cm_per_y;
 ai->st.shot_point_valid=1;
 ai->DPhead=addCross(ai->DPhead,(int)lround(ai->st.shot_point_x),
                    (int)lround(ai->st.shot_point_y),12,255,255,255);
 fprintf(stderr,"Shot point: (%.1f, %.1f) pixels; %.1f cm behind ball\n",
         ai->st.shot_point_x,ai->st.shot_point_y,SHOT_DISTANCE_CM);
 return 1;
}

/* State 102: turn in place toward the selected point, once per camera frame.
 * Image y increases downward, so positive signed error means clockwise.
 * Resolve the marker axis's 180-degree ambiguity using the previous heading,
 * initially supplied by the teacher's self-ID routine. This assumes a fixed
 * elongated marker and less than 90 degrees of rotation between frames.
 * Return 1 after three aligned frames, 0 while turning, -1 on a latched fault.
 * Reset the AI ('r') after a fault; do not resume with an uncertain heading.
 */
int turn_to_shot_point(struct RoboAI *ai)
{
 if (ai==NULL) { BT_all_stop(0); return -1; }
 if (ai->st.turn_fault) { BT_all_stop(0); return -1; }
 struct timespec now;
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0)
 {
  ai->st.turn_fault=1;
  BT_all_stop(0);
  return -1;
 }
 const double seconds=now.tv_sec+now.tv_nsec/1e9;
 if (ai->st.turn_started_at==0) ai->st.turn_started_at=seconds;
 if (!ai->st.shot_point_valid || !ai->st.selfID || ai->st.self==NULL ||
     sx<=2 || sy<=2 || seconds-ai->st.turn_started_at>8.0)
 {
  fprintf(stderr,"Turn stopped: missing detection/target or 8-second timeout. Reset AI to retry.\n");
  ai->st.turn_fault=1;
  BT_all_stop(0);
  return -1;
 }
 double hx=ai->st.sdx, hy=ai->st.sdy;
 const double previous_length=hypot(ai->st.turn_heading_x,ai->st.turn_heading_y);
 const double heading_length=hypot(hx,hy);
 const double scale_x=FIELD_LENGTH_CM/(sx-2.0);
 const double scale_y=FIELD_WIDTH_CM/(sy-2.0);
 const double tx=(ai->st.shot_point_x-ai->st.self->cx)*scale_x;
 const double ty=(ai->st.shot_point_y-ai->st.self->cy)*scale_y;
 const double target_distance=hypot(tx,ty);
 if (!isfinite(heading_length) || heading_length<1e-6 ||
     !isfinite(previous_length) || previous_length<1e-6 ||
     !isfinite(target_distance) || target_distance<1e-6)
 {
  ai->st.turn_fault=1;
  BT_all_stop(0);
  fprintf(stderr,"Turn stopped: direction cannot be determined. Reset AI to retry.\n");
  return -1;
 }
 if (hx*ai->st.turn_heading_x+hy*ai->st.turn_heading_y<0)
 { hx=-hx; hy=-hy; }
 ai->st.turn_heading_x=hx;
 ai->st.turn_heading_y=hy;
 // Compare both directions in physical coordinates, not stretched pixels.
 hx*=scale_x;
 hy*=scale_y;
 const double error=atan2(hx*ty-hy*tx,hx*tx+hy*ty);
 if (fabs(error)<=8.0*3.141592653589793/180.0)
 {
  BT_all_stop(0);
  ai->st.turn_aligned_frames++;
  if (ai->st.turn_aligned_frames>=3)
  {
   fprintf(stderr,"Turn aligned: three frames within 8 degrees. Entering state 103.\n");
   return 1;
  }
  return 0;
 }
 ai->st.turn_aligned_frames=0;
 const int power=(error>0) ? 12 : -12;
 if (BT_turn(LEFT_MOTOR,power,RIGHT_MOTOR,-power)!=0)
 {
  ai->st.turn_fault=1;
  BT_all_stop(0);
  fprintf(stderr,"Turn stopped: motor command failed. Reset AI to retry.\n");
  return -1;
 }
 return 0;
}

/* State 103: move the tracked marker centre toward the selected shot point.
 * Called once per camera frame. Distances are measured in physical cm.
 * Return 0 while driving, 1 on arrival, 2 to re-align in 102, -1 on a
 * latched fault. Stop before every transition. Preserve heading continuity
 * when returning to 102; do not reuse the initial self-ID heading.
 * The 20-second limit spans re-alignment retries and is checked per frame.
 */
int drive_to_shot_point(struct RoboAI *ai)
{
 if (ai==NULL) { BT_all_stop(0); return -1; }
 if (ai->st.drive_fault) { BT_all_stop(0); return -1; }
 struct timespec now;
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0)
 {
  ai->st.drive_fault=1;
  BT_all_stop(0);
  return -1;
 }
 const double seconds=now.tv_sec+now.tv_nsec/1e9;
 if (ai->st.drive_started_at==0) ai->st.drive_started_at=seconds;
 if (!ai->st.shot_point_valid || !ai->st.selfID || ai->st.self==NULL ||
     sx<=2 || sy<=2 || seconds-ai->st.drive_started_at>20.0)
 {
  ai->st.drive_fault=1;
  BT_all_stop(0);
  fprintf(stderr,"Drive stopped: missing detection/target or 20-second timeout. Reset AI to retry.\n");
  return -1;
 }
 const double scale_x=FIELD_LENGTH_CM/(sx-2.0);
 const double scale_y=FIELD_WIDTH_CM/(sy-2.0);
 const double tx=(ai->st.shot_point_x-ai->st.self->cx)*scale_x;
 const double ty=(ai->st.shot_point_y-ai->st.self->cy)*scale_y;
 const double distance=hypot(tx,ty);
 double hx=ai->st.sdx, hy=ai->st.sdy;
 const double heading_length=hypot(hx,hy);
 const double previous_length=hypot(ai->st.turn_heading_x,ai->st.turn_heading_y);
 if (!isfinite(distance) || !isfinite(heading_length) || heading_length<1e-6 ||
     !isfinite(previous_length) || previous_length<1e-6)
 {
  ai->st.drive_fault=1;
  BT_all_stop(0);
  fprintf(stderr,"Drive stopped: position or heading cannot be determined. Reset AI to retry.\n");
  return -1;
 }
 if (hx*ai->st.turn_heading_x+hy*ai->st.turn_heading_y<0)
 { hx=-hx; hy=-hy; }
 ai->st.turn_heading_x=hx;
 ai->st.turn_heading_y=hy;
 // Arrival takes priority: at the target there is no useful target direction.
 if (distance<=1.5)
 {
  BT_all_stop(1);
  if (ai->st.arrival_until==0) { ai->st.arrival_until=seconds+0.4; return 0; }
  if (seconds<ai->st.arrival_until) return 0;
  if (check_shot_line(ai,"103 arrival")!=1)
  {
   ai->st.drive_fault=1;
   fprintf(stderr,"State 103 stopped: robot, ball and goal not aligned or tracking unavailable. Reset AI to reposition.\n");
   return -1;
  }
  if (++ai->st.arrival_frames<3) return 0;
  fprintf(stderr,"Shot point reached: %.2f cm away. Entering state 104 for shot alignment.\n",distance);
  return 1;
 }
 ai->st.arrival_until=0;
 ai->st.arrival_frames=0;
 hx*=scale_x;
 hy*=scale_y;
 const double error=atan2(hx*ty-hy*tx,hx*tx+hy*ty);
 if (fabs(error)>18.0*3.141592653589793/180.0)
 {
  BT_all_stop(0);
  fprintf(stderr,"Drive paused: heading error %.1f degrees; return to state 102.\n",error*180.0/3.141592653589793);
  return 2;
 }
 const int power=(distance<=10.0) ? 15 : 30;
 if (BT_drive(LEFT_MOTOR,RIGHT_MOTOR,power)!=0)
 {
  ai->st.drive_fault=1;
  BT_all_stop(0);
  fprintf(stderr,"Drive stopped: motor command failed. Reset AI to retry.\n");
  return -1;
 }
 return 0;
}

/* State 104: settle, then rotate in place toward the current ball position.
 * State 101 places the robot behind the ball relative to goal centre.
 * Preserve the heading from 103; never reuse the initial self-ID heading.
 * Use power 12, EV3-timed 100 ms pulses, 3-degree tolerance,
 * and three-frame confirmation without a total timeout. Return 1 aligned, 0 turning,
 * or -1 on a latched fault. No forward motion or shooting in this function.
 */
int align_shot(struct RoboAI *ai)
{
 if (ai==NULL) { BT_all_stop(1); return -1; }
 if (ai->st.turn_fault) { BT_all_stop(1); return -1; }
 struct timespec now;
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0)
 {
  ai->st.turn_fault=1;
  BT_all_stop(1);
  return -1;
 }
 const double seconds=now.tv_sec+now.tv_nsec/1e9;
 if (ai->st.turn_started_at==0)
 {
  ai->st.turn_started_at=seconds;
  ai->st.shot_turn_phase=0;
  ai->st.shot_phase_until=0;
 }
 if (!ai->st.ballID || ai->st.ball==NULL ||
     (ai->st.side!=0 && ai->st.side!=1) || !ai->st.selfID || ai->st.self==NULL ||
     sx<=2 || sy<=2)
 {
  fprintf(stderr,"Shot alignment stopped: robot/ball detection or field data missing. Reset AI to retry.\n");
  ai->st.turn_fault=1;
  BT_all_stop(1);
  return -1;
 }
 const double elapsed=seconds-ai->st.turn_started_at;
 // Let the drive stop before making a new heading decision.
 if (elapsed<0.4)
 {
  BT_all_stop(1);
  ai->st.turn_aligned_frames=0;
  return 0;
 }
 // EV3 ends each powered pulse itself; brake and allow settling before measuring.
 if (ai->st.shot_turn_phase==1)
 {
  if (seconds<ai->st.shot_phase_until) return 0;
  BT_all_stop(1);
  ai->st.shot_turn_phase=2;
  ai->st.shot_phase_until=seconds+0.6;
  return 0;
 }
 if (ai->st.shot_turn_phase==2)
 {
  BT_all_stop(1);
  if (seconds<ai->st.shot_phase_until) return 0;
  ai->st.shot_turn_phase=0;
 }
 double hx=ai->st.sdx, hy=ai->st.sdy;
 const double previous_length=hypot(ai->st.turn_heading_x,ai->st.turn_heading_y);
 const double heading_length=hypot(hx,hy);
 const double scale_x=FIELD_LENGTH_CM/(sx-2.0);
 const double scale_y=FIELD_WIDTH_CM/(sy-2.0);
 const double goal_x=(ai->st.side==0) ? sx-1.0 : 1.0;
 const double tx=(ai->st.ball->cx-ai->st.self->cx)*scale_x;
 const double ty=(ai->st.ball->cy-ai->st.self->cy)*scale_y;
 const double target_distance=hypot(tx,ty);
 if (!isfinite(heading_length) || heading_length<1e-6 ||
     !isfinite(previous_length) || previous_length<1e-6 ||
     !isfinite(target_distance) || target_distance<1e-6)
 {
  ai->st.turn_fault=1;
  BT_all_stop(1);
  fprintf(stderr,"Shot alignment stopped: direction cannot be determined. Reset AI to retry.\n");
  return -1;
 }
 if (hx*ai->st.turn_heading_x+hy*ai->st.turn_heading_y<0)
 { hx=-hx; hy=-hy; }
 ai->st.turn_heading_x=hx;
 ai->st.turn_heading_y=hy;
 // Compare both directions in physical coordinates, not stretched pixels.
 hx*=scale_x;
 hy*=scale_y;
 const double error=atan2(hx*ty-hy*tx,hx*tx+hy*ty);
 if (fabs(error)<=3.0*3.141592653589793/180.0)
 {
  BT_all_stop(1);
  ai->st.turn_aligned_frames++;
  if (ai->st.turn_aligned_frames>=3)
  {
   fprintf(stderr,"Alignment diagnostic: goal_error=%.2f deg, ball_error=%.2f deg, self=(%.1f,%.1f), ball=(%.1f,%.1f), heading=(%.4f,%.4f)\n",atan2(hx*((sy/2.0-ai->st.ball->cy)*scale_y)-hy*((goal_x-ai->st.ball->cx)*scale_x),hx*((goal_x-ai->st.ball->cx)*scale_x)+hy*((sy/2.0-ai->st.ball->cy)*scale_y))*180.0/3.141592653589793,error*180.0/3.141592653589793,ai->st.self->cx,ai->st.self->cy,ai->st.ball->cx,ai->st.ball->cy,hx,hy);
   fprintf(stderr,"Shot aligned: three settled frames within 3 degrees toward ball. Entering state 105 (slow approach).\n");
   return 1;
  }
  return 0;
 }
 ai->st.turn_aligned_frames=0;
 const int power=(error>0) ? 12 : -12;
 // The supplied nonblocking API times each motor on the EV3 (milliseconds).
 // Commands are sent separately, so their starts need not be simultaneous.
 if (BT_timed_motor_port_start(LEFT_MOTOR,power,0,100,0)!=0 ||
     BT_timed_motor_port_start(RIGHT_MOTOR,-power,0,100,0)!=0)
 {
  ai->st.turn_fault=1;
  BT_all_stop(1);
  fprintf(stderr,"Shot alignment stopped: motor command failed. Reset AI to retry.\n");
  return -1;
 }
 // Start the wait after both commands return, never from an older frame time.
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0)
 {
  ai->st.turn_fault=1;
  BT_all_stop(1);
  return -1;
 }
 ai->st.shot_turn_phase=1;
 ai->st.shot_phase_until=now.tv_sec+now.tv_nsec/1e9+0.1;
 fprintf(stderr,"Shot turn pulse: error=%.2f deg, power=%d, EV3 duration=100 ms\n",
         error*180.0/3.141592653589793,power);
 return 0;
}



/* State 105: short, low-power forward pulses with fresh settled observations.
 * Distances are in the calibrated ground plane. Return 1 ready to shoot,
 * 2 needing alignment, 0 approaching, or -1 on a latched fault.
 */
int approach_ball(struct RoboAI *ai)
{
 struct timespec now;
 double seconds,hx,hy,scale_x,scale_y,length,dx,dy,forward,error,gap;
 int pulse_ms;
 if (ai==NULL) { BT_all_stop(1); return -1; }
 if (ai->st.approach_fault) { BT_all_stop(1); return -1; }
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0) goto approach_failed;
 seconds=now.tv_sec+now.tv_nsec/1e9;
 if (!ai->st.selfID || !ai->st.ballID || ai->st.self==NULL ||
     ai->st.ball==NULL || sx<=2 || sy<=2) goto approach_failed;
 if (ai->st.approach_phase==1)
 {
  if (seconds<ai->st.approach_until) return 0;
  BT_all_stop(1);
  ai->st.approach_phase=2;
  ai->st.approach_until=seconds+0.4;
  return 0;
 }
 if (ai->st.approach_phase==2 && seconds<ai->st.approach_until) return 0;
 ai->st.approach_phase=0;
 hx=ai->st.sdx; hy=ai->st.sdy;
 if (!isfinite(hx) || !isfinite(hy) || hypot(hx,hy)<1e-6) goto approach_failed;
 if (hx*ai->st.turn_heading_x+hy*ai->st.turn_heading_y<0) { hx=-hx; hy=-hy; }
 ai->st.turn_heading_x=hx; ai->st.turn_heading_y=hy;
 scale_x=FIELD_LENGTH_CM/(sx-2.0); scale_y=FIELD_WIDTH_CM/(sy-2.0);
 hx*=scale_x; hy*=scale_y;
 length=hypot(hx,hy);
 hx/=length; hy/=length;
 dx=(ai->st.ball->cx-ai->st.self->cx)*scale_x;
 dy=(ai->st.ball->cy-ai->st.self->cy)*scale_y;
 forward=dx*hx+dy*hy;
 error=atan2(hx*dy-hy*dx,forward)*180.0/3.141592653589793;
 gap=forward-MARKER_TO_BAR_CM-BALL_RADIUS_CM;
 if (!isfinite(gap) || !isfinite(error) || gap<1.5) goto approach_failed;
 if (fabs(error)>3.0)
 {
  BT_all_stop(1);
  fprintf(stderr,"Approach paused: angle %.2f deg, gap %.2f cm; return to 104.\n",error,gap);
  return 2;
 }
 if (gap<=APPROACH_GAP_CM+0.5)
 {
  BT_all_stop(1);
  if (check_shot_line(ai,"105 before shot")!=1)
  {
   fprintf(stderr,"State 105 stopped: shooting line changed during approach; do not shoot. Reset AI to reposition.\n");
   goto approach_failed;
  }
  if (++ai->st.approach_frames<3) return 0;
  fprintf(stderr,"Approach ready: estimated crossbar gap %.2f cm, angle %.2f deg. Entering 106.\n",gap,error);
  return 1;
 }
 ai->st.approach_frames=0;
 pulse_ms=(gap>6.0)?100:50;
 if (BT_timed_motor_port_start(LEFT_MOTOR|RIGHT_MOTOR,APPROACH_POWER,0,pulse_ms,0)<0)
  goto approach_failed;
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0) goto approach_failed;
 ai->st.approach_until=now.tv_sec+now.tv_nsec/1e9+pulse_ms/1000.0;
 ai->st.approach_phase=1;
 fprintf(stderr,"Approach pulse: gap %.2f cm, angle %.2f deg, power %d, %d ms.\n",gap,error,APPROACH_POWER,pulse_ms);
 return 0;
approach_failed:
 ai->st.approach_fault=1;
 BT_all_stop(1);
 fprintf(stderr,"Approach stopped: missing tracking, invalid geometry/shooting line, gap below 1.5 cm or command failure. Reset AI to retry.\n");
 return -1;
}

/* State 106: one straight timed push, then brake. Never sleep in the frame loop.
 * The EV3 times the motion itself; loss of camera frames cannot extend the push.
 * Returns 0 while running, 1 after stopping, -1 on a latched fault.
 * Reset the shot fields on every transition from 105 to 106.
 */
int execute_shot(struct RoboAI *ai)
{
 struct timespec now;
 double seconds;
 if (ai==NULL) { BT_all_stop(1); return -1; }
 if (ai->st.shot_fault) { BT_all_stop(1); return -1; }
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0) goto shot_failed;
 seconds=now.tv_sec+now.tv_nsec/1e9;
 if (!ai->st.shot_started)
 {
  // Require current detections before initiating the single push.
  if (ai->st.self==NULL || ai->st.ball==NULL)
  {
   BT_all_stop(1);
   return 0;
  }
  // Recheck the next camera frame immediately before issuing motor commands.
  if (check_shot_line(ai,"106 launch")!=1) goto shot_failed;
  // Trial straight-line trim: lower left power to compensate for right drift.
  // The teacher API requires separate commands for different motor powers.
  if (BT_timed_motor_port_start(LEFT_MOTOR,SHOT_LEFT_POWER,
       SHOT_RAMP_UP_MS,SHOT_RUN_MS,SHOT_RAMP_DOWN_MS)<0) goto shot_failed;
  if (BT_timed_motor_port_start(RIGHT_MOTOR,SHOT_RIGHT_POWER,
       SHOT_RAMP_UP_MS,SHOT_RUN_MS,SHOT_RAMP_DOWN_MS)<0) goto shot_failed;
  ai->st.shot_started=1;
  // Start the host deadline after the command acknowledgement.
  if (clock_gettime(CLOCK_MONOTONIC,&now)!=0) goto shot_failed;
  seconds=now.tv_sec+now.tv_nsec/1e9;
  ai->st.shot_until=seconds+(SHOT_RAMP_UP_MS+SHOT_RUN_MS+SHOT_RAMP_DOWN_MS)/1000.0;
  fprintf(stderr,"Shot started: left %d, right %d, ramp %d ms, push %d ms, ramp down %d ms.\n",
          SHOT_LEFT_POWER,SHOT_RIGHT_POWER,SHOT_RAMP_UP_MS,SHOT_RUN_MS,SHOT_RAMP_DOWN_MS);
  return 0;
 }
 if (seconds>=ai->st.shot_until)
 {
  BT_all_stop(1);
  fprintf(stderr,"Shot completed; stopped in state 107. Result assessment not implemented yet.\n");
  return 1;
 }
 // If our robot disappears during the push, stop rather than extend/restart it.
 if (ai->st.self==NULL) goto shot_failed;
 return 0;
shot_failed:
 ai->st.shot_fault=1;
 BT_all_stop(1);
 fprintf(stderr,"Shot stopped: tracking, clock or motor command failed. Reset AI to retry.\n");
 return -1;
}
