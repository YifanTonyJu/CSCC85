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
       if (ai->st.state==201) reset_chase(ai);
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
  if (ai->st.state>=201 && ai->st.state<=299)
  {
   run_chase(ai);
   return;
  }
  switch (ai->st.state)
  {
   case 101:
    BT_all_stop(1);
    if (choose_shot_point(ai))
    {
     ai->st.shot_started=0;
     ai->st.shot_fault=0;
     ai->st.shot_until=0;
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
     ai->st.state=106; // Keep the same run-up; never clear the one-shot latch.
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
    // Terminal one-shot hold. Only a manual AI reset permits another attempt.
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

/* Penalty-only helpers. Heading is signed using the previous marker axis;
 * the original identification routine remains the source of the initial sign.
 */
static double penalty_clock(void)
{
 struct timespec t;
 if (clock_gettime(CLOCK_MONOTONIC,&t)!=0) return -1;
 return t.tv_sec+t.tv_nsec/1e9;
}
static double penalty_clip(double x,double lo,double hi)
{ return fmax(lo,fmin(hi,x)); }
static double penalty_angle(double hx,double hy,double dx,double dy)
{ return atan2(hx*dy-hy*dx,hx*dx+hy*dy)*180.0/3.141592653589793; }
static int penalty_heading(struct RoboAI *ai,double *hx,double *hy)
{
 double x=ai->st.sdx,y=ai->st.sdy;
 if (!isfinite(x)||!isfinite(y)||hypot(x,y)<1e-6 ||
     !isfinite(ai->st.turn_heading_x)||!isfinite(ai->st.turn_heading_y)||
     hypot(ai->st.turn_heading_x,ai->st.turn_heading_y)<1e-6) return 0;
 if (x*ai->st.turn_heading_x+y*ai->st.turn_heading_y<0) {x=-x;y=-y;}
 ai->st.turn_heading_x=x; ai->st.turn_heading_y=y;
 x*=FIELD_LENGTH_CM/(sx-2.0); y*=FIELD_WIDTH_CM/(sy-2.0);
 const double n=hypot(x,y); *hx=x/n; *hy=y/n;
 return 1;
}
static int penalty_inside(double x,double y)
{
 const double m=PENALTY_BODY_RADIUS_CM+PENALTY_CLEARANCE_CM;
 return isfinite(x)&&isfinite(y)&&x>=m&&x<=FIELD_LENGTH_CM-m&&
        y>=m&&y<=FIELD_WIDTH_CM-m;
}
static double penalty_segment_distance(double ax,double ay,double bx,double by,
                                       double px,double py)
{
 const double dx=bx-ax,dy=by-ay,n=dx*dx+dy*dy;
 const double t=n>1e-9?penalty_clip(((px-ax)*dx+(py-ay)*dy)/n,0,1):0;
 return hypot(px-ax-t*dx,py-ay-t*dy);
}
static int penalty_tracking(struct RoboAI *ai)
{
 if (!ai||sx<=2||sy<=2||!ai->st.selfID||!ai->st.ballID||
     !ai->st.self||!ai->st.ball) return 0;
 const double kx=FIELD_LENGTH_CM/(sx-2.0),ky=FIELD_WIDTH_CM/(sy-2.0);
 const double bx=(ai->st.ball->cx-1)*kx,by=(ai->st.ball->cy-1)*ky;
 return penalty_inside((ai->st.self->cx-1)*kx,(ai->st.self->cy-1)*ky)&&
        isfinite(bx)&&isfinite(by)&&bx>=0&&bx<=FIELD_LENGTH_CM&&
        by>=0&&by<=FIELD_WIDTH_CM;
}
static int penalty_plan_current(struct RoboAI *ai)
{
 if (!penalty_tracking(ai)) return 0;
 return hypot((ai->st.ball->cx-1)*FIELD_LENGTH_CM/(sx-2.0)-ai->st.penalty.planned_bx,
              (ai->st.ball->cy-1)*FIELD_WIDTH_CM/(sy-2.0)-ai->st.penalty.planned_by)
        <=PENALTY_BALL_PLAN_DRIFT_CM;
}
static int penalty_turn(struct RoboAI *ai,double error,int duration)
{
 (void)ai;
 int power=(int)lround(penalty_clip(PENALTY_TURN_KP*fabs(error),
                                  PENALTY_TURN_MIN_POWER,PENALTY_TURN_MAX_POWER));
 if (error<0) power=-power;
 return BT_timed_motor_pair(LEFT_MOTOR,power,RIGHT_MOTOR,-power,duration);
}
static int penalty_forward(double base,double steer,int duration)
{
 // Apply the measured left/right trim at every forward power. Allocate
 // steering headroom before trim, so saturation never erases the correction.
 const double l=penalty_clip(base+steer,0,100)*SHOT_LEFT_POWER/100.0;
 const double r=penalty_clip(base-steer,0,100)*SHOT_RIGHT_POWER/100.0;
 return BT_timed_motor_pair(LEFT_MOTOR,(int)lround(l),RIGHT_MOTOR,(int)lround(r),duration);
}

/* State 101: choose a point PENALTY_RUNUP_CM behind the ball, away from goal centre.
 * Requires the field corners to have been calibrated. getH() maps those
 * corners to (1,1)..(sx-1,sy-1), so the physical spans are sx-2 and sy-2.
 * Normalize in centimetres, not pixels: the two image scales can differ.
 * This checks a direct route with a circular footprint; blocked routes wait.
 * A detour planner is not implemented in penalty mode.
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

 const double target_x=ball_x-PENALTY_RUNUP_CM*dx/distance;
 const double target_y=ball_y-PENALTY_RUNUP_CM*dy/distance;
 // Do not silently move an out-of-field target: that would change shot alignment.
 // Check the whole marker-centred footprint and direct route below.
 if (target_x<0 || target_x>FIELD_LENGTH_CM ||
     target_y<0 || target_y>FIELD_WIDTH_CM) return 0;

 const double rx=(ai->st.self->cx-1)*cm_per_x;
 const double ry=(ai->st.self->cy-1)*cm_per_y;
 if (!penalty_inside(rx,ry)||!penalty_inside(target_x,target_y) ||
     penalty_segment_distance(rx,ry,target_x,target_y,ball_x,ball_y)<
       PENALTY_BODY_RADIUS_CM+BALL_RADIUS_CM+PENALTY_CLEARANCE_CM) {
  fprintf(stderr,"Penalty staging route blocked/too close to ball or border; staying in 101.\n");
  return 0;
 }
 memset(&ai->st.penalty,0,sizeof(ai->st.penalty));
 ai->st.penalty.planned_bx=ball_x; ai->st.penalty.planned_by=ball_y;
 ai->st.shot_point_x=1.0+target_x/cm_per_x;
 ai->st.shot_point_y=1.0+target_y/cm_per_y;
 ai->st.shot_point_valid=1;
 ai->DPhead=addCross(ai->DPhead,(int)lround(ai->st.shot_point_x),
                    (int)lround(ai->st.shot_point_y),12,255,255,255);
 fprintf(stderr,"Shot point: (%.1f, %.1f) pixels; %.1f cm behind ball\n",
         ai->st.shot_point_x,ai->st.shot_point_y,PENALTY_RUNUP_CM);
 return 1;
}

/* State 102: turn in place toward the selected point, once per camera frame.
 * Image y increases downward, so positive signed error means clockwise.
 * Resolve the marker axis's 180-degree ambiguity using the previous heading,
 * initially supplied by the teacher's self-ID routine. This assumes a fixed
 * elongated marker and less than 90 degrees of rotation between frames.
 * Return 1 after CONFIRM_FRAMES aligned frames, 0 while turning, -1 on a latched fault.
 * Reset the AI ('r') after a fault; do not resume with an uncertain heading.
 */
int turn_to_shot_point(struct RoboAI *ai)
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
 if (ai->st.turn_started_at==0) ai->st.turn_started_at=seconds;
 if (!penalty_plan_current(ai) || !ai->st.shot_point_valid || !ai->st.selfID || ai->st.self==NULL ||
     sx<=2 || sy<=2 || seconds-ai->st.turn_started_at>8.0)
 {
  fprintf(stderr,"Turn stopped: missing detection/target or 8-second timeout. Reset AI to retry.\n");
  ai->st.turn_fault=1;
  BT_all_stop(1);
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
 if (isfinite(target_distance) && target_distance<=TARGET_ARRIVAL_CM) {
  BT_all_stop(1); return 1; // Already at staging; no atan2(0,0).
 }
 if (!isfinite(heading_length) || heading_length<1e-6 ||
     !isfinite(previous_length) || previous_length<1e-6 ||
     !isfinite(target_distance) || target_distance<1e-6)
 {
  ai->st.turn_fault=1;
  BT_all_stop(1);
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
 if (fabs(error)<=TARGET_HEADING_TOLERANCE_DEG*3.141592653589793/180.0)
 {
  BT_all_stop(1);
  ai->st.turn_aligned_frames++;
  if (ai->st.turn_aligned_frames>=CONFIRM_FRAMES)
  {
   fprintf(stderr,"Turn aligned: configured heading tolerance confirmed. Entering state 103.\n");
   return 1;
  }
  return 0;
 }
 ai->st.turn_aligned_frames=0;
 if (penalty_turn(ai,error*180.0/3.141592653589793,PENALTY_COMMAND_MS)!=0)
 {
  ai->st.turn_fault=1;
  BT_all_stop(1);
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
 if (ai==NULL) { BT_all_stop(1); return -1; }
 if (ai->st.drive_fault) { BT_all_stop(1); return -1; }
 struct timespec now;
 if (clock_gettime(CLOCK_MONOTONIC,&now)!=0)
 {
  ai->st.drive_fault=1;
  BT_all_stop(1);
  return -1;
 }
 const double seconds=now.tv_sec+now.tv_nsec/1e9;
 if (ai->st.drive_started_at==0) ai->st.drive_started_at=seconds;
 if (!penalty_plan_current(ai) || !ai->st.shot_point_valid || !ai->st.selfID || ai->st.self==NULL ||
     sx<=2 || sy<=2 || seconds-ai->st.drive_started_at>20.0)
 {
  ai->st.drive_fault=1;
  BT_all_stop(1);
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
  BT_all_stop(1);
  fprintf(stderr,"Drive stopped: position or heading cannot be determined. Reset AI to retry.\n");
  return -1;
 }
 if (hx*ai->st.turn_heading_x+hy*ai->st.turn_heading_y<0)
 { hx=-hx; hy=-hy; }
 ai->st.turn_heading_x=hx;
 ai->st.turn_heading_y=hy;
 // Arrival takes priority: at the target there is no useful target direction.
 if (distance<=TARGET_ARRIVAL_CM)
 {
  BT_all_stop(1);
  if (ai->st.arrival_until==0) { ai->st.arrival_until=seconds+ARRIVAL_SETTLE_SEC; return 0; }
  if (seconds<ai->st.arrival_until) return 0;
  if (check_shot_line(ai,"103 arrival")!=1)
  {
   ai->st.drive_fault=1;
   fprintf(stderr,"State 103 stopped: robot, ball and goal not aligned or tracking unavailable. Reset AI to reposition.\n");
   return -1;
  }
  if (++ai->st.arrival_frames<CONFIRM_FRAMES) return 0;
  fprintf(stderr,"Shot point reached: %.2f cm away. Entering state 104 for shot alignment.\n",distance);
  return 1;
 }
 ai->st.arrival_until=0;
 ai->st.arrival_frames=0;
 hx*=scale_x;
 hy*=scale_y;
 const double error=atan2(hx*ty-hy*tx,hx*tx+hy*ty);
 if (fabs(error)>DRIVE_REALIGN_DEG*3.141592653589793/180.0)
 {
  BT_all_stop(1);
  fprintf(stderr,"Drive paused: heading error %.1f degrees; return to state 102.\n",error*180.0/3.141592653589793);
  return 2;
 }
 const double blend=penalty_clip((distance-TARGET_ARRIVAL_CM)/15.0,0,1);
 const double power=PENALTY_DRIVE_NEAR_POWER+
                    blend*(PENALTY_DRIVE_FAST_POWER-PENALTY_DRIVE_NEAR_POWER);
 const double steer=penalty_clip(PENALTY_STEER_KP*error*180.0/3.141592653589793,
                                 -PENALTY_STEER_MAX,PENALTY_STEER_MAX);
 const double hlen=hypot(hx,hy);
 const double rx=(ai->st.self->cx-1)*scale_x,ry=(ai->st.self->cy-1)*scale_y;
 // Shorten the lease near the waypoint to avoid a full fast frame of overshoot.
 const int ms=(int)penalty_clip(1000*fmax(0.5,distance-TARGET_ARRIVAL_CM)/
                               PENALTY_MAX_SPEED_CM_S,1,PENALTY_COMMAND_MS);
 const double reach=PENALTY_MAX_SPEED_CM_S*ms/1000.0;
 const double ex=rx+reach*hx/hlen,ey=ry+reach*hy/hlen;
 const double bx=(ai->st.ball->cx-1)*scale_x,by=(ai->st.ball->cy-1)*scale_y;
 if (!penalty_inside(ex,ey)||penalty_segment_distance(rx,ry,ex,ey,bx,by)<
       PENALTY_BODY_RADIUS_CM+BALL_RADIUS_CM+PENALTY_CLEARANCE_CM) {
  ai->st.drive_fault=1; BT_all_stop(1);
  fprintf(stderr,"Penalty positioning stopped: path too close to ball/border.\n");
  return -1;
 }
 if (penalty_forward(power,steer,ms)!=0)
 {
  ai->st.drive_fault=1;
  BT_all_stop(1);
  fprintf(stderr,"Drive stopped: motor command failed. Reset AI to retry.\n");
  return -1;
 }
 return 0;
}

/* State 104: coarse proportional turns run continuously at 18..38 power.
 * Near alignment use 60 ms corrections and an 80 ms settling interval. This
 * retains settled confirmation without pausing after every large turn.
 */
int align_shot(struct RoboAI *ai)
{
 if (!ai) {BT_all_stop(1);return -1;}
 { // Local scope permits the shared failure label in C and C++.
 double now=penalty_clock(),hx,hy;
 if (ai->st.turn_fault || now<0 || !penalty_plan_current(ai) ||
     !penalty_heading(ai,&hx,&hy)) goto failed;
 if (ai->st.turn_started_at==0) {
  ai->st.turn_started_at=now;
  ai->st.shot_turn_phase=2;
  ai->st.shot_phase_until=now+PENALTY_AIM_SETTLE_SEC;
 }
 if (now-ai->st.turn_started_at>12.0) goto failed;
 if (ai->st.shot_turn_phase==1) {
  if (now<ai->st.shot_phase_until) return 0;
  BT_all_stop(1);ai->st.shot_turn_phase=2;
  ai->st.shot_phase_until=now+PENALTY_AIM_SETTLE_SEC;return 0;
 }
 if (ai->st.shot_turn_phase==2) {
  BT_all_stop(1);
  if (now<ai->st.shot_phase_until) return 0;
  ai->st.shot_turn_phase=0;
 }
 const double dx=(ai->st.ball->cx-ai->st.self->cx)*FIELD_LENGTH_CM/(sx-2.0);
 const double dy=(ai->st.ball->cy-ai->st.self->cy)*FIELD_WIDTH_CM/(sy-2.0);
 const double error=penalty_angle(hx,hy,dx,dy);
 if (ai->st.shot_turn_phase==3 && fabs(error)<=PENALTY_AIM_FINE_DEG) {
  BT_all_stop(1);ai->st.shot_turn_phase=2;
  ai->st.shot_phase_until=now+PENALTY_AIM_SETTLE_SEC;return 0;
 }
 if (fabs(error)<=BALL_ALIGN_TOLERANCE_DEG) {
  BT_all_stop(1);
  if (++ai->st.turn_aligned_frames>=CONFIRM_FRAMES) {
   fprintf(stderr,"Penalty aimed from distance: %.2f deg; ready for run-up.\n",error);
   return 1;
  }
  return 0;
 }
 ai->st.turn_aligned_frames=0;
 const int fine=fabs(error)<=PENALTY_AIM_FINE_DEG;
 const int ms=fine?PENALTY_AIM_PULSE_MS:PENALTY_COMMAND_MS;
 if (penalty_turn(ai,error,ms)!=0) goto failed;
 ai->st.shot_turn_phase=fine?1:3;
 ai->st.shot_phase_until=now+ms/1000.0;
 return 0;
 }
failed:
 ai->st.turn_fault=1;BT_all_stop(1);
 fprintf(stderr,"Penalty aim stopped: tracking/plan/timeout/command fault; reset required.\n");
 return -1;
}

/* State 105 now validates and LAUNCHES the run-up from the staging point.
 * There is no creep to the ball and no stop between 105 and 106.
 * Return 2 only before launch if heading needs another settled correction.
 */
int approach_ball(struct RoboAI *ai)
{
 double hx,hy;
 if (!ai) {BT_all_stop(1);return -1;}
 { // Exit this scope on failure; compatible with the supplied g++ build.
 if (ai->st.approach_fault || !penalty_plan_current(ai) ||
     !penalty_heading(ai,&hx,&hy)) goto failed;
 const double dx=(ai->st.ball->cx-ai->st.self->cx)*FIELD_LENGTH_CM/(sx-2.0);
 const double dy=(ai->st.ball->cy-ai->st.self->cy)*FIELD_WIDTH_CM/(sy-2.0);
 if (fabs(penalty_angle(hx,hy,dx,dy))>BALL_ALIGN_TOLERANCE_DEG) {
  BT_all_stop(1);return 2;
 }
 if (execute_shot(ai)<0) goto failed;
 return 1;
 }
failed:
 ai->st.approach_fault=1;BT_all_stop(1);return -1;
}

static int penalty_finish(struct RoboAI *ai,const char *reason)
{
 ai->st.penalty.finished=1;
 BT_all_stop(1);
 fprintf(stderr,"Penalty stopped: %s. Holding; no second kick.\n",reason);
 return 1;
}

/* One continuous run-up. Camera frames raise the power, retaining straight-line
 * trim and small steering corrections until the final 8 cm. Freeze the ball
 * position on launch: never chase it after contact. Stop on first ball motion,
 * the predicted contact plane, a short EV3 lease expiry, or any fault.
 * The small follow-through is a geometric limit, NOT a timed post-hit push.
 */
int execute_shot(struct RoboAI *ai)
{
 double hx,hy;
 if (!ai) {BT_all_stop(1);return -1;}
 struct PenaltyData *p=&ai->st.penalty;
 { // Keep initialized locals inside the scope exited by failure paths.
 if (ai->st.shot_fault) {BT_all_stop(1);return -1;}
 if (p->finished) {BT_all_stop(1);return 1;}
 const double now=penalty_clock();
 if (now<0) goto failed;
 // An expired lease must NEVER be renewed. That would start another approach
 // after the robot had already braked, potentially causing a second touch.
 if (ai->st.shot_started && now>=p->command_until)
  return penalty_finish(ai,"motor timer expired (contact not confirmed)");
 if (!penalty_tracking(ai)||!penalty_heading(ai,&hx,&hy)) goto failed;
 const double kx=FIELD_LENGTH_CM/(sx-2.0),ky=FIELD_WIDTH_CM/(sy-2.0);
 const double rx=(ai->st.self->cx-1)*kx,ry=(ai->st.self->cy-1)*ky;
 const double bx=(ai->st.ball->cx-1)*kx,by=(ai->st.ball->cy-1)*ky;
 if (!ai->st.shot_started) {
  const double dx=bx-rx,dy=by-ry,d=hypot(dx,dy);
  if (!penalty_plan_current(ai)||!isfinite(d)||d<1e-6 ||
      d-MARKER_TO_BAR_CM-BALL_RADIUS_CM<PENALTY_MIN_RUNUP_GAP_CM ||
      fabs(penalty_angle(hx,hy,dx,dy))>BALL_ALIGN_TOLERANCE_DEG ||
      check_shot_line(ai,"105 run-up launch")!=1) goto failed;
  p->bx=bx;p->by=by;p->ux=dx/d;p->uy=dy/d;
  p->started=now;p->last_time=now;p->last_rx=rx;p->last_ry=ry;p->speed=0;
  ai->st.shot_until=now+PENALTY_RUN_TIMEOUT_SEC;
  // Latch before the FIRST command, even if acknowledgement fails.
  ai->st.shot_started=1;
  fprintf(stderr,"Penalty run-up: %.1f cm free travel; power %d -> 100 in %.2f s; wheel trim %d:%d.\n",
          d-MARKER_TO_BAR_CM-BALL_RADIUS_CM,PENALTY_START_POWER,
          PENALTY_ACCEL_SEC,SHOT_LEFT_POWER,SHOT_RIGHT_POWER);
 }
 if (now>=ai->st.shot_until) goto failed;
 const double dt=now-p->last_time;
 if (dt>0.001) {
  const double travel=(rx-p->last_rx)*p->ux+(ry-p->last_ry)*p->uy;
  // Reject position jumps rather than interpreting them as a huge velocity.
  if (hypot(rx-p->last_rx,ry-p->last_ry)>PENALTY_MAX_SPEED_CM_S*dt+2.0) goto failed;
  const double measured=penalty_clip(travel/dt,0,PENALTY_MAX_SPEED_CM_S);
  p->speed=0.5*p->speed+0.5*measured;
 }
 p->last_time=now;p->last_rx=rx;p->last_ry=ry;
 const double dx=p->bx-rx,dy=p->by-ry;
 const double remaining=dx*p->ux+dy*p->uy-
        MARKER_TO_BAR_CM*(hx*p->ux+hy*p->uy)-BALL_RADIUS_CM;
 const double lane=fabs(dx*p->uy-dy*p->ux);
 const double heading_error=penalty_angle(hx,hy,dx,dy);
 if (!isfinite(remaining)||lane>PENALTY_LANE_ERROR_CM||
     fabs(heading_error)>18.0) goto failed;
 if (hypot(bx-p->bx,by-p->by)>=PENALTY_BALL_MOVED_CM) {
  if (remaining>PENALTY_COMMIT_GAP_CM) goto failed; // Ball moved before contact
  return penalty_finish(ai,"ball moved at contact");
 }
 const double lead=p->speed*PENALTY_STOP_LATENCY_SEC;
 if (remaining+PENALTY_FOLLOW_THROUGH_CM<=lead)
  return penalty_finish(ai,"reached predicted contact/braking point");
 // Cap every command by the fixed contact location, not the live ball. Even
 // a lost camera stream gets an EV3 active brake, never a 1-second push.
 const double allowed=remaining+PENALTY_FOLLOW_THROUGH_CM;
 const int ms=(int)floor(fmin(PENALTY_COMMAND_MS,
                            1000.0*allowed/PENALTY_MAX_SPEED_CM_S));
 if (ms<1) return penalty_finish(ai,"contact travel limit reached");
 const double travel=PENALTY_MAX_SPEED_CM_S*ms/1000.0;
 if (!penalty_inside(rx+travel*hx,ry+travel*hy)) goto failed;
 const double ramp=penalty_clip((now-p->started)/PENALTY_ACCEL_SEC,0,1);
 const double power=PENALTY_START_POWER+(100-PENALTY_START_POWER)*ramp;
 const double steer=remaining>PENALTY_COMMIT_GAP_CM ?
   penalty_clip(PENALTY_STEER_KP*heading_error,-PENALTY_STEER_MAX,PENALTY_STEER_MAX):0;
 p->command_until=now+ms/1000.0;
 if (penalty_forward(power,steer,ms)!=0) goto failed;
 return 0;
 }
failed:
 ai->st.shot_fault=1;p->finished=1;BT_all_stop(1);
 fprintf(stderr,"Penalty run-up aborted: tracking, geometry, timeout or motor fault; no restart until reset.\n");
 return -1;
}

/* ---------------- Mode 2: nonblocking chase-and-kick controller ----------------
 * The seven public state actions follow the chase diagram. Geometry is in cm.
 * 290 waits for usable tracking/clearance; 299 latches a fault until AI reset.
 * Mode 1 helpers and their settings are independent of these state actions.
 */
static double chase_clock(void)
{
 struct timespec t;
 if (clock_gettime(CLOCK_MONOTONIC,&t)!=0) return -1;
 return t.tv_sec+t.tv_nsec/1e9;
}
static double chase_angle(double ax,double ay,double bx,double by)
{ return atan2(ax*by-ay*bx,ax*bx+ay*by)*180.0/3.141592653589793; }
static int chase_inside(double x,double y)
{
 const double m=CHASE_BODY_RADIUS_CM+CHASE_CLEARANCE_CM;
 return isfinite(x)&&isfinite(y)&&x>=m&&x<=FIELD_LENGTH_CM-m&&
        y>=m&&y<=FIELD_WIDTH_CM-m;
}
static double chase_segment_distance(double ax,double ay,double bx,double by,
                                     double px,double py)
{
 const double dx=bx-ax,dy=by-ay,d=dx*dx+dy*dy;
 double t=d>1e-10 ? ((px-ax)*dx+(py-ay)*dy)/d : 0;
 if(t<0)t=0; if(t>1)t=1;
 return hypot(px-ax-t*dx,py-ay-t*dy);
}
static int chase_clear(struct RoboAI *ai,double ax,double ay,double bx,double by,
                       int avoid_ball)
{
 struct ChaseData *c=&ai->st.chase;
 const double r=CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM;
 if(!chase_inside(ax,ay)||!chase_inside(bx,by)) return 0;
 if(c->opponent && chase_segment_distance(ax,ay,bx,by,c->ox,c->oy)<
    CHASE_BODY_RADIUS_CM+CHASE_OPP_RADIUS_CM+CHASE_CLEARANCE_CM) return 0;
 if(avoid_ball && chase_segment_distance(ax,ay,bx,by,c->bx,c->by)<r)
 {
  /* A robot already close to the ball may retreat monotonically away from it. */
  if(!(hypot(ax-c->bx,ay-c->by)<r && hypot(bx-c->bx,by-c->by)>=r &&
       (ax-c->bx)*(bx-ax)+(ay-c->by)*(by-ay)>=0)) return 0;
 }
 return 1;
}
static void chase_enter(struct RoboAI *ai,int state)
{
 struct ChaseData *c=&ai->st.chase;
 BT_all_stop(1);
 ai->st.state=state;c->entered=c->now;c->frames=0;c->pulse_active=0;
 c->pulse_until=0;c->settle_until=c->now+APPROACH_SETTLE_SEC;
 if(state==207)c->cooldown_until=c->now+CHASE_COOLDOWN_SEC;
 fprintf(stderr,"Chase: entering state %d.\n",state);
}
void reset_chase(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 memset(c,0,sizeof(*c));
 c->hx=ai->st.sdx;c->hy=ai->st.sdy;
 if(sx>2 && sy>2){c->hx*=FIELD_LENGTH_CM/(sx-2.0);c->hy*=FIELD_WIDTH_CM/(sy-2.0);}
 const double n=hypot(c->hx,c->hy);
 if(n>1e-9){c->hx/=n;c->hy/=n;}
 c->now=chase_clock();c->entered=c->now;c->resume_state=201;
}
static int chase_observe(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 double kx,ky,hx,hy,n,dt;
 if(sx<=2||sy<=2||!ai->st.self||!ai->st.ball||!ai->st.selfID||!ai->st.ballID) return 0;
 kx=FIELD_LENGTH_CM/(sx-2.0);ky=FIELD_WIDTH_CM/(sy-2.0);
 c->rx=(ai->st.self->cx-1)*kx;c->ry=(ai->st.self->cy-1)*ky;
 c->bx=(ai->st.ball->cx-1)*kx;c->by=(ai->st.ball->cy-1)*ky;
 hx=ai->st.sdx*kx;hy=ai->st.sdy*ky;n=hypot(hx,hy);
 if(!isfinite(n)||n<1e-9||!isfinite(c->bx)||!isfinite(c->by)||
    c->bx<0||c->bx>FIELD_LENGTH_CM||c->by<0||c->by>FIELD_WIDTH_CM||
    !chase_inside(c->rx,c->ry))return 0;
 hx/=n;hy/=n;
 if(hx*c->hx+hy*c->hy<0){hx=-hx;hy=-hy;}
 c->hx=hx;c->hy=hy;
 c->opponent=(ai->st.oppID && ai->st.opp!=NULL);
 if(c->opponent){
  c->ox=(ai->st.opp->cx-1)*kx;c->oy=(ai->st.opp->cy-1)*ky;
  if(!isfinite(c->ox)||!isfinite(c->oy))return 0;
 }
 dt=c->now-c->last_seen;
 if(c->last_seen>0 && dt>1e-4 && dt<0.5){
  c->ball_vx=0.5*c->ball_vx+0.5*(c->bx-c->last_bx)/dt;
  c->ball_vy=0.5*c->ball_vy+0.5*(c->by-c->last_by)/dt;
 }else{c->ball_vx=0;c->ball_vy=0;}
 c->last_seen=c->now;c->last_bx=c->bx;c->last_by=c->by;
 return 1;
}
/* Finish a previously commanded pulse, then allow the image to settle. */
static int chase_settled(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->pulse_active){
  if(c->now<c->pulse_until)return 0;
  BT_all_stop(1);c->pulse_active=0;c->settle_until=c->now+APPROACH_SETTLE_SEC;
 }
 return c->now>=c->settle_until;
}
static int chase_pulse(struct RoboAI *ai,int left,int right,int ms)
{
 struct ChaseData *c=&ai->st.chase;
 if(BT_timed_motor_port_start(LEFT_MOTOR,left,0,ms,0)!=0 ||
    BT_timed_motor_port_start(RIGHT_MOTOR,right,0,ms,0)!=0){BT_all_stop(1);return -1;}
 const double now=chase_clock();
 if(now<0){BT_all_stop(1);return -1;}
 c->pulse_active=1;c->pulse_until=now+ms/1000.0;
 return 0;
}
static int chase_forward_clear(struct RoboAI *ai,int ms,int avoid_ball)
{
 struct ChaseData *c=&ai->st.chase;
 const double d=CHASE_MAX_SPEED_CM_S*ms/1000.0+CHASE_STOP_MARGIN_CM;
 return chase_clear(ai,c->rx,c->ry,c->rx+d*c->hx,c->ry+d*c->hy,avoid_ball);
}
/* Route around the ball using a small visibility graph and Dijkstra.
 * The ball exclusion disk is inflated by the robot radius and clearance.
 * A rectangular field is convex: in-field segment endpoints imply the whole
 * centre segment is in-field. Opponent disks are checked on every segment.
 */
static int chase_route(struct RoboAI *ai,double tx,double ty,double *xs,double *ys,
                       int *count,double *length)
{
 const int N=18;
 double x[N],y[N],dist[N];int used[N],prev[N],path[N];
 struct ChaseData *c=&ai->st.chase;
 const double radius=(CHASE_BODY_RADIUS_CM+BALL_RADIUS_CM+CHASE_CLEARANCE_CM)/cos(3.141592653589793/16.0)+2.0;
 x[0]=c->rx;y[0]=c->ry;x[1]=tx;y[1]=ty;
 for(int i=2;i<N;i++){double a=2*3.141592653589793*(i-2)/16.;x[i]=c->bx+radius*cos(a);y[i]=c->by+radius*sin(a);}
 for(int i=0;i<N;i++){dist[i]=1e30;used[i]=0;prev[i]=-1;}dist[0]=0;
 for(int step=0;step<N;step++){
  int u=-1;for(int i=0;i<N;i++)if(!used[i]&&(u<0||dist[i]<dist[u]))u=i;
  if(u<0||dist[u]>=1e29)break;
  used[u]=1;if(u==1)break;
  for(int v=1;v<N;v++)if(!used[v] && chase_clear(ai,x[u],y[u],x[v],y[v],1)){
   double nd=dist[u]+hypot(x[u]-x[v],y[u]-y[v]);
   if(nd<dist[v]){dist[v]=nd;prev[v]=u;}
  }
 }
 if(dist[1]>=1e29)return 0;
 int n=0,u=1;
 while(u!=0 && u>=0 && n<N){path[n++]=u;u=prev[u];}
 if(u!=0||n>CHASE_ROUTE_MAX)return 0;
 for(int i=0;i<n;i++){xs[i]=x[path[n-1-i]];ys[i]=y[path[n-1-i]];}
 *count=n;*length=dist[1];return 1;
}
int plan_chase_kick(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 double best=1e30,xs[CHASE_ROUTE_MAX],ys[CHASE_ROUTE_MAX];
 /* Wait rather than pursuing a rapidly moving ball using stale waypoints. */
 if(hypot(c->ball_vx,c->ball_vy)>20.0)return 0;
 const double preferred=atan2(c->by-c->ry,c->bx-c->rx);
 for(int i=0;i<33;i++){
  const double a=i==32?preferred:2*3.141592653589793*i/32.;
  const double ux=cos(a),uy=sin(a),tx=c->bx-SHOT_DISTANCE_CM*ux,ty=c->by-SHOT_DISTANCE_CM*uy;
  const double ready=MARKER_TO_BAR_CM+BALL_RADIUS_CM+APPROACH_GAP_CM;
  const double launchx=c->bx-ready*ux,launchy=c->by-ready*uy;
  const double travel=CHASE_MAX_SPEED_CM_S*CHASE_PUSH_MS/1000.0+CHASE_STOP_MARGIN_CM;
  double length;int n;
  if(!chase_clear(ai,tx,ty,launchx,launchy,0)||
     !chase_clear(ai,launchx,launchy,launchx+travel*ux,launchy+travel*uy,0))continue;
  if(!chase_route(ai,tx,ty,xs,ys,&n,&length))continue;
  const double score=length+0.25*hypot(c->bx+15*ux-FIELD_LENGTH_CM/2,c->by+15*uy-FIELD_WIDTH_CM/2);
  if(score<best){
   best=score;c->kick_x=ux;c->kick_y=uy;c->route_count=n;
   for(int k=0;k<n;k++){c->route_x[k]=xs[k];c->route_y[k]=ys[k];}
  }
 }
 if(best>=1e29)return 0;
 c->planned_bx=c->bx;c->planned_by=c->by;c->route_index=0;c->plan_started=c->now;
 ai->DPhead=clearDP(ai->DPhead);
 for(int i=0;i<c->route_count;i++)ai->DPhead=addCross(ai->DPhead,
  (int)(1+c->route_x[i]*(sx-2.0)/FIELD_LENGTH_CM),(int)(1+c->route_y[i]*(sy-2.0)/FIELD_WIDTH_CM),8,255,255,255);
 return 1;
}
int turn_to_waypoint(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->route_x[c->route_index]-c->rx,dy=c->route_y[c->route_index]-c->ry;
 if(hypot(dx,dy)<=TARGET_ARRIVAL_CM)return 1;
 const double e=chase_angle(c->hx,c->hy,dx,dy);
 if(fabs(e)<=TARGET_HEADING_TOLERANCE_DEG){BT_all_stop(1);return ++c->frames>=CONFIRM_FRAMES;}
 c->frames=0;
 const int p=e>0?TARGET_TURN_POWER:-TARGET_TURN_POWER;
 return chase_pulse(ai,p,-p,100);
}
static double chase_line_error(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 return fabs(chase_angle(c->bx-c->rx,c->by-c->ry,c->kick_x,c->kick_y));
}
int drive_to_waypoint(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->route_x[c->route_index]-c->rx,dy=c->route_y[c->route_index]-c->ry,d=hypot(dx,dy);
 if(d<=TARGET_ARRIVAL_CM){
  if(++c->frames<CONFIRM_FRAMES)return 0;
  if(c->route_index+1<c->route_count){c->route_index++;return 2;}
  return chase_line_error(ai)<=SHOT_LINE_TOLERANCE_DEG?1:-2;
 }
 c->frames=0;
 if(fabs(chase_angle(c->hx,c->hy,dx,dy))>DRIVE_REALIGN_DEG)return 2;
 const int ms=d<=10?50:100,p=d<=10?DRIVE_SLOW_POWER:DRIVE_FAST_POWER;
 if(!chase_forward_clear(ai,ms,1))return -2;
 return chase_pulse(ai,p,p,ms);
}
int align_to_ball(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(chase_line_error(ai)>SHOT_LINE_TOLERANCE_DEG)return -2;
 const double e=chase_angle(c->hx,c->hy,c->bx-c->rx,c->by-c->ry);
 if(fabs(e)<=BALL_ALIGN_TOLERANCE_DEG){BT_all_stop(1);return ++c->frames>=CONFIRM_FRAMES;}
 c->frames=0;const int p=e>0?SHOT_ALIGN_POWER:-SHOT_ALIGN_POWER;
 return chase_pulse(ai,p,-p,100);
}
int approach_for_kick(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double e=fabs(chase_angle(c->hx,c->hy,dx,dy));
 const double gap=dx*c->hx+dy*c->hy-MARKER_TO_BAR_CM-BALL_RADIUS_CM;
 const int ready=gap<=APPROACH_GAP_CM+APPROACH_READY_EXTRA_CM;
 if(gap<APPROACH_MIN_GAP_CM || chase_line_error(ai)>SHOT_LINE_TOLERANCE_DEG)return -2;
 if(e>BALL_REALIGN_DEG || (ready && e>BALL_ALIGN_TOLERANCE_DEG))return 2;
 if(ready){BT_all_stop(1);return ++c->frames>=CONFIRM_FRAMES;}
 c->frames=0;
 const int ms=gap>6?100:50,p=gap>6?APPROACH_POWER:APPROACH_NEAR_POWER;
 if(!chase_forward_clear(ai,ms,0))return -2;
 return chase_pulse(ai,p,p,ms);
}
int execute_safe_push(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 if(c->frames)return 1; /* A completed pulse is never sent twice. */
 const double dx=c->bx-c->rx,dy=c->by-c->ry;
 const double gap=dx*c->hx+dy*c->hy-MARKER_TO_BAR_CM-BALL_RADIUS_CM;
 if(gap<APPROACH_MIN_GAP_CM||gap>APPROACH_GAP_CM+APPROACH_READY_EXTRA_CM||
    fabs(chase_angle(c->hx,c->hy,dx,dy))>BALL_ALIGN_TOLERANCE_DEG||
    chase_line_error(ai)>SHOT_LINE_TOLERANCE_DEG||!chase_forward_clear(ai,CHASE_PUSH_MS,0))return -2;
 const int r=chase_pulse(ai,CHASE_PUSH_LEFT_POWER,CHASE_PUSH_RIGHT_POWER,CHASE_PUSH_MS);
 if(r==0)c->frames=1;
 return r;
}
int observe_ball_motion(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 BT_all_stop(1);
 if(c->now<c->cooldown_until)return 0;
 return ++c->frames>=CONFIRM_FRAMES;
}
void run_chase(struct RoboAI *ai)
{
 struct ChaseData *c=&ai->st.chase;
 int result=0;
 c->now=chase_clock();
 if(c->now<0){BT_all_stop(1);ai->st.state=299;return;}
 if(ai->st.state==299){BT_all_stop(1);return;}
 if(!chase_observe(ai) || !chase_clear(ai,c->rx,c->ry,c->rx,c->ry,0)){
  if(ai->st.state!=290){
   c->resume_state=(ai->st.state==206||ai->st.state==207)?207:201;
   chase_enter(ai,290);
  }
  BT_all_stop(1);c->valid_frames=0;return;
 }
 if(ai->st.state==290){
  BT_all_stop(1);
  if(++c->valid_frames>=CONFIRM_FRAMES)chase_enter(ai,c->resume_state);
  return;
 }
 if(ai->st.state>=202 && ai->st.state<=206){
  if(c->route_count<=0||c->route_index<0||c->route_index>=c->route_count){chase_enter(ai,299);return;}
  if(c->now-c->plan_started>CHASE_PLAN_TIMEOUT_SEC){chase_enter(ai,299);return;}
  /* Ball motion is expected after the push has started. */
  if(!(ai->st.state==206 && c->frames) &&
     hypot(c->bx-c->planned_bx,c->by-c->planned_by)>CHASE_REPLAN_CM){chase_enter(ai,201);return;}
  if(ai->st.state<=203 && !chase_clear(ai,c->rx,c->ry,
     c->route_x[c->route_index],c->route_y[c->route_index],1)){chase_enter(ai,201);return;}
 }
 /* Abort an active forward pulse if its remaining swept path becomes unsafe. */
 if(c->pulse_active && (ai->st.state==203||ai->st.state==205||ai->st.state==206)){
  const double remaining=fmax(0,c->pulse_until-c->now);
  if(!chase_forward_clear(ai,(int)ceil(remaining*1000),ai->st.state==203)){
   chase_enter(ai,201);return;
  }
 }
 if(!chase_settled(ai))return;
 switch(ai->st.state){
  case 201: BT_all_stop(1);result=plan_chase_kick(ai);if(result==1)chase_enter(ai,202);break;
  case 202: result=turn_to_waypoint(ai);if(result==1)chase_enter(ai,203);break;
  case 203: result=drive_to_waypoint(ai);if(result==1)chase_enter(ai,204);else if(result==2)chase_enter(ai,202);break;
  case 204: result=align_to_ball(ai);if(result==1)chase_enter(ai,205);break;
  case 205: result=approach_for_kick(ai);if(result==1)chase_enter(ai,206);else if(result==2)chase_enter(ai,204);break;
  case 206: result=execute_safe_push(ai);if(result==1)chase_enter(ai,207);break;
  case 207: result=observe_ball_motion(ai);if(result==1)chase_enter(ai,201);break;
  default: result=-1;break;
 }
 if(result==-1)chase_enter(ai,299);
 else if(result==-2)chase_enter(ai,201);
}
