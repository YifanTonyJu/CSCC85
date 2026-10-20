/*

  CSC C85 - Embedded Systems - Project # 1 - EV3 Robot Localization
  
 This file provides the implementation of all the functionality required for the EV3
 robot localization project. Please read through this file carefully, and note the
 sections where you must implement functionality for your bot. 
 
 You are allowed to change *any part of this file*, not only the sections marked
 ** TO DO **. You are also allowed to add functions as needed (which must also
 be added to the header file). However, *you must clearly document* where you 
 made changes so your work can be properly evaluated by the TA.

 NOTES on your implementation:

 * It should be free of unreasonable compiler warnings - if you choose to ignore
   a compiler warning, you must have a good reason for doing so and be ready to
   defend your rationale with your TA.
 * It must be free of memory management errors and memory leaks - you are expected
   to develop high wuality, clean code. Test your code extensively with valgrind,
   and make sure its memory management is clean.
 
 In a nutshell, the starter code provides:
 
 * Reading a map from an input image (in .ppm format). The map is bordered with red, 
   must have black streets with yellow intersections, and buildings must be either
   blue, green, or be left white (no building).
   
 * Setting up an array with map information which contains, for each intersection,
   the colours of the buildings around it in ** CLOCKWISE ** order from the top-left.
   
 * Initialization of the EV3 robot (opening a socket and setting up the communication
   between your laptop and your bot)
   
 What you must implement:
 
 * All aspects of robot control:
   - Finding and then following a street
   - Recognizing intersections
   - Scanning building colours around intersections
   - Detecting the map boundary and turning around or going back - the robot must not
     wander outside the map (though of course it's possible parts of the robot will
     leave the map while turning at the boundary)

 * The histogram-based localization algorithm that the robot will use to determine its
   location in the map - this is as discussed in lecture.

 * Basic robot exploration strategy so the robot can scan different intersections in
   a sequence that allows it to achieve reliable localization
   
 * Basic path planning - once the robot has found its location, it must drive toward a 
   user-specified position somewhere in the map.

 --- OPTIONALLY but strongly recommended ---
 
  The starter code provides a skeleton for implementing a sensor calibration routine,
 it is called when the code receives -1  -1 as target coordinates. The goal of this
 function should be to gather informatin about what the sensor reads for different
 colours under the particular map/room illumination/battery level conditions you are
 working on - it's entirely up to you how you want to do this, but note that careful
 calibration would make your work much easier, by allowing your robot to more
 robustly (and with fewer mistakes) interpret the sensor data into colours. 
 
   --> The code will exit after calibration without running localization (no target!)
       SO - your calibration code must *save* the calibration information into a
            file, and you have to add code to main() to read and use this
            calibration data yourselves.
   
 What you need to understand thoroughly in order to complete this project:
 
 * The histogram localization method as discussed in lecture. The general steps of
   probabilistic robot localization.

 * Sensors and signal management - your colour readings will be noisy and unreliable,
   you have to handle this smartly
   
 * Robot control with feedback - your robot does not perform exact motions, you can
   assume there will be error and drift, your code has to handle this.
   
 * The robot control API you will use to get your robot to move, and to acquire 
   sensor data. Please see the API directory and read through the header files and
   attached documentation
   
 Starter code:
 F. Estrada, 2018 - for CSC C85 
 
*/

#include "EV3_Localization.h"
#include "week2_support.h"
#include "project2_support.h" /* PROJECT2: complete mission and recovery. */

/* CHANGED: Week 2 helper calls now use ISO C11 functions (w2_*). */

int map[400][4];            // This holds the representation of the map, up to 20x20
                            // intersections, raster ordered, 4 building colours per
                            // intersection.
int sx, sy;                 // Size of the map (number of intersections along x and y)
double beliefs[400][4];     // Beliefs for each location and motion direction

/* CHANGED: drive mode stops at the SENSOR; drivecenter/localize centers AXLE. */
static int drive_until_yellow(int centre_axle);

int main(int argc, char *argv[])
{
 char mapname[1024];
 int dest_x, dest_y, rx, ry;
 unsigned char *map_image;
 
 memset(&map[0][0],0,400*4*sizeof(int));
 sx=0;
 sy=0;
 
 if (argc<4 || argc>5)
 {
  fprintf(stderr,"Usage: EV3_Localization map_name dest_x dest_y\n");
  fprintf(stderr,"    map_name - should correspond to a properly formatted .ppm map image\n");
  fprintf(stderr,"    dest_x, dest_y - target location for the bot within the map, -1 -1 calls calibration routine\n");
  exit(1);
 }
 snprintf(mapname,sizeof mapname,"%s",argv[1]); // Bounded path copy
 /* PROJECT2: reject malformed coordinates instead of silently treating them as 0. */
 if (!p2_integer(argv[2],&dest_x) || !p2_integer(argv[3],&dest_y)) {
  fprintf(stderr,"Coordinates must be integers.\n"); return 1;
 }
 const char *mode=argc>4?argv[4]:"navigate";
 if(strcmp(mode,"navigate") && strcmp(mode,"localize") && strcmp(mode,"sensor") &&
    strcmp(mode,"drive") && strcmp(mode,"drivecenter") && strcmp(mode,"turntest") &&
    strcmp(mode,"scan") && strcmp(mode,"left") && strcmp(mode,"right") &&
    strcmp(mode,"check-map")) {
  fprintf(stderr,"Unknown mode: %s\n",mode); return 1;
 }
 p2_rng ^= (unsigned int)time(NULL);

 if (dest_x==-1&&dest_y==-1)
 {
  calibrate_sensor();
  return w2_calibrated ? 0 : 1;
 }

 /******************************************************************************************************************
  * OPTIONAL TO DO: If you added code for sensor calibration, add just below this comment block any code needed to
  *   read your calibration data for use in your localization code. Skip this if you are not using calibration
  * ****************************************************************************************************************/
 
 
 if (strcmp(mode,"check-map") && !w2_load()) { fprintf(stderr,"Run calibration first: ./EV3_Localization Map1.ppm -1 -1\n"); return 1; }

 // Your code for reading any calibration information should not go below this line //
 
 map_image=readPPMimage(&mapname[0],&rx,&ry);
 if (map_image==NULL)
 {
  fprintf(stderr,"Unable to open specified map image\n");
  exit(1);
 }
 
 if (parse_map(map_image, rx, ry)==0)
 { 
  fprintf(stderr,"Unable to parse input image map. Make sure the image is properly formatted\n");
  free(map_image);
  exit(1);
 }

 /* PROJECT2: map parsing can be checked without calibration or a robot. */
 if(!strcmp(mode,"check-map")) {
  printf("Validated map: %d x %d intersections.\n",sx,sy);
  free(map_image); return 0;
 }
 if (dest_x<0||dest_x>=sx||dest_y<0||dest_y>=sy)
 {
  fprintf(stderr,"Destination location is outside of the map\n");
  free(map_image);
  exit(1);
 }

 // Initialize beliefs - uniform probability for each location and direction
 for (int j=0; j<sy; j++)
  for (int i=0; i<sx; i++)
  {
   beliefs[i+(j*sx)][0]=1.0/(double)(sx*sy*4);
   beliefs[i+(j*sx)][1]=1.0/(double)(sx*sy*4);
   beliefs[i+(j*sx)][2]=1.0/(double)(sx*sy*4);
   beliefs[i+(j*sx)][3]=1.0/(double)(sx*sy*4);
  }

 // Open a socket to the EV3 for remote controlling the bot.
 if (!w2_connect())
 {
  fprintf(stderr,"Unable to open comm socket to the EV3, make sure the EV3 kit is powered on, and that the\n");
  fprintf(stderr," hex key for the EV3 matches the one in EV3_Localization.h\n");
  free(map_image);
  exit(1);
 }

 fprintf(stderr,"All set, ready to go!\n");
 
/*******************************************************************************************************************************
 *
 *  TO DO - Implement the main localization loop, this loop will have the robot explore the map, scanning intersections and
 *          updating beliefs in the beliefs array until a single location/direction is determined to be the correct one.
 * 
 *          The beliefs array contains one row per intersection (recall that the number of intersections in the map_image
 *          is given by sx, sy, and that the map[][] array contains the colour indices of buildings around each intersection.
 *          Indexing into the map[][] and beliefs[][] arrays is by raster order, so for an intersection at i,j (with 0<=i<=sx-1
 *          and 0<=j<=sy-1), index=i+(j*sx)
 *  
 *          In the beliefs[][] array, you need to keep track of 4 values per intersection, these correspond to the belief the
 *          robot is at that specific intersection, moving in one of the 4 possible directions as follows:
 * 
 *          beliefs[i][0] <---- belief the robot is at intersection with index i, facing UP
 *          beliefs[i][1] <---- belief the robot is at intersection with index i, facing RIGHT
 *          beliefs[i][2] <---- belief the robot is at intersection with index i, facing DOWN
 *          beliefs[i][3] <---- belief the robot is at intersection with index i, facing LEFT
 * 
 *          Initially, all of these beliefs have uniform, equal probability. Your robot must scan intersections and update
 *          belief values based on agreement between what the robot sensed, and the colours in the map. 
 * 
 *          You have two main tasks these are organized into two major functions:
 * 
 *          robot_localization()    <---- Runs the localization loop until the robot's location is found
 *          go_to_target()          <---- After localization is achieved, takes the bot to the specified map location
 * 
 *          The target location, read from the command line, is left in dest_x, dest_y
 * 
 *          Here in main(), you have to call these two functions as appropriate. But keep in mind that it is always possible
 *          that even if your bot managed to find its location, it can become lost again while driving to the target
 *          location, or it may be the initial localization was wrong and the robot ends up in an unexpected place - 
 *          a very solid implementation should give your robot the ability to determine it's lost and needs to 
 *          run localization again.
 *
 *******************************************************************************************************************************/  

 // HERE - write code to call robot_localization() and go_to_target() as needed, any additional logic required to get the
 //        robot to complete its task should be here.


 // Default is the Week 2 demo, not final target navigation.
 int robot_x=-1, robot_y=-1, heading=-1;
 int success=0;
 /* PROJECT2: the legacy Week 2 comment above is retained; default is now navigate. */
 if (!strcmp(mode,"sensor")) {
  success=1;
  for(int i=0;i<200 && !w2_interrupted;i++) {
   double rgb[3],hsv[3];
   if(!w2_raw(rgb)) {success=0; fprintf(stderr,"Sensor read failed.\n"); break;}
   w2_hsv(rgb,hsv); int c=w2_classify(rgb);
   printf("RGB=%.0f,%.0f,%.0f A=%d HSV=%.1f,%.3f,%.3f colour=%d (%s)\n",
     rgb[0],rgb[1],rgb[2],w2_ambient,hsv[0],hsv[1],hsv[2],c,w2_names[c]);
   w2_sleep(100000);
  }
  success=success && !w2_interrupted;
 } else if (!strcmp(mode,"drive")) {
  if(find_street()) {
   int r=p2_drive_mode(0);
   success=r==1 || (r==2 && p2_return_from_boundary(0));
  }
 } else if (!strcmp(mode,"drivecenter")) {
  if(find_street()) {
   int r=p2_drive_traced();
   success=r==1 || (r==2 && p2_return_from_boundary(0));
  }
 } else if (!strcmp(mode,"turntest")) {
  /* CHANGED: one clockwise 90-degree pivot to calibrate physical geometry. */
  fprintf(stderr,"Turn test: requesting one clockwise 90-degree axle pivot.\n");
  success=w2_rotate(90.0);
 } else if (!strcmp(mode,"scan") || !strcmp(mode,"left") || !strcmp(mode,"right")) {
  // In these three modes, manually put axle midpoint at yellow centre, facing a street.
  w2_centred=1;
  if(!strcmp(mode,"scan")) {int a,b,c,d; success=scan_intersection(&a,&b,&c,&d);}
  else success=turn_at_intersection(!strcmp(mode,"left")?1:0);
 } else if (!strcmp(mode,"navigate")) {
  success=p2_mission(dest_x,dest_y);
 } else if (!strcmp(mode,"localize")) {
  success=robot_localization(&robot_x,&robot_y,&heading);
 } else fprintf(stderr,"Unknown mode: %s\n",mode);
 w2_stop();
 fprintf(stderr,"Project 2 %s: %s.\n",mode,success?"completed":"stopped without success");

 // Cleanup and exit - DO NOT WRITE ANY CODE BELOW THIS LINE
 w2_close();
 free(map_image);
 return success?0:1;
}

int find_street(void)   
{
 /*
  * This function gets your robot onto a street, wherever it is placed on the map. You can do this in many ways, but think
  * about what is the most effective and reliable way to detect a street and stop your robot once it's on it.
  * 
  * You can use the return value to indicate success or failure, or to inform the rest of your code of the state of your
  * bot after calling this function
  */   
  // Bounded acquisition. Stop on red or failed sensor reads.
  /* PROJECT2: full angular acquisition, then bounded short translations.
   * Red/transport failure stops acquisition. Do not move off the map while
   * looking for a street. The normal road follower corrects residual yaw. */
  w2_centred=0; p2_red_seen=0;
  for(int ring=0;ring<8 && !w2_interrupted;ring++) {
   for(int probe=0;probe<24 && !w2_interrupted;probe++) {
    int c=w2_colour(5);
    if(c<0) {w2_stop(); return 0;}
    if(c==5) return p2_boundary_turn(0);
    if(c==1 || c==4) return 1;
    if(!w2_rotate(15.0)) return 0;
   }
   for(int step=0;step<8;step++) {
    int c=w2_colour(3);
    if(c<0) {w2_stop(); return 0;}
    if(c==5) return p2_boundary_turn(0);
    if(c==1 || c==4 || w2_acquire(1)) return 1;
    if(p2_red_seen) return p2_boundary_turn(0);
    if(p2_hardware_fault || !w2_move(W2_STEP_MM)) return 0;
   }
  }
  w2_stop(); return 0;
}

int drive_along_street(void)
{
 /*
  * This function drives your bot along a street, making sure it stays on the street without straying to other pars of
  * the map. It stops at an intersection.
  * 
  * You can implement this in many ways, including a controlled (PID for example), a neural network trained to track and
  * follow streets, or a carefully coded process of scanning and moving. It's up to you, feel free to consult your TA
  * or the course instructor for help carrying out your plan.
  * 
  * You can use the return value to indicate success or failure, or to inform the rest of your code of the state of your
  * bot after calling this function.
  */   
  return drive_until_yellow(1);
}

/* CHANGED: bounded, smooth segments with colour polls DURING movement.
 * For a standalone 'drive' test, stop at the first sensor-yellow reading.
 * For localization, do an explicit wheel-axle centering step afterward.
 */
static int drive_until_yellow(int centre_axle)
{
  int departing = w2_centred;
  int recoveries = 0;
  double travel = 0.0;
  int initial = w2_colour(5);
  w2_centred = 0;
  if (initial < 0 || initial == 5) { (void)w2_stop(); return initial==5?2:0; }
  if (initial != 1 && initial != 4) {
    int recovered = w2_edge_recover(!departing, "Drive start");
    initial = recovered == 1 ? 1 : recovered == 2 ? 4 : -1;
    if (initial < 0) return 0;
  }
  if (departing && initial != 1) {
    fprintf(stderr, "Expected black beyond centered intersection, got %d.\n", initial);
    (void)w2_stop(); return 0;
  }
  if (initial == 4) {
    (void)w2_stop();
    if (!centre_axle) return 1;
    return w2_centre_intersection() ? 1 : 0;
  }
  if (initial != 1) {
    fprintf(stderr, "Start drive on black street, current sensor colour=%d.\n", initial);
    (void)w2_stop(); return 0;
  }
  while (travel < W2_MAX_STREET_MM && !w2_interrupted) {
    double distance = fmin(W2_DRIVE_SEGMENT_MM, W2_MAX_STREET_MM-travel);
    double actual = 0;
    int result = w2_drive_segment(distance, &actual);
    travel += actual;
    if (result == 4) {
      int found;
      if (++recoveries > W2_RECOVER_LIMIT) {
        fprintf(stderr, "Road recovery limit reached; check alignment/sensor.\n");
        return 0;
      }
      fprintf(stderr, "Road recovery %d/%d (travel %.1f mm).\n",
              recoveries, W2_RECOVER_LIMIT, travel);
      found = w2_recover_road();
      if (found == 1) { fprintf(stderr, "Black road confirmed; continuing.\n"); continue; }
      if (found == 3) return 2;
      if (found == 4) return centre_axle ? (w2_centre_intersection() ? 1 : 0) : 1;
      if (found != 2) return 0;
      /* Yellow encountered during a sideways probe does not establish an
       * along-road approach suitable for the fixed 40 mm centering move. */
      fprintf(stderr, "Yellow found during recovery; stopped. Re-align along road before centering.\n");
      return centre_axle ? 0 : 1;
    }
    if (result == 1) {
      if (!centre_axle) return 1;
      return w2_centre_intersection() ? 1 : 0;
    }
    if (result == 2) return 2;
    if (result != 3) return 0;
    if (actual < 0.1) {
      fprintf(stderr,"No measurable forward progress; stopped.\n");
      return 0;
    }
  }
  (void)w2_stop();
  fprintf(stderr, "No yellow detected within %.0f mm; stopped.\n", W2_MAX_STREET_MM);
  return 0;
}

int scan_intersection(int *tl, int *tr, int *br, int *bl)
{
 /*
  * This function carries out the intersection scan - the bot should (obviously) be placed at an intersection for this,
  * and the specific set of actions will depend on how you designed your bot and its sensor. Whatever the process, you
  * should make sure the intersection scan is reliable - i.e. the positioning of the sensor is reliably over the buildings
  * it needs to read, repeatably, and as the robot moves over the map.
  * 
  * Use the APIs sensor reading calls to poll the sensors. You need to remember that sensor readings are noisy and 
  * unreliable so * YOU HAVE TO IMPLEMENT SOME KIND OF SENSOR / SIGNAL MANAGEMENT * to obtain reliable measurements.
  * 
  * Recall your lectures on sensor and noise management, and implement a strategy that makes sense. Document your process
  * in the code below so your TA can quickly understand how it works.
  * 
  * Once your bot has read the colours at the intersection, it must return them using the provided pointers to 4 integer
  * variables:
  * 
  * tl - top left building colour
  * tr - top right building colour
  * br - bottom right building colour
  * bl - bottom left building colour
  * 
  * The function's return value can be used to indicate success or failure, or to notify your code of the bot's state
  * after this call.
  */
 
  /************************************************************************************************************************
   *   TO DO  -   Complete this function
   ***********************************************************************************************************************/

 /* CHANGED (scan rollback): restore the first clockwise 360-degree
  * four-corner scan. Drive / drivecenter remain separate commands.
  * Two wheels counter-rotate together via w2_rotate(), NOT one-wheel pivots.
  * No scanning translation; a bounded road-edge check follows the circle.
  *
  * Starting at a yellow intersection with the AXLE centred and robot facing
  * a street, sample at cumulative clockwise headings +45, +135, +225, +315.
  * Corner indexing is relative to robot's ORIGINAL forward direction:
  *   +45=FR(1), +135=RR(2), +225=RL(3), +315=FL(0).
  * Finally rotate +45 degrees clockwise to complete exactly 360 commanded
  * degrees. The final physical heading still depends on turn calibration.
  * Read all four corners, even if one classification is uncertain; never
  * spin backward as a "recovery" after a bad colour reading.
  */
 const int corner_index[4]={1,2,3,0};
 const char *corner_name[4]={"FR","RR","RL","FL"};
 const double clockwise_increment[5]={45.0,90.0,90.0,90.0,45.0};
 int readings[4]={-1,-1,-1,-1};
 int valid=1;
 int k;
 double heading=0.0;

 if (tl==NULL || tr==NULL || br==NULL || bl==NULL) return 0;
 *tl=*tr=*br=*bl=-1;
 if (!w2_centred) {
  fprintf(stderr,"Scan requires axle centred on a yellow intersection.\n");
  return 0;
 }
 if (!w2_stop()) { w2_centred=0; return 0; }
 fprintf(stderr,"Scan: clockwise full circle, stationary votes with limited retries.\n");
 for (k=0; k<4 && !w2_interrupted; ++k) {
  int c;
  if (!w2_rotate(clockwise_increment[k])) {
   w2_centred=0;
   (void)w2_stop();
   return 0;
  }
  heading+=clockwise_increment[k];
  c=w2_stationary_colour(1,corner_name[k]);
  if (c<0) {
   w2_centred=0;
   fprintf(stderr,"Sensor communication failed/interrupted at %.0f degrees; stopping.\n", heading);
   (void)w2_stop();
   return 0;
  }
  readings[corner_index[k]]=c;
  fprintf(stderr,"Clockwise %.0f deg, %s = %s (%d)\n",
          heading, corner_name[k],c>=0 && c<=6?w2_names[c]:"unknown",c);
  if (c!=2 && c!=3 && c!=6) {
   fprintf(stderr,"  Corner does not read blue/green/white; continuing clockwise.\n");
   valid=0;
  } else {
   (void)w2_tone(c);
  }
 }
 if (w2_interrupted) { w2_centred=0; (void)w2_stop(); return 0; }
 if (!w2_rotate(clockwise_increment[4])) { w2_centred=0; (void)w2_stop(); return 0; }
 if (!w2_stop()) { w2_centred=0; return 0; }
 /* Verify the real end position instead of assuming 360 commanded degrees
  * restored the heading. Apply bounded edge correction when necessary. */
 if (w2_edge_recover(0,"Scan end road check")!=1) {
  fprintf(stderr,"Scan did not finish over confirmed black road; localization stopped.\n");
  w2_centred=0;
  valid=0;
 }
 *tl=readings[0]; *tr=readings[1]; *br=readings[2]; *bl=readings[3];
 printf("Scan robot-relative FL FR RR RL: %d %d %d %d\n",*tl,*tr,*br,*bl);
 if (!valid) fprintf(stderr,"Scan finished 360 deg but one or more corners are invalid.\n");
 return valid;
}

int turn_at_intersection(int turn_direction)
{
 /*
  * This function is used to have the robot turn either left or right at an intersection (obviously your bot can not just
  * drive forward!). 
  * 
  * If turn_direction=0, turn right, else if turn_direction=1, turn left.
  * 
  * You're free to implement this in any way you like, but it should reliably leave your bot facing the correct direction
  * and on a street it can follow. 
  * 
  * You can use the return value to indicate success or failure, or to inform your code of the state of the bot
  */
  // CHANGED: avoid blind corrective spins after a 90-degree turn.
  // The wheel axle should still be at the yellow centre, the sensor on black.
  if(!w2_centred || (turn_direction!=0 && turn_direction!=1)) return 0;
  if(!w2_rotate(turn_direction==0?90:-90)) {w2_centred=0; return 0;}
  if(w2_edge_recover(0,"90-degree turn road check")==1) return 1;
  w2_centred=0;
  fprintf(stderr,"90-degree turn did not end over black. Check W2_TURN_SCALE.\n");
  (void)w2_stop(); return 0;
}

int robot_localization(int *robot_x, int *robot_y, int *direction)
{
 /*  This function implements the main robot localization process. You have to write all code that will control the robot
  *  and get it to carry out the actions required to achieve localization.
  *
  *  Localization process:
  *
  *  - Find the street, and drive along the street toward an intersection
  *  - Scan the colours of buildings around the intersection
  *  - Update the beliefs in the beliefs[][] array according to the sensor measurements and the map data
  *  - Repeat the process until a single intersection/facing direction is distintly more likely than all the rest
  * 
  *  * We have provided headers for the following functions:
  * 
  *  find_street()
  *  drive_along_street()
  *  scan_intersection()
  *  turn_at_intersection()
  * 
  *  You *do not* have to use them, and can write your own to organize your robot's work as you like, they are
  *  provided as a suggestion.
  * 
  *  Note that *your bot must explore* the map to achieve reliable localization, this means your intersection
  *  scanning strategy should not rely exclusively on moving forward, but should include turning and exploring
  *  other streets than the one your bot was initially placed on.
  * 
  *  For each of the control functions, however, you will need to use the EV3 API, so be sure to become familiar with
  *  it.
  * 
  *  In terms of sensor management - the API allows you to read colours either as indexed values or RGB, it's up to
  *  you which one to use, and how to interpret the noisy, unreliable data you're likely to get from the sensor
  *  in order to update beliefs.
  * 
  *  HOWEVER: *** YOU must document clearly both in comments within this function, and in your report, how the
  *               sensor is used to read colour data, and how the beliefs are updated based on the sensor readings.
  * 
  *  DO NOT FORGET - Beliefs should always remain normalized to be a probability distribution, that means the
  *                  sum of beliefs over all intersections and facing directions must be 1 at all times.
  * 
  *  The function receives as input pointers to three integer values, these will be used to store the estimated
  *   robot's location and facing direction. The direction is specified as:
  *   0 - UP
  *   1 - RIGHT
  *   2 - BOTTOM
  *   3 - LEFT
  * 
  *  The function's return value is 1 if localization was successful, and 0 otherwise.
  */
 
  /************************************************************************************************************************
   *   TO DO  -   Complete this function
   ***********************************************************************************************************************/

 // Current observation multiplies prior; do not reset at each intersection.
 // NXT samples vote after robust calibration; three valid corners suffice after retries.
 // Motion mixes intended transition with residual probability; every update normalizes.
  // Seeded pseudo-random exploration includes both turns and straight segments.
   // No forward cell transition: travel out and back to the SAME intersection.
 /* PROJECT2: the two legacy action comments above describe the older loop.
  * The policy now scores predicted observations. Boundary recovery turns
  * 180 degrees and drives forward to the same cell with opposite heading.
  * HSV votes feed the current-observation likelihood in w2_observe; no past
  * readings are multiplied again. A repeated boundary visit is not rescanned.
  */
 int observations=0,moves=0,need_scan=1;
 if(!robot_x || !robot_y || !direction || sx<1 || sy<1) return 0;
 *robot_x=*robot_y=*direction=-1;
 if(!w2_centred) {
  int arrived=0;
  if(!find_street()) return 0;
  for(int attempt=0;attempt<2;attempt++) {
   int r=p2_drive_traced();
   if(r==1) {arrived=1; break;}
   if(r!=2 || !p2_return_from_boundary(0)) return 0;
   arrived=1; break;
  }
  if(!arrived) return 0;
 }
 for(int actions=0;actions<4*W2_MAX_EXPLORE && !w2_interrupted;actions++) {
  int x,y,d;
  if(need_scan) {
   int obs[4];
   if(observations>=W2_MAX_EXPLORE || !p2_scan(obs) || !w2_observe(obs)) return 0;
   observations++;
   for(int i=0;i<sx*sy;i++) for(int h=0;h<4;h++) p2_visits[i]+=beliefs[i][h];
   printf("Observation %d: best probability=%.6f\n",observations,w2_best(&x,&y,&d));
   if(p2_confident(observations,moves,&x,&y,&d)) {
    *robot_x=x; *robot_y=y; *direction=d;
    printf("Localized: (%d,%d), heading=%d, scans=%d, moves=%d\n",x,y,d,observations,moves);
    return w2_tone(7);
   }
  }
  int action=p2_choose_action();
  if(action) {
   if(!turn_at_intersection(action>0?0:1)) return 0;
   p2_travel_axis^=1;
   w2_predict_turn(action);
  }
  int result=p2_drive_traced();
  if(result==1) {
   if(p2_last_distance<P2_MIN_CELL_MM) return 0;
   p2_learn_distance(p2_last_distance);
   w2_predict_step(); moves++; need_scan=1;
  } else if(result==2) {
   if(!p2_return_from_boundary(1)) return 0;
   if(!p2_boundary_belief()) return 0;
   need_scan=0;
  } else return 0;
 }
 return 0;
}

int go_to_target(int robot_x, int robot_y, int direction, int target_x, int target_y)
{
 /*
  * This function is called once localization has been successful, it performs the actions required to take the robot
  * from its current location to the specified target location. 
  *
  * You have to write the code required to carry out this task - once again, you can use the function headers provided, or
  * write your own code to control the bot, but document your process carefully in the comments below so your TA can easily
  * understand how everything works.
  *
  * Your code should be able to determine if the robot has gotten lost (or if localization was incorrect), and your bot
  * should be able to recover.
  * 
  * Inputs - The robot's current location x,y (the intersection coordinates, not image pixel coordinates)
  *          The target's intersection location
  * 
  * Return values: 1 if successful (the bot reached its target destination), 0 otherwise
  */   

  /************************************************************************************************************************
   *   TO DO  -   Complete this function
   ***********************************************************************************************************************/
  // Week 3 target-navigation placeholder; never called by Week 2.
  /* PROJECT2: supersedes the retained placeholder comment above.
   * No building scans or belief changes during normal target navigation.
   * Count confirmed centred intersections along a shortest grid route.
   * Unexpected red or implausible travel requests a new localization pass.
   * Communication/stall faults instead stop; no blind automatic retry.
   */
  p2_relocalize_needed=0;
  if(!p2_inside(robot_x,robot_y) || !p2_inside(target_x,target_y) ||
     direction<0 || direction>3 || !w2_centred) return 0;
  while((robot_x!=target_x || robot_y!=target_y) && !w2_interrupted) {
   int wanted=p2_next_heading(robot_x,robot_y,direction,target_x,target_y);
   if(!p2_face(&direction,wanted)) {
    p2_relocalize_needed=!p2_hardware_fault; return 0;
   }
   int result=p2_drive_traced();
   if(result==2) {
    /* An unexpected boundary invalidates navigation pose. Turn around,
     * return to yellow and restart localization with a uniform prior. */
    p2_relocalize_needed=p2_return_from_boundary(1); return 0;
   }
   if(result!=1 || !p2_distance_ok(p2_last_distance)) {
    p2_relocalize_needed=!p2_hardware_fault; return 0;
   }
   robot_x+=w2_dx[direction]; robot_y+=w2_dy[direction];
   printf("Navigation: (%d,%d), target=(%d,%d), travel=%.1f mm\n",
          robot_x,robot_y,target_x,target_y,p2_last_distance);
  }
  if(w2_interrupted || !w2_stop()) return 0;
  for(int note=0;note<3;note++) {
   if(!w2_tone(5+note)) return 0;
   w2_sleep(180000);
  }
  printf("Mission complete at (%d,%d).\n",robot_x,robot_y);
  return 1;
}

void calibrate_sensor(void)
{
 /*
  * This function is called when the program is started with -1  -1 for the target location. 
  *
  * You DO NOT NEED TO IMPLEMENT ANYTHING HERE - but it is strongly recommended as good calibration will make sensor
  * readings more reliable and will make your code more resistent to changes in illumination, map quality, or battery
  * level.
  * 
  * The principle is - Your code should allow you to sample the different colours in the map, and store representative
  * values that will help you figure out what colours the sensor is reading given the current conditions.
  * 
  * Inputs - None
  * Return values - None - your code has to save the calibration information to a file, for later use (see in main())
  * 
  * How to do this part is up to you, but feel free to talk with your TA and instructor about it!
  */   

  /************************************************************************************************************************
   *   OIPTIONAL TO DO  -   Complete this function
   ***********************************************************************************************************************/
  // Calibration runs before main's normal connection, so own its socket.
  if(!w2_connect()) {fprintf(stderr,"Bluetooth connection failed.\n"); return;}
  w2_calibrated=w2_calibration();
  fprintf(stderr,"Calibration %s.\n",w2_calibrated?"saved":"failed");
  w2_close();  
}

int parse_map(unsigned char *map_img, int rx, int ry)
{
 /*
   This function takes an input image map array, and two integers that specify the image size.
   It attempts to parse this image into a representation of the map in the image. The size
   and resolution of the map image should not affect the parsing (i.e. you can make your own
   maps without worrying about the exact position of intersections, roads, buildings, etc.).

   However, this function requires:
   
   * White background for the image  [255 255 255]
   * Red borders around the map  [255 0 0]
   * Black roads  [0 0 0]
   * Yellow intersections  [255 255 0]
   * Buildings that are pure green [0 255 0], pure blue [0 0 255], or white [255 255 255]
   (any other colour values are ignored - so you can add markings if you like, those 
    will not affect parsing)

   The image must be a properly formated .ppm image, see readPPMimage below for details of
   the format. The GIMP image editor saves properly formatted .ppm images, as does the
   imagemagick image processing suite.
   
   The map representation is read into the map array, with each row in the array corrsponding
   to one intersection, in raster order, that is, for a map with k intersections along its width:
   
    (row index for the intersection)
    
    0     1     2    3 ......   k-1
    
    k    k+1   k+2  ........    
    
    Each row will then contain the colour values for buildings around the intersection 
    clockwise from top-left, that is
    
    
    top-left               top-right
            
            intersection
    
    bottom-left           bottom-right
    
    So, for the first intersection (at row 0 in the map array)
    map[0][0] <---- colour for the top-left building
    map[0][1] <---- colour for the top-right building
    map[0][2] <---- colour for the bottom-right building
    map[0][3] <---- colour for the bottom-left building
    
    Color values for map locations are defined as follows (this agrees with what the
    EV3 sensor returns in indexed-colour-reading mode):
    
    1 -  Black
    2 -  Blue
    3 -  Green
    4 -  Yellow
    5 -  Red
    6 -  White
    
    If you find a 0, that means you're trying to access an intersection that is not on the
    map! Also note that in practice, because of how the map is defined, you should find
    only Green, Blue, or White around a given intersection.
    
    The map size (the number of intersections along the horizontal and vertical directions) is
    updated and left in the global variables sx and sy.

    Feel free to create your own maps for testing (you'll have to print them to a reasonable
    size to use with your bot).
    
 */    
 
 /* PROJECT2: validate dimensions before any pixel arithmetic. */
 if(!map_img || rx<1 || ry<1 || rx>10000 || ry>10000) return 0;
 memset(map,0,sizeof(map)); sx=sy=0;
 int x,y;
 unsigned char R,G,B;
 int bx=0,by=0,dx=0,dy=0,wx=0,wy=0;         // Intersection geometry parameters
 int tgl;
 int idx;
 
 /* Unused indices removed. */       // Index to identify the current intersection
 
 // Determine the spacing and size of intersections in the map
 tgl=0;
 for (int i=0; i<rx; i++)
 {
  for (int j=0; j<ry; j++)
  {
   R=*(map_img+((i+(j*rx))*3));
   G=*(map_img+((i+(j*rx))*3)+1);
   B=*(map_img+((i+(j*rx))*3)+2);
   if (R==255&&G==255&&B==0)
   {
    // First intersection, top-left pixel. Scan right to find width and spacing
    bx=i;           // Anchor for intersection locations
    by=j;
    for (int k=i; k<rx; k++)        // Find width and horizontal distance to next intersection
    {
     R=*(map_img+((k+(by*rx))*3));
     G=*(map_img+((k+(by*rx))*3)+1);
     B=*(map_img+((k+(by*rx))*3)+2);
     if (tgl==0&&(R!=255||G!=255||B!=0))
     {
      tgl=1;
      wx=k-i;
     }
     if (tgl==1&&R==255&&G==255&&B==0)
     {
      tgl=2;
      dx=k-i;
     }
    }
    for (int k=j; k<ry; k++)        // Find height and vertical distance to next intersection
    {
     R=*(map_img+((bx+(k*rx))*3));
     G=*(map_img+((bx+(k*rx))*3)+1);
     B=*(map_img+((bx+(k*rx))*3)+2);
     if (tgl==2&&(R!=255||G!=255||B!=0))
     {
      tgl=3;
      wy=k-j;
     }
     if (tgl==3&&R==255&&G==255&&B==0)
     {
      tgl=4;
      dy=k-j;
     }
    }
    
    if (tgl!=4)
    {
     fprintf(stderr,"Unable to determine intersection geometry!\n");
     return(0);
    }
    else break;
   }
  }
  if (tgl==4) break;
 }
  if(tgl!=4 || dx<=0 || dy<=0 || wx<=0 || wy<=0) return 0;
  fprintf(stderr,"Intersection parameters: base_x=%d, base_y=%d, width=%d, height=%d, horiz_distance=%d, vertical_distance=%d\n",bx,by,wx,wy,dx,dy);

  sx=0;
  for (int i=bx+(wx/2);i<rx;i+=dx)
  {
   R=*(map_img+((i+(by*rx))*3));
   G=*(map_img+((i+(by*rx))*3)+1);
   B=*(map_img+((i+(by*rx))*3)+2);
   if (R==255&&G==255&&B==0) sx++;
  }

  sy=0;
  for (int j=by+(wy/2);j<ry;j+=dy)
  {
   R=*(map_img+((bx+(j*rx))*3));
   G=*(map_img+((bx+(j*rx))*3)+1);
   B=*(map_img+((bx+(j*rx))*3)+2);
   if (R==255&&G==255&&B==0) sy++;
  }
  
  fprintf(stderr,"Map size: Number of horizontal intersections=%d, number of vertical intersections=%d\n",sx,sy);

  // Reject oversized or edge-clipped maps before indexing.
  if(sx<1 || sy<1 || sx>20 || sy>20 || sx*sy>400 || bx-wx/2<0 || by-wy/2<0 ||
     bx+(sx-1)*dx+wx/2+wx>=rx || by+(sy-1)*dy+wy/2+wy>=ry) return 0;

  // Scan for building colours around each intersection
  idx=0;
  for (int j=0; j<sy; j++)
   for (int i=0; i<sx; i++)
   {
    x=bx+(i*dx)+(wx/2);
    y=by+(j*dy)+(wy/2);
    
    fprintf(stderr,"Intersection location: %d, %d\n",x,y);
    // Top-left
    x-=wx;
    y-=wy;
    R=*(map_img+((x+(y*rx))*3));
    G=*(map_img+((x+(y*rx))*3)+1);
    B=*(map_img+((x+(y*rx))*3)+2);
    if (R==0&&G==255&&B==0) map[idx][0]=3;
    else if (R==0&&G==0&&B==255) map[idx][0]=2;
    else if (R==255&&G==255&&B==255) map[idx][0]=6;
    else fprintf(stderr,"Colour is not valid for intersection %d,%d, Top-Left RGB=%d,%d,%d\n",i,j,R,G,B);

    // Top-right
    x+=2*wx;
    R=*(map_img+((x+(y*rx))*3));
    G=*(map_img+((x+(y*rx))*3)+1);
    B=*(map_img+((x+(y*rx))*3)+2);
    if (R==0&&G==255&&B==0) map[idx][1]=3;
    else if (R==0&&G==0&&B==255) map[idx][1]=2;
    else if (R==255&&G==255&&B==255) map[idx][1]=6;
    else fprintf(stderr,"Colour is not valid for intersection %d,%d, Top-Right RGB=%d,%d,%d\n",i,j,R,G,B);

    // Bottom-right
    y+=2*wy;
    R=*(map_img+((x+(y*rx))*3));
    G=*(map_img+((x+(y*rx))*3)+1);
    B=*(map_img+((x+(y*rx))*3)+2);
    if (R==0&&G==255&&B==0) map[idx][2]=3;
    else if (R==0&&G==0&&B==255) map[idx][2]=2;
    else if (R==255&&G==255&&B==255) map[idx][2]=6;
    else fprintf(stderr,"Colour is not valid for intersection %d,%d, Bottom-Right RGB=%d,%d,%d\n",i,j,R,G,B);
    
    // Bottom-left
    x-=2*wx;
    R=*(map_img+((x+(y*rx))*3));
    G=*(map_img+((x+(y*rx))*3)+1);
    B=*(map_img+((x+(y*rx))*3)+2);
    if (R==0&&G==255&&B==0) map[idx][3]=3;
    else if (R==0&&G==0&&B==255) map[idx][3]=2;
    else if (R==255&&G==255&&B==255) map[idx][3]=6;
    else fprintf(stderr,"Colour is not valid for intersection %d,%d, Bottom-Left RGB=%d,%d,%d\n",i,j,R,G,B);
    
    fprintf(stderr,"Colours for this intersection: %d, %d, %d, %d\n",map[idx][0],map[idx][1],map[idx][2],map[idx][3]);
    
    for(int corner=0;corner<4;corner++) if(map[idx][corner]==0) return 0;
    idx++;
   }

 return(1);  
}

unsigned char *readPPMimage(const char *filename, int *rx, int *ry)
{
 // Reads an image from a .ppm file. A .ppm file is a very simple image representation
 // format with a text header followed by the binary RGB data at 24bits per pixel.
 // The header has the following form:
 //
 // P6
 // # One or more comment lines preceded by '#'
 // 340 200
 // 255
 //
 // The first line 'P6' is the .ppm format identifier, this is followed by one or more
 // lines with comments, typically used to inidicate which program generated the
 // .ppm file.
 // After the comments, a line with two integer values specifies the image resolution
 // as number of pixels in x and number of pixels in y.
 // The final line of the header stores the maximum value for pixels in the image,
 // usually 255.
 // After this last header line, binary data stores the RGB values for each pixel
 // in row-major order. Each pixel requires 3 bytes ordered R, G, and B.
 //
 // NOTE: Windows file handling is rather crotchetty. You may have to change the
 //       way this file is accessed if the images are being corrupted on read
 //       on Windows.
 //

 FILE *f;
 unsigned char *im;
 char line[1024];

 im=NULL;
 f=fopen(filename,"rb");
 if (f==NULL)
 {
  fprintf(stderr,"Unable to open file %s for reading, please check name and path\n",filename);
  return(NULL);
 }
 if(!fgets(&line[0],1000,f)) {fclose(f); return NULL;}
 if (strcmp(&line[0],"P6\n")!=0)
 {
  fprintf(stderr,"Wrong file format, not a .ppm file or header end-of-line characters missing\n");
  fclose(f);
  return(NULL);
 }
 fprintf(stderr,"%s\n",line);
 // Skip over comments
 if(!fgets(&line[0],511,f)) {fclose(f); return NULL;}
 while (line[0]=='#')
 {
  fprintf(stderr,"%s",line);
  if(!fgets(&line[0],511,f)) {fclose(f); return NULL;}
 }
 if(sscanf(&line[0],"%d %d\n",rx,ry)!=2 || *rx<1 || *ry<1 || *rx>10000 || *ry>10000) {fclose(f); return NULL;}                  // Read image size
 fprintf(stderr,"nx=%d, ny=%d\n\n",*rx,*ry);

 if(!fgets(&line[0],9,f) || atoi(line)!=255) {fclose(f); return NULL;}  	                // Read the remaining header line
 fprintf(stderr,"%s\n",line);
 im=(unsigned char *)calloc((*rx)*(*ry)*3,sizeof(unsigned char));
 if (im==NULL)
 {
  fprintf(stderr,"Out of memory allocating space for image\n");
  fclose(f);
  return(NULL);
 }
 if(fread(im,(size_t)(*rx)*(*ry)*3,1,f)!=1) {free(im); fclose(f); return NULL;}
 fclose(f);

 return(im);    
}