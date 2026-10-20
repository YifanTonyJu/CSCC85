#ifndef PROJECT2_SUPPORT_H
#define PROJECT2_SUPPORT_H
/* PROJECT2: mission policy and recovery. Included after week2_support.h. */
#include <limits.h>

static int p2_relocalize_needed = 0;
static double p2_last_distance = 0.0;
static double p2_distance_samples[2][P2_MAX_DISTANCE_SAMPLES];
static int p2_distance_count[2] = {0,0}, p2_travel_axis=0;
static double p2_visits[400];
static unsigned int p2_rng = 0x85C2026U;

static unsigned int p2_random(void)
{
    p2_rng ^= p2_rng << 13; p2_rng ^= p2_rng >> 17; p2_rng ^= p2_rng << 5;
    return p2_rng;
}

static int p2_inside(int x, int y)
{
    return x>=0 && x<sx && y>=0 && y<sy;
}

static int p2_integer(const char *text, int *value)
{
    char *end;
    long n;
    errno=0;
    n=strtol(text,&end,10);
    if (errno || end==text || *end!='\0' || n<INT_MIN || n>INT_MAX) return 0;
    *value=(int)n;
    return 1;
}

static void p2_uniform(void)
{
    int i,d;
    memset(beliefs,0,sizeof(beliefs));
    for(i=0;i<sx*sy;i++) for(d=0;d<4;d++) beliefs[i][d]=1.0/(4.0*sx*sy);
}

static int p2_confident(int observations, int moves, int *x, int *y, int *d)
{
    double p=w2_best(x,y,d), runner=0.0;
    int i,h;
    for(i=0;i<sx*sy;i++) for(h=0;h<4;h++)
        if(i!=*x+sx*(*y) || h!=*d) runner=fmax(runner,beliefs[i][h]);
    return observations>=P2_MIN_OBSERVATIONS && moves>=P2_MIN_MOVES &&
           p>=W2_CONFIDENCE && p>=P2_MIN_ODDS*runner;
}

/* Score straight/right/left by diversity of predicted next observations,
 * expected unvisited cells, boundary risk and turn cost. Signature entropy
 * is a deterministic proxy for information gain, not an exact noisy-sensor
 * mutual information calculation. It uses the current posterior only.
 * Visitation is a soft expected count, NOT a history of colour observations.
 */
static int p2_choose_action(void)
{
    const int turns[3]={0,1,-1};
    double best=-1e100;
    int winner=0, a,i,d;
    for(a=0;a<3;a++) {
        double outcomes[82]={0}, boundary=0.0, novelty=0.0, entropy=0.0;
        for(i=0;i<sx*sy;i++) for(d=0;d<4;d++) {
            int h=(d+turns[a]+4)%4;
            int x=i%sx+w2_dx[h], y=i/sx+w2_dy[h], code=0, k;
            double p=beliefs[i][d];
            if(!p2_inside(x,y)) {outcomes[81]+=p; boundary+=p; continue;}
            for(k=0;k<4;k++) {
                int c=map[x+sx*y][(k+h)%4];
                code=code*3+(c==2?0:c==3?1:2);
            }
            outcomes[code]+=p;
            novelty+=p/(1.0+p2_visits[x+sx*y]);
        }
        for(i=0;i<82;i++) if(outcomes[i]>0) entropy-=outcomes[i]*log(outcomes[i]);
        {
            double score=entropy+0.5*novelty-1.2*boundary-(a?0.04:0.0);
            score+=0.015*(p2_random()%1000)/1000.0;
            if(score>best) {best=score; winner=turns[a];}
        }
    }
    return winner;
}

/* A rectangular unobstructed street grid has Manhattan shortest paths.
 * Choose the reducing axis that needs the fewest quarter turns. */
static int p2_next_heading(int x, int y, int heading, int tx, int ty)
{
    int candidates[2], count=0, best=-1, cost=5, k;
    if(x!=tx) candidates[count++]=tx>x?1:3;
    if(y!=ty) candidates[count++]=ty>y?2:0;
    for(k=0;k<count;k++) {
        int q=(candidates[k]-heading+4)%4, turns=q==3?1:q;
        if(turns<cost) {cost=turns; best=candidates[k];}
    }
    return best;
}

static int p2_face(int *heading, int wanted)
{
    int q=(wanted-*heading+4)%4;
    if(q==3) {
        if(!turn_at_intersection(1)) return 0;
    } else while(q-->0) {
        if(!turn_at_intersection(0)) return 0;
    }
    p2_travel_axis ^= ((*heading-wanted+4)%2);
    *heading=wanted;
    return 1;
}

static int drive_until_yellow(int centre_axle);

static int p2_drive_mode(int centre_axle)
{
    int result,i;
    p2_red_seen=0;
    p2_trace_count=0; p2_trace_active=0; p2_trace_enabled=1;
    result=drive_until_yellow(centre_axle);
    if(!w2_stop()) result=0;
    if(!result && p2_red_seen && !p2_hardware_fault && !w2_interrupted) result=2;
    p2_trace_enabled=0;
    p2_last_distance=0;
    for(i=0;i<p2_trace_count;i++)
        p2_last_distance+=(p2_trace[i][0]+p2_trace[i][1])*0.5*
                          (3.141592653589793*W2_WHEEL_MM)/360.0;
    return result;
}

static int p2_drive_traced(void) { return p2_drive_mode(1); }

/* Red recovery: brake, undo net road-correction yaw, turn 180 degrees,
 * confirm black, then drive FORWARD to the first yellow intersection.
 * At a boundary excursion from a known intersection this is the same cell,
 * facing the opposite direction. No full-cell translation is predicted.
 * Encoder yaw assumes limited slip; black-road confirmation is mandatory.
 */
static int p2_boundary_turn(int use_trace)
{
    double yaw=0.0;
    int i;
    p2_trace_enabled=0;
    if(!w2_stop() || p2_hardware_fault || w2_interrupted) return 0;
    w2_centred=0;
    if(use_trace) {
        for(i=0;i<p2_trace_count;i++)
            yaw+=(p2_trace[i][0]-p2_trace[i][1])*0.5*
                 W2_WHEEL_MM/(W2_TRACK_MM*W2_TURN_SCALE);
        yaw=remainder(yaw,360.0);
        if(fabs(yaw)>1.0 && !w2_rotate(-yaw)) return 0;
    }
    fprintf(stderr,"PROJECT2: red boundary -> turn 180 degrees.\n");
    if(!w2_rotate(180.0)) return 0;
    p2_red_seen=0;
    if(w2_edge_recover(0,"Boundary U-turn road check")!=1) {
        fprintf(stderr,"No black road after U-turn; stopped.\n");
        return 0;
    }
    return 1;
}

static int p2_return_from_boundary(int was_centred)
{
    if(!p2_boundary_turn(1)) return 0;
    fprintf(stderr,"PROJECT2: driving forward from red to yellow.\n");
    /* One return only: a second red is a failed recovery, not another loop. */
    if(p2_drive_traced()!=1 || !w2_centred) return 0;
    fprintf(stderr,"PROJECT2: %s intersection reached, heading reversed.\n",
            was_centred ? "departure" : "first");
    return 1;
}

static int p2_boundary_belief(void)
{
    double next[400][4]={{0}};
    int i,d;
    /* Boundary evidence applies to the OUTGOING heading before reversal. */
    w2_boundary_evidence();
    for(i=0;i<sx*sy;i++) for(d=0;d<4;d++)
        next[i][(d+2)%4]=beliefs[i][d];
    memcpy(beliefs,next,sizeof next);
    return w2_normalize();
}

/* Robust reference length learned only from completed centre-to-centre moves.
 * Separate relative axes support rectangular physical grids. A wide tolerance
 * accommodates road corrections; it catches many skipped/false intersections,
 * but cannot detect every wrong pose with a single colour sensor. */
static void p2_learn_distance(double mm)
{
    if(mm>=P2_MIN_CELL_MM && mm<=W2_MAX_STREET_MM &&
       p2_distance_count[p2_travel_axis]<P2_MAX_DISTANCE_SAMPLES)
        p2_distance_samples[p2_travel_axis][p2_distance_count[p2_travel_axis]++]=mm;
}

static int p2_distance_ok(double mm)
{
    double reference;
    if(mm<P2_MIN_CELL_MM || mm>W2_MAX_STREET_MM) return 0;
    if(p2_distance_count[p2_travel_axis]<2) return 1;
    reference=w2_median(p2_distance_samples[p2_travel_axis],p2_distance_count[p2_travel_axis]);
    return fabs(mm-reference)<=P2_DISTANCE_TOLERANCE*reference;
}

static int p2_scan(int obs[4])
{
    int attempt;
    for(attempt=0;attempt<P2_SCAN_RETRIES;attempt++) {
        if(scan_intersection(obs,obs+1,obs+2,obs+3)) return 1;
        if(!w2_centred || p2_hardware_fault || w2_interrupted) return 0;
        fprintf(stderr,"PROJECT2: retrying uncertain scan; no belief update applied.\n");
    }
    /* Use only the final completed scan; never combine/recount retries. */
    {
        int k,valid=0;
        for(k=0;k<4;k++) if(obs[k]==2 || obs[k]==3 || obs[k]==6) valid++;
        if(valid>=P2_MIN_VALID_CORNERS) {
            fprintf(stderr,"PROJECT2: using %d valid corners; unknown corner ignored.\n",valid);
            return 1;
        }
    }
    return 0;
}

static int p2_mission(int tx, int ty)
{
    int attempt,x,y,d;
    for(attempt=0;attempt<=P2_MAX_RELOCALIZATIONS;attempt++) {
        memset(p2_distance_count,0,sizeof(p2_distance_count)); p2_travel_axis=0;
        p2_uniform();
        memset(p2_visits,0,sizeof(p2_visits));
        p2_relocalize_needed=0;
        if(!robot_localization(&x,&y,&d)) return 0;
        if(go_to_target(x,y,d,tx,ty)) return 1;
        if(!p2_relocalize_needed || p2_hardware_fault || w2_interrupted) return 0;
        fprintf(stderr,"PROJECT2: pose inconsistent; restarting localization (%d/%d).\n",
                attempt+1,P2_MAX_RELOCALIZATIONS);
    }
    return 0;
}
#endif
