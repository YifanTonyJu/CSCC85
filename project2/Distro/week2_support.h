#ifndef WEEK2_SUPPORT_H
#define WEEK2_SUPPORT_H
// Week 2 implementation. Included once, keeping the original build command usable.
#include "week2_config.h"
#include <algorithm>
#include <vector>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <poll.h>
#include <limits>
#include <cmath>
extern int *socket_id;
extern int map[400][4], sx, sy;
extern double beliefs[400][4];

namespace w2 {
static volatile sig_atomic_t interrupted=0;
static bool connected=false, calibrated=false, centred=false;
static double centre[7][3], spread[7][3];
static const char *names[7]={"unknown","black","blue","green","yellow","red","white"};
static const int dx[4]={0,1,0,-1}, dy[4]={-1,0,1,0};
static void signal_stop(int) { interrupted=1; }
static double now() {
 return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
// Framed, bounded I/O, unlike a single read() on an RFCOMM stream.
static bool transfer(unsigned char *p,size_t n,bool output) {
 double deadline=now()+2.0;
 while(n) {
  int ms=(int)((deadline-now())*1000); if(ms<=0) return false;
  pollfd fd={*socket_id,(short)(output?POLLOUT:POLLIN),0};
  int r=poll(&fd,1,ms);
  if(r<0 && errno==EINTR) continue;
  if(r<=0 || (fd.revents&(POLLERR|POLLHUP|POLLNVAL))) return false;
  ssize_t k=output?send(*socket_id,p,n,MSG_NOSIGNAL):recv(*socket_id,p,n,0);
  if(k<0 && errno==EINTR) continue;
  if(k<=0) return false;
  n-=(size_t)k; p+=k;
 }
 return true;
}
static bool command(const std::vector<unsigned char>& ops,int globals,std::vector<unsigned char>& data) {
 if(!connected) return false;
 unsigned id=(unsigned)message_id_counter++ & 65535;
 std::vector<unsigned char> q={0,0,(unsigned char)id,(unsigned char)(id>>8),0,
   (unsigned char)globals,(unsigned char)(globals>>8)};
 q.insert(q.end(),ops.begin(),ops.end()); unsigned n=q.size()-2;
 q[0]=n&255; q[1]=n>>8;
 if(!transfer(q.data(),q.size(),true)) return false;
 unsigned char len[2]; if(!transfer(len,2,false)) return false;
 n=len[0]+256u*len[1]; if(n<3 || n>1024) return false;
 std::vector<unsigned char> r(n); if(!transfer(r.data(),n,false)) return false;
 if(r[0]!=(id&255) || r[1]!=(id>>8) || r[2]!=2 || n!=(unsigned)(globals+3)) return false;
 data.assign(r.begin()+3,r.end()); return true;
}
static void i32(std::vector<unsigned char>& b,int v) {
 b.push_back(0x83); uint32_t u=(uint32_t)v;
 for(int k=0;k<4;k++) b.push_back((u>>(8*k))&255);
}
static int32_t unpack(const unsigned char *b) {
 uint32_t u=0; for(int k=0;k<4;k++) u|=(uint32_t)b[k]<<(8*k);
 int32_t v; memcpy(&v,&u,4); return v;
}
static bool stop() {
 std::vector<unsigned char> out;
 return command({0xA3,0,(unsigned char)((1<<W2_LEFT_PORT)|(1<<W2_RIGHT_PORT)),1},0,out);
}
static bool encoders(int &l,int &r) {
 std::vector<unsigned char> out;
 if(!command({0xB3,0,W2_LEFT_PORT,0x60,0xB3,0,W2_RIGHT_PORT,0x64},8,out)) return false;
 l=unpack(out.data())*W2_LEFT_SIGN; r=unpack(out.data()+4)*W2_RIGHT_SIGN; return true;
}
// Brick-side finite encoder moves normally complete without further laptop commands.
// Host encoder polling detects a stall; stop is attempted on every failure.
// STEP_SPEED layer, port mask, speed, ramp-up steps, constant steps, ramp-down steps, brake.
static bool wheels(double left,double right,int speed) {
 if(interrupted) return false;
 int l0,r0; if(!encoders(l0,r0)) return false;
 std::vector<unsigned char> ops,out;
 double target[2]={left,right}; int ports[2]={W2_LEFT_PORT,W2_RIGHT_PORT};
 int signs[2]={W2_LEFT_SIGN,W2_RIGHT_SIGN};
 for(int j=0;j<2;j++) {
  int steps=(int)lround(fabs(target[j])); if(!steps) continue;
  ops.insert(ops.end(),{0xAE,0,(unsigned char)(1<<ports[j]),0x81,
   (unsigned char)(signed char)((target[j]<0?-1:1)*signs[j]*speed)});
  i32(ops,0); i32(ops,steps); i32(ops,0); ops.push_back(1);
 }
 if(ops.empty()) return true;
 if(!command(ops,0,out)) {stop(); return false;}
 double deadline=now()+3.0+std::max(fabs(left),fabs(right))/30.0;
 while(!interrupted && now()<deadline) {
  usleep(20000); int l,r; if(!encoders(l,r)) break;
  if(fabs((l-l0)-left)<=3.0 && fabs((r-r0)-right)<=3.0) return stop();
 }
 stop(); fprintf(stderr,"Encoder move failed/stalled/interrupted.\n"); return false;
}
static bool move(double mm) {
 double deg=mm*360.0/(3.141592653589793*W2_WHEEL_MM);
 return wheels(deg,deg,W2_SPEED);
}
static bool rotate(double clockwise) {
 double deg=clockwise*W2_TRACK_MM/W2_WHEEL_MM*W2_TURN_SCALE;
 return wheels(deg,-deg,W2_TURN_SPEED);
}
static bool raw(double rgb[3]) {
 std::vector<unsigned char> out;
 // NXT type 4, mode 5 (RGB+A), READY_RAW, four DATA32 reply slots (even though the sensor uses 16-bit values).
 if(!command({0x99,0x1C,0,W2_SENSOR_PORT,4,5,4,0x60,0x64,0x68,0x6C},16,out)) return false;
 int v[4]; for(int k=0;k<4;k++) v[k]=unpack(out.data()+4*k);
 for(int k=0;k<3;k++) rgb[k]=v[k]-v[3];
 return true;
}
static int classify(const double rgb[3]) {
 double best=1e100; int c=0;
 for(int i=1;i<=6;i++) {
  double d=0; for(int k=0;k<3;k++) {double z=(rgb[k]-centre[i][k])/spread[i][k]; d+=z*z;}
  if(d<best) {best=d; c=i;}
 }
 return best<=36.0?c:0; // reject readings too far from every calibrated cluster
}
static int colour(int samples=5) {
 int votes[7]={0};
 for(int i=0;i<samples && !interrupted;i++) {
  double rgb[3]; if(!raw(rgb)) return -1;
  votes[classify(rgb)]++; usleep(15000);
 }
 int best=1; for(int c=2;c<=6;c++) if(votes[c]>votes[best]) best=c;
 return votes[best]>samples/2?best:0;
}
static bool load() {
 FILE *f=fopen(W2_CAL_FILE,"r"); if(!f) return false;
 bool ok=true;
 for(int c=1;c<=6;c++) for(int k=0;k<3;k++) {
  if(fscanf(f,"%lf%lf",&centre[c][k],&spread[c][k])!=2 ||
     !std::isfinite(centre[c][k]) || !std::isfinite(spread[c][k]) || spread[c][k]<=0) ok=false;
 }
 fclose(f); calibrated=ok; return ok;
}
static bool calibration() {
 for(int c=1;c<=6;c++) {
  printf("Place sensor over %s at installed height, keep still, press Enter: ",names[c]); fflush(stdout);
  char line[128]; if(!fgets(line,sizeof line,stdin)) return false;
  double warm[3]; for(int i=0;i<5;i++) if(!raw(warm)) return false;
  std::vector<double> values[3];
  for(int i=0;i<40;i++) {
   if(interrupted) return false;
   double v[3]; if(!raw(v)) return false;
   for(int k=0;k<3;k++) values[k].push_back(v[k]);
   usleep(25000);
  }
  for(int k=0;k<3;k++) {
   std::sort(values[k].begin(),values[k].end());
   centre[c][k]=(values[k][19]+values[k][20])/2;
   // Robust spread plus illumination/height tolerance. Retune from real samples.
   spread[c][k]=std::max(5.0,std::max((values[k][30]-values[k][10])/1.349,
                                   fabs(centre[c][k])*0.10));
  }
 }
 // Reject a disconnected/incorrect sensor or indistinguishable calibration patches.
 for(int a=1;a<=6;a++) for(int b=a+1;b<=6;b++) {
  double distance=0;
  for(int k=0;k<3;k++) {double z=(centre[a][k]-centre[b][k])/std::max(spread[a][k],spread[b][k]); distance+=z*z;}
  if(distance<9) {fprintf(stderr,"Calibration colours %s/%s overlap: check sensor/height/light.\n",names[a],names[b]); return false;}
 }
 FILE *f=fopen(W2_CAL_FILE ".tmp","w"); if(!f) return false;
 for(int c=1;c<=6;c++) {for(int k=0;k<3;k++) fprintf(f,"%.9g %.9g ",centre[c][k],spread[c][k]); fprintf(f,"\n");}
 bool ok=fclose(f)==0; if(ok) ok=rename(W2_CAL_FILE ".tmp",W2_CAL_FILE)==0;
 calibrated=ok; return ok;
}
static bool tone(int c) {
 std::vector<unsigned char> ops={0x94,1,15,0x82};
 int hz=250+c*110; ops.push_back(hz&255); ops.push_back(hz>>8);
 ops.insert(ops.end(),{0x82,120,0}); std::vector<unsigned char> out;
 return command(ops,0,out);
}
// Search an angular window, returning to its origin between probes. No belief update
// for these corrective motions; this is the motion model's uncertainty source.
static bool acquire(bool allow_yellow=true) {
 int c=colour(); if(c<0) return false;
 if(c==1 || (allow_yellow && c==4)) return true;
 for(double angle=4;angle<=W2_SEARCH_DEG;angle+=4) for(int s : {1,-1}) {
  if(!rotate(s*angle)) return false;
  c=colour(); if(c<0) return false;
  if(c==1 || (allow_yellow && c==4)) return true;
  if(!rotate(-s*angle)) return false;
 }
 return false;
}
// At first yellow detection the sensor is at the near edge. Traverse to the far
// edge and use the measured yellow span + sensor offset to put the axle at centre.
static bool centre_intersection() {
 double span=0;
 while(span<120 && !interrupted) {
  if(!move(W2_STEP_MM)) return false;
  span+=W2_STEP_MM; int c=colour(); if(c<0 || c==5) return false;
  if(c!=4) {
   if(!move(W2_SENSOR_FORWARD_MM-span/2.0)) return false;
   centred=true; return true;
  }
 }
 return false;
}
static inline void uniform() {
 for(int i=0;i<sx*sy;i++) for(int d=0;d<4;d++) beliefs[i][d]=1.0/(4*sx*sy);
}
static bool normalize() {
 double sum=0;
 for(int i=0;i<sx*sy;i++) for(int d=0;d<4;d++) sum+=beliefs[i][d];
 if(!(sum>0) || !std::isfinite(sum)) return false;
 for(int i=0;i<sx*sy;i++) for(int d=0;d<4;d++) beliefs[i][d]/=sum;
 return true;
}
static bool observe(const int obs[4]) {
 // obs is ROBOT-relative FL, FR, RR, RL. Map is absolute NW, NE, SE, SW.
 // heading d rotates relative corner k to absolute corner (k+d)%4.
 for(int i=0;i<sx*sy;i++) for(int d=0;d<4;d++) {
  double likelihood=1;
  for(int k=0;k<4;k++) if(obs[k]==2 || obs[k]==3 || obs[k]==6)
   likelihood*=obs[k]==map[i][(k+d)%4]?0.85:0.075;
  beliefs[i][d]*=likelihood;
 }
 return normalize();
}
static void predict_turn(int q) {
 double next[400][4]={};
 for(int i=0;i<sx*sy;i++) for(int d=0;d<4;d++) {
  next[i][(d+q+4)%4]+=0.96*beliefs[i][d];
  next[i][d]+=0.04*beliefs[i][d];
 }
 memcpy(beliefs,next,sizeof next); normalize();
}
static void predict_step() {
 double next[400][4]={};
 for(int i=0;i<sx*sy;i++) for(int d=0;d<4;d++) {
  int x=i%sx+dx[d], y=i/sx+dy[d];
  next[i][d]+=0.10*beliefs[i][d];
  if(x>=0&&x<sx&&y>=0&&y<sy) next[x+y*sx][d]+=0.90*beliefs[i][d];
  else next[i][d]+=0.90*beliefs[i][d];
 }
 memcpy(beliefs,next,sizeof next); normalize();
}
static void boundary_evidence() {
 for(int i=0;i<sx*sy;i++) for(int d=0;d<4;d++) {
  int x=i%sx+dx[d],y=i/sx+dy[d];
  beliefs[i][d]*=(x<0||x>=sx||y<0||y>=sy)?0.95:0.05;
 }
 normalize();
}
static double best(int &x,int &y,int &d) {
 double p=-1; for(int i=0;i<sx*sy;i++) for(int h=0;h<4;h++) if(beliefs[i][h]>p) {
  p=beliefs[i][h]; x=i%sx; y=i/sx; d=h;
 }
 return p;
}
static bool connect() {
 const char *address=getenv("EV3_ADDRESS"); if(!address) address=HEXKEY;
 if(BT_open(address)!=0) {
  if(socket_id) {::close(*socket_id); free(socket_id); socket_id=nullptr;}
  return false;
 }
 connected=true; signal(SIGINT,signal_stop); signal(SIGTERM,signal_stop);
 if(stop()) return true;
 ::close(*socket_id); free(socket_id); socket_id=nullptr; connected=false; return false;
}
static void close() {
 if(connected) {
  stop(); ::close(*socket_id); free(socket_id); socket_id=nullptr; connected=false;
 }
}
} // namespace w2
#endif
