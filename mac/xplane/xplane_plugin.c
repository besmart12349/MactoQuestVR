#define _POSIX_C_SOURCE 200809L
#include "pose_protocol.h"
#include "xplm_abi.h"
#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#define PORT 9002
#define STALE_SECONDS .40
#define MAX_TRANSLATION .30
#define RAD_TO_DEG 57.29577951308232
enum{PSI,THE,PHI,HEAD_X,HEAD_Y,HEAD_Z,REF_COUNT};
static const char *names[REF_COUNT]={
 "sim/graphics/view/pilots_head_psi","sim/graphics/view/pilots_head_the",
 "sim/graphics/view/pilots_head_phi","sim/graphics/view/pilots_head_x",
 "sim/graphics/view/pilots_head_y","sim/graphics/view/pilots_head_z"};
typedef struct{VrminPose pose;struct timespec at;unsigned long seq;int valid;} Sample;
static XPLMDataRef refs[REF_COUNT];static float original[REF_COUNT];
static int refs_ok,calibrated,changed,loop_registered,receiver_started;
static VrminPose origin;static unsigned long applied_seq;
static pthread_mutex_t lock=PTHREAD_MUTEX_INITIALIZER;static Sample latest;
static atomic_int stopping;static int fd=-1;static pthread_t thread;static double next_ref_retry;
static double now_seconds(void){struct timespec n;if(clock_gettime(CLOCK_MONOTONIC,&n))return 0.0;return (double)n.tv_sec+(double)n.tv_nsec/1e9;}
static double age(const struct timespec *t){return now_seconds()-((double)t->tv_sec+(double)t->tv_nsec/1e9);}
static void logline(const char *s){XPLMDebugString(s);}
static int resolve_refs(void){
 refs_ok=1;
 for(int i=0;i<REF_COUNT;i++){refs[i]=XPLMFindDataRef(names[i]);if(!refs[i]||!XPLMCanWriteDataRef(refs[i]))refs_ok=0;}
 logline(refs_ok?"VRmin X-Plane: six pilot-head datarefs are writable.\\n":"VRmin X-Plane: pilot-head datarefs unavailable/read-only; retrying.\\n");
 return refs_ok;}
static void restore_head(void){
 if(!changed)return;
 for(int i=0;i<REF_COUNT;i++)if(refs[i]&&XPLMCanWriteDataRef(refs[i]))XPLMSetDataf(refs[i],original[i]);
 changed=calibrated=0;applied_seq=0;}
static void *receive_poses(void *unused){
 (void)unused;char buf[4096];
 while(!atomic_load(&stopping)){
  ssize_t n=recvfrom(fd,buf,sizeof(buf)-1,0,NULL,NULL);
  if(n<=0){if(errno==EINTR||errno==EAGAIN||errno==EWOULDBLOCK)continue;if(atomic_load(&stopping))break;continue;}
  buf[n]='\\0';VrminPose p;if(!vrmin_parse_pose(buf,&p))continue;
  Sample s;memset(&s,0,sizeof(s));s.pose=p;clock_gettime(CLOCK_MONOTONIC,&s.at);s.valid=1;
  pthread_mutex_lock(&lock);s.seq=latest.seq+1;latest=s;pthread_mutex_unlock(&lock);
 }return NULL;}
static int start_receiver(void){
 struct sockaddr_in a;memset(&a,0,sizeof(a));a.sin_family=AF_INET;a.sin_port=htons(PORT);a.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
 fd=socket(AF_INET,SOCK_DGRAM,0);if(fd<0){logline("VRmin X-Plane: UDP socket creation failed.\\n");return 0;}
 int reuse=1;setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&reuse,sizeof(reuse));
 struct timeval tv={0,100000};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&tv,sizeof(tv));
 if(bind(fd,(struct sockaddr *)&a,sizeof(a))){logline("VRmin X-Plane: cannot bind loopback UDP 9002.\\n");close(fd);fd=-1;return 0;}
 atomic_store(&stopping,0);if(pthread_create(&thread,NULL,receive_poses,NULL)){close(fd);fd=-1;return 0;}
 receiver_started=1;return 1;}
static void stop_receiver(void){
 if(!receiver_started)return;atomic_store(&stopping,1);shutdown(fd,SHUT_RDWR);pthread_join(thread,NULL);
 close(fd);fd=-1;receiver_started=0;pthread_mutex_lock(&lock);memset(&latest,0,sizeof(latest));pthread_mutex_unlock(&lock);}
static float flight_loop(float a,float b,int c,void *d){
 (void)a;(void)b;(void)c;(void)d;
 if(!refs_ok){double now=now_seconds();if(now>=next_ref_retry){resolve_refs();next_ref_retry=now+1.0;}return refs_ok?-1.0f:1.0f;}
 Sample s;pthread_mutex_lock(&lock);s=latest;pthread_mutex_unlock(&lock);
 if(!s.valid||age(&s.at)>STALE_SECONDS){restore_head();return .05f;}
 if(!calibrated){origin=s.pose;for(int i=0;i<REF_COUNT;i++)original[i]=XPLMGetDataf(refs[i]);calibrated=1;applied_seq=0;logline("VRmin X-Plane: headset pose received; recentered.\\n");}
 if(s.seq!=applied_seq){
  double ypr[3],xyz[3];vrmin_pose_delta(&origin,&s.pose,ypr,xyz);
  for(int i=0;i<3;i++){if(xyz[i]>MAX_TRANSLATION)xyz[i]=MAX_TRANSLATION;if(xyz[i]<-MAX_TRANSLATION)xyz[i]=-MAX_TRANSLATION;}
  XPLMSetDataf(refs[PSI],original[PSI]+(float)(ypr[0]*RAD_TO_DEG));
  XPLMSetDataf(refs[THE],original[THE]+(float)(ypr[1]*RAD_TO_DEG));
  XPLMSetDataf(refs[PHI],original[PHI]+(float)(ypr[2]*RAD_TO_DEG));
  XPLMSetDataf(refs[HEAD_X],original[HEAD_X]+(float)xyz[0]);XPLMSetDataf(refs[HEAD_Y],original[HEAD_Y]+(float)xyz[1]);XPLMSetDataf(refs[HEAD_Z],original[HEAD_Z]+(float)xyz[2]);
  applied_seq=s.seq;changed=1;}
 return -1.0f;}
VRMIN_EXPORT int XPluginStart(char *name,char *sig,char *desc){
 int xp_version=0,xplm_version=0;XPLMHostApplicationID host=0;XPLMGetVersions(&xp_version,&xplm_version,&host);
 if(xplm_version<200){logline("VRmin X-Plane: XPLM 2.0 or newer is required for folder packaging.\\n");return 0;}
 if(name)snprintf(name,256,"VRmin X-Plane");if(sig)snprintf(sig,256,"com.vrmin.xplane.mac");
 if(desc)snprintf(desc,256,"Experimental native macOS head-pose bridge; stereo VR not implied.");
 logline("VRmin X-Plane: plugin loaded.\\n");return 1;}
VRMIN_EXPORT void XPluginStop(void){
 if(loop_registered){XPLMUnregisterFlightLoopCallback(flight_loop,NULL);loop_registered=0;}
 restore_head();stop_receiver();}
VRMIN_EXPORT int XPluginEnable(void){
 resolve_refs();next_ref_retry=now_seconds()+1.0;if(!start_receiver())return 0;XPLMRegisterFlightLoopCallback(flight_loop,-1.0f,NULL);loop_registered=1;
 logline("VRmin X-Plane: waiting for Quest poses on 127.0.0.1:9002.\\n");return 1;}
VRMIN_EXPORT void XPluginDisable(void){
 if(loop_registered){XPLMUnregisterFlightLoopCallback(flight_loop,NULL);loop_registered=0;}restore_head();stop_receiver();}
VRMIN_EXPORT void XPluginReceiveMessage(XPLMPluginID from,int message,void *param){(void)from;(void)message;(void)param;}
