#include "pose_protocol.h"
#include <math.h>
#include <stdio.h>
#define PI 3.14159265358979323846
#define CHECK(c,m) do{if(!(c)){fprintf(stderr,"FAIL: %s\\n",m);return 1;}}while(0)
static void packet(char *b,int valid,double q0,double q1){
 double v[77]={0};v[0]=valid;v[1]=-.03;v[2]=1.61;v[3]=.01;v[7]=q0;v[12]=.03;v[13]=1.63;v[14]=-.01;v[18]=q1;
 int n=sprintf(b,"{\\"xr\\":[");for(int i=0;i<77;i++)n+=sprintf(b+n,"%s%.8f",i?",":"",v[i]);sprintf(b+n,"]}");}
int main(void){
 char b[2048];VrminPose p;packet(b,1,1,-1);CHECK(vrmin_parse_pose(b,&p),"valid packet");
 CHECK(fabs(p.p[0])<1e-8&&fabs(p.p[1]-1.62)<1e-6,"average eye positions");CHECK(fabs(p.q[3]-1)<1e-8,"q/-q average");
 VrminPose o={{0,0,0},{0,0,0,1}},c={{.1,.2,-.1},{0,sin(PI/4),0,cos(PI/4)}};double a[3],t[3];vrmin_pose_delta(&o,&c,a,t);
 CHECK(fabs(a[0]-PI/2)<1e-6,"yaw");CHECK(fabs(a[1])<1e-6&&fabs(a[2])<1e-6,"pure yaw");CHECK(fabs(t[0]-.1)<1e-8&&fabs(t[1]-.2)<1e-8,"translation");
 packet(b,0,1,1);CHECK(!vrmin_parse_pose(b,&p),"reject invalid pose");
 CHECK(!vrmin_parse_pose("{\\"xr\\":[1,0,0]}",&p),"reject short packet");CHECK(!vrmin_parse_pose("{\\"other\\":[]}",&p),"reject missing xr");
 CHECK(!vrmin_parse_pose("{\\"xr\\":[1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}",&p),"reject bad quaternion");
 puts("VRmin X-Plane protocol tests passed");return 0;}
