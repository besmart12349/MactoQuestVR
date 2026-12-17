#include "pose_protocol.h"
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
static int unit(double q[4]){
 double n=sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
 if(!isfinite(n)||n<1e-8)return 0;
 for(int i=0;i<4;i++)q[i]/=n;return 1;
}
static int numbers(const char *json,double *v,int count){
 const char *p=strstr(json?json:"","\\"xr\\"");
 if(!p||!(p=strchr(p,':'))||!(p=strchr(p,'[')))return 0;
 ++p;
 for(int i=0;i<count;i++){
  while(*p&&(isspace((unsigned char)*p)||*p==','))++p;
  if(!*p||*p==']')return 0;
  char *end=0;double x=strtod(p,&end);
  if(end==p||!isfinite(x)||fabs(x)>1000.0)return 0;
  v[i]=x;p=end;
 }
 return 1;
}
int vrmin_parse_pose(const char *json,VrminPose *out){
 double v[19],a[4],b[4];if(!out||!numbers(json,v,19)||v[0]<0.5)return 0;
 for(int i=0;i<4;i++){a[i]=v[4+i];b[i]=v[15+i];}
 if(!unit(a)||!unit(b))return 0;
 double dot=0;for(int i=0;i<4;i++)dot+=a[i]*b[i];
 if(dot<0)for(int i=0;i<4;i++)b[i]=-b[i];
 VrminPose t;
 for(int i=0;i<3;i++){t.p[i]=(v[1+i]+v[12+i])*.5;if(!isfinite(t.p[i])||fabs(t.p[i])>10)return 0;}
 for(int i=0;i<4;i++)t.q[i]=(a[i]+b[i])*.5;
 if(!unit(t.q))return 0;*out=t;return 1;
}
static void qmul(const double a[4],const double b[4],double o[4]){
 o[0]=a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1];
 o[1]=a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0];
 o[2]=a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3];
 o[3]=a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2];
}
void vrmin_pose_delta(const VrminPose *o,const VrminPose *c,double ypr[3],double xyz[3]){
 double qi[4]={-o->q[0],-o->q[1],-o->q[2],o->q[3]},d[4];qmul(qi,c->q,d);
 if(!unit(d)){ypr[0]=ypr[1]=ypr[2]=0;}
 else{
  double x=d[0],y=d[1],z=d[2],w=d[3],sp=2*(w*x-y*z);
  if(sp>1)sp=1;if(sp< -1)sp=-1;
  ypr[0]=atan2(2*(w*y+x*z),1-2*(y*y+z*z));
  ypr[1]=asin(sp);ypr[2]=atan2(2*(w*z+x*y),1-2*(x*x+z*z));
 }
 for(int i=0;i<3;i++)xyz[i]=c->p[i]-o->p[i];
}
