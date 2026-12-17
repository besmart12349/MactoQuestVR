#ifndef VRMIN_XPLANE_POSE_PROTOCOL_H
#define VRMIN_XPLANE_POSE_PROTOCOL_H
typedef struct { double p[3]; double q[4]; } VrminPose;
int vrmin_parse_pose(const char *json, VrminPose *out);
void vrmin_pose_delta(const VrminPose *origin,const VrminPose *current,double ypr[3],double xyz[3]);
#endif
