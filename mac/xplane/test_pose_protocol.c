#include "pose_protocol.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846
#define XR_VALUE_COUNT 77

#define CHECK(condition, message) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL: %s", message); \
        fputc('\n', stderr); \
        return 1; \
    } \
} while (0)

static int build_packet(char *buffer, size_t capacity, int count,
                        int valid, double left_w, double right_w) {
    double values[XR_VALUE_COUNT] = {0};
    values[0] = (double)valid;
    values[1] = -0.03;
    values[2] = 1.61;
    values[3] = 0.01;
    values[7] = left_w;
    values[12] = 0.03;
    values[13] = 1.63;
    values[14] = -0.01;
    values[18] = right_w;

    const char prefix[] = { '{', '"', 'x', 'r', '"', ':', '[', '\0' };
    const size_t prefix_length = sizeof(prefix) - 1;
    if (capacity <= prefix_length) {
        return 0;
    }
    memcpy(buffer, prefix, prefix_length);
    size_t used = prefix_length;

    for (int i = 0; i < count; ++i) {
        const int written = snprintf(buffer + used, capacity - used,
                                     "%s%.8f", i ? "," : "", values[i]);
        if (written < 0 || (size_t)written >= capacity - used) {
            return 0;
        }
        used += (size_t)written;
    }

    const int written = snprintf(buffer + used, capacity - used, "]}");
    return written >= 0 && (size_t)written < capacity - used;
}

int main(void) {
    char buffer[4096];
    VrminPose pose;

    CHECK(build_packet(buffer, sizeof(buffer), XR_VALUE_COUNT, 1, 1.0, -1.0),
          "build valid packet");
    CHECK(vrmin_parse_pose(buffer, &pose), "accept valid 77-value packet");
    CHECK(fabs(pose.p[0]) < 1e-8 &&
          fabs(pose.p[1] - 1.62) < 1e-6,
          "average left and right eye positions");
    CHECK(fabs(pose.q[3] - 1.0) < 1e-8,
          "align q and -q before averaging");

    VrminPose origin = {{0, 0, 0}, {0, 0, 0, 1}};
    VrminPose current = {
        {0.1, 0.2, -0.1},
        {0, sin(PI / 4.0), 0, cos(PI / 4.0)}
    };
    double angles[3];
    double translation[3];
    vrmin_pose_delta(&origin, &current, angles, translation);
    CHECK(fabs(angles[0] - PI / 2.0) < 1e-6, "extract 90-degree yaw");
    CHECK(fabs(angles[1]) < 1e-6 && fabs(angles[2]) < 1e-6,
          "pure yaw has no pitch or roll");
    CHECK(fabs(translation[0] - 0.1) < 1e-8 &&
          fabs(translation[1] - 0.2) < 1e-8,
          "calculate positional delta");

    CHECK(build_packet(buffer, sizeof(buffer), XR_VALUE_COUNT, 0, 1.0, 1.0),
          "build untracked packet");
    CHECK(!vrmin_parse_pose(buffer, &pose), "reject untracked pose");

    CHECK(build_packet(buffer, sizeof(buffer), XR_VALUE_COUNT - 1, 1, 1.0, 1.0),
          "build short packet");
    CHECK(!vrmin_parse_pose(buffer, &pose), "reject 76-value packet");

    CHECK(!vrmin_parse_pose("{\"xr\":[1,0,0]}", &pose),
          "reject truncated array");
    CHECK(!vrmin_parse_pose("{\"other\":[]}", &pose),
          "reject missing xr key");
    CHECK(!vrmin_parse_pose("{\"xr\":[1 0]}", &pose),
          "reject missing comma");
    CHECK(!vrmin_parse_pose("{\"xr\":[NaN]}", &pose),
          "reject non-finite value");

    CHECK(build_packet(buffer, sizeof(buffer), XR_VALUE_COUNT, 1, 0.0, 0.0),
          "build zero-quaternion packet");
    CHECK(!vrmin_parse_pose(buffer, &pose), "reject zero quaternion");

    puts("VRmin X-Plane pose protocol tests passed");
    return 0;
}
