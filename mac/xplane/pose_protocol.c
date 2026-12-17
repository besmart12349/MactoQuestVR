#include "pose_protocol.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define XR_VALUE_COUNT 77

static const char XR_KEY[] = { '"', 'x', 'r', '"', '\0' };

static const char *skip_space(const char *p) {
    while (*p && isspace((unsigned char)*p)) {
        ++p;
    }
    return p;
}

static int unit_quaternion(double q[4]) {
    const double norm = sqrt(q[0] * q[0] + q[1] * q[1] +
                             q[2] * q[2] + q[3] * q[3]);
    if (!isfinite(norm) || norm < 1e-8) {
        return 0;
    }

    for (int i = 0; i < 4; ++i) {
        q[i] /= norm;
    }
    return 1;
}

/* Parse the exact 77-value xr array emitted by the Quest client. */
static int read_xr_values(const char *json, double values[XR_VALUE_COUNT]) {
    if (!json) {
        return 0;
    }

    const char *p = json;
    const size_t key_length = sizeof(XR_KEY) - 1;

    while ((p = strstr(p, XR_KEY)) != NULL) {
        const char *candidate = skip_space(p + key_length);
        if (*candidate == ':') {
            candidate = skip_space(candidate + 1);
            if (*candidate == '[') {
                p = candidate + 1;
                goto parse_values;
            }
        }
        p += key_length;
    }
    return 0;

parse_values:
    for (size_t i = 0; i < XR_VALUE_COUNT; ++i) {
        p = skip_space(p);

        errno = 0;
        char *end = NULL;
        const double value = strtod(p, &end);
        if (end == p || errno == ERANGE || !isfinite(value) ||
            fabs(value) > 1000.0) {
            return 0;
        }
        values[i] = value;
        p = skip_space(end);

        if (i + 1 < XR_VALUE_COUNT) {
            if (*p != ',') {
                return 0;
            }
            ++p;
        } else if (*p != ']') {
            return 0;
        }
    }

    return 1;
}

int vrmin_parse_pose(const char *json, VrminPose *out) {
    double values[XR_VALUE_COUNT];
    double left_q[4];
    double right_q[4];

    if (!out || !read_xr_values(json, values) ||
        values[0] < 0.5 || values[0] > 1.5) {
        return 0;
    }

    for (int i = 0; i < 4; ++i) {
        left_q[i] = values[4 + i];
        right_q[i] = values[15 + i];
    }

    if (!unit_quaternion(left_q) || !unit_quaternion(right_q)) {
        return 0;
    }

    /* q and -q represent the same rotation; align signs before averaging. */
    double dot = 0.0;
    for (int i = 0; i < 4; ++i) {
        dot += left_q[i] * right_q[i];
    }
    if (dot < 0.0) {
        for (int i = 0; i < 4; ++i) {
            right_q[i] = -right_q[i];
        }
    }

    VrminPose pose;
    for (int i = 0; i < 3; ++i) {
        pose.p[i] = (values[1 + i] + values[12 + i]) * 0.5;
        if (!isfinite(pose.p[i]) || fabs(pose.p[i]) > 10.0) {
            return 0;
        }
    }

    for (int i = 0; i < 4; ++i) {
        pose.q[i] = (left_q[i] + right_q[i]) * 0.5;
    }
    if (!unit_quaternion(pose.q)) {
        return 0;
    }

    *out = pose;
    return 1;
}

static void quaternion_multiply(const double a[4], const double b[4],
                                double out[4]) {
    out[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    out[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    out[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    out[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
}

void vrmin_pose_delta(const VrminPose *origin, const VrminPose *current,
                      double ypr[3], double xyz[3]) {
    if (!origin || !current || !ypr || !xyz) {
        return;
    }

    const double inverse_origin[4] = {
        -origin->q[0], -origin->q[1], -origin->q[2], origin->q[3]
    };
    double delta[4];
    quaternion_multiply(inverse_origin, current->q, delta);

    if (!unit_quaternion(delta)) {
        ypr[0] = ypr[1] = ypr[2] = 0.0;
    } else {
        const double x = delta[0];
        const double y = delta[1];
        const double z = delta[2];
        const double w = delta[3];
        double sin_pitch = 2.0 * (w * x - y * z);

        if (sin_pitch > 1.0) {
            sin_pitch = 1.0;
        } else if (sin_pitch < -1.0) {
            sin_pitch = -1.0;
        }

        ypr[0] = atan2(2.0 * (w * y + x * z),
                       1.0 - 2.0 * (x * x + y * y));
        ypr[1] = asin(sin_pitch);
        ypr[2] = atan2(2.0 * (w * z + x * y),
                       1.0 - 2.0 * (x * x + z * z));
    }

    /* Express the head offset in the calibration frame, so "forward" is
       the direction the user faced when recentering. */
    const double offset[4] = {
        current->p[0] - origin->p[0],
        current->p[1] - origin->p[1],
        current->p[2] - origin->p[2],
        0.0
    };
    double rotated[4];
    quaternion_multiply(inverse_origin, offset, rotated);
    double local[4];
    quaternion_multiply(rotated, origin->q, local);
    for (int i = 0; i < 3; ++i) {
        xyz[i] = local[i];
    }
}
