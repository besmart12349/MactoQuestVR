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
/* Brief gaps (Wi-Fi hiccups) hold the last pose; only a longer loss resets the view. */
#define LOST_SECONDS 1.00
#define MAX_TRANSLATION 0.30
#define RAD_TO_DEG 57.29577951308232

enum {
    PSI, THE, PHI, HEAD_X, HEAD_Y, HEAD_Z, REF_COUNT
};

static const char *const dataref_names[REF_COUNT] = {
    "sim/graphics/view/pilots_head_psi",
    "sim/graphics/view/pilots_head_the",
    "sim/graphics/view/pilots_head_phi",
    "sim/graphics/view/pilots_head_x",
    "sim/graphics/view/pilots_head_y",
    "sim/graphics/view/pilots_head_z"
};

typedef struct {
    VrminPose pose;
    struct timespec received_at;
    unsigned long sequence;
    int valid;
} PoseSample;

static XPLMDataRef datarefs[REF_COUNT];
static float original_values[REF_COUNT];
static int datarefs_writable;
static int datarefs_state_logged = -1;
static int link_up;  /* 1 while fresh headset poses are arriving (for logging only) */
static int calibrated;
static int view_changed;
static int flight_loop_registered;
static int receiver_started;
static VrminPose origin_pose;
static unsigned long applied_sequence;
static pthread_mutex_t sample_mutex = PTHREAD_MUTEX_INITIALIZER;
static PoseSample latest_sample;
static atomic_int stopping;
static int receiver_fd = -1;
static pthread_t receiver_thread;
static double next_dataref_retry;

static double monotonic_seconds(void) {
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        return 0.0;
    }
    return (double)now.tv_sec + (double)now.tv_nsec / 1e9;
}

static double sample_age(const struct timespec *timestamp) {
    const double received = (double)timestamp->tv_sec +
                            (double)timestamp->tv_nsec / 1e9;
    return monotonic_seconds() - received;
}

static void log_message(const char *message) {
    XPLMDebugString(message);
}

static int resolve_datarefs(void) {
    datarefs_writable = 1;

    for (int i = 0; i < REF_COUNT; ++i) {
        datarefs[i] = XPLMFindDataRef(dataref_names[i]);
        if (!datarefs[i] || !XPLMCanWriteDataRef(datarefs[i])) {
            datarefs_writable = 0;
        }
    }

    /* Log only when the state changes, not on every one-second retry. */
    if (datarefs_writable != datarefs_state_logged) {
        log_message(datarefs_writable
            ? "VRmin X-Plane: six pilot-head datarefs are writable.\n"
            : "VRmin X-Plane: pilot-head datarefs unavailable/read-only; retrying.\n");
        datarefs_state_logged = datarefs_writable;
    }
    return datarefs_writable;
}

static void restore_view(void) {
    if (!view_changed) {
        calibrated = 0;
        applied_sequence = 0;
        return;
    }

    for (int i = 0; i < REF_COUNT; ++i) {
        if (datarefs[i] && XPLMCanWriteDataRef(datarefs[i])) {
            XPLMSetDataf(datarefs[i], original_values[i]);
        }
    }

    view_changed = 0;
    calibrated = 0;
    applied_sequence = 0;
}

static void *receive_poses(void *unused) {
    (void)unused;
    char buffer[4096];

    while (!atomic_load(&stopping)) {
        const ssize_t received = recvfrom(receiver_fd, buffer,
                                          sizeof(buffer) - 1, 0, NULL, NULL);
        if (received <= 0) {
            if (atomic_load(&stopping)) {
                break;
            }
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            continue;
        }

        /* Always NUL-terminate at the received length, not with a multichar constant. */
        buffer[(size_t)received] = 0;

        VrminPose pose;
        if (!vrmin_parse_pose(buffer, &pose)) {
            continue;
        }

        PoseSample sample;
        memset(&sample, 0, sizeof(sample));
        sample.pose = pose;
        if (clock_gettime(CLOCK_MONOTONIC, &sample.received_at) != 0) {
            continue;
        }
        sample.valid = 1;

        pthread_mutex_lock(&sample_mutex);
        sample.sequence = latest_sample.sequence + 1;
        latest_sample = sample;
        pthread_mutex_unlock(&sample_mutex);
    }

    return NULL;
}

static int start_receiver(void) {
    struct sockaddr_in address;
    memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_port = htons(PORT);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    receiver_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (receiver_fd < 0) {
        log_message("VRmin X-Plane: UDP socket creation failed.\n");
        return 0;
    }

    const int reuse = 1;
    (void)setsockopt(receiver_fd, SOL_SOCKET, SO_REUSEADDR,
                     &reuse, sizeof(reuse));

    const struct timeval timeout = {0, 100000};
    (void)setsockopt(receiver_fd, SOL_SOCKET, SO_RCVTIMEO,
                     &timeout, sizeof(timeout));

    if (bind(receiver_fd, (struct sockaddr *)&address, sizeof(address)) != 0) {
        log_message("VRmin X-Plane: cannot bind loopback UDP port 9002.\n");
        close(receiver_fd);
        receiver_fd = -1;
        return 0;
    }

    atomic_store(&stopping, 0);
    if (pthread_create(&receiver_thread, NULL, receive_poses, NULL) != 0) {
        log_message("VRmin X-Plane: cannot start pose receiver thread.\n");
        close(receiver_fd);
        receiver_fd = -1;
        return 0;
    }

    receiver_started = 1;
    return 1;
}

static void stop_receiver(void) {
    if (!receiver_started) {
        return;
    }

    atomic_store(&stopping, 1);
    (void)shutdown(receiver_fd, SHUT_RDWR);
    (void)pthread_join(receiver_thread, NULL);
    close(receiver_fd);
    receiver_fd = -1;
    receiver_started = 0;

    pthread_mutex_lock(&sample_mutex);
    memset(&latest_sample, 0, sizeof(latest_sample));
    pthread_mutex_unlock(&sample_mutex);
}

static float flight_loop(float elapsed_since_last_call,
                         float elapsed_since_last_loop,
                         int counter, void *refcon) {
    (void)elapsed_since_last_call;
    (void)elapsed_since_last_loop;
    (void)counter;
    (void)refcon;

    if (!datarefs_writable) {
        const double now = monotonic_seconds();
        if (now >= next_dataref_retry) {
            (void)resolve_datarefs();
            next_dataref_retry = now + 1.0;
        }
        return datarefs_writable ? -1.0f : 1.0f;
    }

    PoseSample sample;
    pthread_mutex_lock(&sample_mutex);
    sample = latest_sample;
    pthread_mutex_unlock(&sample_mutex);

    if (!sample.valid || sample_age(&sample.received_at) > LOST_SECONDS) {
        if (link_up) {
            log_message("VRmin X-Plane: no headset poses for 1 s; view restored.\n");
            link_up = 0;
        }
        restore_view();
        return 0.05f;
    }
    if (!link_up) {
        log_message("VRmin X-Plane: receiving headset poses.\n");
        link_up = 1;
    }

    if (!calibrated) {
        origin_pose = sample.pose;
        for (int i = 0; i < REF_COUNT; ++i) {
            original_values[i] = XPLMGetDataf(datarefs[i]);
        }
        calibrated = 1;
        applied_sequence = 0;
        log_message("VRmin X-Plane: headset pose received; recentered.\n");
    }

    if (sample.sequence != applied_sequence) {
        double angles[3];
        double translation[3];
        vrmin_pose_delta(&origin_pose, &sample.pose, angles, translation);

        for (int i = 0; i < 3; ++i) {
            if (translation[i] > MAX_TRANSLATION) {
                translation[i] = MAX_TRANSLATION;
            } else if (translation[i] < -MAX_TRANSLATION) {
                translation[i] = -MAX_TRANSLATION;
            }
        }

        XPLMSetDataf(datarefs[PSI],
                     original_values[PSI] + (float)(angles[0] * RAD_TO_DEG));
        XPLMSetDataf(datarefs[THE],
                     original_values[THE] + (float)(angles[1] * RAD_TO_DEG));
        XPLMSetDataf(datarefs[PHI],
                     original_values[PHI] + (float)(angles[2] * RAD_TO_DEG));
        XPLMSetDataf(datarefs[HEAD_X],
                     original_values[HEAD_X] + (float)translation[0]);
        XPLMSetDataf(datarefs[HEAD_Y],
                     original_values[HEAD_Y] + (float)translation[1]);
        XPLMSetDataf(datarefs[HEAD_Z],
                     original_values[HEAD_Z] + (float)translation[2]);

        applied_sequence = sample.sequence;
        view_changed = 1;
    }

    return -1.0f;
}

VRMIN_EXPORT int XPluginStart(char *name, char *signature, char *description) {
    int xplane_version = 0;
    int xplm_version = 0;
    XPLMHostApplicationID host = 0;
    XPLMGetVersions(&xplane_version, &xplm_version, &host);

    if (xplm_version < 200) {
        log_message("VRmin X-Plane: XPLM 2.0 or newer is required.\n");
        return 0;
    }

    if (name) {
        snprintf(name, 256, "VRmin X-Plane");
    }
    if (signature) {
        snprintf(signature, 256, "com.vrmin.xplane.mac");
    }
    if (description) {
        snprintf(description, 256,
                 "Experimental native macOS head-pose bridge; stereo VR not implied.");
    }

    log_message("VRmin X-Plane: plugin loaded.\n");
    return 1;
}

VRMIN_EXPORT void XPluginStop(void) {
    if (flight_loop_registered) {
        XPLMUnregisterFlightLoopCallback(flight_loop, NULL);
        flight_loop_registered = 0;
    }
    restore_view();
    stop_receiver();
}

VRMIN_EXPORT int XPluginEnable(void) {
    link_up = 0;
    datarefs_state_logged = -1;
    (void)resolve_datarefs();
    next_dataref_retry = monotonic_seconds() + 1.0;

    if (!start_receiver()) {
        return 0;
    }

    XPLMRegisterFlightLoopCallback(flight_loop, -1.0f, NULL);
    flight_loop_registered = 1;
    log_message("VRmin X-Plane: waiting for Quest poses on 127.0.0.1:9002.\n");
    return 1;
}

VRMIN_EXPORT void XPluginDisable(void) {
    if (flight_loop_registered) {
        XPLMUnregisterFlightLoopCallback(flight_loop, NULL);
        flight_loop_registered = 0;
    }
    restore_view();
    stop_receiver();
}

VRMIN_EXPORT void XPluginReceiveMessage(XPLMPluginID from,
                                        int message, void *parameter) {
    (void)from;
    (void)message;
    (void)parameter;
}
