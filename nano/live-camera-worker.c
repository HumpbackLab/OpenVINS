// SPDX-License-Identifier: GPL-3.0-or-later
#define _POSIX_C_SOURCE 200809L
#include "live-camera-wire.h"
#include "ive-lk-service.h"
#include "worker-io.h"
#include "tide_cam.h"

#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>

static int send_frame(const tide_cam_frame_set *set)
{
    const tide_cam_frame *frame = &set->frames[0];
    if (set->camera_count != 1 || set->sync != TIDE_CAM_SYNC_HARDWARE ||
        set->clock != TIDE_CAM_CLOCK_MONOTONIC || set->timestamp_kind != TIDE_CAM_TIMESTAMP_VI_ARRIVAL ||
        frame->camera_id != 0 || frame->pixel_format != TIDE_CAM_MONO8 ||
        frame->stride != frame->width || frame->data_size != (uint64_t)frame->width * frame->height) {
        fputs("Unexpected CV610 camera frame format or timestamp source\n", stderr);
        return -1;
    }
    // tide_cam counts frames. The live wire and MON_V1 recording use two VI ticks per frame.
    struct live_camera_frame header = {frame->timestamp_ns, set->sequence, frame->width, frame->height,
                                       frame->sensor_sequence * 2u, 0};
    if (worker_transfer(STDIN_FILENO, &header, sizeof(header), 1) != 1 ||
        worker_transfer(STDIN_FILENO, (void *)frame->data, frame->data_size, 1) != 1)
        return 0;
    return 1;
}

static void *serve_ive(void *unused)
{
    (void)unused;
    int failed = ive_lk_serve(LIVE_IVE_FD, 1);
    shutdown(LIVE_IVE_FD, SHUT_RDWR);
    return failed ? (void *)1 : NULL;
}

int main(int argc, char **argv)
{
    int ive = argc == 2 && !strcmp(argv[1], "--ive");
    if (argc != 1 && !ive)
        return 2;
    // The MPP loader must not inherit the estimator's LK channel.
    if (ive && (fcntl(LIVE_IVE_FD, F_SETFD, FD_CLOEXEC) < 0 || setenv("TIDE_CAM_CV610_IVE", "1", 1)))
        return 1;
    if (!ive)
        unsetenv("TIDE_CAM_CV610_IVE");
    tide_cam_config config;
    char error[256] = {0};
    int status = tide_cam_config_init(&config, sizeof(config));
    if (!status) {
        config.mode = (tide_cam_mode){LIVE_CAMERA_WIDTH, LIVE_CAMERA_HEIGHT, TIDE_CAM_MONO8};
        config.sync = TIDE_CAM_SYNC_HARDWARE;
        config.fps = (tide_cam_rate){0, 0};
        const char *path = getenv("OPENVINS_CAMERA_CONFIG");
        if (path && *path)
            status = tide_cam_config_load_file(path, &config, error, sizeof(error));
    }
    if (status || config.sync != TIDE_CAM_SYNC_HARDWARE || config.fps.num || config.fps.den || config.jpeg_quality) {
        fprintf(stderr, "Live OpenVINS requires external FSIN mono8 capture: %s\n", error);
        return 1;
    }
    config.queue = TIDE_CAM_FIFO_DROP_OLDEST;
    config.buffer_count = 3;
    tide_cam *camera = NULL;
    status = tide_cam_open(&config, &camera, error, sizeof(error));
    if (status) {
        fprintf(stderr, "tide_cam open: %s %s\n", tide_cam_status_string(status), error);
        return 1;
    }

    // Frame delivery may block while the estimator is waiting for LK results.
    pthread_t lk_thread;
    if (ive && pthread_create(&lk_thread, NULL, serve_ive, NULL)) {
        fputs("Cannot start live IVE LK service\n", stderr);
        tide_cam_close(camera);
        return 1;
    }

    int result = 0;
    for (;;) {
        const tide_cam_frame_set *frame;
        status = tide_cam_acquire(camera, &frame, 1000);
        if (status) {
            tide_cam_get_error(camera, error, sizeof(error));
            fprintf(stderr, "tide_cam acquire: %s %s\n", tide_cam_status_string(status), error);
            result = 1;
            break;
        }
        int sent = send_frame(frame);
        tide_cam_release(camera, frame);
        if (sent <= 0) {
            result = sent < 0;
            break;
        }
    }
    if (ive) {
        void *failed = NULL;
        shutdown(LIVE_IVE_FD, SHUT_RDWR);
        if (pthread_join(lk_thread, &failed) || failed)
            result = 1;
        close(LIVE_IVE_FD);
    }
    if (tide_cam_close(camera)) {
        fputs("tide_cam failed to shut down\n", stderr);
        result = 1;
    }
    return result;
}
