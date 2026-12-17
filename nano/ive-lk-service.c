// SPDX-License-Identifier: GPL-3.0-or-later
#include "ive-lk-service.h"
#include "ive-lk-wire.h"
#include "worker-io.h"

#include <stdio.h>
#include <string.h>
#include "ss_mpi_ive.h"
#include "ss_mpi_sys_mem.h"

_Static_assert(sizeof(ot_svp_point_s25q7) == sizeof(struct ive_lk_point), "unexpected SDK point layout");

struct buffer {
    td_phys_addr_t physical;
    void *data;
    unsigned size;
};

struct work {
    unsigned jobs;
    struct buffer image[2][IVE_LK_MAX_LEVELS];
    struct buffer previous;
    struct buffer next;
    struct buffer status;
    struct buffer error;
    ot_svp_src_img pyramids[2][IVE_LK_MAX_LEVELS];
};

static int check(const char *operation, td_s32 result)
{
    if (result)
        fprintf(stderr, "%s: 0x%08x\n", operation, (unsigned)result);
    return result;
}

#define CHECK(call) check(#call, (call))

static void buffer_release(struct buffer *buffer)
{
    if (buffer->data)
        ss_mpi_sys_mmz_free(buffer->physical, buffer->data);
    *buffer = (struct buffer){0};
}

static int buffer_allocate(struct buffer *buffer, unsigned size)
{
    if (buffer->size >= size)
        return 0;
    buffer_release(buffer);
    if (CHECK(ss_mpi_sys_mmz_alloc(&buffer->physical, &buffer->data, "openvins-lk", NULL, size)))
        return -1;
    buffer->size = size;
    return 0;
}

static ot_svp_mem_info descriptor(const struct buffer *buffer)
{
    return (ot_svp_mem_info){
        .phys_addr = buffer->physical, .virt_addr = (uintptr_t)buffer->data, .size = buffer->size,
    };
}

static int receive_pyramids(int fd, struct work *work, const struct ive_lk_request *request)
{
    for (unsigned frame = 0; frame < 2; ++frame) {
        for (unsigned level = 0; level < ive_lk_levels(request); ++level) {
            unsigned width = request->width >> level;
            unsigned height = request->height >> level;
            unsigned stride = ive_lk_stride(width);
            struct buffer *buffer = &work->image[frame][level];
            if (buffer_allocate(buffer, stride * height) ||
                worker_transfer(fd, buffer->data, stride * height, 0) != 1)
                return -1;
            work->pyramids[frame][level] = (ot_svp_src_img){
                .phys_addr = {buffer->physical}, .virt_addr = {(uintptr_t)buffer->data},
                .stride = {stride}, .width = width, .height = height, .type = OT_SVP_IMG_TYPE_U8C1,
            };
        }
    }
    return 0;
}

static int mostly_subpixel(const struct work *work, unsigned count)
{
    const ot_svp_point_s25q7 *previous = work->previous.data;
    const ot_svp_point_s25q7 *next = work->next.data;
    const unsigned char *status = work->status.data;
    unsigned small = 0, valid = 0;
    for (unsigned i = 0; i < count; ++i) {
        if (!status[i])
            continue;
        ++valid;
        const float dx = (float)next[i].x - previous[i].x;
        const float dy = (float)next[i].y - previous[i].y;
        if (dx * dx + dy * dy < IVE_LK_SCALE * IVE_LK_SCALE)
            ++small;
    }
    return small > valid / 2;
}

static int run_lk(struct work *work, unsigned count, unsigned level)
{
    const ot_svp_mem_info previous = descriptor(&work->previous);
    const ot_svp_mem_info next = descriptor(&work->next);
    const ot_svp_mem_info status = descriptor(&work->status);
    const ot_svp_mem_info error = descriptor(&work->error);

    const ot_ive_lk_optical_flow_pyr_ctrl control = {
        .out_mode = OT_IVE_LK_OPTICAL_FLOW_PYR_OUT_MODE_BOTH,
        .use_init_flow = TD_TRUE,
        .points_num = count,
        .max_level = level,
        .min_eig_val_threshold = 100,
        .iter_cnt = 10,
        .eps = 2,
    };

    ot_ive_handle handle = 0;
    td_bool done = TD_FALSE;
    if (CHECK(ss_mpi_ive_lk_optical_flow_pyr(&handle, work->pyramids[0], work->pyramids[1],
                                            &previous, &next, &status, &error, &control, TD_TRUE)) ||
        CHECK(ss_mpi_ive_query(handle, &done, TD_TRUE)) || !done)
        return -1;

    ++work->jobs;
    return 0;
}

static int track_batch(int fd, struct work *work, unsigned count, unsigned max_level, int refine_small_motion)
{
    unsigned bytes = count * sizeof(ot_svp_point_s25q7);
    if (buffer_allocate(&work->previous, IVE_LK_POINTS * sizeof(ot_svp_point_s25q7)) ||
        buffer_allocate(&work->next, IVE_LK_POINTS * sizeof(ot_svp_point_s25q7)) ||
        buffer_allocate(&work->status, IVE_LK_POINTS) ||
        buffer_allocate(&work->error, IVE_LK_POINTS * sizeof(td_u9q7)))
        return -1;

    if (worker_transfer(fd, work->previous.data, bytes, 0) != 1 ||
        worker_transfer(fd, work->next.data, bytes, 0) != 1)
        return -1;

    if (run_lk(work, count, max_level))
        return -1;

    // Coarse levels can jump to a different patch in an almost stationary scene.
    // Re-track from the original pixels at full resolution so those outliers
    // do not end the initial zero-velocity updates.
    if (refine_small_motion && mostly_subpixel(work, count)) {
        memcpy(work->next.data, work->previous.data, bytes);
        if (run_lk(work, count, 0))
            return -1;
    }

    return worker_transfer(fd, work->next.data, bytes, 1) == 1 &&
           worker_transfer(fd, work->status.data, count, 1) == 1 &&
           worker_transfer(fd, work->error.data, count * sizeof(td_u9q7), 1) == 1 ? 0 : -1;
}

int ive_lk_serve(int fd, int refine_small_motion)
{
    int result = 1;
    unsigned calls = 0;
    struct work work = {0};
    struct ive_lk_request request;
    int input;
    while ((input = worker_transfer(fd, &request, sizeof(request), 0)) == 1) {
        const unsigned shallow = ive_lk_shallow(&request);
        if (shallow > request.count)
            goto end;
        const unsigned scale = 1u << (ive_lk_levels(&request) - 1);
        if (request.width < 64 * scale || request.width > 1280 || request.height < 64 * scale ||
            request.height > 720 || request.width % scale || request.height % scale ||
            request.count == 0 || request.count > IVE_LK_POINTS ||
            receive_pyramids(fd, &work, &request))
            goto end;
        if (request.count > shallow && track_batch(fd, &work, request.count - shallow, ive_lk_levels(&request) - 1, refine_small_motion))
            goto end;
        if (shallow && track_batch(fd, &work, shallow, 1, 0))
            goto end;
        ++calls;
    }
    result = input != 0;
end:
    fprintf(stderr, "TideSense IVE LK: %u hardware jobs completed (%u requests)\n", work.jobs, calls);
    buffer_release(&work.error);
    buffer_release(&work.status);
    buffer_release(&work.next);
    buffer_release(&work.previous);
    for (unsigned frame = 0; frame < 2; ++frame)
        for (unsigned level = 0; level < IVE_LK_MAX_LEVELS; ++level)
            buffer_release(&work.image[frame][level]);
    return result;
}
