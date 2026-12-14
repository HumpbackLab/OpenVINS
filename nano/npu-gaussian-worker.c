// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE
#include "mpp-worker-lock.h"
#include "npu-gaussian-wire.h"
#include "worker-io.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "ot_osal_user.h"
#include "sdk_module_init.h"
#include "ss_mpi_sys.h"
#include "svp_acl.h"
#include "svp_acl_mdl.h"

enum { MODEL_INPUTS = 3 };

struct tensor {
    void *memory;
    size_t bytes;
    size_t stride;
    svp_acl_data_buffer *buffer;
};

struct inference {
    uint32_t id;
    int loaded;
    void *memory;
    svp_acl_mdl_desc *desc;
    svp_acl_mdl_dataset *input;
    svp_acl_mdl_dataset *output;
    struct tensor inputs[MODEL_INPUTS];
    struct tensor image;
};

static int check(const char *operation, int status)
{
    if (status)
        fprintf(stderr, "%s: 0x%08x\n", operation, (unsigned)status);
    return status;
}

#define CHECK(expr) check(#expr, (expr))

static int allocate_tensor(struct tensor *tensor, svp_acl_mdl_dataset *dataset, size_t bytes, size_t stride)
{
    if (!bytes || !stride ||
        CHECK(svp_acl_rt_malloc_cached(&tensor->memory, bytes, SVP_ACL_MEM_MALLOC_NORMAL_ONLY)))
        return -1;
    tensor->bytes = bytes;
    tensor->stride = stride;
    tensor->buffer = svp_acl_create_data_buffer(tensor->memory, bytes, stride);
    if (!tensor->buffer || CHECK(svp_acl_mdl_add_dataset_buffer(dataset, tensor->buffer)))
        return -1;
    return 0;
}

static void release_tensor(struct tensor *tensor)
{
    if (tensor->buffer)
        svp_acl_destroy_data_buffer(tensor->buffer);
    if (tensor->memory)
        svp_acl_rt_free(tensor->memory);
}

static int load_model(struct inference *model, const char *path)
{
    FILE *file = fopen(path, "rb");
    if (!file) {
        perror(path);
        return -1;
    }
    struct stat info;
    int error = fstat(fileno(file), &info) || info.st_size <= 0 ||
        CHECK(svp_acl_rt_malloc(&model->memory, info.st_size, SVP_ACL_MEM_MALLOC_NORMAL_ONLY)) ||
        fread(model->memory, 1, info.st_size, file) != (size_t)info.st_size;
    fclose(file);
    if (error || CHECK(svp_acl_mdl_load_from_mem(model->memory, info.st_size, &model->id)))
        return -1;
    model->loaded = 1;

    model->desc = svp_acl_mdl_create_desc();
    if (!model->desc || CHECK(svp_acl_mdl_get_desc(model->desc, model->id)))
        return -1;
    if (svp_acl_mdl_get_num_inputs(model->desc) != MODEL_INPUTS ||
        svp_acl_mdl_get_num_outputs(model->desc) != 1 ||
        svp_acl_mdl_get_input_data_type(model->desc, 0) != SVP_ACL_UINT8 ||
        svp_acl_mdl_get_output_data_type(model->desc, 0) != SVP_ACL_UINT8) {
        fputs("Unexpected NPU Gaussian model tensor types\n", stderr);
        return -1;
    }
    model->input = svp_acl_mdl_create_dataset();
    model->output = svp_acl_mdl_create_dataset();
    if (!model->input || !model->output)
        return -1;
    for (size_t i = 0; i < MODEL_INPUTS; ++i) {
        if (allocate_tensor(&model->inputs[i], model->input,
                            svp_acl_mdl_get_input_size_by_index(model->desc, i),
                            svp_acl_mdl_get_input_default_stride(model->desc, i)))
            return -1;
    }
    if (allocate_tensor(&model->image, model->output,
                        svp_acl_mdl_get_output_size_by_index(model->desc, 0),
                        svp_acl_mdl_get_output_default_stride(model->desc, 0)))
        return -1;

    const struct tensor *input = &model->inputs[0];
    const struct tensor *output = &model->image;
    if (input->stride < NPU_GAUSSIAN_INPUT_WIDTH ||
        input->bytes < input->stride * (NPU_GAUSSIAN_INPUT_HEIGHT - 1) + NPU_GAUSSIAN_INPUT_WIDTH ||
        output->stride < NPU_GAUSSIAN_WIDTH ||
        output->bytes < output->stride * (NPU_GAUSSIAN_HEIGHT - 1) + NPU_GAUSSIAN_WIDTH) {
        fputs("Unexpected NPU Gaussian model image strides\n", stderr);
        return -1;
    }
    return 0;
}

static void close_model(struct inference *model)
{
    for (size_t i = 0; i < MODEL_INPUTS; ++i)
        release_tensor(&model->inputs[i]);
    release_tensor(&model->image);
    if (model->input)
        svp_acl_mdl_destroy_dataset(model->input);
    if (model->output)
        svp_acl_mdl_destroy_dataset(model->output);
    if (model->desc)
        svp_acl_mdl_destroy_desc(model->desc);
    if (model->loaded)
        svp_acl_mdl_unload(model->id);
    if (model->memory)
        svp_acl_rt_free(model->memory);
}

static int serve(struct inference *model)
{
    enum {
        input_bytes = NPU_GAUSSIAN_INPUT_WIDTH * NPU_GAUSSIAN_INPUT_HEIGHT,
        output_bytes = NPU_GAUSSIAN_WIDTH * NPU_GAUSSIAN_HEIGHT,
    };
    uint8_t *pixels = malloc(input_bytes);
    uint8_t *blurred = malloc(output_bytes);
    const struct tensor *input = &model->inputs[0];
    const struct tensor *output = &model->image;
    unsigned jobs = 0;
    int result = 1;
    int request;
    if (!pixels || !blurred)
        goto end;
    while ((request = worker_transfer(STDIN_FILENO, pixels, input_bytes, 0)) == 1) {
        for (int y = 0; y < NPU_GAUSSIAN_INPUT_HEIGHT; ++y)
            memcpy((uint8_t *)input->memory + y * input->stride,
                   pixels + y * NPU_GAUSSIAN_INPUT_WIDTH, NPU_GAUSSIAN_INPUT_WIDTH);
        if (CHECK(svp_acl_rt_mem_flush(input->memory, input->bytes)) ||
            CHECK(svp_acl_mdl_execute(model->id, model->input, model->output)) ||
            CHECK(svp_acl_rt_mem_invalidate(output->memory, output->bytes)))
            goto end;
        for (int y = 0; y < NPU_GAUSSIAN_HEIGHT; ++y)
            memcpy(blurred + y * NPU_GAUSSIAN_WIDTH,
                   (const uint8_t *)output->memory + y * output->stride, NPU_GAUSSIAN_WIDTH);
        if (worker_transfer(STDIN_FILENO, blurred, output_bytes, 1) != 1)
            goto end;
        ++jobs;
    }
    result = request != 0;
end:
    fprintf(stderr, "TideSense NPU Gaussian: %u hardware jobs completed\n", jobs);
    free(blurred);
    free(pixels);
    return result;
}

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    const char *log_path = getenv("OPENVINS_GAUSSIAN_LOG");
    if (log_path) {
        int log = open(log_path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (log < 0)
            return 1;
        int error = dup2(log, STDERR_FILENO) < 0;
        close(log);
        if (error)
            return 1;
    }
    if (dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
        return 1;

    int lock = lock_mpp();
    if (lock < 0) {
        fputs("TideSense NPU Gaussian requires an idle MPP session\n", stderr);
        return 1;
    }
    svp_npu_module_params_s npu = {
        .power_save_en = 1,
        .max_stream_num = OT_SVP_NPU_DEF_STREAM_NUM,
        .max_task_node_num = OT_SVP_NPU_DEF_TASK_NODE_NUM,
        .max_event_num = OT_SVP_NPU_DEF_EVENT_NUM,
        .prof_buf_size = OT_SVP_NPU_DEF_PROF_MEM_KB,
        .ops_sel = OT_SVP_NPU_DEF_OPS_SEL,
    };
    unsigned stage = 0;
    int result = 1;
    struct inference model = {0};
    if (CHECK(osal_init()))
        goto end;
    ++stage;
    if (CHECK(ot_base_mod_init(0)))
        goto end;
    ++stage;
    if (CHECK(ot_vb_mod_init()))
        goto end;
    ++stage;
    if (CHECK(ot_vca_mod_init()))
        goto end;
    ++stage;
    if (CHECK(ot_sys_mod_init(0)))
        goto end;
    ++stage;
    if (CHECK(ot_pm_mod_init()))
        goto end;
    ++stage;
    if (CHECK(ot_svp_npu_mod_init(&npu)))
        goto end;
    ++stage;
    if (CHECK(osal_uds_server_start()))
        goto end;
    ++stage;
    if (CHECK(ss_mpi_sys_init()))
        goto end;
    ++stage;
    if (CHECK(svp_acl_init(NULL)))
        goto end;
    ++stage;
    if (CHECK(svp_acl_rt_set_device(0)))
        goto end;
    ++stage;

    if (!load_model(&model, argv[1]))
        result = serve(&model);
    close_model(&model);

end:
    if (stage >= 11)
        svp_acl_rt_reset_device(0);
    if (stage >= 10)
        svp_acl_finalize();
    if (stage >= 9)
        ss_mpi_sys_exit();
    if (stage >= 8)
        osal_uds_server_stop();
    if (stage >= 7)
        ot_svp_npu_mod_exit();
    if (stage >= 6)
        ot_pm_mod_exit();
    if (stage >= 5)
        ot_sys_mod_exit();
    if (stage >= 4)
        ot_vca_mod_exit();
    if (stage >= 3)
        ot_vb_mod_exit();
    if (stage >= 2)
        ot_base_mod_exit();
    if (stage >= 1)
        osal_exit();
    close(lock);
    return result;
}
