// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE
#include "ive-lk-service.h"
#include "mpp-worker-lock.h"

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/select.h>
#include <sys/un.h>
#include <unistd.h>

#include "osal_uds.h"
#include "ot_osal_user.h"
#include "sdk_module_init.h"
#include "ss_mpi_sys.h"

static int check(const char *operation, td_s32 result)
{
    if (result)
        fprintf(stderr, "%s: 0x%08x\n", operation, (unsigned)result);
    return result;
}

#define CHECK(call) check(#call, (call))

int main(void)
{
    int result = 1;
    unsigned stage = 0;
    const char *log_path = getenv("OPENVINS_IVE_LOG");
    if (log_path) {
        int log = open(log_path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0600);
        if (log < 0)
            return 1;
        if (dup2(log, STDERR_FILENO) < 0 || dup2(log, STDOUT_FILENO) < 0) {
            close(log);
            return 1;
        }
        close(log);
    }
    int lock = lock_mpp();
    if (lock < 0) {
        fputs("TideSense IVE requires an idle MPP session\n", stderr);
        return 1;
    }
    ive_module_params_s params = {.power_save_en = 1, .mod_node_num = OT_IVE_DEFAULT_NODE_NUM};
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
    if (CHECK(ot_ive_mod_init(&params)))
        goto end;
    ++stage;
    if (CHECK(osal_uds_server_start()))
        goto end;
    ++stage;
    if (CHECK(ss_mpi_sys_init()))
        goto end;

    result = ive_lk_serve(STDIN_FILENO, 0);
    ss_mpi_sys_exit();
end:
    if (stage >= 8) osal_uds_server_stop();
    if (stage >= 7) ot_ive_mod_exit();
    if (stage >= 6) ot_pm_mod_exit();
    if (stage >= 5) ot_sys_mod_exit();
    if (stage >= 4) ot_vca_mod_exit();
    if (stage >= 3) ot_vb_mod_exit();
    if (stage >= 2) ot_base_mod_exit();
    if (stage >= 1) osal_exit();
    close(lock);
    return result;
}
