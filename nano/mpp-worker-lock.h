// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIDESENSE_OPENVINS_MPP_WORKER_LOCK_H
#define TIDESENSE_OPENVINS_MPP_WORKER_LOCK_H

#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "osal_uds.h"

static inline int lock_mpp(void)
{
    int lock = open("/run/tidesense-nano-camera.lock", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock < 0)
        return -1;
    if (flock(lock, LOCK_EX | LOCK_NB) == 0) {
        struct sockaddr_un address = {.sun_family = AF_UNIX, .sun_path = OSAL_UDS_SOCKET_PATH};
        int probe = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (probe >= 0) {
            int connected = connect(probe, (struct sockaddr *)&address, sizeof(address));
            int error = errno;
            close(probe);
            if (connected < 0 && (error == ENOENT || error == ECONNREFUSED))
                return lock;
        }
    }
    close(lock);
    return -1;
}

#endif
