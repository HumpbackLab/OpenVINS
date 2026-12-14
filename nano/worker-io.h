// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIDESENSE_OPENVINS_WORKER_IO_H
#define TIDESENSE_OPENVINS_WORKER_IO_H

#include <errno.h>
#include <stddef.h>
#include <sys/socket.h>

static inline int worker_transfer(int fd, void *data, size_t size, int sending)
{
    unsigned char *buffer = (unsigned char *)data;
    size_t offset = 0;
    while (offset < size) {
        ssize_t result = sending ? send(fd, buffer + offset, size - offset, MSG_NOSIGNAL)
                                 : recv(fd, buffer + offset, size - offset, 0);
        if (result > 0)
            offset += (size_t)result;
        else if (result < 0 && errno == EINTR)
            continue;
        else
            return result == 0 && !offset ? 0 : -1;
    }
    return 1;
}

#endif
