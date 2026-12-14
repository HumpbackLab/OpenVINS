// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TIDESENSE_IVE_LK_SERVICE_H
#define TIDESENSE_IVE_LK_SERVICE_H

// Serve one socket until EOF. The caller owns the socket and the MPP session.
int ive_lk_serve(int fd, int refine_small_motion);

#endif
