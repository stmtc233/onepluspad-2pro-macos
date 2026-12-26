// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

typedef struct __ifnet *ifnet_t;
extern "C" int ifnet_find_by_name(const char *name, ifnet_t *ifp);
extern "C" int ifnet_release(ifnet_t ifp);
