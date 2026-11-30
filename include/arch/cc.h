#ifndef CARGOBOB_LWIP_ARCH_H
#define CARGOBOB_LWIP_ARCH_H

#include <stdlib.h>
#include "stm32f4xx_hal.h"

#define LWIP_PLATFORM_DIAG(message) ((void)0)
// A failed lwIP assertion halts the network task while sensing remains scheduled.
void cargobob_network_assert(void);
#define LWIP_PLATFORM_ASSERT(message) cargobob_network_assert()

#endif
