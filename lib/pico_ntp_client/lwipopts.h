/*------------------------------------------------------/
/ Copyright (c) 2026, Elehobica
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

// lwIP options for pico_ntp_client
// This file takes precedence over lwipopts.h of pico-examples ntp_client (include directory order).
// It uses the common settings of pico-examples, but reduces the pbuf pool, which is allocated
// statically even on boards without WiFi: 24 buffers of about 1.5 KB each (about 36 KB) of the
// common settings leave too little heap. DHCP, DNS and NTP need only a few.

#ifndef _LWIPOPTS_H
#define _LWIPOPTS_H

#include "lwipopts_examples_common.h"

#undef PBUF_POOL_SIZE
#define PBUF_POOL_SIZE 8

#endif
