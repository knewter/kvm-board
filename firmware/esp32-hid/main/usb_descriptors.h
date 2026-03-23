#pragma once

#include <stdint.h>

/* -----------------------------------------------------------------
 * HID Report IDs
 * ----------------------------------------------------------------- */
enum {
    REPORT_ID_KEYBOARD  = 1,
    REPORT_ID_MOUSE     = 2,
    REPORT_ID_ABS_MOUSE = 3,
};

/* -----------------------------------------------------------------
 * Interface numbers
 * ----------------------------------------------------------------- */
enum {
    ITF_NUM_HID_KBD,   /* 0 - keyboard (boot-protocol capable) */
    ITF_NUM_HID_MOUSE, /* 1 - mouse + absolute pointer          */
    ITF_NUM_TOTAL,
};

/* -----------------------------------------------------------------
 * Endpoint addresses
 * ----------------------------------------------------------------- */
#define EPNUM_HID_KBD   0x81
#define EPNUM_HID_MOUSE 0x82
