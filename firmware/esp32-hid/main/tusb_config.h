#pragma once

/* -----------------------------------------------------------------------
 * TinyUSB configuration for KVM HID Bridge (ESP32-S3, Full Speed USB OTG)
 * ----------------------------------------------------------------------- */

/* --- OS / RTOS --------------------------------------------------------- */
#define CFG_TUSB_OS               OPT_OS_FREERTOS

/* --- Debug ------------------------------------------------------------- */
#ifndef CFG_TUSB_DEBUG
#define CFG_TUSB_DEBUG            0
#endif

/* --- Memory allocator -------------------------------------------------- */
#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN        __attribute__((aligned(4)))

/* --- Device stack ------------------------------------------------------- */
#define CFG_TUD_ENABLED           1

/* Full Speed device (ESP32-S3 USB OTG is FS) */
#define CFG_TUD_MAX_SPEED         OPT_MODE_FULL_SPEED

/* Endpoint 0 buffer size */
#define CFG_TUD_ENDPOINT0_SIZE    64

/* --- HID ---------------------------------------------------------------- */
/* Two HID interfaces: 0 = keyboard, 1 = mouse/abs-pointer */
#define CFG_TUD_HID               2
#define CFG_TUD_HID_EP_BUFSIZE    64

/* --- Disable unused classes --------------------------------------------- */
#define CFG_TUD_CDC               0
#define CFG_TUD_MSC               0
#define CFG_TUD_MIDI              0
#define CFG_TUD_VENDOR            0
#define CFG_TUD_AUDIO             0
#define CFG_TUD_VIDEO             0
#define CFG_TUD_DFU_RUNTIME       0
