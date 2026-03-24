#include <string.h>
#include "tusb.h"
#include "usb_descriptors.h"

/* =======================================================================
 * Device Descriptor
 * USB 2.0, class defined per-interface, VID=0x303A (Espressif),
 * PID=0x4004, single configuration.
 * ======================================================================= */
static const tusb_desc_device_t desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,

    /* Class/Subclass/Protocol at device level: 0 means per-interface */
    .bDeviceClass       = 0x00,
    .bDeviceSubClass    = 0x00,
    .bDeviceProtocol    = 0x00,

    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor           = 0x303A,
    .idProduct          = 0x4004,
    .bcdDevice          = 0x0100,

    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,

    .bNumConfigurations = 0x01,
};

/* =======================================================================
 * HID Report Descriptors
 * ======================================================================= */

/* Interface 0: keyboard with boot-protocol support */
static const uint8_t desc_hid_report_kbd[] = {
    TUD_HID_REPORT_DESC_KEYBOARD(HID_REPORT_ID(REPORT_ID_KEYBOARD))
};

/* Interface 1: relative mouse + custom absolute pointer (16-bit, 0-32767) */
static const uint8_t desc_hid_report_mouse[] = {
    /* Relative mouse */
    TUD_HID_REPORT_DESC_MOUSE(HID_REPORT_ID(REPORT_ID_MOUSE))

    /* Absolute pointer — raw bytes to avoid TinyUSB macro compat issues */
    ,
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x02,       /* Usage (Mouse) */
    0xA1, 0x01,       /* Collection (Application) */
    0x85, REPORT_ID_ABS_MOUSE, /* Report ID */

    /* 3 buttons */
    0x05, 0x09,       /* Usage Page (Button) */
    0x19, 0x01,       /* Usage Minimum (1) */
    0x29, 0x03,       /* Usage Maximum (3) */
    0x15, 0x00,       /* Logical Minimum (0) */
    0x25, 0x01,       /* Logical Maximum (1) */
    0x95, 0x03,       /* Report Count (3) */
    0x75, 0x01,       /* Report Size (1) */
    0x81, 0x02,       /* Input (Data, Var, Abs) */
    /* Padding */
    0x95, 0x01,       /* Report Count (1) */
    0x75, 0x05,       /* Report Size (5) */
    0x81, 0x01,       /* Input (Const) */

    /* Absolute X, Y — 16-bit, [0, 32767] */
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x30,       /* Usage (X) */
    0x09, 0x31,       /* Usage (Y) */
    0x15, 0x00,       /* Logical Minimum (0) */
    0x26, 0xFF, 0x7F, /* Logical Maximum (32767) */
    0x35, 0x00,       /* Physical Minimum (0) */
    0x46, 0xFF, 0x7F, /* Physical Maximum (32767) */
    0x95, 0x02,       /* Report Count (2) */
    0x75, 0x10,       /* Report Size (16) */
    0x81, 0x02,       /* Input (Data, Var, Abs) */
    0xC0              /* End Collection */
};

/* =======================================================================
 * Configuration Descriptor
 *
 * Total length = config header + 2x HID interface descriptors
 * Each HID interface: TUD_HID_DESC_LEN bytes
 * ======================================================================= */
#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + 2 * TUD_HID_DESC_LEN)

/* 5 ms poll interval (bInterval = 5 for full-speed, units = 1 ms) */
#define HID_POLL_INTERVAL_MS 5

static const uint8_t desc_configuration[] = {
    /* Configuration header */
    TUD_CONFIG_DESCRIPTOR(
        1,                /* bConfigurationValue */
        ITF_NUM_TOTAL,    /* bNumInterfaces      */
        0,                /* iConfiguration (no string) */
        CONFIG_TOTAL_LEN, /* wTotalLength        */
        0x00,             /* bmAttributes: bus-powered */
        100               /* bMaxPower: 100 mA   */
    ),

    /* Interface 0: HID keyboard, boot protocol */
    TUD_HID_DESCRIPTOR(
        ITF_NUM_HID_KBD,                     /* itf num           */
        0,                                    /* string index      */
        HID_ITF_PROTOCOL_KEYBOARD,            /* boot protocol     */
        sizeof(desc_hid_report_kbd),          /* report desc size  */
        EPNUM_HID_KBD,                        /* ep in address     */
        CFG_TUD_HID_EP_BUFSIZE,               /* ep size           */
        HID_POLL_INTERVAL_MS                  /* bInterval         */
    ),

    /* Interface 1: HID mouse (relative + absolute), boot protocol */
    TUD_HID_DESCRIPTOR(
        ITF_NUM_HID_MOUSE,                    /* itf num           */
        0,                                    /* string index      */
        HID_ITF_PROTOCOL_MOUSE,               /* boot protocol     */
        sizeof(desc_hid_report_mouse),        /* report desc size  */
        EPNUM_HID_MOUSE,                      /* ep in address     */
        CFG_TUD_HID_EP_BUFSIZE,               /* ep size           */
        HID_POLL_INTERVAL_MS                  /* bInterval         */
    ),
};

/* =======================================================================
 * String Descriptors
 * Index 0: language (English US)
 * Index 1: manufacturer
 * Index 2: product
 * Index 3: serial number
 * ======================================================================= */
static const char *string_desc_arr[] = {
    (const char[]){0x09, 0x04}, /* 0: English (0x0409) */
    "Espressif Systems",        /* 1: Manufacturer      */
    "KVM HID Bridge",           /* 2: Product           */
    "KVM-HID-001",              /* 3: Serial number     */
};

/* Scratch buffer for building the string descriptor response */
static uint16_t _desc_str[32];

/* =======================================================================
 * TinyUSB Callbacks
 * ======================================================================= */

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&desc_device;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index; /* only one configuration */
    return desc_configuration;
}

uint8_t const *tud_hid_descriptor_report_cb(uint8_t itf)
{
    switch (itf) {
    case ITF_NUM_HID_KBD:
        return desc_hid_report_kbd;
    case ITF_NUM_HID_MOUSE:
        return desc_hid_report_mouse;
    default:
        return NULL;
    }
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;

    uint8_t chr_count;

    if (index == 0) {
        /* Language descriptor: copy as-is */
        memcpy(&_desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } else {
        if (index >= (sizeof(string_desc_arr) / sizeof(string_desc_arr[0]))) {
            return NULL;
        }

        const char *str = string_desc_arr[index];
        chr_count = (uint8_t)strlen(str);
        if (chr_count > (sizeof(_desc_str) / sizeof(_desc_str[0])) - 1) {
            chr_count = (sizeof(_desc_str) / sizeof(_desc_str[0])) - 1;
        }

        /* Convert ASCII to UTF-16 */
        for (uint8_t i = 0; i < chr_count; i++) {
            _desc_str[1 + i] = str[i];
        }
    }

    /* First word: length (bytes) and descriptor type */
    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));

    return _desc_str;
}
