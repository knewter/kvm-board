#include "hid.h"
#include "usb_descriptors.h"
#include "tusb.h"

/* -----------------------------------------------------------------
 * Helper: clamp int16_t to int8_t range
 * ----------------------------------------------------------------- */
static inline int8_t clamp_i8(int16_t v)
{
    if (v > 127)  return  127;
    if (v < -128) return -128;
    return (int8_t)v;
}

/* -----------------------------------------------------------------
 * Keyboard interface (ITF_NUM_HID_KBD = 0)
 * ----------------------------------------------------------------- */

void hid_send_key_down(uint8_t modifier, uint8_t keycode)
{
    if (!tud_hid_n_ready(ITF_NUM_HID_KBD)) return;

    /* keycodes[6]: fill first slot, rest zeroed */
    uint8_t keycodes[6] = {keycode, 0, 0, 0, 0, 0};
    tud_hid_n_keyboard_report(ITF_NUM_HID_KBD, REPORT_ID_KEYBOARD,
                              modifier, keycodes);
}

void hid_send_key_up(void)
{
    if (!tud_hid_n_ready(ITF_NUM_HID_KBD)) return;

    uint8_t keycodes[6] = {0};
    tud_hid_n_keyboard_report(ITF_NUM_HID_KBD, REPORT_ID_KEYBOARD,
                              0x00, keycodes);
}

/* -----------------------------------------------------------------
 * Mouse interface (ITF_NUM_HID_MOUSE = 1)
 * ----------------------------------------------------------------- */

void hid_send_mouse_move(int16_t dx, int16_t dy)
{
    if (!tud_hid_n_ready(ITF_NUM_HID_MOUSE)) return;

    tud_hid_n_mouse_report(ITF_NUM_HID_MOUSE, REPORT_ID_MOUSE,
                           /*buttons=*/0,
                           clamp_i8(dx), clamp_i8(dy),
                           /*vertical=*/0, /*horizontal=*/0);
}

void hid_send_mouse_button(uint8_t buttons)
{
    if (!tud_hid_n_ready(ITF_NUM_HID_MOUSE)) return;

    tud_hid_n_mouse_report(ITF_NUM_HID_MOUSE, REPORT_ID_MOUSE,
                           buttons,
                           0, 0, 0, 0);
}

void hid_send_mouse_scroll(int8_t delta)
{
    if (!tud_hid_n_ready(ITF_NUM_HID_MOUSE)) return;

    tud_hid_n_mouse_report(ITF_NUM_HID_MOUSE, REPORT_ID_MOUSE,
                           /*buttons=*/0,
                           0, 0,
                           /*vertical=*/delta,
                           /*horizontal=*/0);
}

void hid_send_abs_mouse(uint16_t x, uint16_t y, uint8_t buttons)
{
    if (!tud_hid_n_ready(ITF_NUM_HID_MOUSE)) return;

    /* Absolute pointer report layout (matches descriptor):
     *   byte 0    : buttons [3 bits] + padding [5 bits]
     *   bytes 1-2 : X (LE uint16)
     *   bytes 3-4 : Y (LE uint16)
     */
    uint8_t report[5];
    report[0] = buttons & 0x07;
    report[1] = (uint8_t)(x & 0xFF);
    report[2] = (uint8_t)(x >> 8);
    report[3] = (uint8_t)(y & 0xFF);
    report[4] = (uint8_t)(y >> 8);

    tud_hid_n_report(ITF_NUM_HID_MOUSE, REPORT_ID_ABS_MOUSE,
                     report, sizeof(report));
}
