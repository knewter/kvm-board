#pragma once

#include <stdint.h>

/* -----------------------------------------------------------------
 * HID report sending functions.
 *
 * Each function checks tud_hid_n_ready() for the relevant interface
 * before attempting to send.  Calls are safe to make from any task
 * context, but callers should not issue concurrent calls on the
 * same interface.
 * ----------------------------------------------------------------- */

/**
 * Send a key-down report on the keyboard interface.
 *
 * @param modifier  HID modifier byte (KEYBOARD_MODIFIER_* bitmask).
 * @param keycode   Single HID keycode (0 = no additional key).
 */
void hid_send_key_down(uint8_t modifier, uint8_t keycode);

/**
 * Release all keys (send an all-zero keyboard report).
 */
void hid_send_key_up(void);

/**
 * Send a relative mouse-move report.
 *
 * @param dx  Relative X delta; clamped to int8_t range [-128, 127].
 * @param dy  Relative Y delta; clamped to int8_t range [-128, 127].
 */
void hid_send_mouse_move(int16_t dx, int16_t dy);

/**
 * Send a mouse button-state report (no movement).
 *
 * @param buttons  Bitmask: bit 0=left, bit 1=right, bit 2=middle.
 */
void hid_send_mouse_button(uint8_t buttons);

/**
 * Send a mouse scroll-wheel report.
 *
 * @param delta  Scroll amount; positive = scroll up.
 */
void hid_send_mouse_scroll(int8_t delta);

/**
 * Send an absolute-pointer report.
 *
 * @param x        Absolute X in [0, 32767].
 * @param y        Absolute Y in [0, 32767].
 * @param buttons  Bitmask: bit 0=left, bit 1=right, bit 2=middle.
 */
void hid_send_abs_mouse(uint16_t x, uint16_t y, uint8_t buttons);
