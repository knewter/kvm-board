#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "driver/uart.h"
#include "tinyusb.h"

#include "tusb.h"
#include "usb_descriptors.h"
#include "protocol.h"
#include "hid.h"

/* -----------------------------------------------------------------
 * Configuration
 * ----------------------------------------------------------------- */
static const char *TAG = "kvm_hid";

#define UART_PORT_NUM    UART_NUM_1
#define UART_BAUD_RATE   115200
#define UART_TX_GPIO     17
#define UART_RX_GPIO     18
#define UART_BUF_SIZE    1024

/* Queue depth: room for burst of protocol commands */
#define CMD_QUEUE_DEPTH  16

/* Task stack sizes */
#define UART_TASK_STACK   4096
#define HID_TASK_STACK    4096

/* -----------------------------------------------------------------
 * Internal types
 * ----------------------------------------------------------------- */
static QueueHandle_t s_cmd_queue;

/* -----------------------------------------------------------------
 * UART receive task
 *
 * Reads raw bytes from UART1, feeds them one-by-one into the
 * protocol parser.  When a complete, valid command is received
 * it is pushed onto the command queue for the HID dispatch task.
 * ----------------------------------------------------------------- */
static void uart_rx_task(void *arg)
{
    protocol_parser_t parser;
    protocol_parser_init(&parser);

    uint8_t buf[128];

    while (1) {
        int len = uart_read_bytes(UART_PORT_NUM, buf, sizeof(buf),
                                  pdMS_TO_TICKS(20));
        for (int i = 0; i < len; i++) {
            if (protocol_parser_feed(&parser, buf[i])) {
                /* Complete command received — copy and enqueue */
                protocol_cmd_t cmd;
                memcpy(&cmd, &parser.cmd, sizeof(cmd));

                if (xQueueSend(s_cmd_queue, &cmd, 0) != pdTRUE) {
                    ESP_LOGW(TAG, "CMD queue full, dropping cmd 0x%02x",
                             cmd.type);
                }
            }
        }
    }
}

/* -----------------------------------------------------------------
 * HID dispatch task
 *
 * Receives protocol_cmd_t from the queue and translates each
 * command into the appropriate HID report.
 * ----------------------------------------------------------------- */
static void hid_dispatch_task(void *arg)
{
    protocol_cmd_t cmd;

    while (1) {
        if (xQueueReceive(s_cmd_queue, &cmd, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        switch (cmd.type) {

        case CMD_KEY_DOWN: {
            if (cmd.length < 2) {
                ESP_LOGW(TAG, "KEY_DOWN: short payload (%u)", cmd.length);
                break;
            }
            uint8_t modifier = cmd.payload[0];
            uint8_t keycode  = cmd.payload[1];
            hid_send_key_down(modifier, keycode);
            break;
        }

        case CMD_KEY_UP:
            hid_send_key_up();
            break;

        case CMD_MOUSE_MOVE: {
            if (cmd.length < 4) {
                ESP_LOGW(TAG, "MOUSE_MOVE: short payload (%u)", cmd.length);
                break;
            }
            /* dx and dy are little-endian int16_t */
            int16_t dx = (int16_t)((uint16_t)cmd.payload[0] |
                                   ((uint16_t)cmd.payload[1] << 8));
            int16_t dy = (int16_t)((uint16_t)cmd.payload[2] |
                                   ((uint16_t)cmd.payload[3] << 8));
            hid_send_mouse_move(dx, dy);
            break;
        }

        case CMD_MOUSE_BUTTON: {
            if (cmd.length < 1) {
                ESP_LOGW(TAG, "MOUSE_BUTTON: short payload (%u)", cmd.length);
                break;
            }
            hid_send_mouse_button(cmd.payload[0]);
            break;
        }

        case CMD_MOUSE_SCROLL: {
            if (cmd.length < 1) {
                ESP_LOGW(TAG, "MOUSE_SCROLL: short payload (%u)", cmd.length);
                break;
            }
            hid_send_mouse_scroll((int8_t)cmd.payload[0]);
            break;
        }

        case CMD_RESET:
            /* Release all keys and mouse buttons */
            hid_send_key_up();
            hid_send_mouse_button(0);
            ESP_LOGI(TAG, "RESET: all keys and buttons released");
            break;

        default:
            ESP_LOGW(TAG, "Unknown command type 0x%02x", cmd.type);
            break;
        }
    }
}

/* -----------------------------------------------------------------
 * TinyUSB HID callbacks (required by the stack)
 * ----------------------------------------------------------------- */

/**
 * Called when the host requests a GET_REPORT control transfer.
 * Return 0 to stall the request (we only do interrupt-endpoint reports).
 */
uint16_t tud_hid_get_report_cb(uint8_t itf, uint8_t report_id,
                                hid_report_type_t report_type,
                                uint8_t *buffer, uint16_t reqlen)
{
    (void)itf;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)reqlen;
    return 0;
}

/**
 * Called when the host sends a SET_REPORT (e.g. keyboard LED state).
 */
void tud_hid_set_report_cb(uint8_t itf, uint8_t report_id,
                            hid_report_type_t report_type,
                            const uint8_t *buffer, uint16_t bufsize)
{
    (void)report_type;

    if (itf == ITF_NUM_HID_KBD &&
        report_id == REPORT_ID_KEYBOARD &&
        bufsize >= 1) {
        uint8_t leds = buffer[0];
        ESP_LOGI(TAG, "Keyboard LEDs: NumLock=%d CapsLock=%d ScrollLock=%d",
                 (leds >> 0) & 1,
                 (leds >> 1) & 1,
                 (leds >> 2) & 1);
    }
}

/* -----------------------------------------------------------------
 * app_main
 * ----------------------------------------------------------------- */
void app_main(void)
{
    ESP_LOGI(TAG, "KVM HID Bridge starting");

    /* --- UART1 initialisation (protocol link to Milk-V Duo S) ---------- */
    uart_config_t uart_cfg = {
        .baud_rate  = UART_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM,
                                 UART_TX_GPIO, UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM,
                                        UART_BUF_SIZE, 0,
                                        0, NULL, 0));

    ESP_LOGI(TAG, "UART1 init: %d baud, TX=GPIO%d RX=GPIO%d",
             UART_BAUD_RATE, UART_TX_GPIO, UART_RX_GPIO);

    /* --- TinyUSB initialisation ---------------------------------------- */
    const tinyusb_config_t tusb_cfg = {
        .device_descriptor        = NULL, /* use tud_descriptor_device_cb    */
        .string_descriptor        = NULL, /* use tud_descriptor_string_cb    */
        .string_descriptor_count  = 0,
        .external_phy             = false,
        .configuration_descriptor = NULL, /* use tud_descriptor_configuration_cb */
    };

    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));
    ESP_LOGI(TAG, "TinyUSB installed");

    /* --- Command queue -------------------------------------------------- */
    s_cmd_queue = xQueueCreate(CMD_QUEUE_DEPTH, sizeof(protocol_cmd_t));
    if (s_cmd_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create command queue");
        return;
    }

    /* --- Launch tasks --------------------------------------------------- */
    xTaskCreate(uart_rx_task,    "uart_rx",  UART_TASK_STACK, NULL,
                configMAX_PRIORITIES - 2, NULL);
    xTaskCreate(hid_dispatch_task, "hid_dispatch", HID_TASK_STACK, NULL,
                configMAX_PRIORITIES - 3, NULL);

    ESP_LOGI(TAG, "Tasks started");
}
