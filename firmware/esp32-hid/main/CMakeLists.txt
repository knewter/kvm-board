idf_component_register(
    SRCS
        "main.c"
        "protocol.c"
        "usb_descriptors.c"
        "hid.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_tinyusb
)
