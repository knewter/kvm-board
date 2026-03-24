idf_component_register(
    SRCS "usb_descriptors.c"
    INCLUDE_DIRS "include"
    REQUIRES espressif__tinyusb espressif__esp_tinyusb
)
