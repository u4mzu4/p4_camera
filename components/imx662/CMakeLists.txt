idf_component_register(SRCS "imx662.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_cam_sensor
                       PRIV_REQUIRES esp_sccb_intf esp_driver_gpio)

# The driver is only found through its entry in the sensor detection table, so keep the linker from dropping it.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u imx662_detect")
