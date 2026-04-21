idf_component_register(
    SRCS "main.cpp"
         "sys/i2c_bus.cpp"
         "sensors/imu.cpp"
         "sensors/gnss.cpp"
    INCLUDE_DIRS "."
    REQUIRES espressif__arduino-esp32 sparkfun_icm20948 sparkfun_ublox_gnss_v3
)
