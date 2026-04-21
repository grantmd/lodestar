idf_component_register(
    SRCS "main.cpp"
         "sys/i2c_bus.cpp"
         "sys/flight_log.cpp"
         "sensors/battery.cpp"
         "sensors/imu.cpp"
         "sensors/gnss.cpp"
         "fusion/attitude.cpp"
    INCLUDE_DIRS "."
    REQUIRES espressif__arduino-esp32
             esp_driver_usb_serial_jtag
             sparkfun_icm20948
             sparkfun_ublox_gnss_v3
)
