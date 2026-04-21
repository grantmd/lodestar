idf_component_register(
    SRCS "main.cpp"
         "sys/i2c_bus.cpp"
    INCLUDE_DIRS "."
    REQUIRES espressif__arduino-esp32
)
