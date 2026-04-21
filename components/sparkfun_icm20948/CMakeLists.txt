file(GLOB_RECURSE LIB_SRCS
    "upstream/src/*.cpp"
    "upstream/src/*.c"
)

idf_component_register(
    SRCS ${LIB_SRCS}
    INCLUDE_DIRS "upstream/src"
    REQUIRES espressif__arduino-esp32
)
