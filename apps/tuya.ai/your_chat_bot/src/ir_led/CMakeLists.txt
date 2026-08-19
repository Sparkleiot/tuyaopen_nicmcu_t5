##
# @file CMakeLists.txt
# @brief IR LED strip NEC TX/RX module
#/
if (CONFIG_ENABLE_APP_IR_LED STREQUAL "y")

set(APP_MODULE_PATH ${CMAKE_CURRENT_LIST_DIR})

file(GLOB_RECURSE APP_MODULE_SRCS "${APP_MODULE_PATH}/*.c")

target_sources(${EXAMPLE_LIB}
    PRIVATE
        ${APP_MODULE_SRCS}
    )

endif()
