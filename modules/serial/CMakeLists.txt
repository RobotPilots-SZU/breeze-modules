# Copyright (c) 2026 RobotPilots-SZU
# SPDX-License-Identifier: Apache-2.0

# Keep each direction's SYS_INIT and stack only when its implementation is referenced.
add_library(breeze_module_serial STATIC src/callbacks.cpp src/receiver.cpp src/transmitter.cpp)
add_dependencies(breeze_module_serial zephyr_generated_headers)
target_include_directories(breeze_module_serial PUBLIC inc)
target_link_libraries(breeze_module_serial PUBLIC ramenx PRIVATE zephyr_interface)
if(NOT CONFIG_KERNEL_WHOLE_ARCHIVE)
    target_link_libraries(breeze_module_serial PRIVATE kernel)
endif()

add_library(breeze::module::serial ALIAS breeze_module_serial)
