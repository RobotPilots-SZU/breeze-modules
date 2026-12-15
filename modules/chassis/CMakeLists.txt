# Copyright (c) 2026 RobotPilots-SZU
# SPDX-License-Identifier: Apache-2.0

zephyr_library_named(breeze_module_chassis)

target_include_directories(breeze_module_chassis
    PUBLIC
        inc
    PRIVATE
        src/internal
)

target_link_libraries(breeze_module_chassis
    PUBLIC
        breeze::module::models
        ramenx
    PRIVATE
        robotpilots::algorithm
)

if(CONFIG_BREEZE_MODULE_CHASSIS_UNSELECTED)
    message(FATAL_ERROR
        "Chassis is enabled, but no chassis type was selected. "
        "Select a type in menuconfig or prj.conf."
    )
endif()

if(CONFIG_BREEZE_MODULE_CHASSIS_MECANUM)
    zephyr_library_sources(
        src/chassis_mecanum.cpp
    )
endif()

if(CONFIG_BREEZE_MODULE_CHASSIS_OMNI)
    zephyr_library_sources(
        src/chassis_omni.cpp
    )
endif()