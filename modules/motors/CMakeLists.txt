# Copyright (c) 2026 RobotPilots-SZU
# SPDX-License-Identifier: Apache-2.0

zephyr_library_named(breeze_module_motors)
zephyr_library_sources(src/module.cpp src/motor_core.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_MOTORS_DEBUG
    src/debug/debug.cpp
    src/debug/shell.cpp
)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_MOTORS_VOFA src/debug/vofa.cpp)

target_include_directories(breeze_module_motors
    PUBLIC
        "inc"
	PRIVATE
		"src"
)
target_link_libraries(breeze_module_motors
    PRIVATE
        robotpilots::algorithm
	PUBLIC
		ramenx
		breeze::module::models
)

add_library(breeze::module::motors ALIAS breeze_module_motors)
