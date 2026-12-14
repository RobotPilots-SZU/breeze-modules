# Copyright (c) 2026 RobotPilots-SZU
# SPDX-License-Identifier: Apache-2.0

zephyr_library_named(breeze_module_gimbal)
zephyr_library_sources(src/yaw1_pitch1_pid.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_GIMBAL_DEBUG src/debug/debug.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_GIMBAL_SHELL src/debug/shell.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_GIMBAL_VOFA src/debug/vofa.cpp)
target_include_directories(breeze_module_gimbal
    PUBLIC
        "inc"
	PRIVATE
		"src"
)

target_link_libraries(breeze_module_gimbal
    PRIVATE
		ramenx
		breeze::module::models
		robotpilots::algorithm
)

add_library(breeze::module::gimbal ALIAS breeze_module_gimbal)
