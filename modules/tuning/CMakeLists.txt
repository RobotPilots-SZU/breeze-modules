# Copyright (c) 2026 RobotPilots-SZU
# SPDX-License-Identifier: Apache-2.0

zephyr_library_named(breeze_module_tuning)

zephyr_library_sources(src/service.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_TUNING_VOFA src/vofa.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_TUNING_RTT src/rtt.cpp)

target_include_directories(breeze_module_tuning
	PUBLIC
		"${CMAKE_CURRENT_LIST_DIR}/inc"
	PRIVATE
		"${CMAKE_CURRENT_LIST_DIR}/src"
)

target_link_libraries(breeze_module_tuning
	PUBLIC
		breeze::module::models
)

add_library(breeze::module::tuning ALIAS breeze_module_tuning)
