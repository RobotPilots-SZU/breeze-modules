# Copyright (c) 2026 RobotPilots-SZU
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories("${CMAKE_CURRENT_LIST_DIR}/inc")

zephyr_library_named(breeze_module_tuning)

zephyr_library_sources(src/service.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_TUNING_VOFA src/vofa.cpp)
if(CONFIG_BREEZE_MODULE_TUNING_RTT OR CONFIG_BREEZE_MODULE_TUNING_PROTO)
	zephyr_library_sources(src/rtt.cpp)
endif()
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_TUNING_PROTO src/frame.cpp src/proto_service.cpp)
zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_TUNING_SHELL src/shell.cpp)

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

if(CONFIG_BREEZE_MODULE_TUNING_PROTO)
	target_link_libraries(breeze_module_tuning PRIVATE robotpilots::algorithm rp_proto)
endif()

zephyr_interface_library_named(breeze_module_tuning_internal)
target_include_directories(breeze_module_tuning_internal
	INTERFACE
		"${CMAKE_CURRENT_LIST_DIR}/src"
)

add_library(breeze::module::tuning ALIAS breeze_module_tuning)
