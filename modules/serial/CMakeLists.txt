# Copyright (c) 2026 RobotPilots-SZU
# SPDX-License-Identifier: Apache-2.0

zephyr_library_named(breeze_module_serial)

zephyr_library_sources(
	"src/executor.cpp"
	"src/module.cpp"
)

target_include_directories(breeze_module_serial
	PUBLIC
		"inc"
)

target_link_libraries(breeze_module_serial
	PUBLIC
		ramenx
)

add_library(breeze::module::serial ALIAS breeze_module_serial)
