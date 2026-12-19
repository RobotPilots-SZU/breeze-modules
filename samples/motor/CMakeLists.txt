cmake_minimum_required(VERSION 3.20)

if(NOT BOARD)
    set(BOARD damiao_mc02)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(breeze-module-motor-sample)

if(CONFIG_BREEZE_MODULE_MOTORS_TUNING)
	target_sources(app PRIVATE debug.cpp)
else()
	target_sources(app PRIVATE main.cpp)
endif()

target_link_libraries(app
	PRIVATE
		ramenx
		breeze::module::models
		breeze::module::motors
)
