cmake_minimum_required(VERSION 3.20)

if(NOT BOARD)
    set(BOARD damiao_mc02)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(breeze-module-motor-sample)

target_sources(app
	PRIVATE
		./main.cpp
)

target_link_libraries(app
	PRIVATE
		ramenx
		breeze::module::models
		breeze::module::motors
)
