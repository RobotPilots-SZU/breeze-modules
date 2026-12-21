# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(serial_usb)

target_sources(app PRIVATE main.cpp)
target_link_libraries(app PRIVATE breeze::module::serial)
