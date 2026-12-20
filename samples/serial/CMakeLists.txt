cmake_minimum_required(VERSION 3.20)
list(APPEND EXTRA_CONF_FILE referee.conf)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(serial_loopback)

target_sources(app PRIVATE main.cpp raw.cpp referee.cpp)
target_link_libraries(app PRIVATE
    breeze::module::serial
    breeze_module_referee
    breeze::module::models
    robotpilots::algorithm
)

# Reuse the receiver's packed wire types in the simulator.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../modules/referee/src/protocol)
