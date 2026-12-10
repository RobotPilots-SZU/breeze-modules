add_library(serial_test OBJECT
	./test.cpp
	./fake_uart.c
)

target_link_libraries(serial_test PRIVATE breeze::module::serial)
if(CONFIG_BREEZE_MODULE_REFEREE)
	target_link_libraries(serial_test PRIVATE breeze_module_referee breeze::module::models robotpilots::algorithm)
endif()
target_link_libraries(app PRIVATE serial_test)
