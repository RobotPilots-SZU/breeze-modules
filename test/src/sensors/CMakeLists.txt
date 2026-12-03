add_library(sensors_test OBJECT
	./test.cpp
)

target_include_directories(sensors_test
	PRIVATE
		"${CMAKE_CURRENT_LIST_DIR}/../../../modules/sensors/src"
)

target_link_libraries(sensors_test
	PRIVATE
		ramenx
		breeze::module::models
		breeze::module::sensors
)

target_link_libraries(app PRIVATE
    sensors_test
)
