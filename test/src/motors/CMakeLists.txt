add_library(motors_test OBJECT
	./test.cpp
	./control.cpp
)
target_link_libraries(motors_test
	PRIVATE
		breeze_module_models
		breeze_module_motors
)

target_link_libraries(app PRIVATE motors_test)
