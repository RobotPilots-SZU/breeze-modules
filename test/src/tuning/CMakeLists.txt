add_library(tuning_test OBJECT
	./test.cpp
)
target_link_libraries(tuning_test
	PRIVATE
		breeze::module::models
		breeze::module::tuning
		breeze_module_tuning_internal
)

target_link_libraries(app PRIVATE tuning_test)
