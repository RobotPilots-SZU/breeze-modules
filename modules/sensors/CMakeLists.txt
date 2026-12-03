zephyr_library_named(breeze_module_sensors)

file(GLOB SOURCES CONFIGURE_DEPENDS
	"${CMAKE_CURRENT_LIST_DIR}/src/*.cpp"
)

target_sources(breeze_module_sensors
	PRIVATE
		${SOURCES}
)

target_include_directories(breeze_module_sensors
	PUBLIC
		"${CMAKE_CURRENT_LIST_DIR}/inc"
)

target_link_libraries(breeze_module_sensors
	PUBLIC
		ramenx
		breeze::module::models
)

add_library(breeze::module::sensors ALIAS breeze_module_sensors)
