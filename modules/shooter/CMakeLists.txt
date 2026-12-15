zephyr_library_named(breeze_shooter)

zephyr_library_sources(
    src/module.cpp
    src/shooter.cpp
    src/feed.cpp
    src/fric.cpp
)

zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_SHOOTER_SHELL src/shell.cpp)

target_include_directories(breeze_shooter
    PUBLIC "inc"
    PRIVATE "src"
)
target_link_libraries(breeze_shooter PUBLIC
    ramenx
    breeze::module::models
    PRIVATE
    robotpilots::algorithm
)

if(CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER)
    add_library(breeze_shooter_speed_adapter INTERFACE)
    target_include_directories(breeze_shooter_speed_adapter INTERFACE "inc")
    target_link_libraries(breeze_shooter_speed_adapter INTERFACE
        ramenx
        breeze::module::models
    )
    add_library(breeze::module::shooter_speed_adapter ALIAS breeze_shooter_speed_adapter)
endif()
