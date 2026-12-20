zephyr_library_named(breeze_shooter)

zephyr_library_sources(
    src/module.cpp
    src/shooter.cpp
    src/feed.cpp
    src/fric.cpp
)

zephyr_library_sources_ifdef(CONFIG_BREEZE_MODULE_SHOOTER_SPEED_ADAPTER src/speed_adapter.cpp)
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
