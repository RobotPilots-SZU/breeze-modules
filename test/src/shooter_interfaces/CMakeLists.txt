target_include_directories(app PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../../../modules/shooter/src")
target_link_libraries(app PRIVATE breeze_shooter robotpilots::algorithm)
target_sources(app PRIVATE speed_adapter.cpp feed.cpp)

if(CONFIG_BREEZE_MODULE_SHOOTER_HEAT_LIMITER)
    target_sources(app PRIVATE heat_limiter.cpp)
endif()
