# Kconfig 中启用麦轮或全向轮底盘实现后，才把对应的模拟测试加入测试应用。
if(CONFIG_BREEZE_MODULE_CHASSIS_MECANUM OR CONFIG_BREEZE_MODULE_CHASSIS_OMNI)
    # 使用 OBJECT 目标，让测试注册代码随目标文件一起进入最终可执行程序。
    if(CONFIG_BREEZE_MODULE_CHASSIS_MECANUM)
        add_library(chassis_test OBJECT mecanum.cpp)
    else()
        add_library(chassis_test OBJECT omni.cpp)
    endif()

    # 被测底盘库提供公开头文件，以及接口依赖的 models 和 RAMEN 类型。
    target_link_libraries(chassis_test
        PRIVATE
            breeze_module_chassis
    )

    # app 是 Zephyr 测试应用，把本目录的测试目标接到这个应用中。
    target_link_libraries(app PRIVATE chassis_test)
endif()
