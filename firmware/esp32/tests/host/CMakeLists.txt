cmake_minimum_required(VERSION 3.22)
project(robot_host_tests C)

set(FIRMWARE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(mission_test
    mission_test.c
    "${FIRMWARE_ROOT}/components/application/operate/operate.c"
    "${FIRMWARE_ROOT}/components/application/line_tracking/line_tracking.c"
    "${FIRMWARE_ROOT}/components/application/sampling_manager/sampling_manager.c"
    "${FIRMWARE_ROOT}/components/application/telemetry/telemetry.c"
    "${FIRMWARE_ROOT}/components/application/controller/controller.c"
    "${FIRMWARE_ROOT}/components/application/controller/velocity_ramp.c"
    "${FIRMWARE_ROOT}/components/application/output/output.c"
)
target_compile_features(mission_test PRIVATE c_std_11)
target_compile_options(mission_test PRIVATE -Wall -Wextra -Werror)
target_include_directories(mission_test PRIVATE
    stubs
    "${FIRMWARE_ROOT}/components/application"
    "${FIRMWARE_ROOT}/components/application/operate"
    "${FIRMWARE_ROOT}/components/application/line_tracking"
    "${FIRMWARE_ROOT}/components/application/sampling_manager"
    "${FIRMWARE_ROOT}/components/application/telemetry"
    "${FIRMWARE_ROOT}/components/application/controller"
    "${FIRMWARE_ROOT}/components/application/output"
    "${FIRMWARE_ROOT}/components/driver/camera_interface"
    "${FIRMWARE_ROOT}/components/driver/slaveunit_interface"
    "${FIRMWARE_ROOT}/components/driver/wsensor_interface"
    "${FIRMWARE_ROOT}/components/driver/wifi/wifi_interface"
)
target_link_libraries(mission_test PRIVATE m)
enable_testing()
add_test(NAME mission_integration COMMAND mission_test)

add_executable(stm32_link_test
    stm32_link_test.c
    "${FIRMWARE_ROOT}/components/application/output/output.c"
    "${FIRMWARE_ROOT}/components/driver/slaveunit_interface/slaveunit_interface.c"
)
target_compile_features(stm32_link_test PRIVATE c_std_11)
target_compile_options(stm32_link_test PRIVATE -Wall -Wextra -Werror)
target_include_directories(stm32_link_test PRIVATE
    stubs
    "${FIRMWARE_ROOT}/components/application/output"
    "${FIRMWARE_ROOT}/components/driver/slaveunit_interface"
    "${FIRMWARE_ROOT}/components/driver/spi_interface"
)
add_test(NAME stm32_link COMMAND stm32_link_test)

add_executable(camera_lamp_test
    camera_lamp_test.c
    "${FIRMWARE_ROOT}/components/driver/camera_interface/camera_interface.c"
)
target_compile_features(camera_lamp_test PRIVATE c_std_11)
target_compile_options(camera_lamp_test PRIVATE -Wall -Wextra -Werror)
target_include_directories(camera_lamp_test PRIVATE
    stubs
    "${FIRMWARE_ROOT}/components/driver/camera_interface"
    "${FIRMWARE_ROOT}/components/driver/uart_interface"
)
add_test(NAME camera_lamp COMMAND camera_lamp_test)

add_executable(velocity_ramp_test
    velocity_ramp_test.c
    "${FIRMWARE_ROOT}/components/application/controller/velocity_ramp.c"
)
target_compile_features(velocity_ramp_test PRIVATE c_std_11)
target_compile_options(velocity_ramp_test PRIVATE -Wall -Wextra -Werror)
target_include_directories(velocity_ramp_test PRIVATE
    stubs
    "${FIRMWARE_ROOT}/components/application/controller"
)
target_link_libraries(velocity_ramp_test PRIVATE m)
add_test(NAME velocity_ramp COMMAND velocity_ramp_test)

add_executable(scheduler_test
    scheduler_test.c
    "${FIRMWARE_ROOT}/components/application/scheduler/scheduler.c"
)

target_compile_features(scheduler_test PRIVATE c_std_11)
target_compile_options(scheduler_test PRIVATE -Wall -Wextra -Werror)
target_include_directories(scheduler_test PRIVATE
    stubs
    "${FIRMWARE_ROOT}/components/application/scheduler"
    "${FIRMWARE_ROOT}/components/application/sampling_manager"
    "${FIRMWARE_ROOT}/components/application/line_tracking"
    "${FIRMWARE_ROOT}/components/application/operate"
    "${FIRMWARE_ROOT}/components/application/output"
    "${FIRMWARE_ROOT}/components/driver/camera_interface"
    "${FIRMWARE_ROOT}/components/driver/slaveunit_interface"
)

foreach(scenario normal sampling_overrun exact_boundary one_tick_overrun
                 repeated_overrun operate_overrun output_overrun
                 tick_wrap overrun_tick_wrap late_wake)
    add_test(NAME scheduler_${scenario} COMMAND scheduler_test ${scenario})
endforeach()
