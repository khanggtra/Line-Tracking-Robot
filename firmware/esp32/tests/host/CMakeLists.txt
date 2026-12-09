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
