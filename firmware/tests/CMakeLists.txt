cmake_minimum_required(VERSION 3.16)

project(stackchan_firmware_tests LANGUAGES CXX)

enable_testing()

add_executable(motion_math_test
    motion_math_test.cpp
    ../main/stackchan/motion/motion_math.cpp
)

target_include_directories(motion_math_test PRIVATE
    ../main
)

target_compile_features(motion_math_test PRIVATE cxx_std_17)

add_test(NAME motion_math_test COMMAND $<TARGET_FILE:motion_math_test>)

add_executable(reply_audio_metrics_test reply_audio_metrics_test.cpp)
target_include_directories(reply_audio_metrics_test PRIVATE ../main)
target_compile_features(reply_audio_metrics_test PRIVATE cxx_std_17)
add_test(NAME reply_audio_metrics_test COMMAND $<TARGET_FILE:reply_audio_metrics_test>)

# The servo tests run the servo code of the firmware on the spring library it is built with
set(COMPONENTS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../components)
if(NOT EXISTS ${COMPONENTS_DIR}/smooth_ui_toolkit OR NOT EXISTS ${COMPONENTS_DIR}/mooncake_log)
    message(FATAL_ERROR "The components are missing. Run python3 ./fetch_repos.py in the firmware folder first.")
endif()

file(GLOB_RECURSE SERVO_TEST_COMPONENT_SOURCES
    ${COMPONENTS_DIR}/smooth_ui_toolkit/src/core/*.cpp
    ${COMPONENTS_DIR}/mooncake_log/src/*.cc
    ${COMPONENTS_DIR}/mooncake_log/src/*.cpp
)
add_executable(servo_motion_test
    servo_motion_test.cpp
    ../main/stackchan/motion/pitch_limit.cpp
    ../main/stackchan/motion/servo.cpp
    ${SERVO_TEST_COMPONENT_SOURCES}
)
target_include_directories(servo_motion_test PRIVATE ../main)
target_include_directories(servo_motion_test SYSTEM PRIVATE
    ${COMPONENTS_DIR}/smooth_ui_toolkit/src
    ${COMPONENTS_DIR}/mooncake_log/src
)
target_compile_features(servo_motion_test PRIVATE cxx_std_17)

foreach(TEST_NAME
    servo_yaw_motion_unchanged
    servo_pitch_limit_low
    servo_pitch_limit_high
    servo_pitch_limit_overshoot
    servo_pitch_limit_invalid_input
    servo_pitch_limit_invalid_input_stall
    servo_pitch_limit_invalid_input_recovery
    servo_pitch_limit_after_stall
)
    add_test(NAME ${TEST_NAME} COMMAND $<TARGET_FILE:servo_motion_test> ${TEST_NAME})
endforeach()
