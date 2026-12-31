find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_test(
    NAME pitch_control
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_pitch_control.py
)

add_test(
    NAME yaw_receiver
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_yaw_receiver.py
)

add_test(
    NAME eight_thruster_control
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_eight_thruster_control.py
)

add_test(
    NAME telemetry_interop
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_telemetry_interop.py
)

add_test(
    NAME companion_link
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_companion_link.py
)
