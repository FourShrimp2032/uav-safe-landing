cmake_minimum_required(VERSION 3.16)
project(safe_landing)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs video calib3d features2d)

add_library(safe_landing_algorithms
    src/geometry.cpp
    src/feel.cpp
    src/look.cpp
    src/motion.cpp
    src/link_failsafe.cpp
    src/look_bare.cpp
    src/ultrasonic.cpp
)
target_include_directories(safe_landing_algorithms PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(safe_landing_algorithms ${OpenCV_LIBRARIES})

add_executable(landing_node src/landing_node.cpp)
target_link_libraries(landing_node safe_landing_algorithms ${OpenCV_LIBRARIES})
ament_target_dependencies(landing_node
    rclcpp std_msgs geometry_msgs sensor_msgs mavros_msgs cv_bridge
)

# Driver for the UART ultrasonic rangefinder on the Pi (/dev/ttyUSB0).
add_executable(ultrasonic_node src/ultrasonic_node.cpp)
target_link_libraries(ultrasonic_node safe_landing_algorithms)
ament_target_dependencies(ultrasonic_node rclcpp sensor_msgs)

add_executable(fc_failsafe_node src/fc_failsafe_node.cpp)
target_link_libraries(fc_failsafe_node safe_landing_algorithms)
ament_target_dependencies(fc_failsafe_node rclcpp std_msgs mavros_msgs)

install(TARGETS landing_node ultrasonic_node fc_failsafe_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS safe_landing_algorithms DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    enable_testing()
    add_executable(test_algorithms test/test_algorithms.cpp)
    target_link_libraries(test_algorithms safe_landing_algorithms ${OpenCV_LIBRARIES})
    add_test(NAME algorithms COMMAND test_algorithms)

    add_executable(test_link_failsafe test/test_link_failsafe.cpp)
    target_link_libraries(test_link_failsafe safe_landing_algorithms)
    add_test(NAME link_failsafe COMMAND test_link_failsafe)

    add_executable(test_look_bare test/test_look_bare.cpp)
    target_link_libraries(test_look_bare safe_landing_algorithms ${OpenCV_LIBRARIES})
    target_compile_definitions(test_look_bare PRIVATE
        SAFE_LANDING_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    add_test(NAME look_bare COMMAND test_look_bare)

    add_executable(test_ultrasonic test/test_ultrasonic.cpp)
    target_link_libraries(test_ultrasonic safe_landing_algorithms)
    add_test(NAME ultrasonic COMMAND test_ultrasonic)
endif()

ament_package()
