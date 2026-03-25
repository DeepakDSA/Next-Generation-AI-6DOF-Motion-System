cmake_minimum_required(VERSION 3.10)
project(6DOF_Motion_System)

set(CMAKE_CXX_STANDARD 17)

find_package(OpenCV REQUIRED)

include_directories(include)

file(GLOB_RECURSE SOURCES src/*.cpp)

add_executable(local_test apps/local_test.cpp ${SOURCES})
target_link_libraries(local_test ${OpenCV_LIBS})
add_executable(simple_aruco_calibrate apps/simple_aruco_calibrate.cpp ${SOURCES})
target_link_libraries(simple_aruco_calibrate ${OpenCV_LIBS})