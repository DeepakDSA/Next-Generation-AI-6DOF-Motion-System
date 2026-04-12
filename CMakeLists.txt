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

add_executable(charuco_mirror_virtual_stereo apps/charuco_mirror_virtual_stereo.cpp ${SOURCES})
target_link_libraries(charuco_mirror_virtual_stereo ${OpenCV_LIBS})

add_executable(mirror_stereo_triangulation apps/mirror_stereo_triangulation.cpp ${SOURCES})
target_link_libraries(mirror_stereo_triangulation ${OpenCV_LIBS})

add_executable(dgx_client
	apps/dgx_client.cpp
	src/network/DataSerializer.cpp
	src/network/NetworkClient.cpp)
target_link_libraries(dgx_client ${OpenCV_LIBS})

add_executable(dgx_server
	apps/dgx_server.cpp
	src/aruco/PoseEstimator.cpp
	src/network/DataSerializer.cpp
	src/network/NetworkServer.cpp
	src/processing/DataProcessor.cpp
	src/processing/PoseRefiner.cpp)
target_link_libraries(dgx_server ${OpenCV_LIBS})