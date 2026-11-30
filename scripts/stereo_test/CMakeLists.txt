cmake_minimum_required(VERSION 3.20)
project(stereo_test CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(depthai CONFIG REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(stereo_test main.cpp)
target_link_libraries(stereo_test PRIVATE depthai::core ${OpenCV_LIBS})