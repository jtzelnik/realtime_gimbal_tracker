cmake_minimum_required(VERSION 3.25)
project(yolo_trt LANGUAGES CXX)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_CXX_STANDARD 20)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)        # optimized build
endif()

find_package(OpenCV REQUIRED)          # OpenCV ships a CMake config
find_package(CUDAToolkit REQUIRED)     # gives target CUDA::cudart
find_package(depthai_v3 CONFIG REQUIRED)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# TensorRT: find the header and the library by hand (JetPack puts them here).
find_path(TRT_INCLUDE NvInfer.h HINTS /usr/include/aarch64-linux-gnu /usr/include)
find_library(TRT_LIB nvinfer HINTS /usr/lib/aarch64-linux-gnu)

add_executable(yolo_trt
  src/main.cpp
  src/inference.cpp
  src/camera.cpp
  src/preprocessing.cpp
  src/postprocessing.cpp)

target_compile_definitions(yolo_trt PRIVATE
    DEPTHAI_HAVE_OPENCV_SUPPORT
)

target_include_directories(yolo_trt PRIVATE 
  ${TRT_INCLUDE} ${OpenCV_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)


target_link_libraries(yolo_trt PRIVATE
      ${TRT_LIB}
      CUDA::cudart
      ${OpenCV_LIBS}
      CUDA::nvtx3
      depthai_v3::core
)
