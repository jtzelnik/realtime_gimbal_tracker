cmake_minimum_required(VERSION 3.18)
project(pan_tilt_perception LANGUAGES CXX)

# Compiler configuration
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

# Perception dependencies
find_package(OpenCV REQUIRED)
find_package(CUDAToolkit REQUIRED)
find_package(depthai_v3 CONFIG REQUIRED)
find_package(Threads REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(urdf REQUIRED)

# Locate TensorRT headers
find_path(TRT_INCLUDE NvInfer.h
    HINTS
        /usr/include/aarch64-linux-gnu
        /usr/include
    REQUIRED
)

# Locate TensorRT library
find_library(TRT_LIB nvinfer
    HINTS
        /usr/lib/aarch64-linux-gnu
    REQUIRED
)

# Create executable from translation units
add_executable(perception_node
    src/main.cpp
    src/inference.cpp
    src/camera.cpp
    src/preprocessing.cpp
    src/postprocessing.cpp
    src/spatial.cpp
)

# Compiler options
target_compile_options(perception_node PRIVATE
    -Wno-psabi
)

# Which detector the perception node decodes (see src/postprocessing.cpp).
#   ON (default) = YOLO26, OFF = YOLOv5. Switch with:  --cmake-args -DUSE_YOLO26=OFF
option(USE_YOLO26 "Decode YOLO26 output instead of YOLOv5" ON)
if(USE_YOLO26)
    target_compile_definitions(perception_node PRIVATE PERCEPTION_YOLO26)
endif()

# Header search directories
target_include_directories(perception_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${TRT_INCLUDE}
    ${OpenCV_INCLUDE_DIRS}
)

# Link dependencies
target_link_libraries(perception_node PRIVATE
    rclcpp::rclcpp
    depthai_v3::core
    CUDA::cudart
    Threads::Threads
    ${TRT_LIB}
    ${OpenCV_LIBS}
    ${CMAKE_DL_LIBS}
    ${vision_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    cv_bridge::cv_bridge
    Eigen3::Eigen
    tf2::tf2
    tf2_ros::tf2_ros
    ${geometry_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
)

# Support separate DepthAI OpenCV target, if present
if(TARGET depthai_v3::opencv)
    target_link_libraries(perception_node PRIVATE
        depthai_v3::opencv
    )
endif()

# Install executable into ROS workspace
install(TARGETS perception_node
    DESTINATION lib/${PROJECT_NAME}
)

add_executable(tracker_node src/tracker_node.cpp)
target_link_libraries(tracker_node PRIVATE
    rclcpp::rclcpp
    Eigen3::Eigen
    ${vision_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
)
install(TARGETS tracker_node DESTINATION lib/${PROJECT_NAME})

add_executable(aim_node src/aim_node.cpp)
target_link_libraries(aim_node PRIVATE
    rclcpp::rclcpp 
    Eigen3::Eigen 
    tf2::tf2 
    tf2_ros::tf2_ros 
    urdf::urdf 
    ${geometry_msgs_TARGETS} 
    ${sensor_msgs_TARGETS} 
    ${std_msgs_TARGETS}
)
install(TARGETS aim_node DESTINATION lib/${PROJECT_NAME})

# Register ROS package
ament_package()