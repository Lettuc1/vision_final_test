cmake_minimum_required(VERSION 3.0.2)
project(ft_detector)

# OpenCV 4 / ROS Noetic.

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  dynamic_reconfigure
  geometry_msgs
  image_transport
  roscpp
  roslib
  sensor_msgs
  tf2
  tf2_ros
  ft_detection
)
find_package(OpenCV REQUIRED)

# ONNX Runtime C API.  Set -DONNXRUNTIME_LIB=/path/to/libonnxruntime.so
# if it is not in a standard library directory.
set(ONNXRUNTIME_LIB "" CACHE FILEPATH "libonnxruntime.so path")
if(ONNXRUNTIME_LIB AND NOT EXISTS "${ONNXRUNTIME_LIB}")
  message(WARNING
    "ONNXRUNTIME_LIB='${ONNXRUNTIME_LIB}' does not exist; ignoring it. "
    "Set ONNXRUNTIME_LIB to the real libonnxruntime.so path.")
  set(ONNXRUNTIME_LIB "" CACHE FILEPATH "libonnxruntime.so path" FORCE)
endif()
if(NOT ONNXRUNTIME_LIB)
  find_library(ONNXRUNTIME_LIB onnxruntime
    PATHS /usr/lib /usr/local/lib /usr/lib/x86_64-linux-gnu
    PATH_SUFFIXES lib lib64)
endif()
if(NOT ONNXRUNTIME_LIB OR NOT EXISTS "${ONNXRUNTIME_LIB}")
  message(WARNING
    "libonnxruntime not found: nn_image_receiver will not be built. "
    "Use -DONNXRUNTIME_LIB=/path/to/libonnxruntime.so for NN mode.")
endif()

# Generated from cfg/ArmorReconfigure.cfg.
generate_dynamic_reconfigure_options(
  cfg/ArmorReconfigure.cfg
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    cv_bridge
    dynamic_reconfigure
    geometry_msgs
    image_transport
    roscpp
    roslib
    sensor_msgs
    tf2
    tf2_ros
    ft_detection
)

include_directories(
  include
  src
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(image_receiver src/image_receiver.cpp)
set_target_properties(image_receiver PROPERTIES CXX_STANDARD 14 CXX_STANDARD_REQUIRED ON)

# The node includes the generated ArmorReconfigureConfig.h and the
# ft_detection/DetectionFrame.h message header.
add_dependencies(image_receiver
  ${PROJECT_NAME}_gencfg
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(image_receiver
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)

if(ONNXRUNTIME_LIB AND EXISTS "${ONNXRUNTIME_LIB}")
  add_executable(nn_image_receiver
    src/nn_image_receiver.cpp
    src/nn_armor_detector.cpp)
  set_target_properties(nn_image_receiver PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON)
  add_dependencies(nn_image_receiver
    ${catkin_EXPORTED_TARGETS})
  target_link_libraries(nn_image_receiver
    ${catkin_LIBRARIES}
    ${OpenCV_LIBS}
    ${ONNXRUNTIME_LIB}
  )
endif()
