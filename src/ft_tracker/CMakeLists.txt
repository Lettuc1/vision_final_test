cmake_minimum_required(VERSION 3.0.2)
project(ft_tracker)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  ft_detection
  geometry_msgs
  message_generation
  roscpp
  sensor_msgs
  std_msgs
  visualization_msgs
)
find_package(OpenCV REQUIRED)

add_message_files(FILES Track.msg Target.msg)
generate_messages(DEPENDENCIES geometry_msgs std_msgs)

catkin_package(
  CATKIN_DEPENDS
    cv_bridge
    ft_detection
    geometry_msgs
    message_runtime
    roscpp
    sensor_msgs
    std_msgs
    visualization_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(tracker_node src/tracker_node.cpp)
add_executable(target_node src/target_node.cpp)
add_executable(bad_case_recorder src/bad_case_recorder.cpp)
add_dependencies(tracker_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(tracker_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)

add_dependencies(target_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(target_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)

add_dependencies(bad_case_recorder
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(bad_case_recorder
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
