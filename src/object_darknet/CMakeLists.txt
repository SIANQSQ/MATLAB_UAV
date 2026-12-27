cmake_minimum_required(VERSION 3.0.2)
project(object_darknet)

add_compile_options(-std=c++11)

set(OpenCV_DIR "/home/cwkj/Documents/opencv-4.6.0/build")
#find_package(OpenCV REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  darknet_ros_msgs
  cv_bridge
  image_transport
  tf
  move_base_msgs
  actionlib
  message_generation
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS 
    roscpp 
    std_msgs 
    sensor_msgs
    geometry_msgs
    darknet_ros_msgs
    cv_bridge
    image_transport
    tf
    move_base_msgs
    actionlib
    message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME} 
  src/object_darknet.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
