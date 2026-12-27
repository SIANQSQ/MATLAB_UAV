cmake_minimum_required(VERSION 3.1)
project(agv_offboard_square)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs nav_msgs mavros_msgs)
catkin_package(CATKIN_DEPENDS roscpp geometry_msgs nav_msgs mavros_msgs)

add_executable(offboard_square_node src/offboard_square_node.cpp)
target_include_directories(offboard_square_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(offboard_square_node ${catkin_LIBRARIES})
if(catkin_EXPORTED_TARGETS)
  add_dependencies(offboard_square_node ${catkin_EXPORTED_TARGETS})
endif()

install(TARGETS offboard_square_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
