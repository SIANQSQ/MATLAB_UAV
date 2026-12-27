cmake_minimum_required(VERSION 3.0.2)
project(ctrl_trans_msgs)


find_package(catkin REQUIRED COMPONENTS
  std_msgs
  message_generation
)

add_message_files(
        DIRECTORY msg
        FILES
        ctrl_mode.msg
)

generate_messages(
        DEPENDENCIES
        std_msgs
)

catkin_package(

)


include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)
