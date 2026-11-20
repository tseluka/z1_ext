cmake_minimum_required(VERSION 3.0.2)
project(z1_ext_gazebo)

find_package(catkin REQUIRED COMPONENTS roscpp rosgraph_msgs unitree_legged_msgs)
find_package(gazebo REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)
find_package(Protobuf REQUIRED)

catkin_package()

# Teach panel: gzclient GUI plugin (Start / Stop recording), loaded by launch/include/z1_gui.launch
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS}")
include_directories(SYSTEM ${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS}
                    ${Qt5Core_INCLUDE_DIRS} ${Qt5Widgets_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

qt5_wrap_cpp(z1_teach_panel_MOC src/z1_teach_panel.hh)
add_library(z1_teach_panel SHARED src/z1_teach_panel.cc src/z1_sim_ctrl_console.cc
            ${z1_teach_panel_MOC})
add_dependencies(z1_teach_panel ${catkin_EXPORTED_TARGETS})
target_link_libraries(z1_teach_panel ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES}
                      ${PROTOBUF_LIBRARIES} Qt5::Core Qt5::Widgets util)
