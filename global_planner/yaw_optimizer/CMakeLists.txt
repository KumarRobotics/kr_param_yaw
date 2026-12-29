cmake_minimum_required(VERSION 3.10)
project(yaw_optimizer)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")


find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  kr_traj_msgs
)

find_package(Eigen3 REQUIRED)
find_package(ompl REQUIRED)

# Upstream GCOPTER does not export its headers through catkin.
set(GCOPTER_INCLUDE_DIR ../../third_party/GCOPTER/gcopter/include)

include_directories(
    SYSTEM
    include
    ${GCOPTER_INCLUDE_DIR}
    ${OMPL_INCLUDE_DIRS}
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

catkin_package(
  INCLUDE_DIRS include ${GCOPTER_INCLUDE_DIR}
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs visualization_msgs kr_traj_msgs
  DEPENDS EIGEN3 OMPL
)


add_executable(global_planning 
  src/global_planning.cpp)

target_link_libraries(global_planning
  ${OMPL_LIBRARIES}
  ${catkin_LIBRARIES}
)
add_dependencies(global_planning ${catkin_EXPORTED_TARGETS})
