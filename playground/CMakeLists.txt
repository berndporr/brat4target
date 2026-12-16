cmake_minimum_required(VERSION 3.18 FATAL_ERROR)
project(lidar_avoidance_td0)

set (CMAKE_EXPORT_COMPILE_COMMANDS 1)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Torch REQUIRED)
find_package(OpenCV REQUIRED)

message(STATUS "Libtorch version: ${Torch_VERSION}")
message(STATUS "Libtorch include path: ${TORCH_INCLUDE_DIRS}")

add_compile_options(-Wall -pedantic)

include_directories(${CMAKE_SOURCE_DIR})
include_directories(${TORCH_INCLUDE_DIRS})

include(GNUInstallDirs)

add_executable(train_avoidance main3.cpp)
target_link_libraries(train_avoidance "${TORCH_LIBRARIES}")

