cmake_minimum_required(VERSION 3.0.2)
project(object_tracker)
set(CMAKE_BUILD_TYPE Debug)
find_package(Eigen3 REQUIRED)
## System dependencies are found with CMake's conventions

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
IF(MESSAGE)
   message(STATUS "CMAKE_SOURCE_DIR: ${CMAKE_SOURCE_DIR}")
   message(STATUS "PROJECT_SOURCE_DIR: ${PROJECT_SOURCE_DIR}")
   message(STATUS "CMAKE_CURRENT_SOURCE_DIR: ${CMAKE_CURRENT_SOURCE_DIR}")
ENDIF(MESSAGE)
# =============================
# 1. 指定头文件目录
# =============================
include_directories(
  ${CMAKE_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
)
# =============================
# 2. 构建共享库 .so
# =============================
add_library(ObjectTrackLib SHARED
		src/Hungarian.cpp
		src/IDManager.cpp
		src/objecttracker.cpp
		src/tools.cpp
		src/ukf.cpp
        src/size_kf.cpp
)
# 设置 .so 输出目录
set_target_properties(ObjectTrackLib PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib
)
# =============================
# 3. 构建可执行程序 object_tracker_node
# =============================
add_executable(object_tracker_node src/main.cpp)

# =============================
# 4. 链接 .so 给 object_tracker_node
# =============================
target_link_libraries(object_tracker_node
    ObjectTrackLib
)
