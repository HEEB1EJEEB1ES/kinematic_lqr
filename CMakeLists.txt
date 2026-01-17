cmake_minimum_required(VERSION 3.10)

# 设置项目名称
project(AGV_Path_Tracking)

# 设置C++标准
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED True)

# 查找OpenCV库
find_package(OpenCV REQUIRED)

# 包含头文件目录
include_directories(include ${OpenCV_INCLUDE_DIRS})

# 获取所有源文件
file(GLOB SOURCES "src/*.cpp")

# 创建可执行文件
add_executable(agv_path_tracking ${SOURCES})

# 链接OpenCV库
target_link_libraries(agv_path_tracking ${OpenCV_LIBS})

# 设置输出目录
set_target_properties(agv_path_tracking PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
)
