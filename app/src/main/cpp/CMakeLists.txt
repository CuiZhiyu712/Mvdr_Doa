cmake_minimum_required(VERSION 3.22.1)

# 项目名称
project("mvdr_doa")

# 1. 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 2. 开启编译器优化
add_compile_options(-O3 -fopenmp)

# 3. 定义文件夹路径
# 你的目录结构: src/main/cpp/include
set(MY_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)
set(OBOE_DIR ${MY_INCLUDE_DIR}/oboe)

# 4. 编译本地 Oboe 源码
if(EXISTS "${OBOE_DIR}/CMakeLists.txt")
    add_subdirectory(${OBOE_DIR} oboe_build)
else()
    message(FATAL_ERROR "无法找到 Oboe 源码！请确认文件位于: ${OBOE_DIR}/CMakeLists.txt")
endif()

# 5. 添加你的动态库
add_library(
        mvdr_doa
        SHARED

        # === 源文件列表 ===
        native-lib.cpp
        audio_engine.cpp
        acoustic_algo.cpp
)

# 6. 设置头文件搜索路径 (优化版)
target_include_directories(
        mvdr_doa
        PRIVATE
        # 1. 优先搜索 Eigen 路径 (最重要)
        # 这将允许 #include <Eigen/Dense> 找到 include/eigen/Eigen/Dense
        ${MY_INCLUDE_DIR}/eigen

        # 2. Oboe 头文件路径
        ${OBOE_DIR}/include

        # 3. 当前源文件目录
        ${CMAKE_CURRENT_SOURCE_DIR}


)

# 7. 链接库
target_link_libraries(
        mvdr_doa
        PRIVATE
        oboe
        android
        log
)