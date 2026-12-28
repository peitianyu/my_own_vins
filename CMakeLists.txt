cmake_minimum_required(VERSION 3.0.2)
project(vins)

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall -pthread")

find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    nav_msgs
    tf
    cv_bridge
    image_transport
)

find_package(Eigen3 REQUIRED)
# 注意：OpenCV 只给 app 层（图像解码）用，core 不依赖
find_package(OpenCV REQUIRED)

catkin_package()

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    /usr/include/eigen3
)

# ---------- core：零 ROS / 零 OpenCV 算法库（仅 Eigen + 标准库） ----------
file(GLOB_RECURSE VINS_CORE_SOURCES
    "src/core/*.cpp"
    "src/core/*.cc"
)
add_library(vins_core ${VINS_CORE_SOURCES})
# SIMD：AVX2 + FMA（热点循环手写/自动向量化 + Eigen 小矩阵乘）
target_compile_options(vins_core PUBLIC -mavx2 -mfma)
target_include_directories(vins_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    /usr/include/eigen3
)
target_link_libraries(vins_core
    pthread
)

# ---------- app/test：单元测试 + 离线评测 ----------
file(GLOB_RECURSE VINS_TEST_SOURCES
    "src/app/test/*.cpp"
    "src/app/test/*.cc"
)
add_executable(vins_test ${VINS_TEST_SOURCES})
# OpenCV 只给 app 层（图像解码）用；core 不包含也不链接 OpenCV
target_include_directories(vins_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vins_test vins_core ${OpenCV_LIBS})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
