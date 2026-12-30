cmake_minimum_required(VERSION 3.10)
project(my_own_vins CXX)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall -pthread")

find_package(Eigen3 REQUIRED)
# 注意：OpenCV 只给 app 层（图像解码）用，core 不依赖
find_package(OpenCV REQUIRED)

if(TARGET Eigen3::Eigen)
    set(VINS_EIGEN_TARGET Eigen3::Eigen)
    set(VINS_EIGEN_INCLUDE "")
else()
    set(VINS_EIGEN_TARGET "")
    set(VINS_EIGEN_INCLUDE ${EIGEN3_INCLUDE_DIR})
endif()

# ---------- core：零 ROS / 零 OpenCV 算法库（仅 Eigen + 标准库） ----------
file(GLOB_RECURSE VINS_CORE_SOURCES
    "src/core/*.cpp"
    "src/core/*.cc"
)
add_library(vins_core STATIC ${VINS_CORE_SOURCES})
# SIMD：AVX2 + FMA（热点循环手写/自动向量化 + Eigen 小矩阵乘）
target_compile_options(vins_core PUBLIC -mavx2 -mfma)
target_include_directories(vins_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${VINS_EIGEN_INCLUDE}
)
target_link_libraries(vins_core PUBLIC pthread ${VINS_EIGEN_TARGET})

# ---------- app/test：单元测试 + 离线评测 ----------
file(GLOB_RECURSE VINS_TEST_SOURCES
    "src/app/test/*.cpp"
    "src/app/test/*.cc"
)
add_executable(vins_test ${VINS_TEST_SOURCES})
# OpenCV 只给 app 层（图像解码）用；core 不包含也不链接 OpenCV
target_include_directories(vins_test PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vins_test PRIVATE vins_core ${OpenCV_LIBS})

# ---------- app/vins_lab：imgui 可视化 / 回放 / 评测工具 ----------
# 设计见 src/app/vins_lab/（Session + Source + Snapshot 分层，GUI 无关可 headless）
find_package(OpenGL QUIET)
find_package(glfw3 QUIET)
if(OpenCV_FOUND AND OpenGL_FOUND AND glfw3_FOUND)
    add_library(vins_imgui STATIC
        third_party/imgui/imgui.cpp
        third_party/imgui/imgui_draw.cpp
        third_party/imgui/imgui_tables.cpp
        third_party/imgui/imgui_widgets.cpp
        third_party/imgui/backends/imgui_impl_glfw.cpp
        third_party/imgui/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(vins_imgui PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui/backends
    )
    target_link_libraries(vins_imgui PUBLIC glfw OpenGL::GL ${CMAKE_DL_LIBS})

    add_executable(vins_lab
        src/app/vins_lab/main.cc
        src/app/vins_lab/data_source.cc
        src/app/vins_lab/session.cc
        src/app/vins_lab/trace.cc
        src/app/vins_lab/lab_ui.cc
    )
    target_include_directories(vins_lab PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/core
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(vins_lab vins_core vins_imgui ${OpenCV_LIBS} pthread)
else()
    message(WARNING "OpenCV/OpenGL/glfw3 不全：skip vins_lab target (gui)")
endif()
