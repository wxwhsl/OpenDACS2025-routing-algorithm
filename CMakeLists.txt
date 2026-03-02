cmake_minimum_required(VERSION 3.14)
project(GridRouterProject)

# 1. 强制设置构建类型为 Release（如果命令行没指定）
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 2. 包含本地的 include 文件夹
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# 寻找 Boost
find_package(Boost REQUIRED)
include_directories(${Boost_INCLUDE_DIRS})

# 3. 定义二进制目标
add_executable(router main.cpp)

# 4. 开启最高编译优化选项
if(MSVC)
    # 对于 Windows Visual Studio 编译器
    target_compile_options(router PRIVATE /O2 /Oi /Ot /GT /GL)
    target_link_options(router PRIVATE /LTCG)
else()
    # 对于 GCC 或 Clang 编译器 (Linux/macOS)
    target_compile_options(router PRIVATE 
        -O3                 # 最高级优化
        -march=native       # 自动识别当前 CPU 指令集（如 AVX2, SSE4.2）
        -ffast-math         # 加速数学运算（牺牲微小精度，布线器通常适用）
        -flto               # 开启链接时优化 (Link Time Optimization)
        -fno-plt            # 减少过程链接表调用开销
    )
    # 链接时也需要开启 LTO
    target_link_options(router PRIVATE -O3 -flto -march=native)
endif()

# 5. 禁止标准库的调试检查和断言 (进一步提速)
target_compile_definitions(router PRIVATE NDEBUG)

# 链接线程库
find_package(Threads REQUIRED)
target_link_libraries(router PRIVATE Threads::Threads)

# 6. (可选) 开启 IPO/LTO 支持检查
include(CheckIPOSupported)
check_ipo_supported(RESULT supported OUTPUT error)
if(supported)
    set_target_properties(router PROPERTIES INTERPROCEDURAL_OPTIMIZATION TRUE)
    message(STATUS "IPO/LTO is supported and enabled.")
else()
    message(STATUS "IPO/LTO is not supported: ${error}")
endif()