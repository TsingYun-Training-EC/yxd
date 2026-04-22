cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# 1. 开启 C++ 标准设置 (建议使用 C++17 或 C++14)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME TsingYun_Electronic_Control_Framework_RTOS)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# 2. 开启 C++ (CXX) 语言支持
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# 3. 自动递归搜索 User 文件夹下的所有源文件 (.c, .cpp, .s)
file(GLOB_RECURSE USER_SOURCES
        "User/*.c"
        "User/*.cpp"
        "User/*.s"
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined library search paths
)

# 4. 将搜索到的 User 源文件加入编译
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${USER_SOURCES}
)

# 5. 添加 User 文件夹下的头文件搜索路径
# 注意：每增加一个存放 .h 的子文件夹，建议都在这里加上
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        "User"
        "User/App/Tasks"
        "User/Algorithms/PID"
        "User/Algorithms/Math"
        "User/Components/CANBus"
        "User/Components/IMU"
        "User/Components/BoardLink"
        "User/Components/Judge"
        "User/Components/Motor"
        "User/Components/Remote"
        "User/Components/SuperCap"
        "User/Components/UI"
        "User/BSP/Board"
        "User/BSP/ISR"
        "User/Common"
        "User/Config"
        "User/Config/params"
        "User/Middleware"
        "User/Services/ChassisCtrl"
        "User/Services/Debug"
        "User/Services/PowerMgr"
        "User/Services/ShootCtrl"
        "User/Services/GimbalCtrl"
        "User/Services/HealthMonitor"
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
        stm32cubemx

        # Add user defined libraries
)
