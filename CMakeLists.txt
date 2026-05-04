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

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# 函数: 搜索并添加指定目录下的头文件和源文件
function(SearchFilesFrom search_path)
    # 自动递归搜索所有源文件 (.c, .cpp, .s)
    file(GLOB_RECURSE path_sources
            "${search_path}/*.c"
            "${search_path}/*.cpp"
            "${search_path}/*.s"
    )
    set(USER_SOURCES ${USER_SOURCES} ${path_sources} PARENT_SCOPE)

    # 自动递归搜索所有头文件 (.h, .hpp)
    file(GLOB_RECURSE path_header_files
            "${search_path}/*.h"
            "${search_path}/*.hpp"
    )
    set(USER_HEADER_FILES ${USER_HEADER_FILES} ${path_header_files} PARENT_SCOPE)
endfunction()

# 搜索头文件和源文件
SearchFilesFrom("User")
SearchFilesFrom("Middlewares/Third_Party/SEGGER_RTT")
SearchFilesFrom("Middlewares/Third_Party/EasyLogger")

# 对头文件提取其目录，去重
foreach(HEADER_FILE ${USER_HEADER_FILES})
    get_filename_component(HEADER_DIR ${HEADER_FILE} DIRECTORY)
    list(APPEND USER_INCLUDE_DIRECTORIES ${HEADER_DIR})
endforeach()
list(REMOVE_DUPLICATES USER_INCLUDE_DIRECTORIES)

# 函数: 创建一个构建目标，添加通用配置
function(CreateTarget target_name)
    # Create an executable object type
    add_executable(${target_name})

    # Link directories setup
    target_link_directories(${target_name} PRIVATE
            # Add user defined library search paths
    )

    # 4. 将搜索到的 User 源文件加入编译
    target_sources(${target_name} PRIVATE
            ${USER_SOURCES}
    )

    # 5. 添加 User 文件夹下的头文件搜索路径
    target_include_directories(${target_name} PRIVATE
            ${USER_INCLUDE_DIRECTORIES}
    )

    # Add project symbols (macros)
    target_compile_definitions(${target_name} PRIVATE
            # Add user defined symbols
            "DAPLINK_DEBUG"
            "DAPLINK_DEBUG_RTT"
    )

    # Remove wrong libob.a library dependency when using cpp files
    list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

    # Add linked libraries
    target_link_libraries(${target_name}
            stm32cubemx
            # Add user defined libraries
    )

    # Add STM32CubeMX generated application sources to the project
    target_sources(${target_name} PRIVATE ${MX_Application_Src})

    # Link directories setup
    target_link_directories(${target_name} PRIVATE ${MX_LINK_DIRS})

    # Add libraries to the project
    target_link_libraries(${target_name} ${MX_LINK_LIBS})

    # Add the map file to the list of files to be removed with 'clean' target
    set_target_properties(${target_name} PROPERTIES ADDITIONAL_CLEAN_FILES ${target_name}.map)
endfunction()

# 为双板分别创建构建目标
# 云台板
CreateTarget(GimbalBoard)
target_compile_definitions(GimbalBoard PRIVATE "GIMBAL_BOARD")

# 底盘板
CreateTarget(ChassisBoard)
target_compile_definitions(ChassisBoard PRIVATE "CHASSIS_BOARD")
