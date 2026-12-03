cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME TsingYun_Electronic_Control_Framework_RTOS)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C CXX ASM)

add_subdirectory(cmake/stm32cubemx-wrapper)

# 编译选项
add_compile_options("-fstack-protector-strong")    # 栈溢出检测 (编译器自动识别高风险函数)
#add_compile_options("-fstack-protector-explicit")  # 栈溢出检测 (仅针对手动标记的函数)
#add_compile_options("-fstack-protector-all")       # 栈溢出检测 (针对全部函数；影响性能)

# 链接选项
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -u _printf_float")  # 启用标准库浮点数格式化 (%f等)

# 跳过 cmsis_gcc.h 中 __cmsis_start 的默认定义 (该处无法通过编译，且是死代码)
add_compile_definitions(__PROGRAM_START)

# 函数: 搜索并添加指定目录下的头文件和源文件
function(SearchFilesFrom search_path)
    # 自动递归搜索所有源文件 (.c, .cpp, .s)
    file(GLOB_RECURSE path_sources
            "${search_path}/*.c"
            "${search_path}/*.cpp"
            "${search_path}/*.s"
            "${search_path}/*.S"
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

# 使用 STM32CubeMX 预编译的 CMSIS-DSP 库（Cortex-M7, little-endian, double-precision FPU）
add_library(CMSISDSP STATIC IMPORTED)
set_target_properties(CMSISDSP PROPERTIES
    IMPORTED_LOCATION "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC/libarm_cortexM7lfdp_math.a"
)
# CMSIS-DSP 头文件路径
list(APPEND USER_INCLUDE_DIRECTORIES "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include")
list(APPEND USER_INCLUDE_DIRECTORIES "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Include")

# 对头文件提取其目录，去重
foreach(HEADER_FILE ${USER_HEADER_FILES})
    get_filename_component(HEADER_DIR ${HEADER_FILE} DIRECTORY)
    list(APPEND USER_INCLUDE_DIRECTORIES ${HEADER_DIR})
endforeach()
list(REMOVE_DUPLICATES USER_INCLUDE_DIRECTORIES)

# 占位目标（见 cmake/stm32cubemx-wrapper/CMakeLists.txt）已被 EXCLUDE_FROM_ALL，
# 不会参与默认构建，但仍会出现在 compile_commands.json 里。给它补上 User 头文件路径，
# 避免 CLion 索引其 main.c 时标红 "User_main.h: No such file"。
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${USER_INCLUDE_DIRECTORIES})

# 函数: 创建一个构建目标
function(CreateTarget target_name)
    add_executable(${target_name})

    target_sources(${target_name} PRIVATE
            ${USER_SOURCES}
            ${USER_HEADER_FILES}
            ${MX_Application_Src}
    )

    target_include_directories(${target_name} PRIVATE
            ${USER_INCLUDE_DIRECTORIES}
    )

    # Add project symbols (macros)
    target_compile_definitions(${target_name} PRIVATE
            # Add user defined symbols
            "DAPLINK_DEBUG"
            "DAPLINK_DEBUG_RTT"
    )

    target_link_libraries(${target_name}
            stm32cubemx
            CMSISDSP
            ${MX_LINK_LIBS}
    )

    set_target_properties(${target_name} PROPERTIES ADDITIONAL_CLEAN_FILES ${target_name}.map)
endfunction()

# 云台板构建目标
CreateTarget(GimbalBoard)
target_compile_definitions(GimbalBoard PRIVATE GIMBAL_BOARD __GIMBAL__BOARD__ DUAL_BOARD)
target_compile_definitions(GimbalBoard PRIVATE
    "CAN_BOARD_CONFIG_HEADER=\"${CMAKE_CURRENT_SOURCE_DIR}/User/Config/GimbalCAN_Config.h\""
)

# 底盘板构建目标
CreateTarget(ChassisBoard)
target_compile_definitions(ChassisBoard PRIVATE CHASSIS_BOARD __CHASSIS__BOARD__ DUAL_BOARD)
target_compile_definitions(ChassisBoard PRIVATE
    "CAN_BOARD_CONFIG_HEADER=\"${CMAKE_CURRENT_SOURCE_DIR}/User/Config/ChassisCAN_Config.h\""
)

# 单板构建目标
CreateTarget(SingleBoard)
target_compile_definitions(SingleBoard PRIVATE SINGLE_BOARD)
