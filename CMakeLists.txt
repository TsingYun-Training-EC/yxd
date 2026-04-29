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

add_subdirectory(cmake/stm32cubemx)

file(GLOB_RECURSE USER_SOURCES
        "User/*.c"
        "User/*.cpp"
        "User/*.s"
)

set(USER_INCLUDE_DIRECTORIES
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

function(CreateTarget target_name)
    add_executable(${target_name})

    target_sources(${target_name} PRIVATE
            ${USER_SOURCES}
            ${MX_Application_Src}
    )

    target_include_directories(${target_name} PRIVATE
            ${USER_INCLUDE_DIRECTORIES}
    )

    target_link_directories(${target_name} PRIVATE
            ${MX_LINK_DIRS}
    )

    target_link_libraries(${target_name}
            stm32cubemx
            ${MX_LINK_LIBS}
    )

    set_target_properties(${target_name} PROPERTIES ADDITIONAL_CLEAN_FILES ${target_name}.map)
endfunction()

CreateTarget(GimbalBoard)
target_compile_definitions(GimbalBoard PRIVATE GIMBAL_BOARD)

CreateTarget(ChassisBoard)
target_compile_definitions(ChassisBoard PRIVATE CHASSIS_BOARD)
