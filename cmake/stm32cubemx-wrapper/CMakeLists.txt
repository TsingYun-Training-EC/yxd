# 占位目标：CubeMX 生成的脚本会执行 target_sources(${CMAKE_PROJECT_NAME} ...)，
# 把 main.c 等源文件挂到「与工程同名的目标」上，所以这里必须先存在这个目标。
# 它只用于承接源文件并导出 MX_* 变量，本身不是要烧录的固件：
# 顶层 CMakeLists 稍后才计算 USER_INCLUDE_DIRECTORIES（User/ 等头文件路径），
# 该目标拿不到这些路径，一旦参与默认构建就会报 "User_main.h: No such file"。
# 用 EXCLUDE_FROM_ALL 排除后，Build All / Ctrl+F9 只会构建
# GimbalBoard / ChassisBoard / SingleBoard 这三个真正的目标。
add_executable(${CMAKE_PROJECT_NAME} EXCLUDE_FROM_ALL)

# 调用CubeMX生成的CMake脚本
include(../stm32cubemx/CMakeLists.txt)

# 将脚本中的变量导出至上级作用域
set(MX_Application_Src ${MX_Application_Src} PARENT_SCOPE)
set(MX_LINK_DIRS ${MX_LINK_DIRS} PARENT_SCOPE)
set(MX_LINK_LIBS ${MX_LINK_LIBS} PARENT_SCOPE)
