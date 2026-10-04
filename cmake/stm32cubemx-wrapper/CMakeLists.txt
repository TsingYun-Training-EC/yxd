# 添加空构建目标 (抑制脚本中的报错)
add_executable(TsingYun_Electronic_Control_Framework_RTOS)

# 调用CubeMX生成的CMake脚本
include(../stm32cubemx/CMakeLists.txt)

# 将脚本中的变量导出至上级作用域
set(MX_Application_Src ${MX_Application_Src} PARENT_SCOPE)
set(MX_LINK_DIRS ${MX_LINK_DIRS} PARENT_SCOPE)
set(MX_LINK_LIBS ${MX_LINK_LIBS} PARENT_SCOPE)
