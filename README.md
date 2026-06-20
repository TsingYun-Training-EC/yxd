# TsingYun_Electronic_Control_Framework

青云战队电控组通用框架，基于STM32H723与FreeRTOS。

祝大家调车顺利🥰🥰😋😋

## 分层架构

- HAL (硬件抽象层)
- Middlewares (第三方中间件): FreeRTOS, RTT, 日志框架
- BSP (芯片/开发板支持层)
- Device_Drivers (外设驱动)
- Components / Algorithm / Services (通用组件/算法/服务)
- App (应用层)

## 工具链

[环境配置教程 (飞书)](https://ycnp01nibp6c.feishu.cn/wiki/RcGhwqedviVcXjkcnenc4fsdnPc)

- 代码生成: STM32CubeMX
- 编译器: ARM GCC
- 构建系统: CMake + Ninja
- 调试器: OpenOCD + GDB
- 可视化: Ozone, VarScope等
- IDE: CLion等

## 通用文档 (Docs)

- [代码架构 (TODO)](Docs/Structure.md)
- [开发指南 (TODO)](Docs/Directions/Directions.md)
  - [新车上手](Docs/Directions/NewRobot.md)
  - [新任务接入](Docs/Directions/TaskIntegration.md)
  - [电机接入](Docs/Directions/MotorIntegration.md)
- [开发规范](Docs/Standards/Standards.md)
  - [代码规范](Docs/Standards/Coding.md)
  - [任务编写规范](Docs/Standards/Task.md)
  - [坐标系约定](Docs/Standards/Conventions.md)

## 索引

- `Docs`: 通用文档
- `User`: 各个模块的代码与文档
- `Tools`: 一些实用工具

### 芯片/开发板支持层 (User/BSP)

- CAN管理
- UART管理
- 中断回调
- 内存&DMA
- 其余杂项...

### 设备驱动 (User/Device_Drivers)

- UART通用逻辑 (UART)
- [电机控制 (Motor)](User/Device_Drivers/Motor/Motor.md)
- 遥控器 (Remote)
- 陀螺仪 (IMU)

### 通用算法 (User/Algorithms)

- 常用数学库
- PID
- 数据格式处理

### 通用组件 (User/Components)

- [任务间通信 (Messaging)](User/Components/Messaging/Messaging.md)
- [双板通信 (BoardLink)](User/Components/BoardLink/BoardLink.md)
- 视觉通信 (Vision)
- 裁判系统通信 (Judge) (TODO)

### 服务 (User/Services)

- 任务管理 (TaskManager)
- [自检 (Health)](User/Services/Health/Health.md)
- 急停 (StopMode)
- 调试波形 (Plot) (TODO)

### 应用 (User/App)

- [任务注册 (Tasks)](User/App/Tasks/Tasks.md)
- 临时测试区域 (TestingFunction)

### 配置 (User/Config)

## 工具 (Tools)

[工具文档](Tools/Tools.md)

### RTT记录器

记录单片机RTT日志，自动连接/重连，自动写入文件([见 .rtt_logs 目录](.rtt_logs))，调车时可以挂在后台。

- 启动: `nohup python ./Tools/rtt_recorder.py &`
