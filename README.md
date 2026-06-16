# 仓库名（太长了懒得写

青云战队电控组通用框架，基于STM32H723与FreeRTOS。

## 分层架构

- HAL (硬件抽象层)
- Middlewares (第三方中间件): FreeRTOS, RTT, 日志框架
- BSP (芯片/开发板支持层)
- Device_Drivers (外设驱动)
- Components/Algorithm/Services (通用组件/算法/服务)
- App (应用层)

## 索引

一些通用性的文档放置在`Docs`文件夹下；各个模块的文档与该模块的代码放在一起。

### 通用文档 (Docs)

- [开发环境配置 (飞书)](https://ycnp01nibp6c.feishu.cn/wiki/RcGhwqedviVcXjkcnenc4fsdnPc)
- [项目代码架构 (TODO)](Docs/Structure.md)
- [开发规范 (TODO)](Docs/Standards.md)
- [坐标系约定](Docs/Conventions.md)
- [常见问题排查 (TODO)](Docs/Problems.md)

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

### 配置 (User/Config)
