# TsingYun Electronic Control Framework RTOS

青云电控 RTOS 通用框架，面向 RoboMaster 双板控制架构。当前工程基于 STM32H723、STM32CubeMX、FreeRTOS CMSIS-RTOS2、CMake/Ninja，目标是把底盘板、云台板、通用外设、控制服务和调试监控沉淀成可复用框架。

## 工程目标

- 区分底盘板和云台板，分别生成独立固件。
- 将电机、遥控、裁判、CAN、IMU、双板通信等能力拆成通用组件。
- 将底盘、云台、发射、功率管理等机器人业务放在服务层。
- 使用 RTOS 任务替代老工程的定时器集中调度。
- 提供 HealthMonitor / DebugTask 等框架级调试与安全基础设施。

## 目录结构

```text
Core/                       CubeMX 生成的 HAL 初始化与中断入口
Drivers/                    STM32 HAL / CMSIS 驱动
Middlewares/                FreeRTOS 等第三方中间件
cmake/                      CMake 工具链和 CubeMX 子工程
User/
  Algorithms/               通用算法，如 PID、数学工具
  App/Tasks/                RTOS 任务创建与任务骨架
  BSP/ISR/                  HAL 回调转发层
  Components/               通用硬件/协议组件
    CANBus/                 RTOS CAN/FDCAN 设备管理器
    Motor/                  DJI / DM 电机底层
    Remote/                 遥控器接收与解析
    Judge/                  裁判系统通信
    BoardLink/              双板 CAN 通信
    IMU/                    IMU 接收与在线检测
    SuperCap/               超级电容
    UI/                     裁判 UI
  Config/                   板卡选择、功能开关、参数配置
  Services/                 机器人业务服务
    ChassisCtrl/            底盘控制
    GimbalCtrl/             云台控制
    ShootCtrl/              发射控制
    PowerMgr/               功率管理
    HealthMonitor/          任务/链路健康监控
    Debug/                  调试任务预留
  User_main.cpp             用户侧启动入口
```

## 构建

使用cmake+Clion工具链

在Clion分别配置ChassisBoard和GimbalBoard的Openocd DAPLink，烧录时注意分好版型

## 板卡选择

板卡角色由 CMake target 决定：

```cmake
CreateTarget(GimbalBoard)
target_compile_definitions(GimbalBoard PRIVATE GIMBAL_BOARD)

CreateTarget(ChassisBoard)
target_compile_definitions(ChassisBoard PRIVATE CHASSIS_BOARD)
```

[board_config.h](User/Config/board_config.h) 会根据 target 自动定义：

```cpp
GIMBAL_BOARD  -> __GIMBAL__BOARD__
CHASSIS_BOARD -> __CHASSIS__BOARD__
```

不要手动在业务文件里重复定义板卡宏。

## 配置分层

```text
board_config.h             只放板卡角色选择
feature_config.h           只放 ENABLE_* 功能开关
params/board_params.h      板级硬件映射，如 CAN 通道、UART、Motor ID
params/chassis_params.h    底盘参数
params/gimbal_params.h     云台参数
params/shoot_params.h      发射参数
params/power_params.h      功率/超级电容参数
params/monitor_params.h    掉线、watchdog、监控阈值
```

约定：

- 硬件接线、ID、总线通道放 `board_params.h`。
- PID、速度、限幅、机构参数放对应业务参数文件。
- 单位写进宏名或注释，比如 `_RPM`、`_DEG`、`_RAD_S`、`_MS`。

## RTOS 任务规划
此为暂定，后面根据实际情况修改
任务创建入口在 [TaskManager.cpp](User/App/Tasks/TaskManager.cpp)。

当前任务只写了框架骨架。除 `CanTask` 和 `HealthTask` 外，其它任务暂时只保留周期、优先级和心跳，不包含实际业务逻辑。

### 公共任务

| 任务 | 周期 | 优先级 | 作用 |
|---|---:|---|---|
| `CanTask` | 1 ms | `osPriorityRealtime` | CAN 接收分发、BusOff 恢复、设备离线检测 |
| `HealthTask` | 10 ms | `osPriorityBelowNormal` | 任务心跳和栈水位监控 |
| `DebugTask` | 20 ms | `osPriorityLow` | 调试变量发布、调试命令预留 |
| `BoardTask` | 100 ms | `osPriorityLow` | LED、蜂鸣器、电源状态指示预留 |

### 底盘板任务

| 任务 | 周期 | 优先级 | 作用 |
|---|---:|---|---|
| `RemoteTask` | 1 ms | `osPriorityHigh` | 遥控器服务、控制源解析 |
| `BoardLinkTask` | 1 ms | `osPriorityHigh` | 底盘板与云台板通信 |
| `ChassisTask` | 1 ms | `osPriorityHigh` | 底盘运动解算与轮电机控制 |
| `ShootTask` | 1 ms | `osPriorityAboveNormal` | 摩擦轮、拨弹、热量保护、防堵转 |
| `PowerTask` | 2 ms | `osPriorityAboveNormal` | 功率限制、超级电容策略 |
| `JudgeTask` | 2 ms | `osPriorityNormal` | 裁判数据、键鼠数据 |
| `UiTask` | 20 ms | `osPriorityLow` | 裁判 UI |

### 云台板任务

| 任务 | 周期 | 优先级 | 作用 |
|---|---:|---|---|
| `ImuTask` | 1 ms | `osPriorityRealtime` | 姿态反馈 |
| `BoardLinkTask` | 1 ms | `osPriorityHigh` | 云台板与底盘板通信 |
| `GimbalTask` | 1 ms | `osPriorityHigh` | 云台 pitch/yaw 控制 |
| `AutoAimTask` | 2 ms | `osPriorityAboveNormal` | 自瞄收发与指令桥接 |
| `JudgeTask` | 2 ms | `osPriorityNormal` | 裁判转发或裁判服务 |

## HealthMonitor

`HealthMonitor` 是框架级软件健康监控，不替代设备自己的 watchdog。

它负责检查：

- RTOS 任务是否按时运行。
- 某任务是否超时未喂心跳。
- 任务栈剩余量是否危险。
- 全局健康状态和 fault bitmap。

设备级 watchdog 仍然由对应组件负责：

- 遥控器：`REMOTE_WATCHDOG_TIMEOUT_MS`
- 裁判系统：`JUDGE_WATCHDOG_TIMEOUT_MS`
- IMU：`IMU_WATCHDOG_TIMEOUT_MS`
- 电机/CAN 设备：`MOTOR_LOST_TIMEOUT` 和 `CAN_Device_t::offline_callback`

推荐最终保护层级：

```text
设备 watchdog       判断设备掉线，最快速保护
HealthMonitor       判断任务卡死、调度异常、栈风险
硬件 IWDG           系统级死锁复位
```

未来启用硬件 IWDG 时，建议只在系统健康时喂狗：

```cpp
if (HealthMonitor::monitor.IsHealthy())
{
    // HAL_IWDG_Refresh(&hiwdg);
}
```

## CAN 设备管理

`CANTask` 是 RTOS 场景下的统一 CAN/FDCAN 管理器：

- ISR 只把硬件 FIFO 数据压入软件队列。
- `CAN_Service()` 在任务上下文中分发接收帧。
- 设备通过 `CAN_RegisterDevice()` 注册。
- 支持设备离线检测和 offline callback。
- 发送路径带总线互斥，避免多个任务同时操作同一路 FDCAN。

典型流程：

```cpp
CAN_Init();

CAN_Device_t device = {};
device.bus = CAN_TYPE_1;
device.rx_id = 0x201;
device.tx_id = 0x200;
device.is_ext = 0U;
device.device_ptr = &motor;
device.rx_callback = MotorRxCallback;
device.offline_callback = MotorOfflineCallback;
device.offline_timeout_ms = MOTOR_LOST_TIMEOUT;

CAN_RegisterDevice(&device);

for (;;)
{
    CAN_Service(1U);
}
```

## 电机控制约定

DJI 电机底层以公共字段作为控制入口：

```cpp
motor.targetSpeed = 1000.0f; // rpm
motor.targetAngle = 30.0f;   // deg
motor.Handle();
```

`target.target_speed` 和 `target.target_angle` 只作为兼容镜像，不作为主要控制入口。

DM 电机仍然按自身协议打包逻辑工作，速度单位以达妙底层定义为准。

## 当前状态

已经具备：

- CMake 双 target 构建。
- 底盘板 / 云台板宏区分。
- RTOS 任务骨架。
- CAN 设备管理器。
- DJI / DM 电机组件。
- 底盘、云台、发射等服务层雏形。
- HealthMonitor 软件心跳监控。

仍需逐步接入：

- `RemoteTask` 实际调用遥控服务。
- `BoardLinkTask` 实际注册和收发双板数据。
- `ChassisTask` 接入底盘控制服务。
- `GimbalTask` 接入 IMU 和云台控制服务。
- `ShootTask` 接入发射控制服务。
- `PowerTask` 接入功率控制和超级电容。
- `DebugTask` 增加调试变量和调试命令。
- `BoardTask` 增加板载 LED / 蜂鸣器 / 电源指示。

## 推荐调试顺序

1. 先调 `CanTask` 和单电机反馈。
2. 调底盘四轮反馈和目标速度。
3. 接入遥控器，确认控制输入。
4. 接入底盘 `ChassisTask`。
5. 接入双板通信。
6. 接入云台 `ImuTask` 和 `GimbalTask`。
7. 接入发射 `ShootTask`。
8. 接入功率管理、裁判、UI。
9. 最后打开硬件 IWDG。

调试整车时，不要一次性打开所有任务业务逻辑。每接入一个任务，先确认：

- 任务心跳正常。
- 设备在线状态正常。
- CAN 总线无 BusOff。
- 栈水位安全。
- 电机目标值和输出值符合预期。

