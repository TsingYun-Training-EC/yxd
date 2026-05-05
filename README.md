# TsingYun Electronic Control Framework RTOS

青云电控 RTOS 通用框架，面向 RoboMaster 双板控制架构。工程基于 STM32H723、STM32CubeMX、FreeRTOS CMSIS-RTOS2、CMake/Ninja，目标是把底盘板、云台板、通用外设、控制服务和调试监控沉淀成一套可复用框架。

> 当前仓库更像“框架 + 组件库 + 部分服务层雏形”，不是开箱即跑整车固件。`CanTask` 和 `HealthTask` 已接入实际逻辑，其它业务任务多数仍是周期骨架，需要按本文把对应服务的 `Init()` / `Service()` 挂进去。

## 1. 新手先看

如果你第一次打开这个工程，按这个顺序来：

1. 确认你要烧的是哪个目标：
   - `ChassisBoard`：底盘板固件。
   - `GimbalBoard`：云台板固件。
2. 检查硬件映射：
   - CAN 通道、UART、Motor ID 都在 `User/Config/params/board_params.h`。
   - 同一条 CAN 总线上，电机 ID 不能冲突。
3. 先跑 CAN 和单电机反馈：
   - 确认 `CAN_Service()` 正常执行。
   - 确认电机注册的 `rx_id` 和实际反馈 ID 一致。
4. 再接业务服务：
   - 底盘接 `Chassis_SP::chassis_sp.Init()` / `Service()`。
   - 云台接 `Gimbal_Pitch::pitch.Init()`、`Gimbal_Yaw::yaw.Init()` / `Service()`。
   - 发射接 `Shoot::shoot.Init()` / `Service(now_ms)`。
5. 最后再接遥控、双板通信、裁判系统、功率管理和 UI。

最常见的新手坑：

- 只创建了任务，但任务里没有调用业务 `Service()`，电机当然不动。
- 烧错目标，比如把 `ChassisBoard` 当云台板烧。
- Pitch 和 Yaw 在同一条 CAN 上用了同一个 ID。
- DJI 6020 的反馈 ID 和 3508/2006 不同，不要手写猜 ID，优先用 `Motor_DJI::GetFeedbackRxId()`。
- Yaw 回正后切到 IMU 反馈，如果没有给 `Gimbal_Yaw::SetImuFeedback()` 喂有效数据，会停在保护逻辑里。

## 2. 工程结构

```text
Core/                       CubeMX 生成的 HAL 初始化与中断入口
Drivers/                    STM32 HAL / CMSIS 驱动
Middlewares/                FreeRTOS、SEGGER RTT 等第三方中间件
cmake/                      CMake 工具链和 CubeMX 子工程
User/
  Algorithms/               通用算法，例如 PID、数学工具
  App/Tasks/                RTOS 任务创建与任务骨架
  BSP/                      RTT、ISR 回调转发等板级支持
  Components/               通用硬件/协议组件
    CANBus/                 RTOS CAN/FDCAN 设备管理器
    Motor/                  DJI / DM 电机底层
    Remote/                 遥控器接收与解析
    Judge/                  裁判系统通信
    BoardLink/              双板 CAN 通信
    IMU/                    IMU 接收与在线检测
    SuperCap/               超级电容通信/控制预留
    UI/                     裁判 UI
  Config/                   板卡选择、功能开关、参数配置
    params/                 硬件映射和各业务参数
  Services/                 机器人业务服务
    ChassisCtrl/            底盘控制
    GimbalCtrl/             云台控制
    ShootCtrl/              发射控制
    PowerMgr/               功率管理预留
    HealthMonitor/          任务/链路健康监控
    Debug/                  调试任务预留
  User_main.cpp             用户侧启动入口
```

入口调用链：

```text
main.c
  -> User_Main()
       -> RTT_Init()
       -> Power_OUT1_ON / Power_OUT2_ON
       -> TaskManager_Init()
            -> HealthMonitor::monitor.Init()
            -> CAN_Init()
            -> 创建 RTOS 任务
```

## 3. 构建与烧录

工程使用 CMake Presets 和 Ninja。

配置：

```powershell
cmake --preset Debug
```

构建底盘板：

```powershell
cmake --build --preset Debug --target ChassisBoard
```

构建云台板：

```powershell
cmake --build --preset Debug --target GimbalBoard
```

Release 构建：

```powershell
cmake --preset Release
cmake --build --preset Release --target ChassisBoard
cmake --build --preset Release --target GimbalBoard
```

CLion 使用建议：

- CMake profile 选择 `Debug` 或 `Release`。
- 分别创建 `ChassisBoard` 和 `GimbalBoard` 的 OpenOCD / DAPLink 烧录配置。
- 烧录时确认目标板卡，不要把底盘固件烧进云台板。

## 4. 双板目标和宏

板卡角色由 CMake target 决定：

```cmake
CreateTarget(GimbalBoard)
target_compile_definitions(GimbalBoard PRIVATE GIMBAL_BOARD)

CreateTarget(ChassisBoard)
target_compile_definitions(ChassisBoard PRIVATE CHASSIS_BOARD)
```

`User/Config/board_config.h` 会转换成工程内部宏：

```cpp
GIMBAL_BOARD  -> __GIMBAL__BOARD__
CHASSIS_BOARD -> __CHASSIS__BOARD__
```

`User/Config/feature_config.h` 根据板卡角色打开功能：

```cpp
__GIMBAL__BOARD__:
  ENABLE_BOARD_GIMBAL
  ENABLE_JUDGE_TRANSMISSION
  ENABLE_MINIPC_AIM
  ENABLE_IMU

__CHASSIS__BOARD__:
  ENABLE_BOARD_CHASSIS
  ENABLE_CHASSIS
  ENABLE_FRIC
  ENABLE_SHOOT_FIRE
  ENABLE_JUDGE_NORMAL
  ENABLE_REMOTE_UART
  ENABLE_SUPERCAP_CHASSIS
  ENABLE_UI
```

约定：

- 不要在业务 `.cpp` 里手动重复定义 `GIMBAL_BOARD` 或 `CHASSIS_BOARD`。
- 云台电机控制逻辑默认属于 `GimbalBoard`。
- 底盘板需要云台角度时，应通过 `BoardLink` 接收云台板发来的状态，而不是在底盘板直接创建云台任务。

## 5. 配置文件分层

```text
User/Config/board_config.h
  只负责板卡角色宏转换。

User/Config/feature_config.h
  只放 ENABLE_* 功能开关。

User/Config/params/board_params.h
  板级硬件映射：CAN 通道、UART、Motor ID、电源 GPIO 宏。

User/Config/params/chassis_params.h
  底盘结构、速度、PID、限幅参数。

User/Config/params/gimbal_params.h
  云台零位、限位、PID、滤波、补偿参数。

User/Config/params/shoot_params.h
  发射机构电机、热量、卡弹、摩擦轮参数。

User/Config/params/board_link_params.h
  双板 CAN ID 和收发槽位数量。

User/Config/params/monitor_params.h
  掉线、watchdog、UI、调试周期等保护参数。
```

建议：

- 接线、ID、总线通道放 `board_params.h`。
- PID、速度、限位、零位、方向系数放对应业务参数文件。
- 单位写进宏名或注释，例如 `_RPM`、`_DEG`、`_RAD_S`、`_MS`。

## 6. RTOS 任务现状

任务创建入口在 `User/App/Tasks/TaskManager.cpp`。

### 6.1 公共任务

| 任务 | 周期 | 优先级 | 当前状态 |
|---|---:|---|---|
| `CanTask` | 1 ms | `osPriorityRealtime` | 已调用 `CAN_Service(1U)` |
| `HealthTask` | 10 ms | `osPriorityBelowNormal` | 已调用 `HealthMonitor::monitor.Service()` |
| `DebugTask` | 20 ms | `osPriorityLow` | 骨架 |
| `BoardTask` | 100 ms | `osPriorityLow` | 骨架 |

### 6.2 底盘板任务

| 任务 | 周期 | 优先级 | 当前状态 |
|---|---:|---|---|
| `RemoteTask` | 1 ms | `osPriorityHigh` | 骨架，尚未调用 `Remote::remote.Service()` |
| `BoardLinkTask` | 1 ms | `osPriorityHigh` | 骨架，尚未调用 BoardLink service |
| `ChassisTask` | 1 ms | `osPriorityHigh` | 骨架，尚未调用 `Chassis_SP::chassis_sp.Service()` |
| `ShootTask` | 1 ms | `osPriorityAboveNormal` | 骨架，尚未调用 `Shoot::shoot.Service()` |
| `PowerTask` | 2 ms | `osPriorityAboveNormal` | 预留 |
| `JudgeTask` | 2 ms | `osPriorityNormal` | 骨架，尚未调用 Judge service |
| `UiTask` | 20 ms | `osPriorityLow` | 骨架 |

### 6.3 云台板任务

| 任务 | 周期 | 优先级 | 当前状态 |
|---|---:|---|---|
| `ImuTask` | 1 ms | `osPriorityRealtime` | 骨架，尚未调用 `IMU::imu.Service()` |
| `BoardLinkTask` | 1 ms | `osPriorityHigh` | 骨架，尚未调用 BoardLink service |
| `GimbalTask` | 1 ms | `osPriorityHigh` | 骨架，尚未调用 Pitch/Yaw service |
| `AutoAimTask` | 2 ms | `osPriorityAboveNormal` | 骨架 |
| `JudgeTask` | 2 ms | `osPriorityNormal` | 骨架，尚未调用 Judge service |

骨架任务不是 bug，而是框架预留。接新业务时，一般在对应任务中增加一次性初始化和周期服务。

## 7. 如何把服务挂进任务

### 7.1 通用写法

任务中不要每轮都 `Init()`。推荐使用局部静态标志：

```cpp
void SomeTask(void* argument)
{
    TaskSpec* task = static_cast<TaskSpec*>(argument);

    static uint8_t initialized = 0U;
    if (initialized == 0U)
    {
        SomeService::service.Init();
        initialized = 1U;
    }

    for (;;)
    {
        SomeService::service.Service(HAL_GetTick());
        Kick(task);
        DelayPeriod(task);
    }
}
```

### 7.2 底盘服务接入示例

头文件：

```cpp
#include "ChassisSP_Task.h"
```

任务示例：

```cpp
void ChassisTask(void* argument)
{
    TaskSpec* task = static_cast<TaskSpec*>(argument);

    Chassis_SP::chassis_sp.Init();
    Chassis_SP::chassis_sp.SetMode(CHASSIS_MODE_STOP);

    for (;;)
    {
        // 上层应在这里根据遥控/键鼠/双板数据设置目标速度和 yaw error。
        Chassis_SP::chassis_sp.Service();
        Kick(task);
        DelayPeriod(task);
    }
}
```

调试时可先用 `CHASSIS_MODE_DEBUG` 给小目标：

```cpp
Chassis_SP::chassis_sp.SetMode(CHASSIS_MODE_DEBUG);
Chassis_SP::chassis_sp.SetTargetVelocity(0.2f, 0.0f, 0.0f);
```

确认方向和 ID 正确后，再接遥控输入。

### 7.3 云台服务接入示例

头文件：

```cpp
#include "GimbalTask.h"
#include "IMUTask.h"
```

IMU 任务示例：

```cpp
void ImuTask(void* argument)
{
    TaskSpec* task = static_cast<TaskSpec*>(argument);

    IMU::imu.Init(&IMU_UART);

    for (;;)
    {
        IMU::imu.Service(HAL_GetTick());
        Kick(task);
        DelayPeriod(task);
    }
}
```

云台任务示例：

```cpp
void GimbalTask(void* argument)
{
    TaskSpec* task = static_cast<TaskSpec*>(argument);

    Gimbal_Pitch::pitch.Init();
    Gimbal_Yaw::yaw.Init();

    for (;;)
    {
        const imu_t& imu = IMU::imu.GetData();
        Gimbal_ImuFeedback_t fb = {};
        fb.pitch_deg = imu.pit;
        fb.yaw_deg = imu.yaw;
        fb.pitch_speed_deg_s = imu.wy;
        fb.yaw_speed_deg_s = imu.wz;
        fb.valid = IMU::imu.Online() ? 1U : 0U;

        Gimbal_Pitch::pitch.SetImuFeedback(fb);
        Gimbal_Yaw::yaw.SetImuFeedback(fb);

        Gimbal_Pitch::pitch.Service(HAL_GetTick());
        Gimbal_Yaw::yaw.Service(HAL_GetTick());

        Kick(task);
        DelayPeriod(task);
    }
}
```

注意：当前 Yaw 逻辑回正阶段使用编码器；回正结束后会切到 IMU 反馈。如果 `fb.valid == 0`，Yaw 会保护停机。

### 7.4 发射服务接入示例

头文件：

```cpp
#include "ShootTask.h"
```

任务示例：

```cpp
void ShootTask(void* argument)
{
    TaskSpec* task = static_cast<TaskSpec*>(argument);

    Shoot::shoot.Init();

    for (;;)
    {
        Shoot::shoot.Service(HAL_GetTick());
        Kick(task);
        DelayPeriod(task);
    }
}
```

发射机构涉及摩擦轮、拨弹、热量和卡弹保护，上电调试时先关闭弹丸和高转速目标，逐步验证。

## 8. CAN 设备管理

`User/Components/CANBus` 是统一 CAN/FDCAN 管理器。

它负责：

- 初始化并启动 FDCAN1/2/3。
- 配置接收过滤。
- 在 ISR 中把硬件 FIFO 数据压入软件队列。
- 在 `CAN_Service()` 中分发接收帧。
- 管理 `CAN_Device_t` 注册表。
- 检测设备离线并调用 offline callback。
- 发送时按总线加互斥锁，避免多任务同时操作同一路 FDCAN。

典型流程：

```cpp
CAN_Init();

static CAN_Device_t device = {};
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

重要约定：

- `CAN_Device_t` 不能是临时局部变量，生命周期必须覆盖整个运行过程。
- `rx_id` 是你要接收的反馈 ID，不是控制 ID。
- 注册设备后，必须有任务持续调用 `CAN_Service()`，否则收不到反馈回调。
- 同一个设备如果没有反馈，`online` 会为 0，offline callback 会把输出置零。

## 9. DJI 电机使用说明

文件：

- `User/Components/Motor/MotorTask_DJI.h`
- `User/Components/Motor/MotorTask_DJI.cpp`

支持：

- DJI 3508
- DJI 2006
- DJI 6020

基础使用：

```cpp
Motor_DJI motor;

motor.Init(DJI_3508,
           1U,
           10.0f, 0.0f, 0.0f,  // speed PID
           0.0f, 0.0f, 0.0f);  // angle PID

motor.EnablePositionLoop(0U);
motor.targetSpeed = 1000.0f; // rpm
motor.Handle();
```

位置串级：

```cpp
motor.EnablePositionLoop(1U);
motor.targetAngle = 30.0f; // deg
motor.Handle();
```

ID 规则：

| 电机 | 反馈 ID | 控制 ID |
|---|---|---|
| 3508 / 2006, ID 1-4 | `0x200 + id` | `0x200` |
| 3508 / 2006, ID 5-8 | `0x200 + id` | `0x1FF` |
| 6020, ID 1-4 | `0x204 + id` | `0x1FF` |
| 6020, ID 5-8 | `0x204 + id` | `0x2FF` |

不要手写这些 ID，优先使用：

```cpp
Motor_DJI::GetFeedbackRxId(DJI_6020, YAW_ID);
Motor_DJI::GetControlTxId(DJI_6020, YAW_ID);
```

打包规则：

- DJI 控制帧一个 ID 里有 4 个电机槽位。
- 同组多个电机要先清一个 8 字节数组，再分别 `PackData()`，最后只发一次。

```cpp
uint8_t tx_data[8] = {0};
Motor_DJI::ClearTxFrame(tx_data);

motor1.PackData(tx_data);
motor2.PackData(tx_data);
motor3.PackData(tx_data);
motor4.PackData(tx_data);

CAN_SendFrame(bus, Motor_DJI::GetControlTxId(DJI_3508, 1U), 0U, tx_data, 8U);
```

## 10. DM 电机使用说明

文件：

- `User/Components/Motor/MotorTask_DM.h`
- `User/Components/Motor/MotorTask_DM.cpp`

DM 电机有两个容易混淆的 ID：

- `MasterID`：反馈帧 ID，用于 `CAN_Device_t.rx_id`。
- `CAN_ID`：电机接收命令的 ID。

模式：

- `DM_Motor_MIT`
- `DM_Motor_POS`
- `DM_Motor_SPD`
- `DM_Motor_FPV`

初始化示例：

```cpp
Motor_DM motor;
motor.Init(DM_Motor_SPD, MY_DM_MASTER_ID, MY_DM_CAN_ID);

static CAN_Device_t can = {};
can.bus = CAN_ChannelToType(MY_MOTOR_CAN_CHANNEL);
can.rx_id = motor.MasterID;
can.tx_id = motor.CAN_ID_Tx;
can.is_ext = 0U;
can.device_ptr = &motor;
can.rx_callback = DmRxCallback;
can.offline_callback = DmOfflineCallback;
can.offline_timeout_ms = MOTOR_LOST_TIMEOUT;

CAN_RegisterDevice(&can);
```

发送时建议显式使用当前 `motor.CAN_ID_Tx`：

```cpp
motor.targetSpeed = 20.0f; // rad/s
motor.Handle();

uint8_t tx_data[8] = {0};
Motor_DM::ClearTxFrame(tx_data);
motor.PackData(tx_data);

CAN_SendFrame(can.bus, motor.CAN_ID_Tx, 0U, tx_data, motor.tx_len);
```

使用前通常需要清错和使能：

```cpp
motor.CmdClearError();
motor.PackData(tx_data);
CAN_SendFrame(bus, motor.CAN_ID_Tx, 0U, tx_data, motor.tx_len);

motor.CmdEnable();
motor.PackData(tx_data);
CAN_SendFrame(bus, motor.CAN_ID_Tx, 0U, tx_data, motor.tx_len);
```

## 11. 底盘服务 Chassis_SP

文件：

- `User/Services/ChassisCtrl/ChassisSP_Task.h`
- `User/Services/ChassisCtrl/ChassisSP_Task.cpp`

能力：

- 四轮速度闭环。
- 全向轮 / 麦克纳姆运动学。
- 停止、跟随、小陀螺、调试直驱模式。
- 平移和旋转限幅。
- 根据轮速估算底盘实际速度。

底盘类型在 `chassis_params.h` 中选择：

```cpp
// #define MECANUM_CHASSIS
#define OMNI_DIRECTIONAL_CHASSIS
```

主要接口：

```cpp
Chassis_SP::chassis_sp.Init();
Chassis_SP::chassis_sp.SetMode(CHASSIS_MODE_DEBUG);
Chassis_SP::chassis_sp.SetTargetVelocity(vx, vy, wz);
Chassis_SP::chassis_sp.SetYawErrorDeg(yaw_error_deg);
Chassis_SP::chassis_sp.Service();
Chassis_SP::chassis_sp.Stop();
```

调试顺序：

1. 空载确认四个电机反馈在线。
2. `CHASSIS_MODE_DEBUG` 下给很小 `vx`，确认轮子方向。
3. 调整 `FL/FR/BL/BR_MOTOR_ID` 和电机安装方向。
4. 调 `CHASSIS_MOTOR_PID_*`。
5. 再接遥控和 `FOLLOW` 模式。

## 12. 云台服务 Gimbal_Pitch / Gimbal_Yaw

文件：

- `User/Services/GimbalCtrl/GimbalTask.h`
- `User/Services/GimbalCtrl/GimbalTask.cpp`

能力：

- DJI 6020 Pitch / Yaw 控制。
- 编码器回零。
- IMU 反馈闭环。
- Pitch 重力/弹簧补偿预留。
- 小陀螺补偿预留。

主要接口：

```cpp
Gimbal_Pitch::pitch.Init();
Gimbal_Yaw::yaw.Init();

Gimbal_Pitch::pitch.SetMode(GIMBAL_MODE_REMOTE);
Gimbal_Yaw::yaw.SetMode(GIMBAL_MODE_REMOTE);

Gimbal_Pitch::pitch.SetImuFeedback(fb);
Gimbal_Yaw::yaw.SetImuFeedback(fb);

Gimbal_Pitch::pitch.AddTargetAngle(delta_pitch);
Gimbal_Yaw::yaw.AddTargetAngle(delta_yaw);

Gimbal_Pitch::pitch.Service(HAL_GetTick());
Gimbal_Yaw::yaw.Service(HAL_GetTick());
```

重要注意：

- `PITCH_ID` 和 `YAW_ID` 必须和实际 6020 ID 一致。
- 如果 Pitch 和 Yaw 在同一条 CAN 上，两个 ID 不能相同。
- 回正能动，只说明电机反馈和编码器路径基本通了。
- 回正后如果 IMU 无效，Yaw / Pitch 可能进入保护停机。
- 如果临时不用 IMU，需要把 `UpdateFeedback()` 改成继续使用编码器反馈。

## 13. 遥控 Remote

文件：

- `User/Components/Remote/RemoteTask.h`
- `User/Components/Remote/RemoteTask.cpp`

流程：

```cpp
Remote::remote.Init(&REMOTE_UART);

for (;;)
{
    Remote::remote.Service(HAL_GetTick());

    if (Remote::remote.Online() && Remote::remote.DataAvailable())
    {
        const RemoteData_t* rc = Remote::remote.GetData();
        // 使用 rc->Joystick_Left / Switch_* 映射控制指令
    }
}
```

遥控组件只负责接收、解析和在线状态，不直接决定底盘或云台模式。模式切换应在上层任务里根据开关状态完成。

## 14. 双板通信 BoardLink

文件：

- `User/Components/BoardLink/BoardLinkTask.h`
- `User/Components/BoardLink/BoardLinkTask.cpp`
- `User/Config/params/board_link_params.h`

用途：

- 底盘板把遥控、裁判、底盘状态发给云台板。
- 云台板把 yaw/pitch、控制模式、键鼠/自瞄状态发给底盘板。

基本流程：

```cpp
BoardLink_ChassisToGimbal::link.Init(CAN_ChannelToType(CAN_BUS_BOARD_LINK_CHANNEL));
BoardLink_ChassisToGimbal::link.RegisterTx(CAN_ID_C2G_RC1, 1U, PackRc1, user);
BoardLink_ChassisToGimbal::link.RegisterRx(CAN_ID_G2C_CTRL, BOARDLINK_GIMBAL_OFFLINE_MS, UnpackGimbalCtrl, user);

for (;;)
{
    BoardLink_ChassisToGimbal::link.Service(HAL_GetTick());
}
```

`RegisterTx()` 只登记如何打包，真正周期发送在 `Service()` 里完成。`RegisterRx()` 会内部注册 `CAN_Device_t` 到 CANTask。

## 15. HealthMonitor

文件：

- `User/Services/HealthMonitor/HealthMonitor.h`
- `User/Services/HealthMonitor/HealthMonitor.cpp`

它负责框架级软件健康监控：

- 任务是否按时运行。
- 任务是否超时未踢心跳。
- 任务栈水位是否危险。
- 全局 fault bitmap。

任务创建时，`TaskManager` 会注册任务：

```cpp
task.health_id = HealthMonitor::monitor.RegisterTask(task.name, timeout_ms, task.handle);
```

任务循环里调用：

```cpp
Kick(task);
```

设备级 watchdog 仍由各组件负责：

- 电机：`MOTOR_LOST_TIMEOUT` + `CAN_Device_t::offline_callback`
- IMU：`IMU_WATCHDOG_TIMEOUT_MS`
- Remote：`REMOTE_WATCHDOG_TIMEOUT_MS`
- Judge：`JUDGE_WATCHDOG_TIMEOUT_MS`

将来启用硬件 IWDG 时，建议只在系统健康时喂狗：

```cpp
if (HealthMonitor::monitor.IsHealthy())
{
    // HAL_IWDG_Refresh(&hiwdg);
}
```

## 16. 推荐整车调试顺序

不要一次打开所有业务逻辑。建议：

1. 上电后确认电源输出、RTT 日志、系统不复位。
2. 构建并烧录正确目标：`ChassisBoard` 或 `GimbalBoard`。
3. 只跑 `CanTask`，确认无 BusOff。
4. 注册一个电机，确认反馈回调和 `everRx`。
5. 给单电机小目标，确认方向和 PID。
6. 接底盘四轮，先 `CHASSIS_MODE_DEBUG` 小速度。
7. 接遥控，映射到底盘目标速度。
8. 接云台 Pitch/Yaw，先编码器回正，再接 IMU。
9. 接双板通信，让底盘跟随云台 yaw。
10. 接发射，先摩擦轮，再拨弹，再热量/卡弹保护。
11. 接裁判、UI、功率限制。
12. 最后打开硬件 IWDG。

每接入一个模块，检查：

- 任务心跳正常。
- 设备在线状态正常。
- CAN 没有 BusOff。
- 栈水位安全。
- 电机反馈值、目标值、输出值符合预期。
- 急停/掉线保护能把输出置零。

## 17. 常见问题

### 17.1 任务创建了，电机不动

检查任务循环里是否真的调用了业务 `Service()`。当前很多任务默认只是骨架。

### 17.2 电机注册了，但没有反馈

检查：

- `CAN_Service()` 是否持续运行。
- `rx_id` 是否是反馈 ID。
- `bus` 是否和实际 CAN 通道一致。
- FDCAN 线序、终端电阻、波特率是否正确。
- 电机 ID 是否冲突。

### 17.3 云台能回正，之后停住

回正阶段用编码器，回正后默认用 IMU。检查：

- `IMU::imu.Service()` 是否在跑。
- 是否调用 `SetImuFeedback()`。
- `Gimbal_ImuFeedback_t.valid` 是否为 1。

### 17.4 Pitch 和 Yaw 反馈混乱

检查 `PITCH_ID` 和 `YAW_ID`。同一条 CAN 上的 6020 ID 不能相同。

### 17.5 底盘板上创建 Yaw 任务后，底盘和云台都不动

这个框架是双板架构。底盘板不应直接控制云台电机。云台电机控制应在 `GimbalBoard`，底盘板通过 `BoardLink` 获取云台状态。

## 18. 继续阅读

- 电机接入细节：`User/Components/Motor/MOTOR_INTEGRATION_GUIDE.md`
- 底盘快速接入：`User/Services/ChassisCtrl/ChassisSP_QuickStart.md`
- CAN 管理器：`User/Components/CANBus/CANTask.h`
- 任务入口：`User/App/Tasks/TaskManager.cpp`
- 板级硬件映射：`User/Config/params/board_params.h`
