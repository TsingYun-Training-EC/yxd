# 电机接入说明

这份文档回答一个问题：在当前工程里想“多驱动一个电机”，除了 `MotorTask_DJI.*` / `MotorTask_DM.*` 这些电机组件本身，还需要在别的地方补哪些东西。

当前电机代码已经把底层能力分好了层：

- `User/Components/Motor/MotorTask_DJI.*`：DJI 3508 / 2006 / 6020，负责解析反馈、本地 PID、打包控制电流。
- `User/Components/Motor/MotorTask_DM.*`：达妙电机，负责协议打包、反馈解析、使能/失能/清错/参数读写命令。
- `User/Components/CANBus/CANTask.*`：统一 CAN 设备注册、接收分发、离线检测、发送。
- `User/Services/*`：真正的业务控制层。新增一个具体电机，通常应该在这里或对应业务模块里写对象、注册、控制逻辑。

所以，大多数情况下你不需要改电机组件文件；你要写的是“这个电机属于哪个业务、在哪条 CAN 上、ID 是多少、目标量怎么给、多久发一次”。

## 新增电机需要补的东西

1. 在参数文件里补硬件映射

建议放在 `User/Config/params/board_params.h` 或对应业务参数文件里：

```cpp
#define MY_MOTOR_CAN_CHANNEL 2U
#define MY_DJI_MOTOR_ID 1U

// 达妙建议分清两个 ID：
#define MY_DM_MASTER_ID 1U  // 反馈帧 ID
#define MY_DM_CAN_ID 5U     // 电机接收控制命令的 ID
```

如果这个电机有 PID、减速比、限幅、零位、方向等业务参数，放到对应的 `*_params.h` 中，不建议散落在 `.cpp` 里。

2. 在业务类或任务里声明电机对象和 CAN 设备对象

DJI 示例：

```cpp
#include "CANTask.h"
#include "MotorTask_DJI.h"

class MyService
{
private:
    Motor_DJI motor_;
    CAN_Device_t motor_can_{};
};
```

达妙示例：

```cpp
#include "CANTask.h"
#include "MotorTask_DM.h"

class MyService
{
private:
    Motor_DM motor_;
    CAN_Device_t motor_can_{};
};
```

3. 写接收回调和离线回调

CANBus 只负责按 `rx_id` 分发，不会自动解析电机协议。你需要把收到的 8 字节数据转交给电机对象。

DJI：

```cpp
static void DjiRxCallback(void* device, const CAN_Frame_t* frame)
{
    if ((device == nullptr) || (frame == nullptr))
    {
        return;
    }

    Motor_DJI* motor = static_cast<Motor_DJI*>(device);
    motor->RxFromCAN((uint8_t*)frame->data);
}

static void DjiOfflineCallback(void* device)
{
    if (device == nullptr)
    {
        return;
    }

    Motor_DJI* motor = static_cast<Motor_DJI*>(device);
    motor->targetSpeed = 0.0f;
    motor->targetAngle = motor->realAngle;
    motor->Setzeroputput();
}
```

达妙：

```cpp
static void DmRxCallback(void* device, const CAN_Frame_t* frame)
{
    if ((device == nullptr) || (frame == nullptr))
    {
        return;
    }

    Motor_DM* motor = static_cast<Motor_DM*>(device);
    motor->RxFromCAN((uint8_t*)frame->data);
}

static void DmOfflineCallback(void* device)
{
    if (device == nullptr)
    {
        return;
    }

    Motor_DM* motor = static_cast<Motor_DM*>(device);
    motor->SetZeroOutput();
}
```

如果你担心 `frame->dlc < 8`，可以像 `ShootTask.cpp` 那样先拷贝到本地 8 字节数组并补零。

4. 在初始化函数里初始化电机并注册 CAN 设备

DJI：

```cpp
void MyService::Init()
{
    motor_.Init(DJI_3508,
                MY_DJI_MOTOR_ID,
                10.0f, 0.0f, 0.0f,  // speed PID
                0.0f, 0.0f, 0.0f); // angle PID
    motor_.EnablePositionLoop(0U);  // 速度模式填 0，位置串级填 1

    memset(&motor_can_, 0, sizeof(motor_can_));
    motor_can_.bus = CAN_ChannelToType(MY_MOTOR_CAN_CHANNEL);
    motor_can_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_3508, MY_DJI_MOTOR_ID);
    motor_can_.tx_id = Motor_DJI::GetControlTxId(DJI_3508, MY_DJI_MOTOR_ID);
    motor_can_.is_ext = 0U;
    motor_can_.device_ptr = &motor_;
    motor_can_.rx_callback = DjiRxCallback;
    motor_can_.offline_callback = DjiOfflineCallback;
    motor_can_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;

    CAN_RegisterDevice(&motor_can_);
}
```

达妙：

```cpp
void MyService::Init()
{
    motor_.Init(DM_Motor_SPD, MY_DM_MASTER_ID, MY_DM_CAN_ID);

    memset(&motor_can_, 0, sizeof(motor_can_));
    motor_can_.bus = CAN_ChannelToType(MY_MOTOR_CAN_CHANNEL);
    motor_can_.rx_id = motor_.MasterID; // 注意：注册接收用 MasterID
    motor_can_.tx_id = motor_.CAN_ID_Tx;
    motor_can_.is_ext = 0U;
    motor_can_.device_ptr = &motor_;
    motor_can_.rx_callback = DmRxCallback;
    motor_can_.offline_callback = DmOfflineCallback;
    motor_can_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;

    CAN_RegisterDevice(&motor_can_);
}
```

达妙的 `CAN_ID_Tx` 会随着模式或命令变化，所以发送时建议用 `CAN_SendFrame()` 显式传 `motor_.CAN_ID_Tx`，不要长期依赖注册时的 `motor_can_.tx_id`。

5. 在周期控制里写目标、调用 `Handle()`、打包并发送

DJI 速度模式：

```cpp
void MyService::Service()
{
    motor_.targetSpeed = 1000.0f; // 单位 rpm，当前组件语义为减速后输出轴
    motor_.Handle();

    uint8_t tx_data[8];
    Motor_DJI::ClearTxFrame(tx_data);
    motor_.PackData(tx_data);

    CAN_SendFrame(motor_can_.bus, motor_can_.tx_id, motor_can_.is_ext, tx_data, 8U);
}
```

DJI 位置串级：

```cpp
motor_.EnablePositionLoop(1U);
motor_.targetAngle = 90.0f; // 单位 deg，当前组件语义为减速后输出轴
motor_.Handle();
```

达妙速度模式：

```cpp
void MyService::Service()
{
    motor_.targetSpeed = 20.0f; // 单位 rad/s
    motor_.Handle();

    uint8_t tx_data[8];
    Motor_DM::ClearTxFrame(tx_data);
    motor_.PackData(tx_data);

    CAN_SendFrame(motor_can_.bus, motor_.CAN_ID_Tx, 0U, tx_data, motor_.tx_len);
}
```

达妙位置速度模式：

```cpp
motor_.SetMode(DM_Motor_POS);
motor_.targetAngle = 45.0f; // 对外单位 deg，内部发送 rad
motor_.targetSpeed = 10.0f; // rad/s
motor_.Handle();
```

达妙 MIT 模式：

```cpp
motor_.SetMode(DM_Motor_MIT);
motor_.SetMitLimits(12.5f, 30.0f, 10.0f); // 按电机参数改
motor_.SetMitControl(20.0f, 1.0f, 0.0f);
motor_.targetAngle = 0.0f;  // deg
motor_.targetSpeed = 0.0f;  // rad/s
motor_.targetTorque = 0.0f; // Nm
motor_.Handle();
```

6. 确保系统里有人周期调用 `CAN_Service()`

电机反馈不是在中断里直接进入 `RxFromCAN()` 的。中断只把帧压进队列，真正分发靠：

```cpp
CAN_Service(1U);
```

这个函数应该放在某个 CAN 任务或系统周期任务里持续调用。否则 `CAN_RegisterDevice()` 注册了也收不到反馈回调，电机对象的 `everRx` 会一直为 0，`Handle()` 会保持零输出或保护停机。

7. 把你的业务 `Init()` / `Service()` 挂到任务系统

当前电机组件不创建 RTOS 任务。新增电机后，你还需要确保：

- 启动时调用你的 `Init()`。
- 周期任务里调用你的 `Service()`。
- 控制周期和 PID 的 `dt` 大致匹配。当前 DJI 初始化里 PID 周期按 `0.001f` 写，默认思路是 1 kHz 控制。

8. 电机方向问题

DJI/DM电机驱动均支持软件层面的反向。配置参数时设置`motor.reverseDirection = true`即可。

上层应用可以统一约定各电机的正方向，不需要提供设置电机正方向的接口。只需在移植上层应用时按需开启/关闭电机反向，确保正方向正确即可。

## DJI 电机特别注意

- `Motor_DJI::Init(type, id, speed_pid..., angle_pid...)` 里的 `id` 是电调逻辑 ID，通常 1 到 8。
- 3508 / 2006 的反馈 ID 是 `0x200 + id`，6020 的反馈 ID 是 `0x204 + id`，建议统一用 `GetFeedbackRxId()`。
- 控制帧一个 ID 里装 4 个电机的输出：
  - 3508 / 2006：ID 1 到 4 发 `0x200`，ID 5 到 8 发 `0x1FF`。
  - 6020：ID 1 到 4 发 `0x1FF`，ID 5 到 8 发 `0x2FF`。
- 多个 DJI 电机在同一组控制帧里时，要先清一个 8 字节数组，再分别 `PackData()`，最后只发一次。
- `targetSpeed / realSpeed` 是 rpm，`targetAngle / realAngle` 是 deg。代码里已经按 `reductionRate` 换算成减速后输出轴语义。
- 如果上层自己做控制，例如云台用 IMU 反馈和补偿电流，可以不调用 `Motor_DJI::Handle()`，直接改 `motor_.intensity` 再 `PackData()`。

## 达妙电机特别注意

- `MasterID` 是反馈帧 ID，用于 `CAN_Device_t.rx_id`。
- `CAN_ID` 是电机接收命令的 ID。
- `CAN_ID_Tx` 是当前要发送的真实 ID，会随 `mode` 或命令变化：
  - MIT：`0x000 + CAN_ID`
  - 位置速度：`0x100 + CAN_ID`
  - 速度：`0x200 + CAN_ID`
  - 力位混控：`0x300 + CAN_ID`
  - 参数读写 / 保存参数：可能使用 `0x7FF`
- 使用前通常要发清错和使能命令：

```cpp
motor_.CmdClearError();
motor_.PackData(tx_data);
CAN_SendFrame(bus, motor_.CAN_ID_Tx, 0U, tx_data, motor_.tx_len);

motor_.CmdEnable();
motor_.PackData(tx_data);
CAN_SendFrame(bus, motor_.CAN_ID_Tx, 0U, tx_data, motor_.tx_len);
```

- 达妙组件不做本地 PID。`Handle()` 的主要工作是把当前目标值按当前模式打包成协议帧。
- 达妙的速度单位是 `rad/s`，扭矩单位是 `Nm`。`targetAngle` 对外写 `deg`，打包时会转成 `rad`。
- `SetMitLimits()` 要和电机内部的 `PMAX / VMAX / TMAX` 保持一致，否则反馈解析和命令映射都会不准。

## 什么时候才需要改 `MotorTask_*`

一般新增一个已有型号的 DJI 或达妙电机，不需要改 `User/Components/Motor` 的 `.h/.cpp`。

需要改或新增电机组件的情况：

- 接入了全新协议或全新品牌电机。
- 现有 DJI 类型的减速比、扭矩系数、ID 规则不适配。
- 达妙反馈格式或控制格式和当前代码不一致。
- 需要把通用能力沉到底层，例如统一的电机温度保护、速度滤波、输出斜坡等。

如果只是多一个底盘轮、拨弹轮、摩擦轮、云台轴，优先在 `User/Services` 和 `User/Config/params` 里补业务代码。

## 接入检查清单

- 硬件 CAN 通道在 `board_params.h` 里定义清楚。
- 电机 ID 没有和同一条总线上的其它设备冲突。
- `CAN_Init()` 已在系统启动阶段调用。
- 有任务周期调用 `CAN_Service()`。
- 新电机对象和 `CAN_Device_t` 生命周期足够长，不能是函数里的临时局部变量。
- 已调用 `CAN_RegisterDevice()`，并检查 `rx_id` 是否是反馈 ID。
- DJI 已设置合适 PID 和是否启用位置环。
- 达妙已完成清错、使能，发送时使用 `motor.CAN_ID_Tx` 和 `motor.tx_len`。
- 周期控制里有 `Handle()`、`PackData()`、`CAN_SendFrame()`。
- 离线回调能把目标和输出置零。
- 上电初期先小目标测试，确认方向、单位、限幅和零位都正确。

