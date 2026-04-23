# Chassis_SP 新手上手文档

## 1. 模块概述

`Chassis_SP` 是一个四轮底盘速度控制模块。

- 输入：目标底盘速度 `vx`、`vy`、`wz`，以及偏航误差 `yaw_error_deg`。
- 输出：四个轮电机目标转速 `motor_fl/fr/bl/br.targetSpeed`，并通过 CAN 下发 DJI 电机控制帧。
- 控制流程：模式求解 -> 平移限幅 -> 旋转限幅 -> 轮速解算 -> 电机更新 -> CAN 发送。

核心源码：

- `User/Services/ChassisCtrl/ChassisSP_Task.h`
- `User/Services/ChassisCtrl/ChassisSP_Task.cpp`

---

## 2. 支持的底盘类型与实现功能

底盘类型在 `User/Config/params/chassis_params.h` 通过宏选择：

- `OMNI_DIRECTIONAL_CHASSIS`（全向轮）
- `MECANUM_CHASSIS`（麦克纳姆轮）

兼容说明：`LimitRotationSpeed()` 中已兼容历史拼写 `MECHANUM_CHASSIS`。

两种底盘都实现了这些功能：

- 平移控制（`vx`、`vy`）
- 旋转控制（`wz`）
- 平移 + 旋转混合控制
- 跟随模式闭环（`YAW_FOLLOW_*`）
- 小陀螺模式（未给 `wz` 时使用 `CHASSIS_REMOTE_SPIN_SPEED`）
- 速度与转速保护（`CHASSIS_MAX_SPEED`、`MAX_MOTOR_RPM`）
- 基于轮速反馈的底盘实际速度估计（`GetActualVx/Vy/Wz`）

类型相关部分：

- `DecodeWheelSpeed()` 内部对全向轮和麦轮分别实现了运动学解算与逆解算。

---

## 3. 快速接入步骤（新手）

当前仓库的 `TaskManager.cpp` 还没有把 `Chassis_SP` 接入任务调度，需要你补上初始化和周期调用。

1. 在任务代码中包含头文件：

```cpp
#include "ChassisSP_Task.h"
```

2. 在启动阶段初始化一次：

```cpp
Chassis_SP::chassis_sp.Init();
```

3. 在周期控制任务中（建议 `1ms` 周期）持续调用：

```cpp
// 示例：跟随模式
Chassis_SP::chassis_sp.SetMode(CHASSIS_MODE_FOLLOW);
Chassis_SP::chassis_sp.SetTargetVelocity(vx, vy, wz_cmd);   // m/s, m/s, rad/s
Chassis_SP::chassis_sp.SetYawErrorDeg(yaw_err_deg);         // deg
Chassis_SP::chassis_sp.Service();
```

4. 需要停机时：

```cpp
Chassis_SP::chassis_sp.Stop();
Chassis_SP::chassis_sp.Service();
```

接入注意事项：

- `Service()` 建议固定高频调用（推荐 `1kHz`）。
- `FOLLOW` / `SPIN` 模式下，每个周期都应更新 `SetYawErrorDeg(...)`。
- `yaw_error_deg` 的正负方向要和你的 IMU/云台坐标定义一致。

---

## 4. 控制模式说明

- `CHASSIS_MODE_STOP`：清空目标和指令，输出置零。
- `CHASSIS_MODE_FOLLOW`：偏航误差滤波 + PID 计算 `wz`，保留平移控制。
- `CHASSIS_MODE_SPIN`：保留平移控制；若 `target_wz` 很小则使用默认小陀螺转速。
- `CHASSIS_MODE_DEBUG`：直接使用设置的 `vx`、`vy`、`wz`，不走跟随/小陀螺逻辑。

---

## 5. 可调参数清单

### 5.1 底盘核心参数（`User/Config/params/chassis_params.h`）

| 宏名 | 含义 | 单位 | Chassis_SP 是否直接使用 |
|---|---|---:|---|
| `OMNI_DIRECTIONAL_CHASSIS` / `MECANUM_CHASSIS` | 底盘类型选择 | - | 是 |
| `CHASSIS_MOTOR_SPEED_K` | 底盘线速度到电机转速换算系数 | rpm/(m/s) | 是 |
| `MAX_MOTOR_RPM` | 电机最大允许转速 | rpm | 是 |
| `CHASSIS_WHEEL_BASE` | 轴距 | m | 是 |
| `CHASSIS_WHEEL_TRACK` | 轮距 | m | 是 |
| `CHASSIS_MAX_SPEED` | 平移速度上限 | m/s | 是 |
| `CHASSIS_SPEED_K` | 全局速度缩放系数 | - | 是 |
| `YAW_FOLLOW_KP` / `KI` / `KD` | 跟随模式偏航 PID 参数 | - | 是 |
| `CHASSIS_MOTOR_PID_KP` / `KI` / `KD` | 轮电机速度环 PID 参数 | - | 是 |
| `CHASSIS_REMOTE_SPIN_SPEED` | 遥控小陀螺默认角速度 | rad/s | 是 |
| `CHASSIS_YAW_ERROR_FILTER_ALPHA` | 偏航误差一阶滤波系数 | - | 是 |
| `CHASSIS_KEYMOUSE_SPIN_SPEED` | 键鼠小陀螺默认角速度 | rad/s | 否（本模块未直接使用） |
| `CHASSIS_RC_STICK_TO_VEL_DIV` | 遥控平移映射分母 | - | 否（通常由上层输入映射使用） |
| `CHASSIS_RC_STICK_TO_W_DIV` | 遥控旋转映射分母 | - | 否（通常由上层输入映射使用） |
| `ROTATE_SPEED_K` | 旋转缩放系数 | - | 否（预留） |
| `YAW_ENCODER_MAX` / `YAW_INIT_ERR` | 偏航编码器范围/偏置 | deg | 否（预留） |
| `CHASSIS_WHEEL_RADIUS` / `WHEEL_DIAMETER` | 轮子几何参数 | m | 否（本类未直接使用） |

### 5.2 板级映射参数

来源：`User/Config/params/board_params.h`

- `CAN_BUS_CHASSIS_MOTOR_CHANNEL`：底盘电机 CAN 通道（1/2/3）。
- `FL_MOTOR_ID`、`FR_MOTOR_ID`、`BL_MOTOR_ID`、`BR_MOTOR_ID`：四个轮电机 CAN ID。

这些参数决定 `Chassis_SP` 的 CAN 注册与指令打包目标。

### 5.3 保护相关参数

来源：`User/Config/params/monitor_params.h`

- `MOTOR_LOST_TIMEOUT`：电机离线超时阈值（用于 CAN 设备离线判定）。

---

## 6. 推荐调参顺序

1. 先确认电机 ID 和 CAN 通道映射（`board_params.h`）。
2. 再确认底盘类型宏（`chassis_params.h`）。
3. 标定 `CHASSIS_MOTOR_SPEED_K`（速度与转速换算）。
4. 调轮电机速度环 PID（`CHASSIS_MOTOR_PID_*`）。
5. 调跟随 PID 和滤波（`YAW_FOLLOW_*`、`CHASSIS_YAW_ERROR_FILTER_ALPHA`）。
6. 最后收紧安全上限（`CHASSIS_MAX_SPEED`、`MAX_MOTOR_RPM`、`CHASSIS_SPEED_K`）。
