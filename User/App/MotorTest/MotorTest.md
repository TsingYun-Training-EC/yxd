# MotorTest 电机正弦跟踪测试

培训作业「电控框架 + 电机闭环控制」的测试任务：让一台电机跟踪振幅 30°、周期 3s 的正弦目标，算法可选双环 PID / SMC。

## 文件

| 文件 | 内容 |
|---|---|
| `MotorTest_Config.h` | 测试模式（电机 + 算法）、波形参数、力矩限幅、速度环调试开关 |
| `MotorTest_Para.h` | 参数结构体定义 + 各模式的参数实例（调参改这里） |
| `MotorTest.h/.cpp` | 任务类：参考轨迹生成、控制目标下发、绘图 |
| `MotorTest.md` | 本文档 |

任务注册在 `User/App/Tasks/UserTasks.cpp`，绘图模块名 `MotorTest`。

## 测试模式

同一台电机的驱动只能注册一次（CAN ID 冲突），所以「电机 + 算法」用编译期开关切换：

```cpp
// MotorTest_Config.h：按实验进度选择，四种模式均已验证可编译
#define MOTOR_TEST_MODE MOTOR_TEST_MODE_SMC_4340
```

| 宏 | 组合 |
|---|---|
| `MOTOR_TEST_MODE_PID_6020` | 6020（电流模式）+ 双环 PID |
| `MOTOR_TEST_MODE_PID_4340` | 4340（达妙）+ 双环 PID |
| `MOTOR_TEST_MODE_SMC_4340` | 4340（达妙）+ SMC |
| `MOTOR_TEST_MODE_SMC_6020` | 6020（电流模式）+ SMC |

改完宏重新编译烧录即可，四种组合 + 速度环调试模式均已验证可编译。

## 速度环单独调试

按培训建议「PID 先调速度环，再在此之上调角度环」，提供编译期开关：

```cpp
// MotorTest_Config.h
#define MOTOR_TEST_SPEED_LOOP_ONLY 1   // 1 = 只跑速度环，0 = 正常正弦跟踪
```

置 1 时电机以 `MOTOR_TEST_SPEED_TEST_RPM`（默认 10 rpm，约等于正弦峰值转速 10.5 rpm）匀速转动、
关闭角度环，绘图通道变为 `speed_ref / speed_now / speed_err / torque`，专门用来整定 `speed_pid`。
只对 PID 模式生效；调完务必改回 0 再录视频（启动日志会打一条 `SPEED LOOP ONLY` 警告提醒）。

## 4340 驱动参数

`MotorTest_Para.h` 中两组 4340 参数为 `PMAX=12.5664 / VMAX=10 / TMAX=28`。依据是达妙官方《电机参数配置》教程中「以 4340 为例」的 DMTool 参数设置页实例（教程中 PMAX 12.5664 与 CAN Timeout 2000 被红圈标出）。**不要沿用网络参数表或 Wiki 示例里 4310 时代的旧值**；现场仍以 DMTool「读参数」读出的实际值为最终准绳，两边必须一致。

这三个值参与 MIT 帧的线性归一化，**必须与 DMTool 写入电机的一致**：

- `PMAX` 错 → 角度解算整体缩放错（框架要求多圈固定 12.5664）
- `VMAX` 错 → 反馈速度换算错，速度环增益全部失真
- `TMAX` 错 → 力矩指令与反馈力矩都错；代码 TMAX 偏小会导致实际输出偏大

## 控制流程

1. 电机上线后，把**当前角度**记为摆动中心 `center`，先原地保持 `MOTOR_TEST_HOLD_MS`（默认 1s），确认锁得住。
2. 之后按 `θ(t) = center + A·sin(2πt/T)` 输出参考，同时给出解析的角速度、角加速度前馈。
3. 目标下发：
   - PID：`angle = θ`，`speed_ff = θ'`（角度环输出目标转速，速度环输出力矩）
   - SMC：`angle = θ`，`speed = θ'`，`acc = θ''`，`use_target_vel_acc = true`
4. 每个周期绘图：`ref` / `now` / `err` / `torque` 四个通道。

注意：参考轨迹用的是**相对起始位置**的正弦，不依赖编码器零点，所以不用先标零也能跑；但正方向（`reverse`）必须先标定正确，否则误差符号相反，闭环会发散。

## 安全

- 力矩限幅：`MOTOR_TEST_TORQUE_LIMIT_6020`（默认 1.2 N·m，满量程约 2.22）、`MOTOR_TEST_TORQUE_LIMIT_4340`（默认 3.0 N·m，满量程 TMAX=28）。首次调试先改小到 0.5。
- 电机不在线时任务自动失能并暂停，重新上线后重新取中心起振。
- 调试时手不要放在电机臂旋转范围内；6020 力矩很大。
- 单板调试请使用 CLion 的 `SingleBoard` 运行配置：`GimbalBoard`/`ChassisBoard` 编译时会定义 `DUAL_BOARD`，另一块板不在线会被判定为通信急停（`Board comm lost`），全局电机使能一直为 false，电机不会出力。

## 绘图

`Plot_Config.h` 已默认 `PLOT_USE_RTT` + VOFA。RTT 通道 1（二进制绘图）→ TCP **8889**、通道 0（文本日志）→ TCP **8888** 的转发规则写在 **`Tools/rtt_only.cfg`**【框架】，由 `rtt_recorder.py --server` 启动的 OpenOCD 执行。

**本作业的时序**（用「分时」满足组长说的「server 模式不可与 IDE 同时使用」）：

1. CLion 选 `SingleBoard` 点 ▶ **烧录** —— 这个 OpenOCD 命令行末尾带 `-c shutdown`，烧完立即退出，**不会留下 8888 / 8889**；烧录 cfg（`daplink_stm32H723.cfg`）是纯烧录配置，不含 `init` / RTT。
2. **在工程根目录用本地 Python 启动 RTT 服务**：
   ```bat
   cd /d <仓库根目录>
   set "PATH=<OpenOCD安装目录>\bin;%PATH%"
   python Tools\rtt_recorder.py --server
   ```
   若系统 `python` 命令不可用，请替换成本机 Python 解释器的完整路径（需 Python 3）。脚本用 `Tools/rtt_only.cfg` 自己起一个 OpenOCD 并常驻 8888 / 8889；这个窗口同时就是日志与调试指令控制台，出现 `[REC] Connected` 即就绪。
3. **要重烧** → 先在这个终端按 **Ctrl+C** 停掉 `--server`，再去 CLion 点 ▶；烧完再起。两个 OpenOCD 绝不同时跑。

> 只有当你改用 CLion 的 **Debug** 会话（OpenOCD 常驻）时，才用 NORMAL 模式（`python Tools\rtt_recorder.py`，不加 `--server`）去连它。详见指导书 3.1 / 4.3。

上位机用 VOFA+：数据接口 **`TCP客户端`**（不是串口）、IP `127.0.0.1` / 端口 `8889`、数据引擎 **`JustFloat`**，点连接后拖入「波形图」控件并绑定 4 个通道。或另开一个终端用 NORMAL 模式加 `--pj` 转发到 PlotJuggler。

一条帧 = 4 个小端 `float`（`ref / now / err / torque`）+ 帧尾 `00 00 80 7F`，共 20 字节（见 `Plot.cpp::Plot_MakeFrame_Vofa()`）。速度环调试模式下 4 通道变为 `speed_ref / speed_now / speed_err / torque`。

> ⚠️ **VOFA 连上没有曲线，先看日志而不是改 VOFA**：`MotorTest::Service()` 在 `!motor.Online()` 时直接 `return`，**不会调用 `Plot_Set`**，因此 8889 上没有任何帧；`Plot_Service()` 会每 5 s 报一次 `Data unavailable from module(s): MotorTest`。此时 8888 日志必然同时反复刷 `motor TestMotor offline`。**先让电机上线**（供电 / CAN 线接到开发板 CAN1 / 固件模式与台架电机匹配），`motor ls` 变绿后 4 条曲线自动出现。重新烧录不能解决 offline。详见指导书 4.2.4 / 8.1 A。

运行时也可用调试指令 `plot` 查看当前通道含义，`plot MotorTest` 切换绘图模块。
