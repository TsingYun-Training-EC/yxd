# Motor 电机控制

## 模型

### 架构

每个电机的控制分为如下三个部分：

- 电机驱动 (Driver): 收发CAN帧，解析数据
- 控制算法 (Controller): 接收反馈，给出控制指令
- 通用功能: 多圈角度解算，零点设置，反馈源切换等；连接驱动与控制算法

每个电机对象是上述三部分的组合。其中电机驱动和控制算法的类型可自由选择，通用功能由`Motor`类统一提供。

### 约定

- 通用单位:
    - 力矩 (N·m)
    - 角度 (deg)
    - 转速 (rpm)


- 单圈角度: 范围 [0, 360)
- 多圈角度: 无范围，随旋转圈数累积；如正转两圈后为720


- 力矩 (Torque): 电机输出力矩 (N·m) (推荐使用)
- 原始值 (Intensity): 电机输出原始值，与力矩呈线性关系；单位由电机驱动定义 (仅为兼容性而保留，不推荐使用)

## 快速上手

### 参数填写

#### 驱动层 - DJI

```cpp
DJI_Motor_Para_t driver_para = {
    .motor_type = DJI_Motor_Type::DJI_6020,  // 电机型号
    .can_type = CAN_TYPE_1,                  // 总线编号
    .motor_id = 1                            // 电调ID (1~8)
};
```

电调ID可以看电调/电机上的指示灯闪烁次数。

程序会自动检查同一条总线上的电机ID是否相互冲突。

#### 驱动层 - DM

```cpp
DM_Motor_Para_t driver_para = {
    .can_type = CAN_TYPE_1,  // 总线编号
    .can_id = 0x01,          // CAN ID
    .master_id = 0x02,       // Master ID
    
    .PMAX = 12.5664,
    .VMAX = 30.0,
    .TMAX = 10.0
};
```

其中CAN ID，Master ID见DMTool参数配置页面，请注意保证同一条总线上的电机不要相互冲突。

`PMAX`, `VMAX`, `TMAX`见DMTool参数配置页面，务必保证与实际参数一致。

需要多圈转动的电机，务必配置`PMAX = 12.5664`，否则会导致编码器角度读取异常。

#### 通用参数

```cpp
Motor_Para_t motor_para = {
    .reverse = false,                 // 反转电机方向
    .encoder_zero_pos = 0,            // 编码器零点 (deg, 0~360) (减速前)
    .reduction_rate = 1,              // 减速比
    
    .use_ext_speed_feedback = false,  // 是否使用外部速度反馈
    .use_ext_angle_feedback = false,  // 是否使用外部角度反馈
    
    .use_angle_limit = true,          // 是否启用软件限位
    .angle_limit_min = -25.0,         // 限位角度下限 (deg, 对应编码器角度, [-360, 360])
    .angle_limit_max = 30.0           // 限位角度上限 (deg, 对应编码器角度, [-360, 360])
};
```

`reverse`可以使电机在软件层面反转(包括反馈值、控制输出)。

减速比不影响编码器角度，影响控制反馈角度/速度等。

软件限位:

- 仅对直接给出力矩的控制算法生效 (其他情况下将被忽略)
- 对编码器角度进行限位 (考虑正方向、零点)
- 限位原理: 角度小于下限时，只允许输出正向力矩；角度大于上限时，只允许输出负向力矩
- 限位区间 $[L, R]$ 应满足: $0 < R - L < 360, R, L \in [-360, 360]$

注: 电机名称在调用`motor.Init()`函数时传入。名称只用于日志记录，可选但推荐。

#### 控制参数

控制参数含义由具体控制算法定义。请参考对应参数结构体的注释。

### 电机接入流程

- 确认通信正常
- 标定电机正方向 (`motor_para.reverse`)
- 标定编码器零点
    - DJI电机: 调节`encoder_zero_pos` (该值受`reverse`影响；务必先标定正方向)
    - DM电机: 建议直接使用DMTool调试工具标定零点
- 设置软件限位 (若需要)
- 填写减速比
- 编写控制逻辑，调节控制参数

### 代码使用

```cpp
// 定义电机 (全局变量)
// Motor<驱动类型, 控制算法类型>
// Motor类的生命周期必须为全局
Motor<DJI_Motor_Driver, PID_Controller> test_motor{}; // DJI电机驱动，PID控制

// 初始化电机
// driver_para和control_para的类型与你选择的驱动&控制算法类型有关
// 参数具体内容，请参见对应的结构体定义
// driver_para: 电机驱动参数 (CAN总线，ID，型号等)
// motor_para: 电机通用参数 (反转方向，编码器零点，反馈源类型等)
// control_para: 控制算法参数 (PID等)
// name: 电机名称 (可选，用于日志记录)
test_motor.Init(driver_para, motor_para, control_para, "Test Motor");

// 在Task中:
test_motor.target.angle = 10; // 设置控制目标
test_motor.Service(now_ms); // 执行控制

// 读取电机反馈
float angle = test_motor.feedback.angle; 

// 失能状态下：电机无输出，控制算法不工作，反馈数据正常更新
bool enabled = test_motor.Enabled(); // 判断电机是否使能
test_motor.SetEnabled(false or true); // 失能/使能电机

// 电机不在线时：控制算法不工作，反馈数据不更新
// 电机掉线后重新上线时，会自动重置控制算法
bool online = test_motor.Online(); // 判断电机是否在线 (通讯正常)

// 动态刷新控制算法参数
motor.RefreshPara(new_control_para);
```

也可以分开处理反馈数据和控制，这种写法下，不再需要调用`motor.Service()`函数。

```cpp
motor.Service_Feedback(now_ms); // 更新反馈

// 处理电机反馈...

motor.Service_Control(now_ms); // 执行控制 (必须先调用Service_Feedback)
```

## 电机驱动

### `DJI_Motor_Driver` DJI电机驱动

### `DM_Motor_Driver` DM电机驱动

## 控制算法

若要实现新的Controller，建议以`PID_Controller`为模板，参照注释实现所有`public`成员即可。

### `Torque_Controller` 纯力矩控制

无控制算法，用户直接给出电机的输出力矩。

### `PID_Controller` PID控制

PID控制算法，包含 速度环 / 位置+速度双环 两种模式，可在运行时切换。

PID底层实现采用中科大版本。

启用/关闭角度环: `motor.target.enable_angle_loop = true or false;`。 启用角度环瞬间，会将目标位置与实际位置对齐，以防电机突然疯转。

支持力矩前馈/速度前馈。具体逻辑：输出力矩=速度环输出+力矩前馈；速度环输入=角度环输出+速度前馈。可用于实现重力补偿，小陀螺补偿等逻辑。

### `MIT_Controller` MIT控制

使用DM电机时，会利用电机内自带的MIT控制器；使用DJI电机时，则在单片机上进行MIT闭环计算。

注意：使用MIT模式控制DM电机时，如果你的MIT参数是利用DMTool调试电机测出的，请不要直接构造MIT参数结构体，而是使用
`MIT_Para_From_DM(dm_kp, dm_kd)`进行转换。这是因为我们的MIT参数单位与DMTool中的不同。
