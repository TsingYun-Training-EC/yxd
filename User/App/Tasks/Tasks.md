# 任务注册

[`UserTasks.cpp`](UserTasks.cpp)用来定义和初始化任务、定义任务间通信关系。

## 任务

- 在`Task Instances`区域中，以全局变量的形式定义任务对象。
- 在函数中初始化任务，并用`AddTask()`函数将其添加到任务管理系统。

示例:

```cpp
IMU_CH imu{}; // IMU任务对象

void User_TaskInstance_Init()
{
    // 传入参数 & 初始化
    imu.uart_id = 10;
    imu.Init();
    
    // 注册到任务管理器
    // AddTask(任务对象, "任务名称")
    AddTask(imu, "IMUTask");
}
```

## 任务间通信

- 在`Messaging`区域中，以全局变量的形式定义话题(`Topic<T>`)。
- 在函数中绑定数据输出，话题，数据输入。

示例:

```cpp
Topic<IMU_Data_t> imu_topic; // IMU数据话题

void User_Messaging_Init()
{
    // 定义任务间通信关系 (绑定输出/话题/输入)
    // 输出 >> 话题 >> 输入1 >> 输入2 >> ...
    imu.imu_data_out >> imu_topic >> gimbal.imu_data_in >> autoaim.imu_data_in;
}
```

## 系统任务

以下系统任务在[`SystemTasks.cpp`](SystemTasks.cpp)中初始化，且系统任务的初始化先于用户任务进行。用户一般不应修改这部分代码。

- CAN总线
- 电机驱动 (DJI, DM)
- 自检
- 急停
