# Messaging 任务间通信

`Messaging`是一个单发多收的通信模型。

作用:

- 用于并发执行的代码（如RTOS任务、中断函数等）之间的通信，解决数据竞争问题
- 解耦各个模块
  - 只需事先约定好通信格式，即可分头开发
  - 只要通信格式兼容，即可在同一功能的不同实现间无缝切换
- 动态切换控制关系
  - 例如将控制指令话题按需绑定到 遥控器/键鼠/MiniPC，即可实现控制模式的切换
- 隔离测试单个模块
  - 可以方便的替代上游模块，模拟其输出，达到单独测试下游模块的目的
  - 例如可以模拟自瞄三角波，以检验云台控制效果

## 用法

头文件: `Messaging.h`

### 发送方

需要做的事:

- 定义一个`Output<T>`公有成员
- 写入数据
- 设置数据有效期（可选）

推荐给所有数据设置有效期，有利于故障的排查、安全性与稳定性等。

例如当IMU出现异常时，`IMUTask`停止写入数据，超出有效期后，下游的其他任务检测到IMU数据不可用，可做对应处理。云台pitch可以回退到编码器反馈，yaw可以急停以免失控疯转；自检模块可以据此判定IMU故障，反馈在显示屏上，协助队员定位问题和修车。

使用示例:

```cpp
class IMUTask {
public:
    Output<IMU_Data_t> imu_data_out{}; // IMU数据输出
    
    void Handle() {
        ...
        
        // 设置数据有效期:
        // 数据默认永久有效
        // 设置有效期后，到下一次写入时才会生效
        imu_data_out.setExpiry(10); // 设置有效期为10ms
        // or:
        imu_data_out.setNoExpiry(); // 设置数据永久有效
        
        // 写入数据:
        imu_data_out = my_data;
        // or (两种写法等价):
        imu_data_out.write(my_data);
    }
};
```

### 接收方

需要做的事:

- 定义一个`Input<T>`公有成员
- 每次任务执行前调用`refresh()`函数
- 判断数据可用性
  - 数据不可用时，尝试读取数据会报错
- 读取数据
- 当数据有更新时按需计算（可选）

使用示例:

```cpp
class GimbalTask {
public:
    Input<IMU_Data_t> imu_data_in{}; // IMU数据输入
    
    void Handle() {
        // 重要: 任务执行前调用所有 Input 的 refresh() 函数
        imu_data_in.refresh();
        
        // Input<T> 对象的用法类似 const T* 指针
        // 请注意判断数据的可用性，不可用时为“空指针”
        // 也可用 .available() 来判断可用性
        if (imu_data_in != nullptr) {
            // 读取数据
            float yaw = imu_data_in->yaw;
        } else {
            // 数据不可用，做对应处理
        }
        
        // or 仅当数据更新时按需计算:
        if (imu_data_in.updated()) {
            // 只有当发送方写入了新的值后，这里的逻辑才会被执行
        }
    }
};
```

### 上层配置

需要做的事:

- 为每条消息创建一个`Topic<T>`全局变量
- 绑定所有发送方、话题、接收方
- 如有需要，可以动态的绑定/解除绑定
  - 一个话题只能同时绑定一个发送方，否则将引发报错

使用示例:

```cpp
Topic<IMU_Data_t> imu_data_topic{}; // IMU数据 话题全局变量

void User_Init() {
    // 绑定发送方、话题与接收方
    // 格式: output >> topic >> input_1 >> input_2 >> ...;
    imu_task.imu_data_out >> imu_data_topic >> gimbal_task.imu_data_in >> autoaim_task.imu_data_in;
    
    // or:
    imu_task.imu_data_out.bind(imu_data_topic);
    gimbal_task.imu_data_in.bind(imu_data_topic);
    autoaim_task.imu_data_in.bind(imu_data_topic);
    
    // 解除绑定:
    imu_task.imu_data_out.unbind(); // 解除发送方与话题的绑定
    gimbal_task.imu_data_in.unbind(); // 解除接收方与话题的绑定
}
```

## 实现原理

`Topic<T>`是一个双缓冲，采用`std::atomic_bool`作为标志位，读写分开，写入完成后读写缓冲区交换。由此实现无锁的单写多读。

发送方维护一个全局自增的数据版本ID。`Input<T>`在被调用`refresh()`之后，会从双缓冲读取数据，若数据版本有更新，则将新版本拷贝到自身的缓冲区。之后任务执行过程中，都从自身缓冲区内读数据，无数据竞争问题。
