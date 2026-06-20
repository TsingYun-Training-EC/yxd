# 任务(Task)编写规范

## 基本组成

- `User\...\MyTask\`:
  - `MyTask_Para.h`: 参数定义
  - `MyTask_Data.h`: 数据接口定义 (用于与其他模块交互的数据结构)
  - `MyTask.h/.cpp`: 任务类定义/实现
  - `MyTask.md`: 模块文档

- `User\Config\`:
  - `MyTask_Config.h`: 配置 (若有)

## 说明

### 结构体定义文件 (参数、数据接口)

- 只写参数/数据接口的结构体定义
- 只能包含系统头文件，或其他模块的结构体定义文件
  - 否则容易导致头文件循环依赖，无法通过编译

### 任务类

成员变量:

- 任务参数
- 任务内部状态
- 数据接口 (必须为公开成员，[请参考Messaging模块文档](../../User/Components/Messaging/Messaging.md#用法))

成员函数 (必写，基本组成部分；具体写法见示例):

- `GetTaskPara`返回任务参数
- `Init`初始化函数:
  - 传入参数，初始化任务
  - 上下文类型: 初始化
- `Service`服务函数 (主循环):
  - 定期调用
  - 执行任务处理逻辑
  - 上下文类型: 任务
- `HealthCheck`自检:
  - 不定期，低频调用(<1Hz)
  - 检查任务工作是否正常
  - 发现问题时在日志中记录 (统一使用`warn`等级)
  - 上下文类型: 任务 (但禁止阻塞式操作)

成员函数 (可选):

- `RefreshPara`更新参数
- `Online`外设是否在线

注: 

1. 初始化逻辑不要写在构造函数内，必须写在`Init`函数内（这是为了能严格控制初始化顺序）
2. 任务对象的生命周期: 全局静态（即全局变量），不需要考虑删除/析构等
3. `Service()`函数里可以调用RTOS阻塞式操作；但我们默认它不会阻塞，若你需要调用阻塞式操作，务必修改`timeout`参数，否则可能被自检模块误报。

### 任务参数

`TaskPara`结构体含义:

- `period_ms`: 执行周期 (ms)
  - `Service()`函数的运行周期，不得为0
- `stack_words`: 任务栈大小 (单位: 字长=4Byte)
  - 建议设置为实际用量的两倍以上
  - 使用率超过75%时，会在日志中警告
- `priority`: 优先级
- `timeout`: 服务函数的超时时间 (ms)
  - 一般默认服务函数不阻塞，立即返回
  - 若服务函数有阻塞式操作，应将该值改为最长阻塞时间，或0(允许无限期阻塞)
- `bypass_health_check`: 是否关闭自检 (一般不要)

### 模块文档



## 示例

- `MyTask_Para.h`: `MyTaskPara`结构体定义
- `MyTask_Data.h`: `MyInData`, `MyOutData`结构体定义
- `MyTask.h`: `MyTask`类的定义

```cpp
class MyTask {
public:
    // 数据接口
    Output<MyOutData> my_out{};
    Input<MyInData> my_in{};

public:
    // 任务初始化
    // 参数: 任务参数
    // 上下文: 初始化
    void Init(MyTaskPara para);
    
    // 服务函数 (主循环)
    // 参数: 当前时间
    // 上下文: RTOS任务
    void Service(uint32_t now_ms);
    
    // 自检
    // 返回: 是否正常
    // 若存在异常，在日志记录警告 (warn等级)
    // 上下文: RTOS任务
    bool HealthCheck();
    
    // 获取任务参数
    // 返回: 任务参数结构体
    TaskPara GetTaskPara();
};
```

- `MyTask.cpp`: `MyTask`类的函数实现
- `MyTask_Config.h`:  任务配置

```cpp
#define ENABLE_XXX_FEATURE // 是否启用XXX功能
constexpr size_t MYTASK_BUFFER_SIZE = 64; // 缓冲区大小
```
