# TaskManager 任务管理

## 任务

任务通常以类的形式定义。任务类不需要继承任何基类，但必须提供如下三个成员函数，否则无法被任务管理器正确处理。

```cpp
class MyTask {
public:
    // 服务函数
    // now_ms: 当前时间 (ms)
    void Service(uint32_t now_ms);
    
    // 自检
    bool HealthCheck() const;
    
    // 返回任务参数
    TaskPara GetTaskPara();
};
```

任务的初始化应当写在一个单独的函数`void Init()`中，而不是在构造函数中实现。`Init()`的参数为任务的具体参数，如PID参数、UART端口号等。

### 服务函数 `Service()`

服务函数包含任务的核心逻辑。它会被定时调用（周期为任务参数中的`period_ms`），运行在RTOS任务上下文中。

#### 栈空间

服务函数使用的栈空间大小上限为任务参数中的`stack_words`(单位为4Byte)。请注意控制栈空间使用，例如避免在栈上创建大型对象（~~英雄就是这么被我整疯的qwq~~）、谨慎使用递归等。

推荐将`stack_words`设为实际使用栈空间的两倍以上。自检模块会记录使用栈空间的最高水位（栈空间使用量的历史最高值），超过警戒值(75%)时会在日志中警告。开发新任务时请留意栈水位安全。

#### 阻塞式操作

服务函数中可以使用RTOS阻塞式操作，例如：

- 延时：`osDelay`
- 队列操作：`xQueueReceive`
- 等待信号量：`xSemaphoreTake`

若你的服务函数包含阻塞式操作，请务必将任务参数中的`timeout`值修改为最长阻塞时间(ms)，或0（无限期阻塞）。

禁止使用HAL阻塞式操作，例如`HAL_Delay`，`HAL_UART_Receive`等。

#### 日志

推荐任务函数将关键信息记录到日志中。

注意：高频记录(>10Hz)的日志必须使用`debug`或`verbose`等级；`info`及以上等级的日志不可记录过于频繁，否则可能导致输出带宽不足，日志内容出现丢失。

### 自检函数 `HealthCheck()`

自检函数检查任务当前的运行状态，一切正常时返回`true`；存在问题时，通过日志反映问题，并返回`false`。

在开启自检功能后，自检函数会被低频定期调用（通常间隔数秒），运行在RTOS任务上下文中。

一些对自检函数的要求：

- 不应对任务执行产生影响
- 不应使用阻塞式操作
- 反馈问题的日志，请使用`warn`等级

### 任务参数

`GetTaskPara()`函数返回任务的参数，在任务注册时被调用。

任务参数结构体定义如下：

```cpp
struct TaskPara 
{
    uint32_t period_ms = 1;                    // 执行周期 (ms)
    uint32_t stack_words = 512;                // 栈大小 (单位：字长，即4Byte)
    osPriority_t priority = kPriorityService;  // 优先级
    uint32_t timeout = 1000;                   // 服务超时时间 (ms)
    bool bypass_health_check = false;          // 是否跳过自检
};
```
