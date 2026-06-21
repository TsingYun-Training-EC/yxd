# AGENTS.md

一句话介绍项目: 青云RoboMaster战队的机器人电控通用代码框架，负责电子系统控制、运动控制等，基于STM32H7与FreeRTOS。

下文中“你”指AI Agent；“用户”指本框架的研发者和使用者，即RoboMaster电控队员；“车”一般代指机器人。

## 文档

- 我们的Wiki作为一个Git子模块挂在本仓库下
- 请在 Wiki/ 路径下阅读文档
- 文档总索引页为 Wiki/Home.md
- 若Wiki子目录不存在或为空，请使用如下命令一键同步: `git submodule update --init --remote --recursive`

## 重要开发原则

### 1. 工作语言: 中文

- 请在以下场景使用中文: 代码注释、文档
- 例外(必须英文，避免编码问题): 字符串、`#pragma region`区域名称

### 2. 兼容性

- 项目涉及团队合作，有多个下游仓库
- 改动现有内容时，尽量不破坏公共接口的兼容性
- 确有需要时，必须明确告知用户: "我的修改可能破坏...接口的兼容性"，获得用户许可

### 3. 如何测试

- 机器人测试涉及硬件，具有一定危险性、复杂性，原则上必须由用户负责
- 你可以指导用户如何测试，告诉用户该给你哪些信息

### 4. 遵循规范

- 开发规范是本项目开发效率与稳定性的保障
- 后文中有一些通用的开发规范，还有更多具体要求在其他文档中
- 请你务必仔细阅读开发规范，并严格执行

### 5. 稳定性/鲁棒性优先

- 机器人控制系统对稳定性、鲁棒性要求极高
- 编写代码时应充分考虑异常状态处理，少做假设
- 异常/故障/错误应当可追溯化，例如: 在日志中记录设备掉线情况、用assert检查参数正确性

## 文件结构

- 文档: Wiki/
- 用户代码: User/
- 工具脚本: Tools/
- 以下目录下为自动生成的代码，一般不用看也不用改: Core/, Drivers/, Middlewares/

详细的分层架构说明，模块与文档索引，请参考: README.md

## 开发规范

### 代码风格

- 总体采用Google风格
- 以可读性、鲁棒性为重
- 一般不需要性能优化，不要为了性能牺牲可读性、鲁棒性

- 命名:
  - 类型, 函数, 文件名: PascalCase
  - 变量, 参数: snake_case
  - 宏, 常量: UPPER_SNAKE_CASE
  - 命名尽可能语义化，不要使用较偏僻的缩写
  - 除循环变量外，不要用i, j等单字母变量名

- 头文件:
  - 统一使用.h后缀名
  - 添加头文件保护宏: `#ifndef MY_HEADER_H`

### 注释与文档

- 类型、函数: Doxygen风格
- 变量等: 可直接写成普通注释，也可采用Doxygen风格
- 逻辑复杂的函数，应通过注释说明实现思路和细节


- 所有文档统一采用Markdown格式编写
- 各模块要有对应的文档，放在Wiki中
- 文档需要: 实现思路、重要参数含义、用法示例

### 日志

- 头文件: `elog.h`
- 语法: `elog_LEVEL("模块名", /* 格式化参数，同printf */);`，其中LEVEL替换为日志等级
- 日志等级:
  - 一般使用: info, warn, error (速率有限，禁止以>10Hz频率输出)
  - 平常关闭: debug, verbose (临时调试用，可根据模块按需开启)

### 临时测试

- 若需要临时写代码测试某模块，请写在: User/App/TestingFunction/TestingFunction.cpp
- 不要在项目里到处乱放
- 临时测试代码禁止提交到Git

### 更多开发规范

以下是针对具体场景的规范文档，请按需参考:

- 如何编写一个新任务: Wiki/Standards/Task.md
- 坐标系约定: Wiki/Standards/Conventions.md

## 常用文档

- 模块与文档总索引: Wiki/Home.md
- 代码架构: Wiki/Structure/Structure.md
- 如何接入现有任务: Wiki/Directions/TaskIntegration.md
- 问题排查指南: Wiki/Problems/Problems.md

## 操作

- 编译: `cmake --build cmake-build-debug`
- 编译单个目标: `cmake --build cmake-build-debug --target <target_name>`
- 代码格式化: `clang-format -style=file --files="<filename>"` (Commit前，务必跑一下格式化)

### 工具: RTT记录器

记录单片机RTT日志，自动连接/重连，自动写入文件，在调试时可以挂在后台。

- 启动: `nohup python ./Tools/rtt_recorder.py &` (无需安装依赖)
- 查看帮助: `--help`
- 记录到: .rtt_logs/

提示: 日志输出内容较多，若你要提取日志进行分析，请用grep等进行过滤，以免浪费token。

## 禁止事项

### 禁止直接操控机器人

机器人测试具有一定危险性，禁止你以任何方式直接操控单片机/机器人，包括烧录、调试等。

### 第三方代码

以下目录存放的是第三方代码，一般不得作任何修改:

```
cmake/
Core/
Drivers/
Middlewares/
```

若确需修改，必须明确告知用户，征得同意。禁止对第三方代码进行格式化。

### CubeMX工程

- .ioc文件是STM32CubeMX的工程文件，禁止你直接修改
- 若有修改需要，请向用户提出建议，由用户手动修改
