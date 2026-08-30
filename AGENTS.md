# AGENTS.md

一句话介绍项目: 青云RoboMaster战队的机器人电控通用代码框架，负责电子系统控制、运动控制等，基于STM32H7与FreeRTOS。

下文中“你”指AI Agent；“用户”指本框架的研发者和使用者，即RoboMaster电控队员；“车”一般代指机器人。

## 文档

- 请在 Wiki/ 路径下阅读文档
- 文档总索引页为 Wiki/_Sidebar.md
- 若 Wiki/ 目录不存在，使用如下指令一键同步: `python Tools/sync_wiki.py`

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
- 编写或审阅代码前，请调用 tsingyun-coding-standards 技能，以明确本项目的代码规范
- 请你务必仔细阅读开发规范，并严格执行

### 5. 稳定性/鲁棒性优先

- 机器人控制系统对稳定性、鲁棒性要求极高
- 编写代码时应充分考虑异常状态处理，少做假设
- 程序错误按fail-fast原则处理，多写assert
- 异常情况必须可追溯化，例如在日志中记录

## 文件结构

- 文档: Wiki/
- 用户代码: User/
- 工具脚本: Tools/
- 以下目录下为自动生成的代码，一般不用看也不用改: Core/, Drivers/, Middlewares/

## 常用文档

- 如何编写一个新任务: Wiki/Standards/Task.md
- 坐标系约定: Wiki/Standards/Conventions.md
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
