# TsingYun_Electronic_Control_Framework

青云战队电控组通用框架，基于STM32H723与FreeRTOS。

祝大家调车顺利🥰🥰😋😋

## 文档

[**Wiki链接**](https://github.com/TsingYun-RoboMaster/TsingYun_Electronic_Control_Framework_RTOS/wiki)

本仓库的文档由GitHub Wiki统一管理。

[**电控工具仓库**]([https:/](https://github.com/TsingYun-RoboMaster/Electronic_Control_Toolsets)): Skills等

使用脚本一键将Wiki, Skills同步到当前目录下:

```bash
# 仓库目录下执行
python Tools/sync_wiki.py
```

## 注意事项

使用CubeMX重新`Generate Code`后，需要执行以下脚本，回退CubeMX对某些文件的覆盖:

```bash
./Tools/after_cubemx_generate.bat  # Windows
bash Tools/after_cubemx_generate.sh  # Linux
```