# TsingYun_Electronic_Control_Framework

青云战队电控组通用框架，基于STM32H723与FreeRTOS。

祝大家调车顺利🥰🥰😋😋

## 文档

[**Wiki链接**](https://github.com/TsingYun-RoboMaster/TsingYun_Electronic_Control_Framework_RTOS/wiki)

本仓库的文档由GitHub Wiki统一管理。

为方便AI工具在本地查询文档，我们推荐将Wiki同步到当前目录下。可以使用下面的指令一键同步:

```bash
./Tools/sync_wiki.bat  # Windows
bash Tools/sync_wiki.sh  # Linux
```

## 注意事项

使用CubeMX重新`Generate Code`后，需要执行以下脚本，回退CubeMX对某些文件的覆盖:

```bash
./Tools/after_cubemx_generate.bat  # Windows
bash Tools/after_cubemx_generate.sh  # Linux
```