# 工具

## RTT记录器

记录单片机RTT日志，自动连接/重连，自动写入文件，调车时可以挂在后台。

- 启动: `python ./Tools/rtt_recorder.py`
- 启动 (挂在后台): `nohup python ./Tools/rtt_recorder.py &`
- 记录到: [`.rtt_logs`目录](../.rtt_logs)
- 命令行参数: 
  - `--port n` 端口 (默认8888)
  - `--filter "regex"` 添加过滤条件 (正则表达式，若设置多个则为“或”关系)
  - `--help` 帮助信息
