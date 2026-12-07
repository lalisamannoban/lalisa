# 扶桑拧盖机械臂上位机

上位机使用 Python 3.9+ 标准库。命令行和 Web 控制台共用设备控制、工艺编译和状态机。

```powershell
python Host/fusang_ui.py --simulate
python Host/fusang_host.py --simulate run capping_demo --dry-run
python Host/fusang_host.py --simulate run capping_demo --yes
```

控制台默认监听 `127.0.0.1:8765`。打开网页后选择后端并连接。`--config` 优先于 `FUSANG_DEVICE_CONFIG`，默认读取 `Host/config/device.json`。相对 DLL 路径和桥接器路径以该配置文件所在目录为基准。Linux 使用已经配置好波特率的 SocketCAN 接口。Windows 下，64 位 Python 配合 32 位驱动时先运行 `Host/bridge/build_bridge.ps1`。实机工艺请使用对位后的点位表。

工艺入口注册在 `definitions/protocols/manifest.json`。流程可以用 `{"ref":"模块名"}` 引用模块，用 `"point.<name>"` 取当前轴的绝对坐标，或用 `type: loop`、`count`、`steps` 声明循环。`params` 提供变量，字段中的 `${变量名}` 会在编译时替换。并行组接受 2 至 4 个不同运动通道。示教点位覆盖同名默认点位，并随实机或仿真的状态目录分别保存。

`axis_pose.json` 记录已确认的反馈，`device_runtime_state.json` 记录运行状态，`flow_checkpoint.json` 记录暂停或中断位置。实机使用 `Host/.state/`，仿真使用 `Host/.simulation/`。续跑从已完成步骤的边界起步，并校验计划摘要及设备当前状态。

## 桥接器标准输入和输出

| 方向 | 行格式 | 行为 |
|---|---|---|
| 输入 | `OPEN [type index channel bitrate]` | 默认 `4 0 0 500000`，成功回复 `OK OPEN` |
| 输入 | `TX S/E <hex_id> <hex_16>` | 发送 8 字节 CAN 帧，`S` 为标准帧，`E` 为扩展帧 |
| 输出 | `RX S/E <hex_id> <hex_16>` | 异步接收 8 字节 CAN 帧，ID 与数据均为十六进制 |
| 输入 | `CLOSE` / `QUIT` | 关闭设备 / 退出进程 |
| 输出 | `ERR <verb> <message>` | 命令或驱动错误 |

`ControlCanBridge.exe --self-test` 可在没有适配器时检查 x86 ABI、500 kbps 双滤波配置和两种帧格式。`--dll` 可传入目标 `ControlCAN.dll` 路径。
