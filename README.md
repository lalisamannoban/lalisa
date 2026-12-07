# 扶桑拧盖机械臂 V5.0

四代细胞工厂一号臂使用两块 STM32F405RGT6 控制板。固件执行轴移动、回零、夹持、旋转和灯光等原子指令，Python 上位机通过 JSON 编排开盖、锁盖和转板工艺。Z 轴与旋转夹爪可以占用各自的通道并行执行。

## 系统拓扑

```text
Python CLI / Web 控制台
    │ CAN1 · 500 kbit/s · CAN RPC v2
    ▼
总控 FS02-00-010 · Board 1
    ├── USART3 · 57 600 bit/s · Modbus RTU ── 雷赛 iSV2 X 轴
    ├── PA6 / TIM3 / DMA ── 22 颗 WS2812B
    └── CAN2 · 500 kbit/s · CAN RPC v2 ── 分控 FS02-01-021 · Board 2
                                               ├── CAN1 · 1 Mbit/s · CiA 402 ── Y 节点 2 / Z 节点 1
                                               └── USART3 · 115 200 bit/s · Modbus RTU ── 慧灵 Z-ERG 夹爪
```

CAN RPC v2 通过 11 位标准帧握手，业务请求、回复和心跳使用 29 位扩展帧。X、Y、Z 和夹爪分别对应掩码 `0x01`、`0x02`、`0x04` 和 `0x08`。心跳周期为 250 ms，链路看门狗为 2 s。并行步骤中任一路拒绝、失败或超时，或操作员停止流程，上位机发送全机 `CMD_STOP`。故障排除后执行 `CMD_RECOVER` 恢复驱动，仍有效的回零标志会保留。恢复中途的通道停止会提升为全机停止。完整帧布局、安全逻辑和外设参数见 [ARCHITECTURE.md](ARCHITECTURE.md)。

## 仓库结构

| 路径 | 内容 |
| --- | --- |
| [Shared/](Shared/) | CAN RPC 协议与板状态机，共用 CAN、Modbus RTU、轴换算、EEPROM 参数和任务邮箱 |
| [SoftCode/FS02-00-010_V4.0/](SoftCode/FS02-00-010_V4.0/) | 总控固件，负责上行会话、板间转发、X 轴和 LED |
| [SoftCode/FS02-01-021_V4.0/](SoftCode/FS02-01-021_V4.0/) | 分控固件，负责 Y/Z 和夹爪 |
| [Host/](Host/) | CLI、Web 控制台、设备配置、工艺定义、仿真与 Windows x86 桥接器 |
| [tests/](tests/) · [Host/tests/](Host/tests/) | C 宿主机测试与 Python 上位机测试 |
| [tools/](tools/) · `build/firmware/` | Keil 批量构建脚本与本机生成的固件和日志 |
| [Hardware/](Hardware/) · [output/](output/) | PCB 工程、接线图和接口标注 |

## 定位、回零与调试

V5.0 已移除三轴外置 RS485 编码器。X 轴从雷赛 iSV2 的 `0x602C:0x602D` 读取实际位置，Y/Z 从冯哈勃驱动的 CiA 402 `0x6064` 读取实际位置。固件用可持久化的方向、比例和行程参数把驱动单位换算为协议中的整数微米。每次相对定位都从当前实际位置计算终点。

| 轴 | 传感器回零输入 | 默认行程 | 驱动回零 `--mode 1` |
| --- | --- | --- | --- |
| X | 总控 `PA5 / SW1`，默认低有效 | 0–2000 mm | 执行雷赛配置的内部回零 |
| Y | 分控 `PB15 / SW1`，默认高有效 | 0–450 mm | CiA 402 方法 35，以当前位置为零 |
| Z | 分控 `PB14 / SW2`，默认低有效 | 0–230 mm | CiA 402 方法 35，以当前位置为零 |

`home <轴> --mode 0` 使用传感器。若起步时已经压住开关，先退出，再向开关寻零，刹停后低速退离，最后在释放侧设零。`set-zero <轴>` 可在手动对齐后以当前位置设零。未回零时可以读位置和相对点动，绝对移动要求已回零且目标在行程内。触发开关时，正向点动可显式使用 `--allow-switch-exit` 脱离开关。

## Keil 编译与烧录

两块板使用 Keil µVision、ARM Compiler 5.06 Update 5 和 STM32F4xx DFP 2.14.0。工程沿用硬件版本目录名，固件版本通过 RPC `VERSION` 返回 `5.0.0`。

| 板卡 | Keil 工程 | 批量构建输出 |
| --- | --- | --- |
| 总控 | [FS02-00-010_V4.0.uvprojx](SoftCode/FS02-00-010_V4.0/MDK-ARM/FS02-00-010_V4.0.uvprojx) | `build/firmware/FS02-00-010_V4_0.hex` |
| 分控 | [FS02-01-021.uvprojx](SoftCode/FS02-01-021_V4.0/MDK-ARM/FS02-01-021.uvprojx) | `build/firmware/FS02-01-021.hex` |

```powershell
python tools/build_firmware.py --rebuild
# µVision 安装在其他目录时
python tools/build_firmware.py --uv4 'C:\Keil_v5\UV4\UV4.exe' --rebuild
```

1. 脚本默认调用 `D:\keil5\UV4\UV4.exe`。也可分别打开工程，在 µVision 中执行 **Project → Rebuild all target files**，检查两块板均为零错误。
2. 调试器通过 SWD 接到目标板。在 **Options for Target → Debug / Utilities** 选择实际调试器和 STM32F405 Flash 算法。
3. 在对应板卡的工程执行 **Flash → Download**。两块板分别下载后复位，核对总控 `VERSION` 的板号和 `STATUS` 的 `slave_online`。

## 启动上位机

从仓库根目录运行，使用 Python 3.9+ 标准库。默认设备配置为 [Host/config/device.json](Host/config/device.json)，可通过 `--config` 或 `FUSANG_DEVICE_CONFIG` 指定其他文件。

**Windows / USBCAN**

```powershell
powershell -ExecutionPolicy Bypass -File Host/bridge/build_bridge.ps1
.\Host\bridge\ControlCanBridge.exe --self-test
python Host/fusang_ui.py --backend controlcan
python Host/fusang_host.py --backend controlcan query
```

设备类型、编号、通道与 DLL 路径由配置文件指定。64 位 Python 遇到 32 位 `ControlCAN.dll` 时自动启动 x86 桥接器。桥接器与原生后端均接收标准握手帧和扩展业务帧。

**Linux / SocketCAN**

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
python3 Host/fusang_ui.py --backend socketcan
python3 Host/fusang_host.py --backend socketcan query
```

**离线仿真**

```bash
python Host/fusang_ui.py --simulate
python Host/fusang_host.py --simulate run capping_demo --dry-run
python Host/fusang_host.py --simulate run capping_demo --yes
```

Web 控制台默认地址为 `http://127.0.0.1:8765`。连接后可查看状态和位置、点动和回零、示教点位、预检及执行工艺、暂停后续跑、执行停止和恢复。适配器由当前会话独占，使用 CLI 操作同一适配器前先从 Web 控制台断开。

### 常用 CLI 命令

下表中的子命令接在 `python Host/fusang_host.py --simulate` 或相应实机后端选项后。

| 子命令 | 操作 |
| --- | --- |
| `query` · `version` · `list` | 查状态、版本、工艺清单 |
| `home z --mode 0` · `pos z` | 传感器回零、读实际位置 |
| `jog x 1 --speed-rpm 100` · `move x 25 --speed-rpm 100` | 相对点动 1 mm、绝对定位到 25 mm |
| `grip init` · `grip state` · `grip angle` | 夹爪初始化、状态和实际角度 |
| `teach station_a` | 保存当前位置为示教点 |
| `stop` · `stop --ch-mask 0x04` · `recover` | 全机停止、停止 Z 轴、恢复 |
| `run capping_demo --dry-run` · `run capping_demo --preflight` | 离线展开工艺、连接设备做预检 |
| `run capping_demo --yes` · `resume` | 执行工艺、从已验证的暂停边界续跑 |

## JSON 工艺与并行拧盖

[Host/definitions/](Host/definitions/) 下的 `points.json` 定义点位，`modules/*.json` 提供可复用的动作模块，`workflows/*.json` 编排完整流程，`protocols/manifest.json` 登记面板和 CLI 可用的入口。步骤通过 `ref` 引用模块，`point.<名称>` 按当前轴引用坐标，`${参数名}` 做编译期替换。`loop` 使用 `count` 和 `steps` 声明循环。

下面是 [锁盖模块](Host/definitions/modules/cap.json) 中的并行步骤。将它放在模块或流程的 `steps` 数组内，两个分支分别占用 Z 和夹爪通道。编译器允许 2–4 个不同运动通道，组结束后才进入下一步。

```json
{
  "id": "sync_cap_press",
  "type": "parallel",
  "title": "Z 轴下压并顺时针旋转",
  "actions": [
    {"id": "lower_z", "type": "move_rel", "axis": "z", "delta_mm": 15, "speed_rpm": 800},
    {"id": "screw", "type": "grip_rotate_rel", "angle_deg": 720, "speed_dps": 360, "current_a": 1.2}
  ]
}
```

工艺层以 mm、度、mm/s、度/s 和 A 表达参数，协议层转换为整数线格式。样例点位、方向和电流需按实际瓶盖及夹具标定。实机与仿真状态分别保存在 `Host/.state/` 和 `Host/.simulation/`。

## 硬件与历史资料

- PCB、原理图和制造资料见 [Hardware/](Hardware/)。
- 总控、分控、伺服和夹爪的接线与接口见 [扶桑拧盖机械臂接线图](output/扶桑拧盖机械臂_接线图.html)。
- [总控 V4.0 协议与代码说明](SoftCode/FS02-00-010_V4.0/Doc/) 和 [XYZJog V4.0 调试工具](SoftCode/HostTools/XYZJog/) 为历史参考。V5.0 使用 [Host/](Host/) 和 [ARCHITECTURE.md](ARCHITECTURE.md)。
