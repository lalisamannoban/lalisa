# 扶桑拧盖机械臂 · 重构架构设计规范（V5.0）

本文档是扶桑拧盖机械臂（四代细胞工厂一号臂）V5.0 重构的**唯一架构与协议事实源（Single Source of Truth）**。
固件（`Shared/`、`SoftCode/FS02-00-010_V4.0/`、`SoftCode/FS02-01-021_V4.0/`）、上位机（`Host/`）及测试套件（`tests/`、`Host/tests/`）必须严格遵守本文档的帧格式、状态机、硬件参数与分层边界。

---

## 1. 重构目标与核心原则

1. **下位机只执行原子动作，上位机编排工艺流程**
   - 下位机彻底移除硬编码的复合工艺（原 `HL.c` 中的 `OpenLid()` / `CloseLid()` 及三套盖型 EEPROM 参数）。
   - 所有工位点位、开盖/锁盖/转板流程、重试与暂停断点全部上移至上位机 JSON 声明式编排（参考 `yuanma-main/DEYU_LinuxHost`）。
2. **全面取消外置编码器**
   - 彻底移除 X（总控 `USART6`）、Y（分控 `USART2`）、Z（分控 `USART6`）三路外置 26 位 RS485 磁栅编码器代码、标定原码 EEPROM 与软件速度微调闭环。
   - 位置反馈与定位完全采用**伺服驱动器内置闭环**：
     - **X 轴**：雷赛 `iSV2-RS6020-V24`（RS485 Modbus RTU PR 位置/速度模式，实际位置读 `0x602C:0x602D`）。
     - **Y / Z 轴**：冯哈勃伺服（CANopen CiA 402 PP/PV/HM 模式，实际位置读 `0x6064`）。
3. **简化通信链路：全面采用多通道 CAN RPC v2**
   - 废弃旧版 CAN1 CANopen SDO 影子寄存器 + `0x4005` 魔数提交 + `0x4020` 轮询协议，以及旧版 CAN2 私有帧 `0x01/0x11` 和 `HOST-PLUGIN-FS02-00-010.json` 三处配置同步。
   - **CAN1（上位机 ↔ 总控）与 CAN2（总控 ↔ 分控）统一采用同一套 CAN RPC v2 协议**：单帧 29 位扩展 ID 直接下发动作，内置会话代号、序号幂等去重、异步 `A0/A1/A2/A3` 应答与心跳看门狗。
4. **解除过度限制，支持多执行器并发**
   - 废弃全机单槽互斥限制：将执行机构拆分为 **4 个独立通道**（`CH_X`、`CH_Y`、`CH_Z`、`CH_GRIP`）外加 `CH_CONTROL` 控制通道。
   - 上位机既可单步顺序执行，也可**同时下发多个不同通道指令**（例如开盖/锁盖时并发执行 `Z_MOVE_ABS` 与 `GRIP_ROTATE_REL` 实现同步拧盖）。
   - 下位机仅保留**最小必要硬件安全底线**：急停/停止锁存、断联看门狗、驱动故障检测、原点开关防撞、已回零轴绝对定位软限位；**未回零时允许相对点动、读位置、设零与回零**，不再阻止调试。

---

## 2. 系统拓扑与硬件资源分配

```mermaid
flowchart LR
  subgraph Host["上位机 Host/ (Python 3 零第三方依赖)"]
    UI["CLI / Web 面板 (8765)"]
    SVC["services (目录/预检/控制)"]
    RT["runtime (单步与并行引擎、流程执行器)"]
    PR["protocol (CAN RPC v2 与仿真板模型)"]
    TR["transport (ControlCAN 32位桥接 / SocketCAN / 仿真)"]
    UI --> SVC --> RT --> PR --> TR
  end

  subgraph Master["总控板 FS02-00-010 (STM32F405RGT6, Board=1)"]
    M_LINK["can_link (CAN1 上行 + CAN2 下行)"]
    M_APP["master_app (路由 + 状态汇总)"]
    M_X["leadshine_x (USART3 57600 RS485 + PA5 SW1)"]
    M_LED["ws2812 (PA6 TIM3_CH1 DMA1_Stream2)"]
    M_LINK --> M_APP
    M_APP --> M_X
    M_APP --> M_LED
  end

  subgraph Slave["分控板 FS02-01-021 (STM32F405RGT6, Board=2)"]
    S_LINK["can_link (CAN2 上行)"]
    S_APP["slave_app (YTask / ZTask / GripperTask)"]
    S_FH["faulhaber_drv (CAN1 1Mbps 节点 Y=2 / Z=1 + PB15/PB14)"]
    S_HL["hl_gripper (USART3 115200 RS485 慧灵 Z-ERG)"]
    S_LINK --> S_APP
    S_APP --> S_FH
    S_APP --> S_HL
  end

  TR <-->|"CAN1 500kbps CAN RPC v2"| M_LINK
  M_LINK <-->|"CAN2 500kbps CAN RPC v2"| S_LINK
```

### 2.1 硬件外设与引脚清单（严禁随意改动 CubeMX 物理引脚）

| 板卡 | 外设/引脚 | 用途 | 参数/极性 | 备注 |
|---|---|---|---|---|
| **总控 FS02-00-010** | `CAN1` (`PA11/PA12`) | 上位机总线 | **500 kbps**, `Prescaler=6, BS1=10TQ, BS2=3TQ, SJW=2TQ`, FilterBank=0 | 开启 `AutoRetransmission` 与 `AutoBusOff` |
| **总控 FS02-00-010** | `CAN2` (`PB12/PB13`) | 板间总线 | **500 kbps**, `Prescaler=6, BS1=10TQ, BS2=3TQ, SJW=2TQ`, FilterBank=14 | `SlaveStartFilterBank=14` |
| **总控 FS02-00-010** | `USART3` + `PB1` (`RS485_EN`) | 雷赛 iSV2 X 轴伺服 | 57600 8N1, 从站 ID `1`, Modbus RTU | DMA TX + IDLE DMA RX |
| **总控 FS02-00-010** | `PA5` (`SW1`) | X 轴原点接近开关 | 默认低有效（可通过参数动态配置极性） | 预留端子 `P207`，支持传感器寻零或手动设零 |
| **总控 FS02-00-010** | `PA6` (`TIM3_CH1`, `DMA1_Stream2`) | 22 颗 WS2812B 灯带 | 800 kHz PWM+DMA | 总亮度限流，防止 K7805 1A 过载 |
| **总控 FS02-00-010** | `I2C1` + `M24C64` | X 轴运动参数持久化 | 器件地址 `0xA0` | 仅存速度/加减速/方向/行程/开关极性，不再存编码器原码 |
| **总控 FS02-00-010** | `USART6` | ~~旧 X 编码器~~ | **停用** | 不再初始化与轮询 |
| **分控 FS02-01-021** | `CAN2` (`PB12/PB13`) | 板间总线（对接总控） | **500 kbps**, `Prescaler=6, BS1=10TQ, BS2=3TQ, SJW=2TQ`, `FilterBank=14` | `SlaveStartFilterBank=14`，CAN1 使用 Bank 0 |
| **分控 FS02-01-021** | `CAN1` (`PA11/PA12`) | 冯哈勃伺服总线 | **1 Mbps**, `Prescaler=2, BS1=16TQ, BS2=4TQ, SJW=3TQ`, FilterBank=0 | Node `2` (`0x602`/`0x582`) = Y 轴；Node `1` (`0x601`/`0x581`) = Z 轴 |
| **分控 FS02-01-021** | `PB15` (`SW1`) | Y 轴原点槽型开关 | **高电平有效** (`GPIO_PIN_SET`) | 端子 `P201` |
| **分控 FS02-01-021** | `PB14` (`SW2`) | Z 轴原点槽型开关 | **低电平有效** (`GPIO_PIN_RESET`) | 端子 `P202` |
| **分控 FS02-01-021** | `USART3` + `PB1` (`RS485_EN`) | 慧灵 Z-ERG-20-100 旋转夹爪 | 115200 8N1, 从站 ID `1`, Modbus RTU | DMA TX + IDLE DMA RX |
| **分控 FS02-01-021** | `I2C1` + `M24C64` | Y/Z 轴运动参数持久化 | 器件地址 `0xA0` | 移除编码器原码与开盖/锁盖工艺区 |
| **分控 FS02-01-021** | `USART2` / `USART6` | ~~旧 Y/Z 编码器~~ | **停用** | 不再初始化与轮询 |

---

## 3. 统一通信协议：多通道 CAN RPC v2

### 3.1 帧标识与会话握手（沿用 `yuanma-main/Shared/protocol/rpc.h` 位布局）

- **板号定义**：
  - `RPC_BOARD_MASTER = 1`（总控板 `FS02-00-010`）
  - `RPC_BOARD_SLAVE  = 2`（分控板 `FS02-01-021`）
- **协议版本**：`RPC_VERSION = 2`
- **时序常量**：
  - `RPC_HEARTBEAT_MS = 250`（每 250 ms 发一次心跳）
  - `RPC_TIMEOUT_MS = 2000`（超过 2000 ms 无有效主机帧/心跳，自动触发链路断联停机）
- **标准帧握手（11 位 `StdId`，`DLC = 8`）**：
  - 请求 `StdId = 0x700 | board`：`[nonce3, nonce2, nonce1, nonce0, RPC_VERSION, 0, 0, 0]`（`nonce != 0`，大端）
  - 应答 `StdId = 0x710 | board`：`[nonce3, nonce2, nonce1, nonce0, generation, board_state, fault_code, RPC_VERSION]`
    - `nonce == 0` 表示板卡刚重启/未连接的主动信标。
    - `RTC->BKP18R` 存魔数 `0x46533035`。`RTC->BKP19R` 的低 8 位存本板 generation，启动和接受新会话时递增，`255` 回绕至 `1`。高 24 位存板间 HELLO nonce 计数。两者均跳过零。
- **扩展帧业务报文（29 位 `ExtId`，`DLC = 8`）**：
  - `bit 28`：`1`（`RPC_MARKER = 0x10000000UL`）
  - `bit 27`：`0` 请求 / `1` 回复（`RPC_REPLY_BIT = 0x08000000UL`）
  - `bit 26..12`：15 位递增序号 `sequence`（`1..32767`；`0` 专供心跳 `0xF8`）
  - `bit 11..4`：8 位会话代号 `generation`
  - `bit 3..0`：4 位板号 `board`

### 3.2 应答阶段与结果码

```c
typedef enum {
    RPC_ACCEPTED  = 0xA0, /* 命令已准入，正在异步执行 */
    RPC_COMPLETED = 0xA1, /* 执行成功，payload[1..7] 携带业务结果 */
    RPC_REJECTED  = 0xA2, /* 准入阶段拒绝（未执行动作），payload[2] 为 RpcResult */
    RPC_FAILED    = 0xA3, /* 执行中途失败/被取消/故障，payload[2] 为 RpcResult */
    RPC_PROGRESS  = 0xA4, /* 可选进度回报 */
    RPC_HEARTBEAT = 0xF8  /* sequence=0 心跳请求与状态回复 */
} RpcPhase;

typedef enum {
    RPC_OK           = 0,
    RPC_BUSY         = 1, /* 目标通道已有动作在途 */
    RPC_NOT_READY    = 2, /* 未回零(仅限绝对定位)/分控离线/驱动未使能 */
    RPC_RANGE        = 3, /* 目标坐标、速度或参数越界 */
    RPC_FAULT_LOCKED = 4, /* 处于停止或故障锁存态，需先 CMD_RECOVER */
    RPC_BAD_COMMAND  = 5, /* 不支持的命令码或参数冲突 */
    RPC_STALE        = 6, /* 会话未建立、generation 不匹配或序号过期 */
    RPC_CANCELLED    = 7, /* 被 CMD_STOP 取消 */
    RPC_TIMEOUT      = 8, /* 链路或执行超时 */
    RPC_DRIVE_ERROR  = 9, /* 伺服/夹爪底层通信失败、报警或堵转 */
    RPC_LIMIT_HIT    = 10 /* 运动途中意外触发原点/限位保护 */
} RpcResult;
```

`BoardStatus` 的值依次为 `READY=0`、`BUSY=1`、`STOPPING=2`、`STOPPED=3`、`FAULT=4`。`A0` 与 `A2/A3` 使用 `B1=cmd, B2=result, B3=board_state, B4=fault_code, B5..B7=0`。`A0` 的 `result` 为 0。

### 3.3 多通道并发模型（核心改进）

- 定义 5 个逻辑通道：
  - `RPC_CH_X = 0`（总控本地执行）
  - `RPC_CH_Y = 1`（分控执行）
  - `RPC_CH_Z = 2`（分控执行）
  - `RPC_CH_GRIP = 3`（分控执行）
  - `RPC_CH_CONTROL = 4`（控制/查询/灯光，不占运动通道，随时允许插队）
- `RPC_MOTION_CHANNELS = 4`，`RPC_CACHE_SIZE = 16`。
- `RpcServer` 为 4 个运动通道各维护独立槽位 `int8_t active[4]`（`-1` 表示空闲）。
  - 同一通道并发提交 -> 返回 `RPC_REJECTED / RPC_BUSY`。
  - 不同通道并发提交（如 `CH_Z` + `CH_GRIP`）-> 各自独立准入，分别回复 `A0` 并按各自 `sequence` 异步回报 `A1/A3`！
  - `allocate_record()` 跳过所有 `active[0..3]` 及 `deferred_control` 的槽位，保留在途命令和恢复请求的幂等重发记录。
  - 总控板的下行 `RpcClient`（分控 `board=2`）为 Y/Z/夹爪和常规控制各维护请求槽，并为 STOP 保留独立槽。转发使用非阻塞事件驱动：
  - 收到上位机 Y/Z/GRIP 指令时，总控记录 `upstream_seq <-> downstream_seq`，立刻通过 CAN2 发往分控板；分控板回报 `A1/A3/A2` 时，总控立刻按原 `upstream_seq` 回发 CAN1！

### 3.4 完整命令码与 8 字节载荷规范（多字节统一大端 Big-Endian）

#### A. 系统与控制指令（`RPC_CH_CONTROL`）

| 命令码 | 名称 | 请求载荷 `B1..B7` | `A1` 成功回复 `B1..B7` | 说明 |
|---|---|---|---|---|
| `0xF8` | `CMD_HEARTBEAT` (`seq=0`) | `0` | `B1=board_state, B2=fault_code, B3=busy_mask, B4=homed_mask, B5=sw_mask, B6=slave_online, B7=0` | `busy_mask` bit0..3=X/Y/Z/GRIP；`homed_mask` bit0..3=X/Y/Z/GRIP_INIT；`sw_mask` bit0..2=X/Y/Z 原点开关实时状态 |
| `0xFA` | `CMD_STATUS` | `0` | `B1=0xFA, B2=board_state, B3=fault_code, B4=busy_mask, B5=homed_mask, B6=sw_mask, B7=slave_online` | 同步立即完成 |
| `0xF2` | `CMD_STOP` | `B1=ch_mask` (`0x00` 或 `0x0F`=全机停；bit 0..3 选择通道) | `B1=0xF2, B2=ch_mask, B3=board_state, B4..7=0` | 取消受影响动作（`A3/RPC_CANCELLED`）并优先调度刹停。恢复期间按全机停止执行，回复原请求掩码 |
| `0xE7` | `CMD_FAULT_STOP` | `B1=reason` | `B1=0xE7, B2=reason, B3=board_state, B4..7=0` | 接收板锁存 `BOARD_FAULT`。总控通过 CAN2 向分控转发全机 `CMD_STOP` |
| `0xE9` | `CMD_RECOVER` | `0` | `B1=0xE9, B2=board_state, B3=fault_code, B4..7=0` | 解除总控+分控的 `STOPPED`/`FAULT` 锁存，重新使能各伺服与夹爪（**不强制全机回零**，保留安全状态；若某轴已失步由操作员决定是否回零） |
| `0xE6` | `CMD_RELEASE` | `0` | `B1=0xE6, B2..7=0` | 空闲时优雅释放主机租约，保留已回零标志与当前位置 |
| `0xF4` | `CMD_VERSION` | `0` | `B1=0xF4, B2=5(major), B3=0(minor), B4=0(patch), B5=board_id, B6=RPC_VERSION, B7=0` | 查询固件与协议版本 |
| `0x60` | `CMD_LED_SET` | `B1=mode(0全灯/1单颗), B2=R, B3=G, B4=B, B5=index(0..21), B6..7=0` | `B1=0x60, B2=mode, B3=R, B4=G, B5=B, B6=index, B7=0` | 总控支持。各颜色输入为 0..255，固件按单色上限 85 限幅，回复限幅后的值 |

#### B. 三轴统一原子指令（X=`0x10..0x17` / Y=`0x20..0x27` / Z=`0x30..0x37`）

| 偏移 | X / Y / Z 命令码 | 名称 | 请求载荷 `B1..B7` | `A1` 成功回复 `B1..B7` | 行为与约束 |
|---|---|---|---|---|---|
| `+0` | `0x10 / 0x20 / 0x30` | `*_HOME` | `B1=mode(0传感器寻零/1驱动内回零), B2..B3=speed_rpm(u16, 0=默认)` | `B1=cmd, B2..B5=pos_um(i32=0), B6=1(homed), B7=0` | 模式 0 触发开关后刹车，以半速（至少 1 rpm）退离并设零。开关起步已触发时先退离再回找。模式 1 由 X 驱动执行其回零配置，Y/Z 以 CiA 402 方法 35 将当前位置置零。 |
| `+1` | `0x11 / 0x21 / 0x31` | `*_MOVE_ABS` | `B1..B4=target_um(i32), B5..B6=speed_rpm(u16, 0=默认), B7=flags` | `B1=cmd, B2..B5=actual_pos_um(i32), B6=1, B7=0` | 要求 `homed==1` 且 `0 <= target_um <= max_travel_um`；未回零返回 `RPC_NOT_READY`，超程返回 `RPC_RANGE`。 |
| `+2` | `0x12 / 0x22 / 0x32` | `*_MOVE_REL` | `B1..B4=delta_um(i32), B5..B6=speed_rpm(u16, 0=默认), B7=flags` | `B1=cmd, B2..B5=actual_pos_um(i32), B6=homed, B7=0` | **未回零也允许执行！** 已回零时校验终点不超 `[0, max_travel_um]`；负向接近原点若碰开关立即停并返回 `RPC_LIMIT_HIT`（`flags bit0=1` 允许正向脱离开关）。 |
| `+3` | `0x13 / 0x23 / 0x33` | `*_SET_ZERO` | `0` | `B1=cmd, B2..B5=0, B6=1(homed), B7=0` | 将当前位置设为驱动器 0 点，置 `homed=1`。适用于无开关或手动对零场景。 |
| `+4` | `0x14 / 0x24 / 0x34` | `*_GET_POS` | `0` | `B1=cmd, B2..B5=pos_um(i32), B6=flags(bit0=homed,bit1=sw,bit2=fault), B7=0` | 实时读取伺服内部编码器位置换算 `um`。 |
| `+5` | `0x15 / 0x25 / 0x35` | `*_SET_MOTION` | `B1=param_id, B2..B5=value(i32), B6=save_eeprom(0/1), B7=0` | `B1=cmd, B2=param_id, B3..B6=value(i32), B7=0` | `param_id`: `1`=默认速度(rpm), `2`=加速度, `3`=减速度, `4`=方向符号(+1/-1), `5`=最大行程(um), `6`=原点开关极性(0低/1高), `7`=换算分子(scale_num), `8`=换算分母(scale_den) |
| `+6` | `0x16 / 0x26 / 0x36` | `*_GET_MOTION` | `B1=param_id, B2..7=0` | `B1=cmd, B2=param_id, B3..B6=value(i32), B7=0` | 读取当前轴参数 |
| `+7` | `0x17 / 0x27 / 0x37` | `*_ENABLE` | `B1=action(0失能/1使能/2清报警), B2..7=0` | `B1=cmd, B2=action, B3=drive_ok(0/1), B4..7=0` | 控制伺服使能或清除伺服报警 |

#### C. 慧灵 Z-ERG-20-100 夹爪原子指令（`0x40..0x47`，`RPC_CH_GRIP`）

| 命令码 | 名称 | 请求载荷 `B1..B7` | `A1` 成功回复 `B1..B7` | 对应 Modbus 寄存器 |
|---|---|---|---|---|
| `0x40` | `CMD_GRIP_INIT` | `0` | `B1=0x40, B2=init_state(5), B3..7=0` | 写 `0x0000=1`，轮询 `0x0040==5` |
| `0x41` | `CMD_GRIP_CLAMP` | `B1..B2=pos_0p01mm(u16, 0..2000), B3..B4=speed_0p1mms(u16, 0=不改, 10..1000), B5..B6=current_mA(u16, 0=不改, 150..500), B7=flags` | `B1=0x41, B2=clamp_st(0到位/2夹持), B3..B4=actual_pos_0p01mm(u16), B5..7=0` | 可选写 `0x0004`/`0x0006`，写 `0x0002`(float mm)，轮询 `0x0041` (`0` 或 `2` 完成，`3` 掉落报 `RPC_DRIVE_ERROR`)，读 `0x0042` |
| `0x42` | `CMD_GRIP_ROTATE_ABS` | `B1..B4=angle_0p1deg(i32), B5..B6=speed_dps(u16, 0=不改, 1..1080), B7=current_10mA(u8, 0=不改, 60..200)` | `B1=0x42, B2=rot_st(0到位/4堵转停转), B3..B6=actual_angle_0p1deg(i32), B7=0` | 可选写 `0x000E`/`0x0010`，写 `0x000A`(float deg)，轮询 `0x0048` (`0` 或 `4` 结束)，读 `0x004A` |
| `0x43` | `CMD_GRIP_ROTATE_REL` | `B1..B4=delta_0p1deg(i32), B5..B6=speed_dps(u16, 0=不改, 1..1080), B7=current_10mA(u8, 0=不改, 60..200)` | `B1=0x43, B2=rot_st(0到位/4堵转停转), B3..B6=actual_angle_0p1deg(i32), B7=0` | 可选写 `0x000E`/`0x0010`，写 `0x0014`(float deg)，轮询 `0x0048` (`0` 或 `4` 结束)，读 `0x004A` |
| `0x44` | `CMD_GRIP_GET_STATE` | `0` | `B1=0x44, B2=init_st, B3=clamp_st, B4=rot_st, B5..B6=actual_pos_0p01mm(u16), B7=0` | 读 `0x0040`, `0x0041`, `0x0042`, `0x0048` |
| `0x45` | `CMD_GRIP_GET_ANGLE` | `0` | `B1=0x45, B2=rot_st, B3..B6=actual_angle_0p1deg(i32), B7=0` | 读 `0x0048`, `0x004A` |
| `0x46` | `CMD_GRIP_SET_PARAM` | `B1=param_id, B2..B5=val(i32), B6..7=0` | `B1=0x46, B2=param_id, B3..B6=val(i32), B7=0` | `1`=clamp_speed(0.1mm/s->`0x0004`), `2`=clamp_curr(mA->`0x0006`), `3`=rot_speed(dps->`0x000E`), `4`=rot_curr(mA->`0x0010`), `5`=stall_stop_en(`0x009E`), `6`=stall_sens(`0x009F`), `7`=reset_multiturn(`0x008F=1`), `8`=save(`0x0084=1`), `9`=restore(`0x0085=1`), `10`=motor_enable(`0x0016`) |
| `0x47` | `CMD_GRIP_GET_PARAM` | `B1=param_id, B2..7=0` | `B1=0x47, B2=param_id, B3..B6=val(i32), B7=0` | 读对应寄存器并换算返回 |

---

## 4. 下位机默认标定参数与安全边界

| 轴 | 驱动/节点 | 默认换算比例 (`scale_num / scale_den` units per mm) | 默认方向符号 | 默认行程上限 | 默认速度 / 回零速度 | 原点开关 |
|---|---|---|---|---|---|---|
| **X** | 雷赛 iSV2, Modbus ID 1 | `1000 / 1` pulses/mm（来自原 `RS485.h`） | `-1` | `2000.0 mm` (`2000000 um`) | `600 rpm` / `200 rpm` | `PA5`（默认低有效，可配） |
| **Y** | 冯哈勃 Node 2 (`0x602`) | `245 / 4` (`61.25`) drive units/mm | `-1` | `450.0 mm` (`450000 um`) | `1000 rpm` / `300 rpm` | `PB15` (`SW1`, 高有效) |
| **Z** | 冯哈勃 Node 1 (`0x601`) | `1380 / 1` drive units/mm | `+1` | `230.0 mm` (`230000 um`) | `3000 rpm` / `1000 rpm` | `PB14` (`SW2`, 低有效) |

> **关键设计约定**：
> 1. **禁止使用 `malloc`/`free`**：所有 Modbus/CAN 缓冲使用静态数组（修复原 `RS485.c` 中 `Modbus_FC10_WriteRegisters` 调用 `malloc` 的隐患）。
> 2. **Modbus RTU 必须校验 RX CRC16 与从站地址/功能码**，禁止死循环无超时等待。
> 3. **冯哈勃相对移动**：每次相对定位先读实际位置 `0x6064`，计算绝对目标 `actual + delta_units` 后以绝对位置方式写入 `0x607A`（规避冯哈勃相对模式叠加到旧目标而非当前位置的特性）。
> 4. **CAN1 互斥与并发**。Y/Z 共享 `can1_mutex`。单次 SDO 往返持锁，动作轮询间隔释放，待处理的 Halt 优先获取总线。夹爪任务独占 USART3。
> 5. **急停响应**。链路层立即取消受影响的在途请求，标记驱动取消并优先派发停止任务。总控经 CAN2 转发停止。各任务分别发雷赛 `0x6002=0x0040`、冯哈勃 `0x6040=0x010F` 和 `0x60FF=0`、夹爪 `0x0016=0`。STOP 的 `A1` 表示接收板已处理停机请求，物理停机与时延需测量驱动反馈。板间不可达时，分控依赖 2 s 看门狗，总控会在板间重连后补发全机停止。
> 6. **FreeRTOS 堆空间**：两块板 `configTOTAL_HEAP_SIZE` 均提升至 `32768` 字节（F405 共 128 KB SRAM），并为每个工作任务预留充足栈空间。

### 4.1 固件模块与恢复链路

| 模块 | 实现职责 |
|---|---|
| `Shared/protocol/{commands.h,rpc.c,client.c}` | 命令映射、线格式、幂等缓存、板间请求与重试 |
| `Shared/control/board_state.c` | 状态锁存、恢复和通道掩码 |
| `Shared/stm32/can_link.c` | CAN 帧路由、看门狗、停止优先处理及控制槽 |
| `Shared/stm32/rpc_work.h` | 两板共用任务邮箱，停止优先，使用会话及序号令牌过滤迟到结果 |
| `Shared/stm32/motion_axis.c` | 三轴单位换算、终点限制、EEPROM 双槽参数及位置应答 |
| `Shared/stm32/modbus_rtu.c` | 静态缓冲、DMA 收发、CRC、超时及取消，总控与分控各有一份独立实例 |
| `SoftCode/*/App/` 与 `Drivers_Ext/` | 总控 `master_app`、`leadshine_x`、`ws2812`，分控 `slave_app`、`faulhaber_drv`、`hl_gripper` |

总控先向分控发送 `CMD_RECOVER`。分控通过 `CanLink_DeferRecovery` 占用控制槽，跟踪 `recovering_mask`，Y/Z 和夹爪全部完成才发送 `A1`。总控收到分控成功后，通过同一 API 交给 X 轴任务，等 X 完成才对上位机发送 `A1`。分控离线时回复 `A2/RPC_NOT_READY`。跨板恢复有 8 s 截止时间，心跳和重发不延长该期限。执行失败或超时触发停止并释放控制槽。恢复期间收到 STOP 会停整机、清除令牌及分控的恢复位掩码，迟到的完成回复无法解除锁存。

---

## 5. 上位机架构设计（`Host/`，参考 `DEYU_LinuxHost`）

### 5.1 严格单向分层

```text
ui / cli          fusang_host.py, fusang_ui.py, fusang/ui/{cli,panel}.py
  ↓
services          fusang/services/ (catalog.py, preflight.py, controller.py)
  ↓
runtime           fusang/runtime/ (clock.py, events.py, engine.py, runner.py)
  ↓
state             fusang/state/ (atomic.py, pose.py, runtime_state.py, checkpoint.py)
  ↓
workflow          fusang/workflow/ (schema.py, repository.py, compiler.py)
  ↓
protocol          fusang/protocol/ (rpc.py, codes.py, frames.py, validation.py, simulation.py)
  ↓
transport         fusang/transport/ (backend.py, simulator.py, socketcan.py, controlcan.py, lock.py)
  ↓
config            fusang/config/ (defaults.py, loader.py, model.py)
  ↓
domain            fusang/domain/ (commands.py, errors.py)
```

依赖只能指向同层或下层，允许跨越中间层。设备包使用 Python 3.9+ 标准库。协议层负责帧和单位转换，状态层维护运行状态、位置和断点的持久化，传输层收发 CAN 帧。仿真后端由服务层注入协议层的 `SimulatedBoards` 模型。

### 5.2 Windows USBCAN-II 32 位桥接架构（`Host/bridge/`）

由于 Windows 上本机 Python 为 64 位，而创芯 `ControlCAN.dll` 为 32 位 x86，直接 `ctypes` 加载会报 `OSError: [WinError 193]`。
架构采用**自适应双模式**：
- 若检测到目标 `ControlCAN.dll` 与当前 Python 位宽一致：直接 `ctypes` 调用；
- 若为 64 位 Python + 32 位 `ControlCAN.dll`：自动拉起 `Host/bridge/ControlCanBridge.exe`（由系统内置 `.NET Framework csc.exe /platform:x86` 编译），通过标准输入输出行协议（如 `TX <E|S> <hex_id> <hex_data>` / `RX <E|S> <hex_id> <hex_data>`）透明收发帧。
- **关键修复**：`ControlCanBridge.cs` 中 `InitConfig.Filter = 1`（双滤波，**同时接收 11 位标准握手帧与 29 位扩展 RPC 帧**），正确读写 `NativeFrame.ExtendedFlag`。

### 5.3 工艺编排 Schema（支持顺序步 + `parallel` 并发步）

`Host/definitions/` 采用三层分离：
- `points.json`：命名工位点位（单位 mm，如 `home`、`cap_station_1`、`cap_station_2`、`safe_z`）。
- `modules/*.json`：可复用原子/复合动作模块（如 `home_all.json`、`uncap.json`、`cap.json`）。
- `workflows/*.json`：完整实验/产线流程，引用 `modules` 并支持变量参数与循环。
- `protocols/manifest.json`：流程入口清单，CLI 与 Web 面板自动发现。

**并发步示例（开盖同步上升 + 逆时针旋转）**：
```json
{
  "id": "sync_uncap_lift",
  "title": "边旋转边上升开盖",
  "type": "parallel",
  "actions": [
    { "id": "lift", "type": "move_rel", "axis": "z", "delta_mm": -15.0, "speed_rpm": 800 },
    { "id": "unscrew", "type": "grip_rotate_rel", "angle_deg": -720.0, "speed_dps": 360.0, "current_a": 1.2 }
  ]
}
```
- **预检与编译器保障**：
  - 同一 `parallel` 块内禁止出现两个同通道动作（如同时写两条 Z 轴移动），编译期直接报错；
  - 前向模拟三轴 `homed` 状态与行程上限，提前发现未回零绝对移动或超程错误；
  - `RpcEngine.execute_parallel` 在任一分支拒绝、失败、超时或收到停止事件时下发全机 `CMD_STOP`。`WorkflowRunner` 在后续步骤记录中断位置。

---

## 6. 编译、测试与验收门禁

每次重构迭代必须通过全部 5 项自动化门禁：

1. **C 固件宿主机回归测试**。执行 `python tests/run_c_tests.py`，使用 GCC `-std=c99 -Wall -Wextra -Werror` 编译运行 RPC、命令、板状态、CAN 链路与雷赛 X 轴回零测试。
2. **STM32 双板固件 Keil 实编验证**。执行 `python tools/build_firmware.py --rebuild`，两板须为 **0 Error(s)** 并生成最新的 `.hex` 和 `.axf`。
3. **Windows x86 USBCAN 桥接器**。执行 `powershell -ExecutionPolicy Bypass -File Host/bridge/build_bridge.ps1`，再执行 `Host\bridge\ControlCanBridge.exe --self-test`。
4. **Python 上位机单元测试**：`python -m unittest discover -s Host/tests -t Host -v`（覆盖 RPC 帧编解码、多通道并发引擎、故障注入、Workflow 编译与预检、状态原子写与断点续跑、Web API 与 Bridge 协议测试）。
5. **端到端面板与仿真冒烟**。执行 `python Host/scripts/smoke_panel.py`，再分别以 `--dry-run` 和 `--yes` 运行 `python Host/fusang_host.py --simulate run capping_demo`。

门禁完成后执行 `graphify update .`，同步已变更代码的知识图谱。
