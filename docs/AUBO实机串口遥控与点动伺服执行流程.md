# AUBO 实机串口遥控与点动伺服执行流程

整理日期：2026-10-25；计算与误差分析补充：2026-10-30；运动学模型推导补充：2026-11-02；DH入门与两关节变换补充：2026-11-04；正运动学过程改为直接矩阵连乘。本文依据当前仓库源码，入口为
[`cartesian_remote_real.launch`](../aubo/aubo_remote_bridge/launch/cartesian_remote_real.launch)。
本文梳理默认 `backend=sdk` 的程序调用、状态机、控制算法、线程时序和参数；不代表完成了新的实机验证。

使用轨迹跟踪节点让末端连续画圆时，见[第 17 节 实机伺服画圆](#17-实机伺服画圆)。

本文的计算分成三个层次：**遥控输入的理想值、当前算法生成的轨迹值、实机测量值**。前两者可以从代码离线复算；第三者需要采集反馈或外部测量，文中的演算数字均不作为实机精度结论。

需要按计算顺序阅读时，可依次查看：第4.7～4.9节的深度/速度/位移换算，第6.7～6.10节的URDF、DH、雅可比与逆解（第6.7.5～6.7.8节按单级矩阵→直接连乘→最终4×4结果组织，第6.7.9节提取六输入六输出列向量，第6.8.3～6.8.5节给出求导过程），第7.4～7.5节的积分和增益，第8.7节的实际下发，以及第15～16节的误差计算和离线复算程序。

## 1. 总体职责与运行链路

这套程序实现末端 XYZ 连续点动：STM32 采集方向、速度和允许运动键，PC 将输入转换为笛卡尔线速度，计算六轴关节速度，平滑积分为位置点，再通过 AUBO SDK 下发。

启动时 SDK 会执行上电、松刹车相关初始化，但点动默认禁用，也不会自动回 HOME。点动需要显式 ENABLE；HOME 是另一个显式运动请求，要求点动禁用。

```mermaid
flowchart TD
    MCU[STM32：采样、校准、菜单、显示] <-->|POLL / INPUT / FEEDBACK| Bridge[cartesian_serial_bridge]
    Bridge -->|TwistStamped：XYZ线速度| Jog[aubo_cartesian_jog]
    Bridge -->|set_enabled / reset / move_home及cancel| Jog
    Jog --> Target[50 Hz：姿态保持、雅可比阻尼逆解、整体限速]
    Target --> Generator[SDK按需回调：每点按5 ms平滑积分]
    Generator --> Check[候选点与制动尾段检查]
    Check --> SDK[DirectSdkBackend：MAC查询、额度控制、批量下发]
    SDK --> Robot[AUBO控制柜与机械臂]
    Robot -->|SDK实时关节推送| Feedback[反馈缓存与健康检查]
    Feedback --> Jog
    Jog -->|控制器状态| Bridge
    Jog -->|sdk_joint_states| Relay[joint_state_publisher]
    Relay -->|joint_states| Bridge
    Relay --> RSP[robot_state_publisher：TF]
```

这里的“伺服”指 PC 持续更新运动目标并输出位置点。电机电流、速度、位置等驱动器内部控制环不在本仓库中实现。该入口使用 KDL 计算运动学、MoveIt 模型进行碰撞检查；默认不启动 MoveGroup 轨迹执行器、MoveIt Servo 或 JTC。

## 2. launch 展开：实际启动什么

```text
cartesian_remote_real.launch
├── aubo_ros_control/launch/cartesian_jog_real.launch
│   ├── aubo_moveit_config/launch/planning_context.launch
│   │   ├── robot_description：URDF / xacro
│   │   ├── robot_description_semantic：SRDF
│   │   └── 关节限位、笛卡尔限制、运动学配置
│   ├── aubo_joint_state_relay：joint_state_publisher
│   ├── robot_state_publisher
│   └── aubo_ros_control/launch/cartesian_jog.launch
│       └── aubo_cartesian_jog_node，节点名 aubo_cartesian_jog
└── aubo_remote_bridge/launch/cartesian_serial_bridge.launch
    └── cartesian_serial_bridge，节点名 cartesian_serial_bridge
```

launch 的包含顺序不是节点就绪屏障。串口桥和控制节点可以在初始化阶段同时运行，运动权限由状态与反馈检查决定。

### 2.1 顶层参数

| 参数 | 默认值 | 传递位置与作用 |
| --- | --- | --- |
| `port` | `/dev/ttyUSB0` | 串口桥私有参数 `~port` |
| `robot_ip` | `192.168.1.2` | 点动节点及其 SDK 后端 |
| `robot_xacro` | `aubo_i5_with_camera.xacro` | 从 `aubo_description/urdf` 加载对应模型 |
| `robot_srdf` | `aubo_i5_with_camera.srdf` | 从 `aubo_moveit_config/config` 加载语义模型 |
| `max_speed_mm_s` | `100.0` | 遥控输入线速度上限，允许 `(0,100]` mm/s |

顶层还固定传入 `panel=false`、串口桥 `joint_states_topic=/joint_states`。
下层实机 launch 默认 `backend=sdk`，原始六轴发布话题为 `/cartesian_jog/sdk_joint_states`，碰撞场景状态话题为 `/joint_states`。

`backend`、`config`、`panel`、`timing_trace_path` 等虽然在下层 launch 存在，但当前顶层没有声明和转发；不能直接给该顶层入口追加这些参数来修改下层行为。

### 2.2 模型与辅助节点

[`planning_context.launch`](../aubo/aubo_moveit_config/launch/planning_context.launch) 加载 URDF、SRDF、规划限位和运动学配置。点动实际使用自己的 KDL 雅可比求解器，加载 MoveIt 运动学配置不等于执行 MoveIt 全局规划。

`aubo_joint_state_relay` 将 SDK 六轴状态汇总为 `/joint_states`。夹爪模型的 `joint1`、`joint2` 以 `zeros={joint1: 0.0, joint2: 0.0}` 提供默认位置，表示模型采用 open 姿态；它们不是实机夹爪反馈，也不产生夹爪执行指令。

`robot_state_publisher` 依据模型和 `/joint_states` 发布 TF。串口桥使用汇总关节话题回传角度，碰撞场景使用该话题补全模型状态；运动控制健康检查仍来自 SDK 实际推送缓存。

带相机模型包含相机安装结构及碰撞几何，但此入口不启动相机驱动、视觉识别或点云建图。

## 3. 程序与源码索引

以下路径相对仓库根目录 `src/`。

| 文件/程序 | 职责 | 关键入口 |
| --- | --- | --- |
| [`aubo_remote_bridge/src/cartesian_serial_bridge.cpp`](../aubo/aubo_remote_bridge/src/cartesian_serial_bridge.cpp) | 遥控授权、ROS接口、离散操作与应答 | `run / receive / tick / halt / publishTwist / feedback` |
| [`aubo_remote_bridge/src/jog_remote_core.cpp`](../aubo/aubo_remote_bridge/src/jog_remote_core.cpp) | 点动轮询、会话切换、使能确认 | `JogPoller::poll / receive`、`JogEnableConfirmation::update` |
| [`aubo_remote_bridge/include/aubo_remote_bridge/posix_serial.hpp`](../aubo/aubo_remote_bridge/include/aubo_remote_bridge/posix_serial.hpp) | Linux termios串口、读写超时、字节解析接入 | `PosixSerial` |
| [`aubo_remote_bridge/src/RemoteProtocol.c`](../aubo/aubo_remote_bridge/src/RemoteProtocol.c) | 公共帧头、CRC、小端编解码 | `Remote_ParseByte / Remote_Encode / Remote_CRC` |
| [`aubo_remote_bridge/src/RemoteJogProtocol.c`](../aubo/aubo_remote_bridge/src/RemoteJogProtocol.c) | 点动 INPUT/FEEDBACK 编解码、字段检查 | `RemoteJog_DecodeInput / EncodeFeedback` |
| [`aubo_remote_bridge/src/remote_core.cpp`](../aubo/aubo_remote_bridge/src/remote_core.cpp) | 此链路复用请求结果缓存、关节名、帧编码 | `Ledger / jointNames / encode`；旧 `Poller` 不是本入口轮询器 |
| [`aubo_ros_control/src/cartesian_jog.cpp`](../aubo/aubo_ros_control/src/cartesian_jog.cpp) | 点动、HOME、状态机、模型与安全检查 | `CartesianJog` |
| [`aubo_ros_control/include/aubo_ros_control/cartesian_jog_common.h`](../aubo/aubo_ros_control/include/aubo_ros_control/cartesian_jog_common.h) | 固定周期平滑器、停止距离估算 | `VelocitySmoother / interpolationSteps` |
| [`aubo_ros_control/src/direct_sdk_backend.cpp`](../aubo/aubo_ros_control/src/direct_sdk_backend.cpp) | SDK启动、推送接收、MAC供点、传输故障锁存 | `connect / jogOutputLoop / queryDiagnosis / healthyAt` |
| [`aubo_ros_control/include/aubo_ros_control/sdk_jog_timing.h`](../aubo/aubo_ros_control/include/aubo_ros_control/sdk_jog_timing.h) | MAC目标缺口、发送预算、生产速率额度 | `SdkJogTiming / SdkPointPacer` |
| [`aubo_ros_control/include/aubo_ros_control/sdk_flow_control.h`](../aubo/aubo_ros_control/include/aubo_ros_control/sdk_flow_control.h) | MAC观测与在途预留、诊断超时 | `SdkFlowControl`，点动选 `SequentialMac` |
| [`aubo_ros_control/include/aubo_ros_control/sdk_tcp_transport.h`](../aubo/aubo_ros_control/include/aubo_ros_control/sdk_tcp_transport.h) | 当前进程SDK套接字的NODELAY/QUICKACK设置 | `configure / prepare` |
| [`aubo_ros_control/include/aubo_ros_control/motion_lease.h`](../aubo/aubo_ros_control/include/aubo_ros_control/motion_lease.h) | 本机运动写入进程互斥 | `MotionLease::acquire` |
| [`aubo_ros_control/include/aubo_ros_control/sdk_io_diagnostics.h`](../aubo/aubo_ros_control/include/aubo_ros_control/sdk_io_diagnostics.h) | 查询/发送批次、耗时与历史快照 | `SdkIoDiagnostics` |
| [`aubo_ros_control/include/aubo_ros_control/motion_timing_trace.h`](../aubo/aubo_ros_control/include/aubo_ros_control/motion_timing_trace.h) | 可选内存时序记录，退出后落盘 | `MotionTimingTrace` |

`aubo_cartesian_jog_node` 将 `cartesian_jog.cpp`、`direct_sdk_backend.cpp`、`visual_servo_common.cpp` 编译进同一个可执行程序。`DirectSdkBackend` 是节点内部对象，不是额外 ROS 节点。虽然复用视觉伺服命名空间及公共类型，本入口不会启动视觉伺服节点，也没有图像误差输入。

## 4. 串口桥：从输入到 ROS 指令

### 4.1 主循环与串口生命周期

`CartesianSerialBridge::run()` 的单次循环为：

```text
ros::spinOnce() 处理状态、关节、action回调
→ tick() 检查看门狗、异步服务结果、使能确认、周期发布
→ 打开串口或等待重试
→ JogPoller决定是否发送POLL
→ 读取并解析串口帧
→ 验证INPUT的字段、session、sequence及响应时限
→ receive() 处理实时输入与离散请求
→ tick()
→ 回传FEEDBACK
```

串口为 `115200 / 8N1 / 无流控`，独占打开。读操作单次 poll 最多等待 10 ms；写操作总预算 50 ms。异常后调用 `halt()`，释放串口，约 1 s 后重新打开并创建新会话。`baud` 虽为节点私有参数，但串口实现只接受 115200，launch 也未开放波特率参数。

ROS回调与串口在桥节点主线程执行；服务调用使用 `std::async`，避免同步服务阻塞串口心跳和取消。HOME action客户端使用主线程回调处理。

### 4.2 轮询与报文检查

| 项目 | 当前实现 |
| --- | --- |
| 外层帧 | `A5 5A`、版本`02`、类型、sequence、长度、payload、CRC |
| CRC | CRC-16/CCITT-FALSE，初值`0xFFFF`，多项式`0x1021` |
| 字节序 | 多字节整数小端 |
| POLL | 类型`0x11`，payload 4字节：PC生成的session |
| INPUT | 类型`0x12`，payload 18字节 |
| FEEDBACK | 类型`0x13`，payload 28字节 |
| 正常轮询间隔 | 约20 ms，同时最多一个未完成POLL |
| 响应有效窗口 | 小于100 ms，必须匹配当前session和sequence |

无效CRC、越界字段、旧session、旧sequence或重复响应不会刷新输入看门狗。
输入从有效退化为未校准/无效、响应超时或sequence用完后，轮询器会更换session。
新session第一帧只建立编号基线，并触发停止/禁用处理，防止恢复连接时执行缓存请求。

### 4.3 输入字段与速度换算

| 字段 | 范围/含义 |
| --- | --- |
| `request_id` | 离散请求编号，非零命令必须搭配非零编号 |
| `command` | 0无请求、1使能、2停止、3HOME、4取消、5复位 |
| `flags bit0/bit1` | 采样有效、校准完成；两者都为1才认为输入有效 |
| `flags bit2` | 允许运动键（deadman/SW）按住 |
| `frame` | 0基坐标系、1工具坐标系 |
| `speed` | 0.1 mm/s为单位，最大1000；方向非零时速度不能为0 |
| `axis[3]` | XYZ各分量`-1000..1000` |

设方向向量为 `a`，串口速度字段为 `s`，桥接限速为 `Smax`：

```text
S = min(s / 10, Smax)                       # mm/s
v = (S / 1000) × a / max(1000, ||a||)        # m/s
```

例如 `s=100, a=(1000,0,0)` 得到 X+ 10 mm/s；`a=(500,0,0)` 得到5 mm/s；`a=(1000,1000,0)` 的合速度仍为10 mm/s。摇杆死区和校准由MCU处理，回中发送精确零。

`publishTwist()` 发布 `geometry_msgs/TwistStamped`，时间戳为当前ROS时间，`frame_id` 使用配置的 `base_link` 或 `tcp_link`，角速度保持为零。
周期发布约50 Hz；`halt()` 还会额外立即发布一次零速度。

只有同时满足以下条件才发非零值：本端 `armed`、输入有效且新鲜、控制器状态新鲜、deadman按住，以及状态为 `ENABLED_IDLE/JOGGING`。

### 4.4 显式使能的两层授权

桥接节点的 `armed_` 与点动节点的 `enabled_` 是两个不同变量。

1. 输入回中、deadman释放，桥已见过中立输入，控制器状态为 `DISABLED`。
2. 发送新的ENABLE编号，桥异步调用 `/cartesian_jog/set_enabled(true)`。
3. 底层检查反馈、平滑器停稳、无故障、碰撞/限位条件以及SDK诊断就绪；`armMotion()`成功后设置 `enabled_`。
4. 服务成功返回时桥仍保持 `armed_=false`，继续发送零速度。
5. 等待服务返回后新收到的 `ENABLED_IDLE` 状态，最多1 s。
6. 确认后设置 `armed_=true`，该ENABLE请求反馈DONE；此后按住deadman才能点动。

等待期间输入离开中立、断链、控制器状态失效/故障、STOP/CANCEL会撤销授权并请求禁用。桥通过代次编号处理迟到的服务结果，避免已停止后又被旧服务成功结果重新授权。

### 4.5 离散请求、去重与停止

相同编号与命令只回放已有结果；同编号更换命令会拒绝并停止。编号倒退会拒绝，uint16前进距离需小于32768。请求缓存 `Ledger` 最多保存64条结果。

STOP/CANCEL优先进入停止路径；ENABLE/HOME/RESET则要求中立、状态新鲜并且没有未完成服务、使能确认、禁用或HOME等冲突操作。BUSY/拒绝的请求不会自动重试，需要新的显式编号。

`halt()` 会撤销 `armed_`、清除中立确认、发布零速度、取消使能确认、取消正在执行的HOME，并安排禁用服务。禁用服务失败后约250 ms再试。
STOP/CANCEL最终应答还会等待控制器新鲜状态为 `DISABLED`、HOME已结束以及禁用事务完成。

### 4.6 回传信息

FEEDBACK包含请求应答、控制器状态、HOME action状态、输入/授权/事务标志、六轴mrad角度、HOME最大关节误差和故障码。关节消息需时间戳有效，且有效期不超过500 ms；缺失或过期的关节通过mask标记无效。

`/remote/cartesian_status` 约10 Hz输出文字状态。FEEDBACK随有效INPUT返回，不是独立的固定10 Hz发送任务。完整逐字节定义见[串口协议](../aubo/aubo_remote_bridge/CARTESIAN_SERIAL_PROTOCOL.md)。


### 4.7 “摇杆深度”如何变成输入值

先区分三个量，避免把“推到一半”直接当作末端走了一半距离：

1. **物理行程深度**：摇杆偏离中心的机械行程或ADC比例，校准与死区处理前的量。
2. **协议深度**：`axis/1000`，已经经过MCU校准、死区、可能的非线性映射；PC实际使用这个值。
3. **末端运动量**：对经过逆解、缩放、平滑后的速度积分，最后还受实机跟随影响。

本仓库的这条桥接链路包含协议和PC端，没有提供对应MCU的ADC采样/深度映射实现。因此下面的ADC公式是**用于说明和核对固件的示例定义**，不是已确认的遥控器固件算法。

例如某12位ADC的中心为 `c=2048`，正端点 `x+=4095`，负端点 `x-=0`，可先作非对称校准：

```text
x >= c：u = (x - c) / (x+ - c)
x <  c：u = (x - c) / (c - x-)
u = clamp(u, -1, 1)
```

若采用5%死区，并将死区外剩余行程重新拉伸为0～100%：

```text
|u| <= δ：d = 0
|u| >  δ：d = sign(u) × (|u| - δ) / (1 - δ)，δ = 0.05
axis = round(1000 × d)
```

| 物理正向深度 `u` | 示例死区后深度 `d` | 示例协议 `axis_x` |
| --- | --- | --- |
| 0% | 0 | 0 |
| 5% | 0 | 0 |
| 10% | 0.052632 | 53 |
| 25% | 0.210526 | 211 |
| 50% | 0.473684 | 474 |
| 75% | 0.736842 | 737 |
| 100% | 1 | 1000 |

因此，“物理50%行程”是否等于 `axis=500` 取决于固件。实验记录应同时保存原始ADC、校准参数、死区算法和实际发出的axis。下文所有“25%/50%深度”均指**协议深度**，即axis为250/500；负方向只改变符号。

设 `a=(ax,ay,az)`，则PC桥输出的合速度为：

```text
ρ = ||a|| / 1000
||v|| = S × min(ρ, 1)                 # mm/s
v方向 = a / ||a||                     # a非零时
```

单轴时就是 `vx=S×ax/1000`。多轴时要按向量计算，不能把每个轴都当成独立满速。例如设定 `S=10 mm/s`：

| `axis=(ax,ay,az)` | 输出 `(vx,vy,vz)`，mm/s | 合速度，mm/s | 说明 |
| --- | --- | --- | --- |
| `(500,0,0)` | `(5,0,0)` | 5 | 单轴50% |
| `(500,500,0)` | `(5,5,0)` | 7.071068 | 范数小于1000，不额外归一化 |
| `(1000,1000,0)` | `(7.071068,7.071068,0)` | 10 | 对角线合速度饱和 |
| `(1000,1000,1000)` | `(5.773503,5.773503,5.773503)` | 10 | 三轴合速度饱和 |
| `(-250,0,0)` | `(-2.5,0,0)` | 2.5 | X负向25% |

### 4.8 不同速度、深度对应的速度与理想前进量

默认桥接上限100 mm/s。以下表格是单轴、未触发其他缩放时的**桥输出速度**，单位mm/s：

| 菜单设定 `S` | 协议speed | 0%，axis=0 | 10%，axis=100 | 25%，axis=250 | 50%，axis=500 | 75%，axis=750 | 100%，axis=1000 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0.1 mm/s | 1 | 0 | 0.01 | 0.025 | 0.05 | 0.075 | 0.1 |
| 1 mm/s | 10 | 0 | 0.1 | 0.25 | 0.5 | 0.75 | 1 |
| 10 mm/s | 100 | 0 | 1 | 2.5 | 5 | 7.5 | 10 |
| 50 mm/s | 500 | 0 | 5 | 12.5 | 25 | 37.5 | 50 |
| 100 mm/s | 1000 | 0 | 10 | 25 | 50 | 75 | 100 |

若启动时设置 `max_speed_mm_s=20`，菜单发来的100 mm/s先被压到20 mm/s，再乘深度；50%深度得到10 mm/s。不能先算出50 mm/s再只按合速度限到20 mm/s，两者在部分深度下不同。

恒定方向、恒定速度时，桥输出对应的理想位移是：

```text
Δp_ideal = v_bridge × T
单轴：L_ideal = S × d × T               # S为mm/s，T为s，L为mm
```

| `S`，mm/s | 深度 | `axis_x` | `vx`，mm/s | 5 ms理想位移，mm | 20 ms理想位移，mm | 1 s理想位移，mm | 2 s理想位移，mm |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 25% | 250 | 0.25 | 0.00125 | 0.005 | 0.25 | 0.5 |
| 10 | 25% | 250 | 2.5 | 0.0125 | 0.05 | 2.5 | 5 |
| 10 | 50% | 500 | 5 | 0.025 | 0.1 | 5 | 10 |
| 10 | 100% | 1000 | 10 | 0.05 | 0.2 | 10 | 20 |
| 50 | 50% | 500 | 25 | 0.125 | 0.5 | 25 | 50 |
| 100 | 75% | 750 | 75 | 0.375 | 1.5 | 75 | 150 |
| 100 | 100% | 1000 | 100 | 0.5 | 2 | 100 | 200 |

这些5 ms位移用于理解速度单位，**不是每个下发点都能立即前进这么多**。启动阶段关节平滑器从零爬升；正常运动也可能因阻尼、奇异值、关节速度与剩余限位空间减速。工具坐标输入时还要积分随姿态变化的 `R(q)v_tool`。

改变深度时应逐段积分。例如同一X+菜单10 mm/s，先25%持续0.4 s，再50%持续0.3 s，最后100%持续0.3 s：

```text
L_ideal = 2.5×0.4 + 5×0.3 + 10×0.3 = 5.5 mm
```

实际日志中使用每次有效速度的保持区间求和 `Σ vk Δtk`；失效、deadman释放或桥撤销授权后的区间取零。单帧输入不表示“走一固定步长”，也不能把轮询包个数直接当成位移。

### 4.9 从串口字段到ROS值的逐项例子

在会话和授权均有效时，X+、10 mm/s菜单、50%协议深度的一帧可具有：

```text
command=0，request_id=0                  # 连续输入，不重复发ENABLE
flags=0x07                             # 有效、已校准、deadman按住
frame=0                                # base_link
speed=100                              # 小端字节 64 00，单位0.1 mm/s
axis=(500,0,0)                         # 小端 F4 01 00 00 00 00
```

`INPUT`的payload偏移10～11是speed，12～17是三个int16轴值，偏移9必须为0；session及外层sequence必须响应当前POLL。该字段片段不是可直接发送的完整帧，完整帧还需帧头、会话、sequence和CRC。

计算为 `S=100/10=10 mm/s`，分母 `max(1000,500)=1000`，于是 `linear.x=0.005 m/s`，其余五个Twist分量均为0。若 `speed=0` 且任一axis非零，协议层直接拒绝，不将它解释成普通零速输入。

## 5. 点动节点初始化与并发结构

### 5.1 `CartesianJog` 构造过程

```text
parameters()：读取并验证参数，创建六个VelocitySmoother
→ initializeModel()：KDL链、FK、Jacobian、MoveIt场景
→ 注册command/state、set_enabled、reset
→ 创建DirectSdkBackend，注册generate回调并连接SDK
→ 创建50 Hz SDK反馈读取定时器
→ 创建10 Hz状态定时器和move_home action server
→ 启动50 Hz控制目标线程
```

模型检查包括：`base_link→tcp_link` 必须恰有六个活动关节，顺序必须匹配 `joint_names`；SRDF存在；MoveIt组存在；配置限位不能超出模型对应限制。模型错误会拒绝启动。

### 5.2 线程与频率

| 执行位置 | 工作 | 默认频率/触发方式 |
| --- | --- | --- |
| 点动主线程 | 监视健康、处理退出流程 | 50 Hz轮询 |
| ROS `AsyncSpinner(3)` | command、服务、action、反馈定时器、状态定时器等回调 | 按事件调度 |
| `control_thread_` | `updateControlTarget()`，计算关节速度目标 | 50 Hz，即20 ms |
| SDK `output_thread_` | 查询MAC、按需生成一批点、同步下发 | 取决于MAC和SDK RPC耗时 |
| SDK实时推送回调 | 接收真实六轴位置并缓存 | SDK/控制柜决定 |
| `readSdk`定时器 | 检查SDK缓存、更新控制反馈并发布六轴状态 | 50 Hz |
| `publishStatus`定时器 | 状态发布、HOME反馈与结果判定 | 10 Hz |

控制目标、平滑器及反馈等共享状态主要由点动节点 `mutex_` 保护。SDK缓存、流控、诊断等另有短锁。50 Hz目标计算与SDK供点仍可能因同一运动状态锁发生等待。

**5 ms是每个轨迹点的模型积分/执行周期，并不表示PC每隔5 ms准时进行一次网络发送。** SDK可能一次生成并发送多个点；批内每次调用生成器都按5 ms推进。RPC耗时不作为积分步长，也不用于判定控制柜已经消费了多少点。

## 6. 点动伺服：输入、姿态保持与逆解

### 6.0 关节角到末端位置、姿态：能否写成6×6矩阵

**六个绝对关节角到末端绝对XYZ、roll、pitch、yaw，不能用固定的6×6系数矩阵直接相乘得到。** 六个输入和六个输出只说明维度都是6，并不说明关系是线性的。将模型尺寸代入，并展开全部位置、姿态函数，完整表达式如下。

输入为 `q=[q1,q2,q3,q4,q5,q6]ᵀ`，按第11节的关节顺序排列，单位rad。为排版定义以下纯三角函数缩写，**23和234表示带符号的角度组合，不表示角度相乘**：

$$
c_i=\cos q_i,\quad s_i=\sin q_i,\qquad
c_{23}=\cos(q_2-q_3),\quad s_{23}=\sin(q_2-q_3),\qquad
c_{234}=\cos(q_2-q_3+q_4),\quad s_{234}=\sin(q_2-q_3+q_4).
$$

$$
\boxed{
\begin{bmatrix}
x\\ y\\ z\\ \mathrm{roll}\\ \mathrm{pitch}\\ \mathrm{yaw}
\end{bmatrix}
=
\begin{bmatrix}
-c_1(0.408s_2+0.376s_{23}+0.1025s_{234})+0.1215s_1+0.214(c_1s_5c_{234}+s_1c_5)\\[3pt]
-s_1(0.408s_2+0.376s_{23}+0.1025s_{234})-0.1215c_1+0.214(s_1s_5c_{234}-c_1c_5)\\[3pt]
0.122+0.408c_2+0.376c_{23}+0.1025c_{234}+0.214s_5s_{234}\\[3pt]
\operatorname{atan2}\!\left(c_6c_{234}-s_6c_5s_{234},\ s_5s_{234}\right)\\[3pt]
\operatorname{atan2}\!\left(-c_6c_5s_{234}-s_6c_{234},\ \sqrt{(c_6c_5c_{234}-s_6s_{234})^2+(c_6s_5)^2}\right)\\[3pt]
\operatorname{atan2}\!\left(s_1(c_6c_5c_{234}-s_6s_{234})+c_1c_6s_5,\ c_1(c_6c_5c_{234}-s_6s_{234})-s_1c_6s_5\right)
\end{bmatrix}}
$$

此式只需代入六个关节角，输出即为基于 `base_link` 的TCP位置（m）与姿态角（rad）。姿态采用 `R=Rz(yaw)Ry(pitch)Rx(roll)`；`atan2`的第一个参数为纵坐标、第二个为横坐标。pitch取 `[-π/2,π/2]` 主值，roll/yaw取atan2主值；pitch恰为±π/2时roll/yaw不能唯一分离，按第6.7.9节的奇异分支约定处理。

这是6×1的非线性函数列向量，对应本文的**理想化DH模型**：`d1=0.122`、`a2=0.408`、`a3=0.376`、`d4=0.1215`、`d5=0.1025`、`d6=0.094`、工具沿末轴Z方向长 `0.12 m`，因此 `ℓ=d6+0.12=0.214 m`。推导见第6.7.7～6.7.9节；原始URDF保留了导出角度的小数近似，其精确计算仍按第6.7.1节连乘。完整刚体位姿的矩阵形式为 `T(q)=A1(q1)…A6(q6)Ttool`，维度是4×4。

例如上述DH模型在 `q=0` 时，`X=[0,-0.3355,1.0085,π/2,0,0]ᵀ`，并非零向量；任何有限常数6×6矩阵A都有 `A×0=0`，因此不能满足 `X=Aq`。即使加上固定偏置，sin、cos与atan2的非线性也无法在全运动范围由常数矩阵表示。

**6×6解析雅可比表达的是局部增量或速度关系，不是上面的绝对位姿关系。** 在当前工作点附近，可以写成：

```text
          [ ∂x/∂q1  ∂x/∂q2  ∂x/∂q3  ∂x/∂q4  ∂x/∂q5  ∂x/∂q6 ]
          [ ∂y/∂q1  ∂y/∂q2  ∂y/∂q3  ∂y/∂q4  ∂y/∂q5  ∂y/∂q6 ]
Ja(q) =   [ ∂z/∂q1  ∂z/∂q2  ∂z/∂q3  ∂z/∂q4  ∂z/∂q5  ∂z/∂q6 ]
          [ ∂φ/∂q1  ∂φ/∂q2  ∂φ/∂q3  ∂φ/∂q4  ∂φ/∂q5  ∂φ/∂q6 ]
          [ ∂θ/∂q1  ∂θ/∂q2  ∂θ/∂q3  ∂θ/∂q4  ∂θ/∂q5  ∂θ/∂q6 ]
          [ ∂χ/∂q1  ∂χ/∂q2  ∂χ/∂q3  ∂χ/∂q4  ∂χ/∂q5  ∂χ/∂q6 ]

速度关系：      X_dot = Ja(q) q_dot
小范围增量：    ΔX ≈ Ja(q0) Δq
局部位姿预测：  X(q) ≈ X(q0) + Ja(q0) (q-q0)
```

每列表示一个关节的变化对六项输出的影响，每行表示一项输出对六个关节的敏感度。关节角与RPY均用rad，XYZ用m，因此前三行系数单位为m/rad，后三行为rad/rad。RPY选取局部连续分支，并要求 `cosθ≠0`。完整位姿关系是非线性的 `X=f(q)`，不能直接写成全局成立的 `X=Aq`；具体函数及Ja与几何雅可比J的换算见第6.7.9节。

**如果输入是末端六维速度，输出是六个关节速度，当前点动程序使用另一个6×6矩阵：**

```text
b = [vx,vy,vz,ωx,ωy,ωz]ᵀ             # 基坐标中的TCP线速度和角速度
Bλ(q) = J(q)ᵀ [J(q)J(q)ᵀ + λ²I6]⁻¹  # 6×6阻尼逆解矩阵
q_dot_raw = Bλ(q) b                    # 六项关节速度，单位rad/s
q_dot_target = s q_dot_raw             # 共同限速比例s，见第6.6节
```

这里J是**几何雅可比**，对应 `b=J(q)q_dot`，其角速度ω不直接等于RPY变化率。Bλ的第i行表示第i个关节对六项任务速度的响应，第j列表示第j项任务速度对六个关节的作用。阻尼逆解一般保留残差，不能保证 `J Bλ=I6`；具体数值演算见第6.9节。

当前遥控器实际只输入XYZ三个速度，后三项由程序根据姿态保持误差生成，因此完整遥控输入并不是六个独立通道。Bλ随生成轨迹的关节位置 `position_` 更新；限速比例s还取决于指令与制动状态，后续平滑、积分和实机跟随也有各自的动态过程。因此，上述6×6矩阵表达的是当前工作点的运动学关系，不能用一个固定矩阵包办整个遥控到实机位姿的执行过程。

### 6.1 输入检查 `command()`

禁用时忽略点动command。使能后必须先收到一次零线速度，才接收后续非零速度。
每条指令还需满足：

- XYZ及角速度均有限，角速度三个分量必须精确为0。
- 坐标系必须等于配置的基/工具坐标系。
- 时间戳非零，年龄不大于 `command_timeout`，未来偏差不超过50 ms。
- 时间戳不能倒退；同时间戳直接丢弃且不刷新看门狗。

无效输入触发 `invalid_or_stale_command`。有效XYZ合速度按 `max_linear_velocity` 再限幅，记录为 `requested_`。

### 6.2 两类关节位置变量

| 变量 | 含义 | 主要用途 |
| --- | --- | --- |
| `position_` | 生成轨迹当前推进到的六轴位置，可能领先实机 | FK、Jacobian、HOME误差控制、下一点积分与制动预测 |
| `feedback_` | SDK反馈经ROS定时器读取的实际位置 | 跟随误差、HOME实际到位、反馈速度估计 |
| SDK `last_position_` | 后端最近追加到发送批次的位置基准 | 下一点连续性与速度/加速度检查；失败后不恢复供点 |

初次SDK生成时，`position_` 由后端传入的起点初始化；连接时该起点来自SDK实时反馈。此后不会每个周期将轨迹位置强行跳回反馈位置。

因此，当前笛卡尔逆解不是简单的“每次用最新实际关节位置重算并覆盖轨迹”。生成端保持轨迹连续，实际反馈负责约束跟随偏差和判断健康/到位。

### 6.3 50 Hz目标更新 `updateControlTarget()`

```text
检查初始化、反馈超时、点动command超时
→ 无故障且未退出：HOME用homeVelocity，点动用desiredVelocity
→ 本次锁等待与计算达到控制周期预算：触发致命计算超时
→ 保存control_target_、更新时间及ready标志
```

控制线程每次从实际周期起点安排下一周期，发生延迟后不连续突发补算多个控制周期。
供点时若活动目标超过 `2×control_period` 未更新，默认40 ms，则触发 `control_target_timeout`。
零输入、禁用、HOME减速、故障或退出时供点目标直接取零，随后仍经过平滑器。

### 6.4 基坐标/工具坐标转换

`desiredVelocity()` 使用 `position_` 计算TCP正运动学 `R,p` 与六维雅可比 `J`。

```text
基坐标输入：v_base = v_input
工具坐标输入：v_base = R × v_input
```

工具坐标方向随当前TCP姿态定义；控制点是模型中的 `tcp_link`，不是固定假定的法兰原点。

### 6.5 姿态保持

每次使能设置 `capture_orientation_=true`。第一次计算非零点动目标时，保存当前生成轨迹TCP姿态为 `hold_rotation_`；零输入阶段不捕获新姿态。

```text
e_R = KDL::diff(R, R_hold)
ω_i = clamp(2.0 × e_R_i, -0.1, 0.1)       # rad/s
twist = [v_base_x, v_base_y, v_base_z, ω_x, ω_y, ω_z]
```

遥控器只输入XYZ，算法仍使用完整六维任务，通过姿态误差回授保持TCP朝向。增益2.0与角速度限幅0.1在源码中固定，不是当前YAML参数。姿态误差依据生成轨迹FK；对真实姿态的保持效果仍取决于跟随和模型精度。

### 6.6 阻尼最小二乘逆解

关节速度计算为：

```text
qdot_raw = Jᵀ × (J × Jᵀ + λ² × I)⁻¹ × twist
λ = dls_lambda = 0.02
```

SDK默认 `adaptive_damping=false`，因此这里使用固定λ；Gazebo默认开启自适应阻尼，离开奇异区后可减小到 `dls_lambda_min=0.002`，不能把本节SDK数值直接套用到Gazebo。源码使用矩阵分解求解而不是显式求逆。FK/Jacobian失败触发 `kinematics_failed`，结果非有限触发 `invalid_joint_velocity`。

随后以同一个比例缩放全部六轴速度，保持原关节速度向量方向：

```text
σ = J的最小奇异值
σ <= 0.008：singularity_stop
scale_sing = min(1, (σ - 0.008) / (0.06 - 0.008))

scale_vel = 各轴 V_i / |qdot_raw_i| 与1的最小值

room_i = 沿当前运动方向到“关节限位减去margin”的剩余角度
scale_limit_i = clamp((room_i - stoppingDistance_i) / 0.10, 0, 1)

qdot_target = qdot_raw × min(scale_sing, scale_vel, 所有scale_limit_i)
```

这里 `0.10` 是源码固定的关节余量缩放尺度，单位rad，不是末端100 mm/s速度。`singularity_slow/stop` 是当前雅可比定义下的数值阈值，不是距离或角度。


### 6.7 依据实际URDF建立机器人运动学模型

**统一参数基准（2026-11-04）。** 本文以仓库 `aubo/aubo_description/urdf/` 下的文件为唯一模型数据来源。六轴几何、零位固定旋转及关节正轴取自 [`arm.xacro`](../aubo/aubo_description/urdf/arm.xacro)；法兰安装关系取自当前默认入口 [`aubo_i5_with_camera.xacro`](../aubo/aubo_description/urdf/aubo_i5_with_camera.xacro)；夹爪和TCP取自 [`jiazhua.urdf`](../aubo/aubo_description/urdf/jiazhua.urdf)。坐标链统一为 `base_link→tcp_link`，长度用m、角度用rad，关节顺序为 `shoulder_joint、upperArm_joint、foreArm_joint、wrist1_joint、wrist2_joint、wrist3_joint`，q使用ROS关节角，不扣除HOME角。

**数值计算保留URDF原始xyz、rpy和axis；第6.7.2节DH表及两张配图是从同一几何提取的标准DH手算近似。** 其中几何长度一致，固定旋转近似为整倍数π/2；不能把这张简化DH表宣称为与原始URDF逐位精确相等的另一套控制模型。需要与KDL/TF对照时，使用第6.7.1节原始URDF连乘，不使用近似闭式公式替代。SDK历史日志和参考图片的尺寸不覆盖URDF，本次也不修改URDF本身或控制柜参数。

#### 6.7.0 建模流程：由DH矩阵直接计算TCP位姿

**先看坐标系在机械臂上的位置。** 下图按本文理想化标准DH模型的全零关节角绘制，仅保留一台机械臂、夹爪及 `{0}～{6}`和TCP坐标轴。三轴颜色为X红、Y绿、Z蓝；坐标系原点以三轴交点为准，其中 `{0}`与 `base_link`重合。DH原点可能位于关节转轴的延长线上，并不一定在关节外壳中心；图中坐标系不能直接当成URDF各link的TF坐标系。

![AUBO机械臂、夹爪与DH坐标系位置的论文简洁版示意图](images/aubo_dh_frames_paper.png)

[可编辑SVG线稿](images/aubo_dh_frames_editable.svg) · [矢量图预览](images/aubo_dh_frames_editable_preview.png) · [编辑说明](images/aubo_dh_frames_editable.README.md)。SVG中的机械臂轮廓、夹爪、坐标轴和文字均可单独编辑；线稿采用同一DH约定，外形作了简化。

当前模型中 `{6}=wrist3_Link=gripper_base_link`，三者原点和方向重合；`gripper_link=tcp_link`位于 `{6}`局部 `+Z`方向120 mm处，方向与 `{6}`相同。TCP是两指之间的工具参考点，不是某一根手指的关节原点；夹爪两个手指的活动支链不参与机械臂到TCP的主链连乘。全零位时 `{6}`原点为 `(0,-0.2155,1.0085) m`，TCP为 `(0,-0.3355,1.0085) m`，所以这120 mm沿基坐标−Y方向展开。图中结构非比例，准确数值以下文矩阵及URDF定义为准。

**本节采用直接矩阵连乘。** 建模顺序为：坐标系定义 → 标准DH参数表 → 六个单级变换矩阵 → 按关节顺序连乘 → 右乘夹爪TCP固定变换 → 读取最终4×4矩阵中的位置与姿态。

标准DH中 `θi=qi+θ0i`，四步变换为 `Rz(θi) Tz(di) Tx(ai) Rx(αi)`；θ0i是固定零位偏置，ai、di为长度参数，αi为轴间扭角。坐标系构建按此顺序理解，点坐标的列向量运算则从最右侧开始作用。

两个关节之间直接相乘即可。例如本机前两级为：

```text
A1(q1) = Rz(q1) Tz(0.122) Rx(π/2)
A2(q2) = Rz(q2+π/2) Tx(0.408) Rx(π)
⁰T₂ = A1(q1) A2(q2)
```

同样的方法用于全部六轴，不必先逐项求各级原点的XYZ或拆解腕部轴方向。DH参数和各级矩阵见第6.7.2、6.7.5节，完整计算顺序见第6.7.6节，最终矩阵见第6.7.7节。第6.8节的雅可比分析是在正运动学结果上进一步求导，用于速度逆解。

#### 6.7.1 坐标、单位及精确的连乘定义

以下只建模 `base_link→tcp_link` 的六个活动关节。关节角 `q1…q6` 顺序同第11节，单位rad；平移单位m。采用列向量、右手系，`⁰T₆`将第6坐标系的坐标变换到基坐标系。

本程序的运动学依据是[`arm.xacro`](../aubo/aubo_description/urdf/arm.xacro)及[`jiazhua.urdf`](../aubo/aubo_description/urdf/jiazhua.urdf)。URDF的关节变换为：

```text
Oi = Trans(xi,yi,zi) × Rz(yawi) × Ry(pitchi) × Rx(rolli)
Ti(qi) = Oi × Rz(qi)                    # 六个关节axis均为局部(0,0,1)
⁰T_tcp(q) = T1(q1)…T6(q6) × Trans(0,0,0.12)
```

固定工具链是 `wrist3_Link→gripper_base_link` 恒等变换、`gripper_base_link→gripper_link` 沿局部Z平移0.12 m、`gripper_link→tcp_link` 恒等变换。夹爪手指的两条活动支链不在TCP运动学链上。相机安装变换也不在这条链上。

| i/关节 | URDF origin xyz，m | URDF origin rpy，rad |
| --- | --- | --- |
| 1 / shoulder | `(0,0,0.122)` | `(0,0,3.1416)` |
| 2 / upperArm | `(0,0.1215,0)` | `(-1.5708,-1.5708,0)` |
| 3 / foreArm | `(0.408,0,0)` | `(-3.1416,-5.1632e-18,-5.459e-16)` |
| 4 / wrist1 | `(0.376,0,0)` | `(3.1416,-1.8323e-15,1.5708)` |
| 5 / wrist2 | `(0,0.1025,0)` | `(-1.5708,-1.8709e-15,-1.6653e-16)` |
| 6 / wrist3 | `(0,-0.094,0)` | `(1.5708,0,1.7907e-15)` |

URDF的关节坐标系允许任意固定RPY，因此不能把这里的xyz、rpy直接逐行抄成DH表。首先要按上述顺序相乘；惯性坐标、visual mesh偏移不参与这条关节运动学连乘。

**以URDF为准时，前两个关节的实际变换顺序。** 记 `U1、U2`为URDF相邻link变换，区别于重选坐标系后的DH矩阵 `A1、A2`。直接代入文件原值：

```text
U1(q1) = Tz(0.122) Rz(3.1416) Rz(q1)
U2(q2) = Ty(0.1215) Ry(-1.5708) Rx(-1.5708) Rz(q2)
⁰T_upperArm = U1(q1) U2(q2)
```

构建URDF子坐标系时，先附加origin的固定平移，再按 `Rz(yaw) Ry(pitch) Rx(roll)`附加固定旋转，最后绕已建立的局部Z轴旋转qi。这里的固定RPY、关节运动与标准DH的四步分解是不同表示，不能直接混用它们的中间坐标系；若计算一个点的列向量，仍从矩阵乘积最右侧开始作用。默认KDL实际读取这条原始URDF链。

#### 6.7.2 统一标准DH参数：URDF几何的手算近似

为方便手算，把URDF中的 `3.1416/1.5708` 理想化为 `π/π/2`，忽略约 `1e-15` 的导出残差，重新选择DH中间坐标系。采用**标准DH**，明确顺序为：

```text
Ai = Rz(θi) × Tz(di) × Tx(ai) × Rx(αi)
θi = qi + θ0i
```

其4×4矩阵为：

```text
      [ cosθ  -sinθ cosα   sinθ sinα   a cosθ ]
Ai =  [ sinθ   cosθ cosα  -cosθ sinα   a sinθ ]
      [  0        sinα        cosα       d   ]
      [  0          0           0         1   ]
```

下表是一组经连乘核对的参数，**只对应本文选定的坐标系，不是SDK的DH字段表，也不是改进DH表**：

| i | `ai`，m | `αi`，rad | `di`，m | `θ0i`，rad | `θi` | 非零长度的URDF来源 |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 0 | `+π/2` | 0.122 | 0 | `q1` | `shoulder_joint/origin.xyz.z` |
| 2 | 0.408 | `+π` | 0 | `+π/2` | `q2+π/2` | `foreArm_joint/origin.xyz.x` |
| 3 | 0.376 | `+π` | 0 | 0 | `q3` | `wrist1_joint/origin.xyz.x` |
| 4 | 0 | `+π/2` | 0.1215 | `+π/2` | `q4+π/2` | `upperArm_joint/origin.xyz.y`，重选DH原点后移到d4 |
| 5 | 0 | `+π/2` | 0.1025 | `+π` | `q5+π` | `wrist2_joint/origin.xyz.y` |
| 6 | 0 | 0 | 0.094 | 0 | `q6` | `-wrist3_joint/origin.xyz.y` |

工具不并入上述六行DH表，统一使用URDF固定链：`ee_link_joint`为恒等变换，`gripper_joint`沿局部Z平移0.120 m，`tcp_joint`为恒等变换。因此 `Ttool=Tz(0.120)`，闭式位置中的 `ℓ=d6+0.120=0.214 m`。不能把0.214 m当成机械臂第6轴自身的d6，也不能再叠加一次夹爪长度。

构造方法是令 `z(i-1)` 与第i个关节正轴重合，以相邻关节轴公法线确定 `xi`，再用关节零位下的坐标系关系确定θ偏置。平行轴的公法线原点有选择自由，因此URDF中第2行的0.1215 m可以在这套DH坐标选择中出现在第4行的d；中间坐标系不必与URDF link坐标系同名同向。

该选择满足 `⁰T₀_DH=I`、`⁶T_wrist3=I`，所以：

```text
⁰T_tcp_DH = A1 A2 A3 A4 A5 A6 × Tz(0.12)
```

全零关节角的理想化模型可快速验算为：

```text
                 [ 1  0   0     0      ]
⁰T_wrist3(0) =   [ 0  0  -1    -0.2155 ]
                 [ 0  1   0     1.0085 ]
                 [ 0  0   0     1      ]
p_tcp(0) = (0, -0.3355, 1.0085) m
```

这里的全零只用于模型核对，不是系统HOME，也不表示该姿态允许实机运动。

程序实际仍由KDL从**保留原始小数的URDF**建立模型，没有在控制代码中加载此DH表。第16节程序同时计算两种模型：理想化URDF与此DH模型应仅有浮点舍入差；原始URDF与理想化模型存在微小几何差。例如HOME点两者TCP位置差约为微米量级，数值逆解例子统一使用原始URDF，避免混用。

#### 6.7.3 与控制柜DH、基座和实际工具参数的核对

仓库[`CARTESIAN_JOG.md`](../aubo/aubo_ros_control/CARTESIAN_JOG.md)保存的2026-10-23历史SDK日志出现：

```text
DhParam: 0.408000,0.376000,0.098500,0.121500,0.102500,0.094000
```

**这段仅保留为历史记录，不属于本文统一参数表，不参与离线模型或配图计算；本文d1固定采用当前URDF的0.122 m。**

SDK头文件[`AuboRobotMetaType.h`](../aubo/aubo_sdk/include/aubo_driver/AuboRobotMetaType.h)的 `RobotDhPara` 字段顺序为 `A3,A4,D1,D2,D5,D6`；该历史日志中的第三个几何数值0.0985 m与本仓库URDF首轴高度0.122 m相差 **0.0235 m=23.5 mm**。历史日志不是本次对当前控制柜的重新读取，且仅凭这些数值不能确定两套基座原点、零位约定和标定是否相同。

若只在同一模型中把首个 `Tz(0.122)` 改为 `Tz(0.0985)`，所有TCP绝对位置的基座Z都会平移−23.5 mm，位置差分和几何雅可比不变；这是该单一改动的数学结果。**不能据此断言真实机械臂有23.5 mm定位误差**，也不能直接把URDF改成SDK第三个数值。

比较模型FK与控制柜位姿前，应统一：六轴正方向及零位、控制柜base到ROS `base_link` 的固定变换、法兰坐标定义，以及法兰到真实TCP的工具变换。本文的0.12 m是仓库工具模型值，真实夹具应按实际TCP标定值核对。相机手眼外参用于相机与机器人坐标转换，不自动替代机械臂DH或TCP标定。

#### 6.7.4 从物理关节轴到DH坐标系：建模依据

下面第6.7.4～6.7.8节给出第6.7.2节的**理想化几何模型**的坐标依据、单级矩阵、直接连乘及最终结果；原始URDF小数模型仍按第6.7.1节计算。为避免“长度、角度、积分步长”混用，先固定符号：

| 符号 | 本模型数值 | 几何含义 |
| --- | --- | --- |
| `d1` | 0.122 m | 基座原点到首个DH原点的高度 |
| `a2` | 0.408 m | 第2、3关节轴之间的公法线长度 |
| `a3` | 0.376 m | 第3、4关节轴之间的公法线长度 |
| `d4` | 0.1215 m | 沿第4关节轴的有符号偏置，出现在A4中 |
| `d5` | 0.1025 m | 沿第5关节轴的偏置，出现在A5中 |
| `d6` | 0.094 m | 沿第6关节轴到wrist3原点的偏置 |
| `lt` | 0.120 m | wrist3原点沿局部Z到TCP的工具长度 |
| `ℓ=d6+lt` | 0.214 m | 沿第6关节轴的合并长度，仅在当前同轴工具下成立 |

这里只使用与关节几何有关的长度、转轴和零位；质量、质心和惯量用于动力学，不决定本节的几何正运动学。`q_i`直接使用ROS关节角，不能先扣除HOME角；HOME只是一个选定的工作姿态。

以全零关节角观察URDF理想化模型，各活动关节轴在基坐标中的几何关系为：

| 活动关节i | 轴线上选取的URDF关节原点，m | 正轴方向，基坐标表示 |
| --- | --- | --- |
| 1 | `(0,0,0.122)` | `(0,0,+1)` |
| 2 | `(0,-0.1215,0.122)` | `(0,-1,0)` |
| 3 | `(0,-0.1215,0.530)` | `(0,+1,0)` |
| 4 | `(0,-0.1215,0.906)` | `(0,-1,0)` |
| 5 | `(0,-0.1215,1.0085)` | `(0,0,+1)` |
| 6 | `(0,-0.2155,1.0085)` | `(0,-1,0)` |

由此可见第2、3、4轴相互平行，其中第3轴正方向与第2、4轴相反。标准DH把第i个活动关节轴设为 `z(i-1)`，所以平行/反向轴之间出现0或π的扭角，且关节角组合会出现 `q2-q3`。不能套用其他六轴机械臂的 `q2+q3` 公式。

第6.7.2节的DH表还可以用**固定坐标变换**从URDF直接验证。记：

```text
Ui(q) = T1(q1)…Ti(qi)                 # 基座到第i个URDF活动关节子link
Di(q) = A1(q1)…Ai(qi)                 # 基座到第i个DH坐标系
Ci = Ui(q)⁻¹ Di(q)                   # 从DH坐标映射到对应URDF子link坐标
```

对这组理想化模型，Ci与q无关。定义三个常量旋转：

```text
Ma = [-1  0  0]      Mb = [1  0  0]      Mc = [1  0  0]
     [ 0  0  1]           [0 -1  0]           [0  0 -1]
     [ 0  1  0]           [0  0 -1]           [0  1  0]
```

其中 `Ci=[Rci,pci;0,1]` 的具体值是：

| i | `Rci` | `pci`，在第i个URDF子link坐标中，m |
| --- | --- | --- |
| 0 | I | `(0,0,0)` |
| 1 | Ma | `(0,0,0)` |
| 2 | Mb | `(a2,0,-d4)` |
| 3 | Mb | `(a3,0,+d4)` |
| 4 | Ma | `(0,0,0)` |
| 5 | Mc | `(0,0,0)` |
| 6 | I | `(0,0,0)` |

逐个关节满足：

```text
Ai(qi) = Ci-1⁻¹ × Ti(qi) × Ci
A1…A6 = C0⁻¹ T1 C1 C1⁻¹ T2 C2 … C5⁻¹ T6 C6 = T1…T6
```

这给出了DH表与URDF表之间的具体对应，而不只是比较一个末端点。由于 `C0=C6=I`，整个连乘的基座和wrist3端点一致；中间DH原点可以移动到同一关节轴的其他位置。例如第2个DH原点在全零位是 `(0,0,0.530)`，并不等于第2个URDF子link原点 `(0,-0.1215,0.122)`。

#### 6.7.5 六个关节的齐次变换矩阵逐项展开

令 `ci=cos(qi)`、`si=sin(qi)`。将第6.7.2节的θ偏置和α代入标准DH公式，先使用：

```text
cos(q+π/2)=-sin(q)，sin(q+π/2)=cos(q)
cos(q+π)=-cos(q)，sin(q+π)=-sin(q)
cos(π/2)=0，sin(π/2)=1，cos(π)=-1，sin(π)=0
```

得到下面六个**从第i个DH坐标系到前一个DH坐标系**的变换：

```text
     [ c1  0   s1   0  ]
A1 = [ s1  0  -c1   0  ]
     [ 0   1   0    d1 ]
     [ 0   0   0    1  ]

     [-s2   c2   0   -a2 s2 ]
A2 = [ c2   s2   0    a2 c2 ]
     [ 0    0   -1      0   ]
     [ 0    0    0      1   ]

     [ c3   s3   0    a3 c3 ]
A3 = [ s3  -c3   0    a3 s3 ]
     [ 0    0   -1      0   ]
     [ 0    0    0      1   ]

     [-s4   0    c4    0  ]
A4 = [ c4   0    s4    0  ]
     [ 0    1    0     d4 ]
     [ 0    0    0     1  ]

     [-c5   0   -s5    0  ]
A5 = [-s5   0    c5    0  ]
     [ 0    1    0     d5 ]
     [ 0    0    0     1  ]

     [ c6  -s6   0     0  ]
A6 = [ s6   c6   0     0  ]
     [ 0    0    1     d6 ]
     [ 0    0    0     1  ]

        [1 0 0  0 ]
Ttool = [0 1 0  0 ]
        [0 0 1  lt]
        [0 0 0  1 ]
```

六个Ai及工具矩阵均为4×4齐次变换；直接使用完整矩阵相乘即可，计算顺序见下一节。

#### 6.7.6 六轴矩阵连乘与夹爪TCP固定变换

将第6.7.5节的六个矩阵按关节顺序相乘，首先得到 `base_link→wrist3_Link` 的位姿：

$$
{}^{base}T_6(q)=A_1(q_1)A_2(q_2)A_3(q_3)A_4(q_4)A_5(q_5)A_6(q_6).
$$

当前 `{0}`与 `base_link`重合，故 `⁽base⁾T₀=I`。第6坐标系与 `wrist3_Link`、`gripper_base_link`重合；TCP沿其局部+Z偏移0.120 m且方向相同，因此：

$$
{}^6T_{TCP}=T_z(0.120)=
\begin{bmatrix}
1&0&0&0\\
0&1&0&0\\
0&0&1&0.120\\
0&0&0&1
\end{bmatrix}.
$$

完整正运动学直接写为：

$$
\boxed{{}^{base}T_{TCP}(q)=A_1(q_1)A_2(q_2)A_3(q_3)A_4(q_4)A_5(q_5)A_6(q_6)\,{}^6T_{TCP}.}
$$

计算时令T从单位矩阵开始，逐个右乘；这与一次性写出整个乘积完全相同：

```text
T = I4
for i = 1…6:
    T = T × Ai(qi)
T = T × Ttool
R_tcp = T[0:3, 0:3]                 # TCP三轴在base_link中的方向
p_tcp = T[0:3, 3]                   # TCP在base_link中的位置，m
```

`Ttool`必须右乘，表示沿末端局部Z平移；不能直接给基座位置的Z分量加0.120。DH表中 `d6=0.094 m`保持不变，夹爪只额外计算一次0.120 m。整个正运动学计算无需另行分析每级位置分量或轴方向；第16节程序按此顺序直接复算。

#### 6.7.7 矩阵连乘的最终4×4结果

下面直接给出第6.7.6节乘积化简后的结果。定义三角函数简写和角度组合：

```text
ci=cos(qi)，si=sin(qi)
ψ=q2-q3，γ=q2-q3+q4
cψ=cosψ，sψ=sinψ，cγ=cosγ，sγ=sinγ
h1=c1 c5 cγ-s1 s5
h2=s1 c5 cγ+c1 s5
ℓ=d6+lt=0.094+0.120=0.214 m
```

则从 `base_link`到 `tcp_link`的完整矩阵为：

$$
\boxed{
{}^{base}T_{TCP}(q)=
\begin{bmatrix}
c_6h_1-s_6c_1s_\gamma & -s_6h_1-c_6c_1s_\gamma & c_1s_5c_\gamma+s_1c_5 & x(q)\\
c_6h_2-s_6s_1s_\gamma & -s_6h_2-c_6s_1s_\gamma & s_1s_5c_\gamma-c_1c_5 & y(q)\\
c_6c_5s_\gamma+s_6c_\gamma & -s_6c_5s_\gamma+c_6c_\gamma & s_5s_\gamma & z(q)\\
0&0&0&1
\end{bmatrix}.}
$$

最后一列的TCP位置直接为，长度单位m：

```text
x(q) = -c1(0.408 s2+0.376 sψ+0.1025 sγ)
       +0.1215 s1+0.214(c1 s5 cγ+s1 c5)
y(q) = -s1(0.408 s2+0.376 sψ+0.1025 sγ)
       -0.1215 c1+0.214(s1 s5 cγ-c1 c5)
z(q) = 0.122+0.408 c2+0.376 cψ+0.1025 cγ+0.214 s5 sγ
```

前三列组成旋转矩阵R，分别表示TCP的X、Y、Z轴在基坐标中的方向；最后一列前三项是TCP位置。R满足 `RᵀR=I`、`det(R)=+1`。如果只计算六轴乘积 `⁰T₆`而不加入夹爪，旋转部分不变，只需将位置公式中的0.214替换为0.094。

为便于第6.8节对同一结果求雅可比，保留以下**等价简写**；它们不是矩阵相乘前必须执行的计算步骤：

```text
er=[c1,s1,0]ᵀ，eθ=[-s1,c1,0]ᵀ，ez=[0,0,1]ᵀ
ρ=-a2 s2-a3 sψ-d5 sγ+ℓ s5 cγ
η=d4+ℓ c5
z=d1+a2 c2+a3 cψ+d5 cγ+ℓ s5 sγ
p_tcp=ρ er-η eθ+z ez
x=c1ρ+s1η，y=s1ρ-c1η
n=R的第三列=[c1 s5 cγ+s1 c5, s1 s5 cγ-c1 c5, s5 sγ]ᵀ
```

上述结果对应本文标准DH手算近似，原始URDF数值计算仍按第6.7.1节。当前TCP在末轴轴线上，因此q6不改变TCP位置，但会改变旋转矩阵。若工具存在横向偏移或固定旋转，则应以实际完整 `⁶T_TCP`重新相乘，不能继续仅使用 `Tz(0.120)`。

#### 6.7.8 HOME位姿代入与姿态误差

直接将本系统HOME关节角 `q=[0,0,1.6292,0,1.6628,0]ᵀ rad`代入六个Ai并连乘。六轴到法兰的结果为：

```text
             [0.005362725   0.998294990  -0.058123607   0.472220534]
⁰T₆_HOME ≈ [0.995770647   0            0.091873931  -0.112863850]
             [0.091717285  -0.058370476  -0.994072848   0.408626879]
             [0            0             0             1          ]
```

再右乘 `Tz(0.120)`，最终得到 `base_link→tcp_link`：

```text
               [0.005362725   0.998294990  -0.058123607   0.465245701]
⁰T_tcp_HOME ≈ [0.995770647   0            0.091873931  -0.101838979]
               [0.091717285  -0.058370476  -0.994072848   0.289338138]
               [0            0             0             1          ]
```

因此HOME点的TCP位置为 `(0.465245701,-0.101838979,0.289338138) m`，姿态由左上3×3子矩阵给出。

这是**理想化DH模型**的结果。第6.8节及第6.9节的数值使用保留小数的原始URDF，其HOME位置为 `(0.465246109,-0.101841441,0.289336120) m`；两组数字的微小差异来自建模输入的理想化，不能将不同模型的数值混为同一次矩阵运算。

姿态保持需要比较完整R，而不是只比较TCP的某一个轴。若以 `Rd=hold_rotation_`为目标姿态，基坐标姿态误差可写为：

```text
ΔR = Rd R(q)ᵀ
eR = Log(ΔR)∨                         # 轴角旋转向量，基坐标，rad
```

记 `[a]×`为向量a的反对称叉乘矩阵，`∨`为其逆操作。一般非退化角度下：

```text
θ = acos(clamp((trace(ΔR)-1)/2,-1,1))
eR = θ/(2 sinθ) × (ΔR-ΔRᵀ)∨
θ很小时：eR ≈ 1/2 × (ΔR-ΔRᵀ)∨
```

θ接近0或π时需要专门的数值处理，实际代码调用KDL的旋转差函数，不直接按上式作有风险的除法。第6.5节的角速度反馈 `ω=clamp(2eR,-0.1,0.1)`就是在这个基坐标旋转向量上逐分量作用；它不是把roll、pitch、yaw分别相减后当作角速度。

#### 6.7.9 六个关节角输入、XYZ与三个姿态角输出的矩阵形式

将机器人正运动学统一写成**6维输入到6维输出的非线性映射**。输入列向量为六个关节角，输出列向量为TCP的位置与roll、pitch、yaw：

```text
        [q1]                   [  x  ]
        [q2]                   [  y  ]
q =     [q3]，       X =       [  z  ] = f(q)
        [q4]                   [  φ  ]
        [q5]                   [  θ  ]
        [q6]                   [  χ  ]

φ = roll，θ = pitch，χ = yaw
```

六个输入均为rad，输出前三项为m、后三项为rad，均基于 `base_link→tcp_link`。如果界面以度输入，应先乘 `π/180`再代入三角函数。`χ`用于yaw，避免与前文 `ψ=q2-q3`重名。

**三个姿态角的约定。** 本文采用ROS常用的固定轴XYZ roll/pitch/yaw约定，旋转矩阵明确为：

```text
R = Rz(χ) Ry(θ) Rx(φ)

    [cosχ cosθ   cosχ sinθ sinφ-sinχ cosφ   cosχ sinθ cosφ+sinχ sinφ]
  = [sinχ cosθ   sinχ sinθ sinφ+cosχ cosφ   sinχ sinθ cosφ-cosχ sinφ]
    [  -sinθ             cosθ sinφ                   cosθ cosφ       ]
```

矩阵将TCP坐标转换到基坐标；采用列向量相乘时最右侧Rx先作用。不能只写“输出三个角度”而不规定这套旋转顺序，也不能将输出RPY误认为基坐标到TCP的反向旋转。

记第6.7.7节最终矩阵左上3×3部分的元素为 `Rij(q)`，并令 `k=sqrt(R11²+R21²)`。非欧拉奇异姿态下，按主值分支提取：

```text
φ(q) = atan2(R32(q), R33(q))
θ(q) = atan2(-R31(q), sqrt(R11(q)²+R21(q)²))
χ(q) = atan2(R21(q), R11(q))
```

这里使用双参数atan2保留象限信息。pitch主值范围为 `[-π/2,π/2]`，roll/yaw采用atan2返回的 `[-π,π]`范围，±π表示相同朝向。

**最终六输入、六输出模型。** 使用前文的 `ρ(q)、η(q)、z(q)`，可完整写成一个6×1列向量：

```text
        [  x  ]     [                 cos(q1)ρ + sin(q1)η                  ]
        [  y  ]     [                 sin(q1)ρ - cos(q1)η                  ]
X=f(q)= [  z  ]  =  [ d1+a2 cos(q2)+a3 cosψ+d5 cosγ+ℓ sin(q5) sinγ         ]
        [  φ  ]     [                 atan2(R32(q),R33(q))                 ]
        [  θ  ]     [        atan2(-R31(q),sqrt(R11(q)²+R21(q)²))           ]
        [  χ  ]     [                 atan2(R21(q),R11(q))                 ]

ψ = q2-q3，γ = q2-q3+q4
ρ = -a2 sin(q2)-a3 sinψ-d5 sinγ+ℓ sin(q5) cosγ
η = d4+ℓ cos(q5)

R11 = c6 h1-s6 c1 sγ，R21 = c6 h2-s6 s1 sγ
R31 = c6 c5 sγ+s6 cγ，R32 = -s6 c5 sγ+c6 cγ，R33 = s5 sγ
```

上述Rij及 `h1、h2、ρ、η`均已在第6.7.7节定义，长度参数为第6.7.4节的数值，因此该式只需要六个关节角作为运动输入。它是**列向量形式的非线性函数**；由于含有sin、cos与atan2，不能写成一个固定6×6常数矩阵乘q。这里6×1输出是完整位姿的一种参数表示，4×4齐次矩阵仍用于坐标变换。

**HOME点的六输入、六输出数值。** 使用同一理想化DH模型：

```text
          [0     ]                     [ 0.465245701]   # x，m
          [0     ]                     [-0.101838979]   # y，m
q_HOME =  [1.6292]，       f(q_HOME) ≈ [ 0.289338138]   # z，m
          [0     ]                     [-3.082941489]   # roll，rad
          [1.6628]                     [-0.091846363]   # pitch，rad
          [0     ]                     [ 1.565410877]   # yaw，rad
```

后三个角度换算成度约为 `(-176.639536°, -5.262409°, 89.691436°)`。将这组RPY重新代入 `Rz(yaw)Ry(pitch)Rx(roll)`，应重建第6.7.8节的HOME旋转矩阵。原始URDF的输出由第16节程序另外打印，两者不混用。

**欧拉奇异姿态的约定。** 当 `k≈0`、即pitch接近±π/2时，roll与yaw不能唯一分离。文档示例程序选择一组等价表示：

```text
χ = 0
θ = atan2(-R31,k)
φ = atan2(-R23,R22)
```

该约定在精确奇异姿态下保持同一旋转矩阵；RPY可能发生分支跳变，不能保证沿轨迹连续。欧拉角奇异属于姿态参数化问题，不等同于机械臂几何雅可比奇异。

**与6×6速度矩阵的区别。** 若还希望写出“六个关节角速度→XYZ和RPY变化率”的矩阵，在 `cosθ≠0`时有：

```text
       [ x_dot ]
       [ y_dot ]
X_dot= [ z_dot ] = Ja(q) q_dot
       [ φ_dot ]
       [ θ_dot ]
       [ χ_dot ]

Ja(q) = [ I3    0  ] J(q)
        [  0   E⁻¹ ]

    [cosχ cosθ  -sinχ   0]
E = [sinχ cosθ   cosχ   0]，   ω_base = E [φ_dot,θ_dot,χ_dot]ᵀ
    [  -sinθ       0    1]

       [cosχ/cosθ   sinχ/cosθ   0]
E⁻¹ =  [ -sinχ        cosχ      0]
       [cosχ tanθ   sinχ tanθ   1]
```

Ja是随当前q变化的**解析雅可比**；前文J输出的是基坐标角速度ω，其后三项不直接等于RPY导数。小步长下 `ΔX≈Ja(q)Δq`，这是局部线性近似，不是全局关系 `X=Ja(q)q`。当前点动源码仍使用几何雅可比和旋转向量误差，RPY在这里用于说明和显示六维位姿输出。

### 6.8 从正运动学建立六维雅可比矩阵

#### 6.8.1 几何定义与URDF求轴方法

在基坐标中，设第i个关节轴方向为 `zi`，轴线上一点为 `oi`，TCP位置为 `p`。本文这里的 `zi` 是第i个活动关节的轴，等于标准DH记号的 `z(i-1)`。转动关节的雅可比第i列为：

```text
Jv_i = zi × (p - oi)                    # 线速度部分
Jω_i = zi                              # 角速度部分
J_i = [Jv_i; Jω_i]
J = [J_1 J_2 … J_6]                    # 6×6
[v_base; ω_base] = J(q) qdot
```

从URDF算这些量时，先令 `G=T1…T(i-1)`，即基座到上一link的变换，然后得到本关节轴变换 `Gi=G×Oi`：`oi=Gi.translation`、`zi=Gi.rotation×(0,0,1)`，再更新 `G=Gi×Rz(qi)`。这里正向累乘始终按 `T1…T(i-1)`，不能倒序；第16节代码给出可直接核对的实现。

控制点偏离法兰会改变J的平移部分：`v_tcp=v_flange+ω×r`，其中 `r=R_flange×(0,0,0.12)`。忽略工具长度会使输入线速度与真实TCP线速度不一致，特别是在需要关节转动补偿姿态时。

#### 6.8.2 原始URDF在HOME点的数值矩阵

取YAML的HOME关节角作为**离线演算点**：

```text
q = [0, 0, 1.6292, 0, 1.6628, 0] rad
p_tcp ≈ [0.465246109, -0.101841441, 0.289336120] m
```

使用原始URDF得到：

```text
J ≈ [ 0.101841441  -0.167336120  -0.240663880   0.218715194   0.001149332   0           ]
    [ 0.465246109  -0.000000615   0.000000884  -0.000002369   0.213094914   0           ]
    [ 0             0.465245289  -0.465243646   0.089884666   0.019627445   0           ]
    [ 0             0.000003673   0.000003673  -0.000011007   0.998294561  -0.058133903 ]
    [ 0            -1             1            -1            -0.000007340   0.091874145 ]
    [ 1             0             0             0.000000429  -0.058377810  -0.994072226 ]
```

上三行将rad/s映射到m/s，下三行映射到rad/s。第6轴不改变此模型中位于其轴线上的TCP位置，所以其平移列约为0；它仍改变TCP朝向。显示为0的微小项仅在展示时舍入，实际求解保留完整精度。

此J的奇异值约为 `[1.843380,1.450588,1.022614,0.386521,0.323296,0.213189]`，最小值大于0.06，因此本演算点没有奇异减速。J混合线/角速度尺度，当前代码未设置任务权重或特征长度；其奇异值、阻尼和残差只在当前“m、rad”的数值约定下解释，不能改成mm后沿用相同阈值。

#### 6.8.3 从TCP闭式位置逐列求导

几何叉乘式还可以从第6.7.7节的具体位置模型独立推导。对 `p(q)`作时间求导：

```text
p_dot = Σ(i=1…6) (∂p/∂qi) qdot_i
Jv = [∂p/∂q1, ∂p/∂q2, …, ∂p/∂q6]
```

先求两个水平基向量的导数：

```text
∂er/∂q1 = eθ
∂eθ/∂q1 = -er
```

ρ、η、z均不依赖q1，因此：

```text
∂p/∂q1 = η er + ρ eθ = [-y,x,0]ᵀ
```

对第2～4轴，用下表列出的三个标量偏导数；`ρi=∂ρ/∂qi`、`ηi=∂η/∂qi`、`ζi=∂z/∂qi`，这里ζ表示位置z的导数，避免与关节轴 `zi`混淆：

| i | `ρi` | `ηi` | `ζi` |
| --- | --- | --- | --- |
| 2 | `-a2 c2-a3 cψ-d5 cγ-ℓ s5 sγ` | 0 | `-a2 s2-a3 sψ-d5 sγ+ℓ s5 cγ=ρ` |
| 3 | `a3 cψ+d5 cγ+ℓ s5 sγ` | 0 | `a3 sψ+d5 sγ-ℓ s5 cγ` |
| 4 | `-d5 cγ-ℓ s5 sγ` | 0 | `-d5 sγ+ℓ s5 cγ` |
| 5 | `ℓ c5 cγ` | `-ℓ s5` | `ℓ c5 sγ` |
| 6 | 0 | 0 | 0 |

例如 `∂ψ/∂q3=-1`且 `∂γ/∂q3=-1`，所以：

```text
∂[-a3 sinψ]/∂q3 = +a3 cosψ
∂[ℓ sin(q5) cosγ]/∂q3 = +ℓ sin(q5) sinγ
```

第3列中这些项的正号来自第3轴的正方向定义，不能凭视觉上“相邻连杆同向伸出”猜测。

对i=2…6：

```text
∂p/∂qi = ρi er - ηi eθ + ζi ez
```

因此平移雅可比已经可以完全写成：

```text
      [c1η-s1ρ   c1ρ2   c1ρ3   c1ρ4   ℓ(c1 c5 cγ-s1 s5)   0]
Jv =  [s1η+c1ρ   s1ρ2   s1ρ3   s1ρ4   ℓ(s1 c5 cγ+c1 s5)   0]
      [    0       ζ2      ζ3      ζ4          ℓ c5 sγ          0]
```

这不是仅给求解器一个函数名，而是本模型在任意q处可直接代值的3×6表达式。

#### 6.8.4 角速度雅可比与完整六维矩阵

对空间旋转矩阵，基坐标角速度满足：

```text
[ω]× = R_dot Rᵀ
R_dot = Σ(i=1…6) (∂R/∂qi) qdot_i
Jω_i = ((∂R/∂qi) Rᵀ)∨
```

对第i个转动关节，其角速度轴就是基坐标中的 `z(i-1)`。由第6.7节的逐级旋转可直接得到：

```text
Jω_1 = ez
Jω_2 = -eθ
Jω_3 = +eθ
Jω_4 = -eθ
Jω_5 = -sγ er+cγ ez
Jω_6 = n
```

写成矩阵：

```text
      [0   s1  -s1   s1  -c1 sγ   c1 s5 cγ+s1 c5]
Jω =  [0  -c1   c1  -c1  -s1 sγ   s1 s5 cγ-c1 c5]
      [1    0    0    0      cγ           s5 sγ    ]

J(q) = [Jv(q)]                         # 上三行线速度，m/s
       [Jω(q)]                        # 下三行角速度，rad/s
```

虽然第2、3、4轴的角速度列平行或反向，但它们到TCP的力臂不同，Jv对应列也不同；不能仅由Jω的三列平行就断言完整6×6雅可比在所有姿态下都奇异。

相同Jv还应等于几何式 `z(i-1)×(p-o(i-1))`。例如第1轴正轴为ez，故 `ez×p=(-y,x,0)`，与位置偏导完全一致。第6轴时 `p-o5=ℓ n`，因此 `n×(ℓ n)=0`，解释了Jv第6列为零；Jω第6列n仍为单位向量，解释了第6轴可以转动姿态。

上面的J是**基坐标表达、以TCP为速度参考点的几何雅可比**。它的后三行输出角速度向量，不是欧拉角导数。工具坐标输入应先按当前R转换为基坐标，再与此J配对；若改用工具坐标雅可比，则应将平移和角速度部分同时乘Rᵀ，不能只转换其中一半。

#### 6.8.5 从位姿模型到当前速度逆解

对当前q作一阶展开：

```text
p(q+Δq) ≈ p(q)+Jv(q) Δq
R(q+Δq) ≈ Exp([Jω(q) Δq]×) R(q)
```

若 `Δq=qdot h`，除以h得到：

```text
[v;ω] ≈ J(q) qdot
```

这里h是轨迹推进的5 ms，R的变化使用旋转指数而不是矩阵元素相加。有限角度变化时应使用完整FK重新计算；一阶模型只解释相邻点局部速度关系。

给定遥控线速度与姿态反馈后，源码构造 `b=[v_base;ω_hold]`，再求第6.9节的DLS问题。其正规方程来自对目标函数求导：

```text
F(qdot) = (Jqdot-b)ᵀ(Jqdot-b)+λ² qdotᵀqdot
∂F/∂qdot = 2Jᵀ(Jqdot-b)+2λ²qdot = 0
(JᵀJ+λ²I) qdot = Jᵀb
```

λ>0使 `JJᵀ+λ²I`在有限J下为正定矩阵；代码通过LDLT解线性方程。这个正则化处理和奇异值停机/减速是两个独立步骤，不能因阻尼矩阵可解就跳过奇异保护。

最后依次经过共同缩放、关节平滑和位置积分：

```text
q → (R(q),p(q),J(q))
  → b=[v_base;clamp(2 Log(RdRᵀ)∨)]
  → qdot_raw=Jᵀ solve(JJᵀ+λ²I,b)
  → qdot_target=β qdot_raw
  → v_joint[n]=VelocitySmoother.step(qdot_target)
  → q[n+1]=q[n]+0.005 v_joint[n]
  → 下一点重新使用运动学模型与安全检查
```

目标逆解约50 Hz更新，积分按5 ms轨迹周期推进，实际并发关系仍按第5节和第7节解释。至此，DH参数如何变成TCP位置/姿态、如何求出J、如何得到关节速度再形成下发位置点，构成同一套模型下的完整推导。

### 6.9 逆解矩阵的求解过程与数值残差

这里求的是**微分逆运动学**：由当前q和目标Twist求qdot，随后积分得到相邻关节位置。它不是一次解析求出远处目标位姿的所有关节角分支。

对给定 `b=[v;ω]`，阻尼最小二乘可写成：

```text
min_qdot ||J qdot - b||² + λ² ||qdot||²
(JᵀJ + λ²I) qdot = Jᵀb
qdot_raw = Jᵀ (JJᵀ + λ²I)⁻¹ b
```

上述欧氏范数按当前未加权数值坐标使用。实际代码不构造逆矩阵，而是：

1. 计算 `H=JJᵀ+λ²I`，SDK默认λ=0.02，故对角线加0.0004。
2. Eigen对H执行LDLT分解，求 `H y=b`。概念上依次解 `L z=b`、`D w=z`、`Lᵀ y=w`，实现还可能带置换。
3. 计算 `qdot_raw=Jᵀy`。
4. 根据第6.6节的奇异值、轴速度、制动余量计算共同缩放β，得到 `qdot_target=β qdot_raw`。
5. 再经第7节逐轴平滑器，才得到积分所用的速度。

在上面的HOME演算点，取X+10 mm/s，姿态刚捕获所以姿态误差为0：

```text
b = [0.010,0,0,0,0,0]ᵀ
H ≈ [ 0.144529816   0.047625623   0.053796700   0.001143465  -0.292042962   0.101774439 ]
    [ 0.047625623   0.262263384   0.004181599   0.212731494   0.000002303   0.452806095 ]
    [ 0.053796700   0.004181599   0.441769318   0.019592982  -1.020373744  -0.001145769 ]
    [ 0.001143465   0.212731494   0.019592982   1.000371582  -0.005337323  -0.000488953 ]
    [-0.292042962   0.000002303  -1.020373744  -0.005337323   3.008840858  -0.091329536 ]
    [ 0.101774439   0.452806095  -0.001145769  -0.000488953  -0.091329536   1.991987560 ]
y ≈ [0.119357880,-0.031501095,0.057589717,0.005602128,0.031201873,0.002527467]ᵀ

qdot_raw ≈ [ 0.000027284,
             -0.024381373,
             -0.024316515,
              0.000079956,
             -0.000000406,
              0.000028487 ] rad/s
```

各轴均低于速度限额；若平滑器从静止开始，按该点关节位置计算的余量缩放也为1，因此β=1。六轴协同产生的未平滑Twist为：

```text
J qdot_target ≈ [ 0.009952257, 0.000012600,-0.000023036,   # m/s
                 -0.000002241,-0.000012481,-0.000001011 ] # rad/s
```

即X速度约9.952257 mm/s，比10 mm/s少0.047743 mm/s，局部X方向相对差约0.47743%；还存在约+0.012600 mm/s的Y分量、−0.023036 mm/s的Z分量。这是**当前姿态、固定阻尼、尚未平滑时**的局部求解残差。

用SVD `J=UΣVᵀ` 可以看出残差来源：

```text
qdot_raw = V diag(σi/(σi²+λ²)) Uᵀ b
J qdot_raw = U diag(σi²/(σi²+λ²)) Uᵀ b
```

每个奇异方向都有小于1的增益，因此即使没有速度限幅也不保证 `J qdot=b`。在本点、姿态误差同为0且β始终等于1的前提下，X输入改成5/25/100 mm/s，原始qdot及局部残差分别线性乘0.5/2.5/10；一旦触发缩放或改变姿态，这个比例关系就不再足够。

若冻结J并假定已经进入稳态，持续1 s的平移误差向量约为 `(-0.047743,+0.012600,-0.023036) mm`，范数约0.054487 mm。真实启动后的1 s还包含平滑、姿态变化、50 Hz重新线性化、排队和跟随，不能将0.054487 mm用作实机1 s误差承诺。

### 6.10 增益、反馈和哪些误差当前会被纠正

| 作用 | 当前数值/公式 | 误差或输入来源 | 实际作用 |
| --- | --- | --- | --- |
| 摇杆速度比例 | `S/1000`配合axis归一化 | 协议axis与speed | 开环速度输入，不是位置误差反馈 |
| 姿态比例回授 | `K_R=2.0 s⁻¹`，每分量±0.1 rad/s | `FK(position_)`与使能后捕获姿态 | 在生成轨迹上纠正姿态漂移 |
| HOME比例回授 | `K_home=0.8 s⁻¹`，共同限到默认0.10 rad/s | `q_home-position_` | 在生成轨迹上趋近HOME |
| 阻尼 | SDK默认λ=0.02 | 当前J | 抑制逆解对小奇异值的放大，带来求解偏差 |
| 安全共同缩放 | β，范围0～1 | 奇异值、轴速上限、制动余量 | 降低六轴速度目标 |
| 关节速度平滑 | α=0.033333/0.0375 | 斜坡状态r与平滑状态v | 限制下发序列的动态变化 |
| 实机跟随监视 | `max_i abs(position_i-feedback_i)>0.12 rad`触发故障 | 生成位置与真实SDK反馈 | 超差停止；没有用该误差作连续P/PI补偿 |
| HOME结束检查 | 实际HOME误差≤0.005 rad等条件 | 真实SDK反馈 | 确认到位，不直接修改每个下发点 |

例如基坐标小姿态误差 `e_R=(0.01,-0.02,0.08) rad`，回授角速度为 `(0.02,-0.04,0.10) rad/s`；第三项由0.16限幅到0.10。未限幅且理想连续跟随时，一阶近似 `ė_R≈-2e_R`，时间常数约0.5 s；经过阻尼和平滑后不能直接当作真实闭环时间常数。零线速度输入时 `desiredVelocity()`直接返回零，不继续单独执行姿态纠偏。

HOME中若关节误差为0.05 rad，原始速度为0.04 rad/s；若误差0.20 rad，原始0.16 rad/s超过HOME0.10 rad/s，此轴会使六轴共同缩放到不大于0.625。上述两个增益和姿态角速度限幅均写在C++中，当前没有对应YAML可调参数。

**当前普通点动没有积分得到独立的笛卡尔目标位置 `p_ref`，也没有实现 `K_p(p_ref-p_measured)` 的实机平移闭环。** SDK反馈虽进入保护判断，不能把整条点动链路描述成“已有笛卡尔位置PID”。驱动器内部闭环属于控制柜，仓库没有其实现和可核对的PID参数。

若以后增加实机位置反馈，一种需要另行设计和验证的外环形式是：

```text
p_ref[k+1] = p_ref[k] + h × v_user[k]
e_p[k] = p_ref[k] - FK(q_measured_at_reference_time).translation
v_corrected[k] = v_user[k] + K_p e_p[k]
```

这里 `K_p` 的单位是s⁻¹。例如仅作量纲演算，2 mm误差、`K_p=1 s⁻¹`会增加2 mm/s的修正速度；这不是当前配置或推荐实机增益。真正接入前，需要统一参考执行时间、处理MAC前瞻和反馈延迟、限制修正速度，并规定停止时是否冻结参考及清除误差积分。否则用“未来生成点减去现在反馈”的误差直接加速，可能把正常排队当成跟随不足。本文仅说明扩展原理，没有修改当前控制器。

## 7. 5 ms平滑积分与停止预测

### 7.1 平滑器的离散公式

六个关节分别维护 `VelocitySmoother`。设步长 `h=0.005 s`，速度/加速度/jerk限制为 `V/A/J`，内部斜坡状态为 `r`，输出速度为 `v`：

```text
α = min(1, J × h / (2 × A))
u = clamp(qdot_target, -V, V)
r_next = r + clamp(u - r, -A × h, A × h)
v_next = v + α × (r_next - v)
q_next = q + v_next × h
```

第一层限制速度目标变化率，第二层一阶滤波限制加速度变化率。2026-11-02 点动加速度上限与当前 MoveIt 模型统一为前3轴 0.4、后3轴 0.6 rad/s² 后，六轴默认 `α=0.05`。反向时沿同一状态连续过渡，不直接翻转速度，也不会松手就清空滤波器。

这些限制作用于下发序列的离散速度、加速度、jerk；它们不等同于测得的真实关节瞬态上界。

### 7.2 每个位置点怎样生成

SDK回调调用链：

```text
jogOutputLoop()
→ point_generator_(requested)
→ CartesianJog::generate()
  → prepareGeneration()：初始化、反馈、command、跟随误差检查
  → pointTarget()：读取50 Hz目标或取零
  → interpolatePoint()：复制平滑器，尝试积分下一点
    → safeStop(next, next_filters)：预测该候选状态的完整减速尾段
  → 提交position_和filters_，返回六轴位置点
```

每次供点调用若总耗时超过20 ms（包含等待运动状态锁），触发 `control_computation_overrun` 并置致命标志，本点不继续下发。50 Hz控制目标计算也有自身约20 ms预算，两者不是同一个耗时检查。

### 7.3 `safeStop()`不只检查下一点

1. 复制候选位置和六个平滑器，不改变真实生成状态。
2. 对复制平滑器持续输入零，按5 ms预测减速轨迹。
3. 每个预测点检查有限性及带margin的关节限位。
4. 起点、停稳点、累计最大关节变化达到 `collision_resolution` 等位置执行MoveIt碰撞检查。
5. 最多推进600步，约3 s；不能在此范围内停稳也拒绝。

候选状态不安全时，程序锁存 `collision_or_stopping_limit`，从原有轨迹和平滑器改为零输入减速，不跳回反馈。随后还有不带margin的硬限位检查；非有限或超硬限位触发致命故障。

平滑器用于预先限速的保守剩余角位移估算为：

```text
T = |r| / A
stoppingDistance = |r| × (T + h) / 2 + h × |v| / α
```

碰撞检查依赖已加载模型和已发布场景。程序监听 `/planning_scene`、`/collision_object`、`/planning_scene_world` 等，不会自动识别现实障碍物。`collision_resolution=0.002` 的单位是rad，不是2 mm。离散制动检查不等于连续碰撞检测或全局绕障规划。


### 7.4 速度如何逐点积分：前20 ms完整演算

以下第7.4–7.5节的数值演算保留原参数快照（前3轴 A=0.60、后3轴 A=0.80 rad/s²），
用于说明公式与积分步骤，不是当前启动默认值。当前加速度见第11节；改用当前值时须重新计算 α、积分表和停止余量。

沿用第6.9节HOME演算点、X+10 mm/s、β=1，并假设这四个点使用同一目标。初始化 `r_i=0,v_i=0`。对第2轴：

```text
qdot_target_2 = -0.024381372784 rad/s
V2=0.25 rad/s，A2=0.60 rad/s²，J2=8 rad/s³
h=0.005 s，α2=8×0.005/(2×0.60)=1/30
每点r2最多变化 A2 h=0.003 rad/s
```

第一个点：

```text
r2[1] = 0 + clamp(-0.024381372784,-0.003,+0.003) = -0.003
v2[1] = 0 + (1/30)×(-0.003-0) = -0.000100000 rad/s
q2[1] = 0 + (-0.000100000)×0.005 = -0.000000500 rad
```

第2～4点继续用上次状态，不重新从零开始：

| 点号n | 轨迹时间，ms | `r2[n]`，rad/s | `v2[n]`，rad/s | 本点`Δq2`，rad | 累计`q2[n]-q2[0]`，rad |
| --- | --- | --- | --- | --- | --- |
| 1 | 5 | -0.003 | -0.000100000000 | -0.000000500000 | -0.000000500000 |
| 2 | 10 | -0.006 | -0.000296666667 | -0.000001483333 | -0.000001983333 |
| 3 | 15 | -0.009 | -0.000586777778 | -0.000002933889 | -0.000004917222 |
| 4 | 20 | -0.012 | -0.000967218519 | -0.000004836093 | -0.000009753315 |

六轴分别用各自的V/A/J积分，再重新计算TCP FK，得到下面的离线结果。表中“累计X位移”是**生成轨迹的位置变化**：

| 点号 | 理想恒速X位移，mm | 平滑生成的累计X位移，mm | 累计Y位移，mm | 累计Z位移，mm |
| --- | --- | --- | --- | --- |
| 1 | 0.05 | 0.000207742 | +0.000002099 | +0.000001345 |
| 2 | 0.10 | 0.000820287 | +0.000006228 | +0.000003984 |
| 3 | 0.15 | 0.002028130 | +0.000012318 | +0.000007863 |
| 4 | 0.20 | 0.004015413 | +0.000020304 | +0.000012930 |

20 ms的X差约为 `0.004015413-0.20=-0.195984587 mm`，主要是规定的启动平滑，不是矩阵计算舍入误差。第16节可复算此表。实际运行中50 Hz目标可能在批次生成期间更新，目标线程和SDK线程没有严格四点分组相位关系，此表只描述保持同一目标时的四步积分。

第2轴斜坡r约在第9个点达到目标，之后v仍需继续逼近r。当r不再变化时：

```text
v[n]-r = (1-α)^(n-n0) × (v[n0]-r)
τ_filter = -h / ln(1-α)
前3轴约0.1475 s；后3轴约0.1308 s
```

所以“50 Hz算一次目标、200 Hz生成位置点”本身不能保证瞬时达到菜单速度。长期位移应使用：

```text
q[N] = q[0] + h Σ(n=1…N) v_joint[n]
Δp_gen = FK(q[N]).p - FK(q[0]).p
L_path_gen = Σ ||FK(q[n]).p - FK(q[n-1]).p||
```

净前进量与轨迹弧长不同：转弯、回摆会增加弧长，但可能不增加目标方向的净位移。

### 7.5 松手后的积分、余量与误差

deadman松开将**后续目标**设为零，r和v会连续减小。例如第2轴处于 `r=v=-0.024381373 rad/s`的稳态，下一点零输入：

```text
r_next = -0.021381373 rad/s
v_next = -0.024281373 rad/s
Δq_next = -0.000121406865 rad
```

该点仍向原方向运动。当前平滑器保守剩余角位移公式给出：

```text
T_r = 0.024381373 / 0.60 ≈ 0.040636 s
d_stop_bound = |r|×(T_r+h)/2 + h×|v|/α ≈ 0.004214 rad
```

这是单轴估算上界；实际停止位置要将六个平滑器一起以零目标推进并计算FK。`safeStop()`做的正是这种关节轨迹预测及碰撞/限位检查，不能把单轴弧度直接换成TCP毫米而忽略雅可比与运动方向。

还需计入已提交点。仅按名义250 ms前瞻、恒定直线速度估算，在该时间内的排队运动量为：

| 生成端稳态TCP速度，mm/s | 250 ms所对应的运动量，mm |
| --- | --- |
| 1 | 0.25 |
| 5 | 1.25 |
| 10 | 2.5 |
| 50 | 12.5 |
| 100 | 25 |

这不是保证的停止距离，也不含平滑制动尾段。名义MAC前瞻不是带执行时间戳的测量；实际还包括输入检测、调度、发送、机械臂动态。测试中应分别记录松手时刻、生成目标归零时刻、最后运动点的执行时刻和实机稳定时刻。

## 8. SDK后端：初始化、反馈与供点

### 8.1 SDK连接过程 `connect()`

1. 读取IP、端口、登录配置、碰撞等级和MAC参数并验证。
2. 获取本机 `/tmp/aubo_motion_writer.lock` 文件锁，拒绝另一个使用同一机制的运动写入进程。
3. 登录三个SDK会话，设置匹配控制柜端点的当前进程TCP连接为 `TCP_NODELAY/TCP_QUICKACK`。
4. 注册控制柜事件日志，检查真实机械臂存在；点动接管前检查控制柜报告停止状态。
5. 调用 `rootServiceRobotStartup`，执行握手；最多约10 s等待上电且无软件/远程急停及碰撞等就绪条件。
6. 注册实时路点回调，最多2 s等待首帧，使用该位置初始化后端轨迹起点。
7. 进入TCP2CANBUS；特定返回错误下先退出模式、等待200 ms再尝试一次。
8. 创建 `SequentialMac` 流控，启用首次运动授权门槛，启动输出线程。

当前工作区还增加了启动诊断就绪阶段：首次接受ENABLE/HOME前，需要连续3次及时返回且MAC为空的诊断。未授权阶段遇到慢诊断会撤销就绪并重新等待，不会仅因这类启动诊断超时直接杀死禁用节点；诊断RPC失败、保护标志、非法计数或未知非空MAC仍锁存故障。
`motionReady()`查询就绪状态，`armMotion()`在显式运动请求被接受时单向退出启动等待阶段，此后恢复严格诊断看门狗，即使还未发出首批轨迹也一样。禁用不会重新进入启动宽容阶段。

三个会话在当前点动路径的实际分工：

| SDK对象 | 用途 |
| --- | --- |
| `control_service_` | startup、握手、进入/退出透传、控制柜事件 |
| `state_service_` | 启动阶段状态检查、实时关节位置推送 |
| `mac_service_` | 输出线程串行执行MAC诊断和位置批次下发 |

虽然创建三个会话，点动的MAC查询与轨迹发送明确使用同一个 `mac_service_`，不并发发起这两类RPC。文件锁只约束本机遵守该机制的程序，不约束示教器、其他电脑或外部SDK客户端。

### 8.2 反馈链路

```text
SDK receiveWaypoint()
→ 检查六轴数值有限
→ 缓存pushed_position_及steady_clock接收时间
→ 50 Hz readSdk()调用readState()
→ 检查真实SDK回调缓存年龄不超过feedback_timeout
→ 更新feedback_并发布/cartesian_jog/sdk_joint_states
```

`readState()`不进行RPC，只读取缓存并检查实际SDK回调接收年龄。ROS定时器重新发布不能延长该SDK缓存的有效期。
实际关节速度 `feedback_speed_` 根据点动节点相邻反馈读取值和时间间隔估计，不是直接读取驱动器速度，也不具有控制柜硬件采样时间戳。

### 8.3 MAC单位与供点批次

MAC返回 `macTargetPosDataSize`，单位是关节标量；六个标量为一个完整六轴点。换算时对不完整点向上取整。

```text
target = sdk_mac_buffer_target / 6 = 50点
observed = ceil(mac_scalars / 6)
缺口至少4点时：deficit = target - observed
否则：deficit = 0，暂不补点
```

默认目标300标量，对应50点、名义250 ms前瞻。限额360标量对应60点、名义300 ms。MAC无硬件采样时间戳/点序号；该限额约束软件接受的观测与预留，不能认证任意时刻真实物理排队不超过300 ms。

### 8.4 `jogOutputLoop()`完整工作流

```text
检查healthy()
→ queryDiagnosis()：读取最新MAC及保护标志
→ 检查motionReady()：未就绪时等待，不生成/发送运动点
→ 如首批已发送但未观察到非零MAC，先等待，不重复发送
→ 计算目标缺口deficit
→ SdkPointPacer计算本次允许生成的点数wanted
→ 循环wanted次调用generate，每次按5 ms积分
→ 检查每个点有限、速度/加速度连续
→ 本批必须完整生成
→ 预留MAC容量及生产额度
→ 同步robotServiceSetRobotPosData2Canbus(batch)
→ 检查SDK返回、健康、完成计数与发送预算
→ 再查询MAC，进入下一轮
```

第一批通常按测得缺口建立前瞻；在尚未运动且生成位置未变化时，不发送静止批次。运动开始后则持续供点，包括停止后的保持点，避免已建立的透传流断流。

生产节流器 `SdkPointPacer` 以每5 ms一份额度累积，约200点/s，最大额度为目标点数；首次观察到首批MAC后会以当时缺口初始化额度。正常补点还需达到批次门槛，MAC接近目标时丢弃积存额度。
**时间只授予“可以生产多少点”的额度，不证明控制柜已经消费了点。** 发送仍必须同时满足测得缺口与独立容量预留。

### 8.5 点动分支不经过 `optimize()`

`DirectSdkBackend` 也保留了视觉伺服软件队列路径，但点动在 `outputLoop()` 入口发现 `point_generator_` 后直接进入 `jogOutputLoop()`：

- 点动平滑与积分在 `VelocitySmoother` 完成，SDK层再验证相邻点速度与加速度。
- 点动分支不从公共软件队列pop，也不调用 `optimize()` 二次改写轨迹。
- 节点中的 `unused_queue_(2)` 是复用构造接口用的占位对象，不是两点运动缓冲策略。

### 8.6 SDK健康与故障停流

以下情况会锁存后端故障并停止后续供点：运动授权后的诊断超时、诊断失败、启动未知非空MAC、控制柜保护或MAC中断、实测/预留超限、批次不完整、轨迹点不连续、发送失败、发送耗时超预算、建立后的MAC轨迹流再次观测为零等。首次授权前的慢诊断按上一节的启动就绪规则处理。

默认发送预算为 `min(100 ms, 名义前瞻)`，即100 ms。首批发送后在限额覆盖时间内仍未观察到非零MAC也会失败，默认约300 ms。

SDK调用成功仅表示接口返回成功，不表示点已执行完毕；调用在软件停流后仍可能迟到返回成功。故障后不自动恢复，也不靠补发历史点追赶。
后端已停流时无法继续生成并送出减速点，不能把这一类故障描述为“必然平滑停止”。


### 8.7 一个具体批次：从关节矩阵到SDK字段

假设流已经建立，某次有效诊断返回 `macTargetPosDataSize=252`，即42个六轴点；目标300标量即50点，缺口8点，大于4点门槛。若生产额度和容量预留也允许8点，本次就生成8个位置向量：

```text
q(1), q(2), …, q(8)                    # 每个q含六轴，rad
Q_batch = [q(1)ᵀ; q(2)ᵀ; …; q(8)ᵀ]   # 8×6，轨迹时间跨度40 ms
```

代码不是直接发送qdot或Twist。每一行被复制为：

```cpp
aubo_robot_namespace::wayPoint_S waypoint{};
std::copy(requested.begin(), requested.end(), waypoint.jointpos);
batch.push_back(waypoint);
// 完整生成、连续性检查、MAC容量与生产额度预留成功后：
mac_service_.robotServiceSetRobotPosData2Canbus(batch);
```

此SDK位置点模式使用六轴弧度值；每点名义5 ms，当前位置生成器没有给每行附加独立执行时间。批次耗时40 ms指**点的名义执行跨度**，不指这次RPC必然耗时40 ms，也不指8个点同时到位。

在每个候选点，SDK后端重新计算：

```text
v_i[n] = (q_i[n]-q_i[n-1]) / 0.005
a_i[n] = (v_i[n]-v_i[n-1]) / 0.005
```

分别对照YAML速度和加速度限额；`last_position_ / last_velocity_`跨批次保留，所以前一批末点到后一批首点也检查。这里的“上一点”是后端轨迹序列的上一点，不是重新读取的实机位置。jerk限制来自生成器平滑器，后端此段代码不再独立验证jerk。

不能仅用 `252+8×6=300` 证明物理队列始终正好50点：诊断采样、网络传输、控制柜消费会同时发生。该算式是本次供点缺口的依据，此外仍有在途预留与健康检查；下一轮必须继续查询。SDK成功返回后才能将此批次记为接口成功提交，执行完成仍需反馈和控制柜状态等证据。

## 9. 控制器状态机与停止含义

底层没有一个单独enum贯穿全程，而是根据 `fault_ / home_goal_ / sdk_->motionReady() / initialized_ / enabled_ / settled()` 等变量生成状态文字，优先级为故障、HOME、等待SDK、等待反馈、禁用/停止、使能点动。

| 状态文字 | 生成条件/含义 |
| --- | --- |
| `WAITING_FOR_SDK` | SDK诊断尚未就绪，等待及时、空MAC的启动观测等条件 |
| `WAITING_FOR_FEEDBACK` | 尚未完成生成端初始化 |
| `DISABLED` | 点动禁用、无HOME，平滑器已停稳 |
| `ENABLED_IDLE` | 已使能，平滑器停稳且请求速度为零 |
| `JOGGING` | 已使能且有目标或尚未平滑停稳 |
| `STOPPING` | 已禁用但平滑器尚未停稳 |
| `HOME_MOVING` | 有HOME目标，尚未进入减速阶段 |
| `HOME_STOPPING` | HOME到位/取消/故障后进入减速 |
| `FAULT: ... \| STOPPING/STOPPED` | 锁存故障，后缀依据生成端平滑器是否停稳 |

典型操作过程：

```text
等待SDK/反馈 → DISABLED
→ 显式ENABLE → ENABLED_IDLE
→ 按住deadman并给方向 → JOGGING
→ 松开deadman → 零目标、平滑减速 → ENABLED_IDLE
→ STOP → STOPPING → DISABLED

DISABLED → 显式HOME → HOME_MOVING → HOME_STOPPING → DISABLED
```

松开deadman只让桥发零，链路健康时不会自动禁用；STOP/CANCEL、断链或输入无效会撤销使能。

当前串口桥 `controllerCode()` 尚未单独映射新增的 `WAITING_FOR_SDK`，所以ROS文字状态可以看到该名称，但串口控制器枚举会回传 `UNKNOWN`。等待底层进入 `DISABLED` 后再发ENABLE即可。

**`DISABLED`、故障后缀`STOPPED`及普通STOP应答主要依据生成端平滑器和事务状态，不等同于硬件测量确认整台机械臂已经物理静止。** HOME结果额外检查实际反馈误差、估计速度及反馈新鲜度，要求更严格。

普通控制故障由 `fault()` 置零目标并锁存，条件恢复后可尝试RESET；RESET要求已初始化、禁用、无HOME、无致命故障、平滑器停稳、反馈健康、停止位姿安全且跟随误差合格，成功后也不自动使能。SDK后端停流或致命计算/硬限位故障通常需要重启节点。

## 10. HOME控制也复用同一条伺服管线

[`MoveHome.action`](../aubo/aubo_ros_control/action/MoveHome.action) 的goal为空；目标从YAML读取，result为 `success/message`，feedback包含实际与目标关节位置、最大误差和stopping。

### 10.1 接受条件

`startHome()` 要求无其他HOME、点动未使能、未退出、已初始化、无故障、平滑器停稳、反馈健康、制动状态安全，且生成位置与实际反馈各轴误差不超过0.01 rad；SDK `armMotion()`也必须成功。它不会调用阻塞式SDK `moveJoint`。

### 10.2 关节空间回授

```text
e_i = home_i - position_i
qdot_raw_i = 0.8 × e_i
scale = min(1, 所有 min(home_joint_velocity, V_i) / |qdot_raw_i|)
qdot_home = qdot_raw × scale
```

默认 `home_joint_velocity=0.10 rad/s`。这里误差依据生成轨迹位置；实际反馈另外用于最终到位判定。
最大生成位置误差小于0.001 rad时开始减速；超出90 s触发 `home_timeout`。
HOME绕过笛卡尔雅可比逆解，因此不受点动奇异阈值直接限制，但仍经过相同平滑器、制动碰撞检查、限位、跟随误差和SDK下发检查。

### 10.3 完成与取消判定

`updateHome()` 约10 Hz发布反馈，只有以下条件同时满足才给出最终结果：进入stopping、平滑器停稳、生成与实际各轴误差不超过0.01 rad、估计反馈关节速度不超过0.01 rad/s、反馈新鲜。

随后有故障则ABORTED，已取消则CANCELED，否则实际最大HOME误差不超过0.005 rad才SUCCEEDED，超差则ABORTED。所有结果均保持点动禁用。

## 11. 参数与时序速查

### 11.1 YAML运动参数

来源：[`cartesian_jog.yaml`](../aubo/aubo_ros_control/config/cartesian_jog.yaml)，加载到 `/aubo_cartesian_jog` 私有命名空间。下面是该launch加载后的值，不应与C++缺参时的fallback混淆，例如C++ `max_linear_velocity` fallback为0.02，而YAML覆盖为0.10。

| 参数 | 当前值 | 单位/作用 |
| --- | --- | --- |
| `base_link / tool_link / group_name` | `base_link / tcp_link / aubo_i5` | KDL链、控制坐标系、MoveIt组 |
| `max_linear_velocity` | `0.10` | m/s，XYZ合速度上限 |
| `control_frequency` | `50.0` | Hz；周期须包含1..10个完整5 ms点 |
| `command_timeout / feedback_timeout` | `0.15 / 0.15` | s |
| `max_following_error` | `0.12` | rad，生成与实际位置差阈值 |
| `joint_limit_margin` | `0.08` | rad，限位余量 |
| `dls_lambda` | `0.02` | 阻尼逆解参数 |
| `singularity_stop / singularity_slow` | `0.008 / 0.06` | 最小奇异值停止/减速阈值 |
| `collision_resolution` | `0.002` | rad，制动预测碰撞采样间隔 |
| `home_joint_positions` | `[0,0,1.6292,0,1.6628,0]` | rad，J1..J6，非全零位 |
| `home_joint_velocity / home_timeout` | `0.10 / 90.0` | rad/s、s |
| `planning_scene_topic` | `/planning_scene` | 外部场景输入 |
| `initial_scene_service` | 空字符串 | 默认不主动获取既有完整场景 |
| `sdk_mac_buffer_target / sdk_mac_buffer_limit` | `300 / 360` | 关节标量，即50/60个六轴点 |
| `sdk_diagnosis_timeout` | `0.15` | s |
| `robot_ip / server_port` | `192.168.1.2 / 8899` | IP由launch参数覆盖 |
| `username / password` | 见YAML | SDK登录配置 |
| `collision_class / require_real_robot` | `6 / true` | startup碰撞等级、要求真实机械臂 |

关节顺序固定为 `shoulder_joint, upperArm_joint, foreArm_joint, wrist1_joint, wrist2_joint, wrist3_joint`。

| 限制 | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| 下限rad | -3.04 | -1.0471976 | -3.04 | -3.04 | -3.04 | -3.04 |
| 上限rad | 3.04 | 1.0471976 | 3.04 | 3.04 | 3.04 | 3.04 |
| 速度rad/s | 0.25 | 0.25 | 0.25 | 0.35 | 0.35 | 0.35 |
| 加速度rad/s² | 0.40 | 0.40 | 0.40 | 0.60 | 0.60 | 0.60 |
| jerk rad/s³ | 8 | 8 | 8 | 12 | 12 | 12 |

YAML中的 `controller_command_topic/controller_manager_service/controller_name` 只用于显式选择的旧ros_control路径；`gazebo_command_topics` 用于Gazebo。它们不参与默认SDK运动输出。

### 11.2 各层超时不能互相替代

| 检查 | 阈值 | 处理位置与行为 |
| --- | --- | --- |
| 有效串口输入新鲜度 | 100 ms | 桥撤销armed、零指令、取消HOME、请求禁用 |
| 控制器状态新鲜度 | 300 ms | 桥视为UNKNOWN，活动授权撤销 |
| 使能状态确认 | 1 s | 服务成功后仍需新的ENABLED_IDLE |
| 串口回传关节有效期 | 500 ms | 清除joint_mask，不是底层反馈容忍时间 |
| 点动command | 150 ms | 底层故障并置零目标 |
| 实际SDK推送缓存 | 150 ms | SDK readState失败，底层故障 |
| 活动控制目标 | 默认40 ms | `pointTarget()`触发目标超时 |
| 单点生成总耗时 | 20 ms | 致命计算超时，不发送本点 |
| 控制目标计算耗时 | 默认20 ms | 达到控制周期预算触发致命故障 |
| SDK单次发送 | 默认100 ms | 后端停流 |
| SDK诊断请求/连续无有效响应 | 150 ms | 首次授权前撤销就绪并等待；授权后后端停流 |
| HOME | 90 s | HOME超时故障并请求减速 |

这些是软件检查阈值，触发还依赖线程获得执行机会，不能当作硬实时响应保证。

## 12. 一次X+点动、松手与退出的实际过程

以基坐标10 mm/s为例：

1. MCU持续响应POLL，完成有效/校准标志并回中松键。
2. ENABLE获得服务成功及新状态确认，桥armed、底层enabled。
3. MCU发 `frame=0, speed=100, axis=(1000,0,0), deadman=1`。
4. 桥发布 `linear=(0.01,0,0) m/s`。
5. 下一次目标线程用生成轨迹位置计算FK/Jacobian、捕获姿态、计算关节速度及整体缩放。
6. SDK查询发现足够MAC缺口且生产额度充足，调用生成器若干次，逐点平滑、积分、验证并组批发送。
7. 实机执行队列中的点，SDK推送反馈；生成与实际位置偏差超过0.12 rad会故障。
8. 松开deadman后桥发零；随后生成的新点逐步减速，但已提交的点不能撤回。
9. 平滑器停稳后底层可能进入ENABLED_IDLE，链路正常时无需重新使能即可再次按住点动。

实际松手延迟包含MCU采样、轮询、ROS发布与调度、SDK同步调用、已有前瞻点、平滑减速以及机械臂跟随。不能只用20 ms或100 ms代表总停止时间。

桥正常退出先 `halt()`，最多约2 s等待禁用相关事务；点动节点处理SIGINT/SIGTERM时保持回调与SDK运行，先请求零目标和取消HOME，健康时最多约3 s等待平滑器停稳，再留400 ms名义缓冲排空余量。随后停止线程、退出透传、注销回调和登录、释放文件锁。该排空等待不证明硬件实际队列已经清空。

## 13. 查看状态与定位问题

先加载工作空间环境，以下查看命令分别在终端执行：

```bash
source /home/zlab/aubo/ros_mobile_manipulation_lab/devel/setup.bash
rostopic echo /remote/cartesian_status
rostopic echo /cartesian_jog/state
rostopic echo /cartesian_jog/command
rostopic echo /cartesian_jog/sdk_joint_states
rosparam get /aubo_cartesian_jog
rosnode info /aubo_cartesian_jog
```

| 现象 | 优先查看 |
| --- | --- |
| `WAITING_FOR_SDK` | 连续3次及时空MAC诊断、诊断RPC耗时；串口枚举暂显示UNKNOWN |
| 串口收到字节但没有有效输入 | 串口诊断的bytes/frames/accepted；版本、类型、CRC、session/sequence |
| ENABLE服务成功但不能点动 | 桥armed、使能确认、是否等到新ENABLED_IDLE、是否中立/松键 |
| 使能后仍不动 | deadman、axis、speed、底层首次零指令要求、command坐标系与时间戳 |
| 速度低于遥控设定 | 关节限速、奇异值缩放、限位制动余量、平滑器过渡 |
| `following_error` | 生成位置领先量、实机反馈、MAC前瞻、执行及反馈延迟 |
| `control_computation_overrun` | 控制/供点计算耗时、锁等待、碰撞检查负载 |
| SDK后端故障/节点退出 | `[sdk/transport]`、`[sdk/history]`、发送返回耗时、MAC与反馈年龄 |
| STOP有应答但实机仍有短暂运动 | 已提交轨迹、平滑尾段；注意普通DISABLED不是硬件静止确认 |

当前仓库[点动说明](../aubo/aubo_ros_control/CARTESIAN_JOG.md)记录过SDK同步发送超时，且连续XYZ实机点动尚未验证通过。进一步时序诊断见[SDK时间线与MAC分析](../aubo/aubo_ros_control/TIMING_DIAGNOSIS.md)。本文保留该验证边界，不将代码设计或离线测试视为实机连续运动通过。

## 14. 建议阅读源码顺序

1. 顶层launch → `cartesian_jog_real.launch` → `cartesian_jog.launch`：确定参数和节点。
2. 桥 `receive / tick / publishTwist`：理解授权与XYZ输入。
3. 点动 `command / enable / desiredVelocity`：理解指令检查、姿态保持和逆解。
4. `updateControlTarget / pointTarget / generate / interpolatePoint`：理解50 Hz目标和5 ms点。
5. `VelocitySmoother / safeStop`：理解平滑、减速与碰撞预测。
6. SDK `connect / queryDiagnosis / jogOutputLoop / healthyAt`：理解实际传输与故障边界。
7. `startHome / homeVelocity / updateHome / publishStatus`：理解HOME和状态结果。

## 15. 误差怎样计算、分解和记录

### 15.1 先统一时间与被比较的轨迹

应至少区分以下量：

| 量 | 含义 | 当前可获取的来源 |
| --- | --- | --- |
| `v_bridge(t)` | 经过授权、深度换算及桥接上限后的输入速度 | `/cartesian_jog/command` |
| `q_gen[n]` | 平滑积分产生的第n个位置点 | 完整SDK point trace；`joint_target`只提供降采样快照 |
| `q_sent[n]` | 属于成功返回批次的点 | 关联point、batch与send事件；成功返回仍不等于已执行 |
| `q_fb(t)` | SDK最新实际关节反馈 | `/cartesian_jog/sdk_joint_states` |
| `p_fb_model(t)` | 用相同模型对反馈做FK得到的TCP位置 | `FK(q_fb)`，或时间对应的base→TCP TF |
| `p_external(t)` | 外部测量的真实TCP位置，换算到同一基坐标 | 外部标定/测量系统，本入口没有此测量值 |

这里n是**5 ms轨迹点序号**，t是采集时间，两者不能直接混为一谈。生成时刻不等于执行时刻，`joint_target.header.stamp`也不是控制柜承诺的执行时间。

软件跟随保护实际检查 `q_gen_now-q_fb_now`，其中生成点可能领先控制柜正在执行的点。局部恒速近似下，若某轴0.25 rad/s、名义前瞻0.25 s，即使执行完全跟随已到期轨迹，当前生成端与实际端也可能相差约0.0625 rad。末端10 mm/s时对应名义2.5 mm领先量。因此0.12 rad是当前软件阈值，不能据此宣称定位精度为0.12 rad或已测得真实跟随误差。

动态跟踪精度应比较 `q_reference_at_execution_time(t)-q_fb(t)`；当前接口没有硬件执行点编号/时间戳，不能精确恢复这一配对。可以另行通过轨迹与反馈做延迟估计并报告估计误差，但不能将固定250 ms平移当作已测得的真实延迟。稳定起止点之间的位移比较能减少这种相位混淆，仍需记录输入窗口和减速尾段。

### 15.2 四种位移及误差分解

在统一基坐标、统一起止区间后，定义：

```text
Δp_ideal = ∫ v_bridge_base(t) dt
Δp_gen   = FK(q_gen_end).p - FK(q_gen_start).p
Δp_fb    = FK(q_fb_end).p  - FK(q_fb_start).p
Δp_ext   = p_external_end - p_external_start

e_algorithm = Δp_gen - Δp_ideal
e_follow    = Δp_fb  - Δp_gen
e_model     = Δp_ext - Δp_fb
e_total     = Δp_ext - Δp_ideal
            = e_algorithm + e_follow + e_model
```

上述等式是位移向量的代数分解，**只有起止点和轨迹阶段对应时才有相应的物理解释**。若输入截止时轨迹仍在排队，拿该时刻q_fb减未来q_gen，`e_follow`就混入排队相位。

- `e_algorithm`包含DLS偏差、共同缩放、平滑启停和离散重线性化；这些不一定属于程序错误。
- `e_follow`在执行时间对齐后描述生成轨迹与关节反馈所对应模型轨迹的差；还会受到反馈采样和同步误差影响。
- `e_model`包含运动学几何参数、工具TCP、坐标标定以及外部测量误差；仅凭关节反馈不能分离这些因素。

同一URDF计算 `q_gen`和`q_fb`的FK，只能评价该模型下的一致性，不能独立验证连杆尺寸或真实TCP的绝对精度。固定基座平移偏差会在起止位移中抵消，但会保留在绝对定位误差中；工具长度、零位和旋转标定误差则可能随姿态改变。

工具坐标指令的理想位移应明确用哪条姿态轨迹转换：源码采用生成轨迹 `R(q_gen)`，对应的命令解释可写为 `∫R(q_gen(t))v_tool(t)dt`；若用反馈姿态计算，则应另标为基于反馈姿态的参考。不要在比较中悄悄更换定义。

### 15.3 前进量、方向偏差与统计指标

设一段固定基坐标直线输入的单位方向为 `n`，例如X+为 `(1,0,0)`，则：

```text
L_ideal = nᵀ Δp_ideal
L_actual = nᵀ Δp_actual
有符号前进误差 e_parallel = L_actual - L_ideal
前进绝对误差 = |e_parallel|
前进相对误差 = e_parallel / |L_ideal| × 100%
横向误差 e_perp = (I - nnᵀ)(Δp_actual - Δp_ideal)
总位移误差 E = ||Δp_actual - Δp_ideal||
```

负的前进误差表示少走，正值表示多走。`L_ideal=0`时相对误差不定义；短行程也应优先给出mm误差，避免接近零的分母夸大百分比。若方向在过程中变化，应分段计算，或比较整条时序轨迹，而不是使用一个固定n概括全程。

对时间已对齐的M个误差样本 `e[k]=p_actual[k]-p_reference[k]`：

```text
RMSE = sqrt((1/M) Σ ||e[k]||²)
最大误差 = max ||e[k]||
稳态速度误差 = v_measured_steady - v_command_steady
```

稳态速度可对稳态窗口的 `nᵀp_fb(t)`作直线拟合，斜率即mm/s；注明窗口、是否仍在缩放、拟合残差。不要在启动20 ms区间用净位移除以时间评价稳态速度。

停止实验还应单独报告：输入归零到实机满足停稳判据的时间、该期间的前进量、相对预期终点的超调。停稳判据需写明速度阈值和持续时间，不能只用控制器状态文字替代。相同工况重复测量时，报告样本数、平均误差、标准差和最大值。

### 15.4 输入量化、模型和积分各自带来什么误差

**输入量化。** 假定输入采用四舍五入，单轴未饱和时axis的半个量化单位对应 `|δd|≤0.0005`，speed的半个单位对应 `|δS|≤0.05 mm/s`。一阶估计：

```text
|δv| ≲ S×0.0005 + |d|×0.05            # mm/s，不含二阶小量
```

例如S=100 mm/s、d=0.5，最不利一阶估计约0.075 mm/s，保持1 s约0.075 mm。若菜单本来只允许协议能精确表达的速度，speed并没有这项舍入误差；死区和ADC噪声还需要按实际固件单独统计。多轴饱和归一化时应传播完整向量，不能把单轴估计直接当成合速度误差。

**反馈量化。** 串口FEEDBACK仅回传mrad整数，不适合代替ROS原始双精度关节数据做精度分析。当前桥以 `std::lround(q×1000)`四舍五入，单轴量化误差约±0.0005 rad；在本演算点第2轴的TCP位置敏感度 `||Jv_2||≈0.4944 m/rad`，单这一轴的0.5 mrad就可能对应约0.247 mm的局部位置差。当前桥对非有限或超出int16范围的原始值不打包为有效角度；分析时还必须检查joint_mask及反馈新鲜度。

**运动学误差。** 小扰动时：

```text
δp ≈ Jv δq + J_geometry δπ
```

`δq`包括关节零偏/反馈误差，`δπ`包括连杆长度、固定安装变换和TCP参数误差。两者需要独立标定或外部测量才能分辨。前述URDF与SDK历史几何数值差异应先完成坐标定义核对。

**离散积分与重新线性化。** 单步TCP变化满足：

```text
p(q+h v_joint)-p(q) = h Jv(q) v_joint + O(||h v_joint||²)
```

将每一步FK差分与 `hJv v_joint`比较，可以看到局部非线性项；这不包含控制柜实际跟随。目标50 Hz保持、速度200 Hz平滑以及每次J基于生成q重算，又分别产生控制保持和动态变化。评估积分误差时应把这些因素与DLS残差分开。

**时间误差。** 恒速下同步误差近似带来 `|δp_time|≈|v|×|δt|`。例如100 mm/s时20 ms相位差就对应2 mm，10 mm/s时对应0.2 mm，可能远大于浮点舍入误差。网络发送耗时不能作为轨迹积分步长，也不能直接作为硬件执行延迟。

### 15.5 一个误差计算示例与待填写实验表

以下数字是**人为构造的算术示例**，没有对应实机记录。设X+、S=10 mm/s、50%协议深度，输入窗口2 s；将减速尾段也纳入终点，并正确对应各阶段端点后，假设得到：

```text
理想前进量：10×0.5×2 = 10.00 mm
生成轨迹前进量：          9.72 mm
反馈FK前进量：            9.60 mm
外部测量前进量：          9.55 mm
```

只考虑X方向时，算法位移差为−0.28 mm，跟随位移差为−0.12 mm，模型/测量位移差为−0.05 mm，总误差−0.45 mm，相对误差−4.5%。这些假设数字只展示分解方法，不能用于评价当前参数、计算实际补偿增益或宣称某个速度下的精度。

实际记录可采用下表，每组保留完整原始记录；“待测”必须由测量填写：

| 工况 | S，mm/s | 协议深度 | axis_x | 恒定输入时间，s | 理想前进量，mm | 生成前进量，mm | 反馈FK前进量，mm | 外测前进量，mm | 停止追加量，mm |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A | 1 | 25% | 250 | 1 | 0.25 | 待测 | 待测 | 待测 | 待测 |
| B | 10 | 25% | 250 | 1 | 2.5 | 待测 | 待测 | 待测 | 待测 |
| C | 10 | 50% | 500 | 1 | 5 | 待测 | 待测 | 待测 | 待测 |
| D | 10 | 100% | 1000 | 1 | 10 | 待测 | 待测 | 待测 | 待测 |
| E | 50 | 50% | 500 | 1 | 25 | 待测 | 待测 | 待测 | 待测 |
| F | 100 | 25% | 250 | 1 | 25 | 待测 | 待测 | 待测 | 待测 |

E/F具有相同理想速度，可用于核对“菜单速度×深度”是否一致；实际比较还需保持起始q、坐标系、模型、使能姿态、平滑器初态及输入时序相同。不同机械臂姿态下，同样的输入会有不同J、DLS偏差和缩放，不能混作同一工况。

这张表列出待验证工况，不是已通过实机的执行序列。现有连续点动验证边界仍见第13节；文档和离线计算没有改变这一状态。

### 15.6 当前日志怎样采集和解释

在已经运行的目标系统上，可被动记录相关ROS话题；以下是采集示例，不会发布运动指令：

```bash
rosbag record -O /tmp/aubo_remote_jog_measurement.bag \
  /cartesian_jog/command \
  /cartesian_jog/joint_target \
  /cartesian_jog/servo_diagnostics \
  /cartesian_jog/sdk_joint_states \
  /cartesian_jog/state /remote/cartesian_status \
  /tf /tf_static /rosout
```

每次采集应使用新的文件路径。协议原始axis、speed、deadman、ADC并不全部出现在上述ROS话题中，应另保留MCU或串口接收日志；不能仅从桥输出反推所有原始字段。

`/cartesian_jog/servo_diagnostics`是 `Float64MultiArray`，`data`的零起始下标为：

| 下标 | 含义 | 单位/解释 |
| --- | --- | --- |
| 0 | 最近生成点的ROS时间戳 | s，不是硬件执行时间 |
| 1～3 | `diagnostic_requested_` | 基坐标请求线速度，m/s |
| 4～6 | `J×qdot_target`的线速度部分 | 逆解及共同缩放后的估计值，m/s |
| 7～9 | `J×filters.velocity`的线速度部分 | 平滑后的局部估计值，m/s |
| 10 | 最小奇异值 | 当前数值尺度 |
| 11 | 实际使用的λ | 默认SDK 0.02 |
| 12 | 共同缩放β | 0～1 |
| 13 | 后端编码 | SDK=2、ros_control=1、Gazebo=0 |

诊断与 `joint_target`约50 Hz定时发布，J和逆解诊断来自最近一次目标计算，平滑速度来自发布快照，因此它们不严格构成同一个5 ms点的同步记录。零输入、HOME或故障阶段某些诊断值被清零或沿用旧值，也不能据此重建完整轨迹；分析完整5 ms序列应使用SDK timing trace。

顶层遥控launch没有转发 `timing_trace_path`。需要完整点记录时，可以用下层实机入口和桥分别启动，构成同一SDK运动路径。下面仅给出启动方式，运动仍按第4节显式授权；不要与另一套SDK/ros_control运动节点重复运行：

```bash
# 终端1；每次替换为新的绝对CSV路径
roslaunch aubo_ros_control cartesian_jog_real.launch \
  backend:=sdk panel:=false robot_ip:=192.168.1.2 \
  timing_trace_path:=/tmp/aubo_remote_jog_timing_run01.csv

# 终端2
roslaunch aubo_remote_bridge cartesian_serial_bridge.launch \
  port:=/dev/ttyUSB0 joint_states_topic:=/joint_states max_speed_mm_s:=100
```

trace在内存记录，节点正常退出并join所有写入线程后才导出CSV；采集过程中磁盘文件不提供实时完整记录。分析时关联 `command→target→point→batch_append→send_begin/send_end`，检查是否丢事件以及批次结果。事件耗时使用steady时钟，`source_ros_ns`属于ROS时钟域，不能直接相减。MAC观测不能恢复硬件逐点执行时间。

同时保存生效ROS参数、URDF/SRDF、源码版本/修改状态、SDK与控制柜版本、真实工具定义和反馈采集方式，这样“同样的速度与深度”才具有可复算的上下文。

## 16. 离线复算程序：DH、雅可比、逆解和四点积分

本节四点积分沿用第7.4节的原参数算例；该自包含算例未读取当前 launch/YAML 的加速度上限。

下面程序只读取本地URDF/xacro的XML关节字段并执行NumPy计算，不导入ROS、不连接SDK、不发布运动。依赖Python 3和NumPy。将代码保存为临时文件后，在仓库 `src/` 目录运行；也可将仓库 `src/` 绝对路径作为第一个参数。

程序从URDF读取六轴和工具长度，DH表、闭式位姿、闭式雅可比共用这些几何变量，不另行写死第二套长度；α和θ偏置采用第6.7.2节已验证的标准DH坐标约定。程序先检查原始axis、平移布局和固定旋转仍适用于此推导，再检查：理想化URDF与DH的逐关节固定坐标变换关系、展开矩阵与DH连乘及闭式位姿的一致性、闭式雅可比与几何叉乘的一致性、原始URDF解析雅可比与位置/旋转中心差分的一致性，RPY提取后旋转重建、欧拉奇异分支、六维解析雅可比，以及DLS线性系统残差；并打印参数来源、HOME六维输出与各级原点、第6.9及7.4节的数值。只检查运动学和积分，不执行碰撞检查、线程时序、流控或实机验证。

```python
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.cwd()
URDF = ROOT / "aubo/aubo_description/urdf/arm.xacro"
NAMES = ["shoulder_joint", "upperArm_joint", "foreArm_joint",
         "wrist1_joint", "wrist2_joint", "wrist3_joint"]
H = 0.005
np.set_printoptions(precision=9, suppress=True, linewidth=150)


def rotation(axis, angle):
    c, s = np.cos(angle), np.sin(angle)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def transform(r=None, p=(0., 0., 0.)):
    t = np.eye(4)
    t[:3, :3] = np.eye(3) if r is None else r
    t[:3, 3] = p
    return t


xml = ET.parse(URDF).getroot()
origins, joint_xyz = [], []
for name in NAMES:
    joint = xml.find("joint[@name='%s']" % name)
    assert joint.attrib["type"] == "revolute"
    assert np.array_equal(np.fromstring(joint.find("axis").attrib["xyz"], sep=" "),
                          [0., 0., 1.]), "关节轴改变，需重新推导DH"
    origin = joint.find("origin")
    xyz = np.fromstring(origin.attrib["xyz"], sep=" ")
    roll, pitch, yaw = np.fromstring(origin.attrib["rpy"], sep=" ")
    r = rotation("z", yaw) @ rotation("y", pitch) @ rotation("x", roll)
    ideal_r = np.round(r)
    assert np.max(np.abs(r-ideal_r)) < 2e-5, "固定旋转改变，不能直接沿用π/2近似"
    assert np.array_equal(ideal_r.T @ ideal_r, np.eye(3))
    assert np.linalg.det(ideal_r) == 1
    joint_xyz.append(xyz)
    origins.append(transform(r, xyz))

# 唯一长度来源：原始URDF。以下提取仅适用于本文已验证的关节布局。
D1 = joint_xyz[0][2]
A2_LEN = joint_xyz[2][0]
A3_LEN = joint_xyz[3][0]
D4 = joint_xyz[1][1]
D5 = joint_xyz[4][1]
D6 = -joint_xyz[5][1]
expected_xyz = np.array([[0, 0, D1], [0, D4, 0], [A2_LEN, 0, 0],
                         [A3_LEN, 0, 0], [0, D5, 0], [0, -D6, 0]])
assert np.allclose(joint_xyz, expected_xyz, atol=1e-12, rtol=0), "平移布局改变，需重建DH"
assert min(D1, A2_LEN, A3_LEN, D4, D5, D6) > 0
# 读取当前模型的三个固定工具变换，避免漏掉TCP偏置。
gripper_xml = ET.parse(ROOT / "aubo/aubo_description/urdf/jiazhua.urdf").getroot()
arm_xml = ET.parse(ROOT / "aubo/aubo_description/urdf/aubo_i5_with_camera.xacro").getroot()
tool = np.eye(4)
for tree, name in [(arm_xml, "ee_link_joint"),
                   (gripper_xml, "gripper_joint"), (gripper_xml, "tcp_joint")]:
    origin = tree.find("joint[@name='%s']/origin" % name)
    xyz = np.fromstring(origin.attrib["xyz"], sep=" ")
    roll, pitch, yaw = np.fromstring(origin.attrib["rpy"], sep=" ")
    tool = tool @ transform(rotation("z", yaw) @ rotation("y", pitch)
                            @ rotation("x", roll), xyz)
TOOL_LENGTH = tool[2, 3]
assert np.allclose(tool, transform(p=(0, 0, TOOL_LENGTH)), atol=1e-12, rtol=0), "工具不再同轴，需重推闭式模型"
ELL = D6 + TOOL_LENGTH
print("URDF几何 d1,a2,a3,d4,d5,d6,lt (m):",
      [D1, A2_LEN, A3_LEN, D4, D5, D6, TOOL_LENGTH])


def forward(q, ideal=False):
    t, axes, points = np.eye(4), [], []
    for origin, angle in zip(origins, q):
        o = origin.copy()
        if ideal:
            # 仅此模型的固定旋转接近90°/180°，可作此理想化。
            o[:3, :3] = np.round(o[:3, :3])
        t = t @ o
        axes.append(t[:3, 2].copy())
        points.append(t[:3, 3].copy())
        t = t @ transform(rotation("z", angle))
    return t @ tool, axes, points


def jacobian(q, ideal=False):
    t, axes, points = forward(q, ideal=ideal)
    p = t[:3, 3]
    return np.column_stack([np.r_[np.cross(z, p-o), z]
                            for z, o in zip(axes, points)])


# URDF几何的标准DH手算近似：a, alpha, d, theta_offset。
# 数值计算基准仍是forward(q)，这里将固定旋转理想化为整倍数π/2。
DH = [(0, np.pi/2, D1, 0),
      (A2_LEN, np.pi, 0, np.pi/2),
      (A3_LEN, np.pi, 0, 0),
      (0, np.pi/2, D4, np.pi/2),
      (0, np.pi/2, D5, np.pi),
      (0, 0, D6, 0)]


def forward_dh(q):
    t = np.eye(4)
    for qi, (a, alpha, d, offset) in zip(q, DH):
        t = (t @ transform(rotation("z", qi+offset), (0, 0, d))
             @ transform(rotation("x", alpha), (a, 0, 0)))
    return t @ tool


# 第6.7.5节逐项展开的六个关节矩阵。
def expanded_matrices(q):
    c1, c2, c3, c4, c5, c6 = np.cos(q)
    s1, s2, s3, s4, s5, s6 = np.sin(q)
    return [
        np.array([[c1, 0, s1, 0], [s1, 0, -c1, 0],
                  [0, 1, 0, D1], [0, 0, 0, 1]]),
        np.array([[-s2, c2, 0, -A2_LEN*s2], [c2, s2, 0, A2_LEN*c2],
                  [0, 0, -1, 0], [0, 0, 0, 1]]),
        np.array([[c3, s3, 0, A3_LEN*c3], [s3, -c3, 0, A3_LEN*s3],
                  [0, 0, -1, 0], [0, 0, 0, 1]]),
        np.array([[-s4, 0, c4, 0], [c4, 0, s4, 0],
                  [0, 1, 0, D4], [0, 0, 0, 1]]),
        np.array([[-c5, 0, -s5, 0], [-s5, 0, c5, 0],
                  [0, 1, 0, D5], [0, 0, 0, 1]]),
        np.array([[c6, -s6, 0, 0], [s6, c6, 0, 0],
                  [0, 0, 1, D6], [0, 0, 0, 1]])]


def closed_terms(q):
    q1, q2, q3, q4, q5, q6 = q
    psi, gamma = q2-q3, q2-q3+q4
    c1, s1 = np.cos(q1), np.sin(q1)
    er, et, ez = np.array([c1, s1, 0]), np.array([-s1, c1, 0]), np.array([0, 0, 1])
    cp, sp = np.cos(psi), np.sin(psi)
    cg, sg = np.cos(gamma), np.sin(gamma)
    c5, s5 = np.cos(q5), np.sin(q5)
    rho = -A2_LEN*np.sin(q2)-A3_LEN*sp-D5*sg+ELL*s5*cg
    eta = D4+ELL*c5
    height = D1+A2_LEN*np.cos(q2)+A3_LEN*cp+D5*cg+ELL*s5*sg
    return er, et, ez, cp, sp, cg, sg, c5, s5, rho, eta, height


# 第6.7.7节最终矩阵的等价闭式位姿，不调用DH连乘。
def forward_closed(q):
    er, et, ez, cp, sp, cg, sg, c5, s5, rho, eta, height = closed_terms(q)
    u = c5*cg*er+s5*et+c5*sg*ez
    w = -sg*er+cg*ez
    n = s5*cg*er-c5*et+s5*sg*ez
    c6, s6 = np.cos(q[5]), np.sin(q[5])
    r = np.column_stack((c6*u+s6*w, -s6*u+c6*w, n))
    return transform(r, rho*er-eta*et+height*ez)


def rpy_from_rotation(r, eps=1e-10):
    # R = Rz(yaw) Ry(pitch) Rx(roll)，返回rad。
    k = np.hypot(r[0, 0], r[1, 0])
    pitch = np.arctan2(-r[2, 0], k)
    if k > eps:
        roll = np.arctan2(r[2, 1], r[2, 2])
        yaw = np.arctan2(r[1, 0], r[0, 0])
    else:
        # 欧拉奇异时选yaw=0的一组等价解。
        roll = np.arctan2(-r[1, 2], r[1, 1])
        yaw = 0.
    return np.array([roll, pitch, yaw])


def rotation_from_rpy(rpy):
    roll, pitch, yaw = rpy
    return rotation("z", yaw) @ rotation("y", pitch) @ rotation("x", roll)


def pose_vector(q, ideal=False):
    # 默认保留原始URDF；ideal=True时使用本文闭式DH模型。
    t = forward_closed(q) if ideal else forward(q)[0]
    return np.r_[t[:3, 3], rpy_from_rotation(t[:3, :3])]


# 第6.8.3～6.8.4节的闭式六维雅可比，不调用几何叉乘。
def jacobian_closed(q):
    er, et, ez, cp, sp, cg, sg, c5, s5, rho, eta, height = closed_terms(q)
    q2 = q[1]
    rho2 = -A2_LEN*np.cos(q2)-A3_LEN*cp-D5*cg-ELL*s5*sg
    rho3 = A3_LEN*cp+D5*cg+ELL*s5*sg
    rho4 = -D5*cg-ELL*s5*sg
    zeta2 = rho
    zeta3 = A3_LEN*sp+D5*sg-ELL*s5*cg
    zeta4 = -D5*sg+ELL*s5*cg
    linear = np.column_stack((eta*er+rho*et,
                              rho2*er+zeta2*ez,
                              rho3*er+zeta3*ez,
                              rho4*er+zeta4*ez,
                              ELL*(c5*cg*er+s5*et+c5*sg*ez),
                              np.zeros(3)))
    angular = np.column_stack((ez, -et, et, -et, -sg*er+cg*ez,
                               s5*cg*er-c5*et+s5*sg*ez))
    return np.vstack((linear, angular))


# 第6.7.4节Ci的常量旋转与平移。
ma = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]])
mb = np.diag([1, -1, -1])
mc = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
changes = [np.eye(4), transform(ma), transform(mb, (A2_LEN, 0, -D4)),
           transform(mb, (A3_LEN, 0, D4)), transform(ma), transform(mc), np.eye(4)]


rng = np.random.default_rng(20261030)
max_dh_error, max_closed_error, max_closed_j_error = 0., 0., 0.
for _ in range(100):
    # 离线几何采样，不判断该姿态是否碰撞。
    q = rng.uniform(-1., 1., 6)
    dh_pose = forward_dh(q)
    delta = np.max(np.abs(dh_pose-forward(q, ideal=True)[0]))
    max_dh_error = max(max_dh_error, delta)
    assert delta < 1e-12
    explicit_pose = np.eye(4)
    for i, (ai, origin) in enumerate(zip(expanded_matrices(q), origins)):
        oi = origin.copy()
        oi[:3, :3] = np.round(oi[:3, :3])
        # Ai = Ci-1^-1 Ti Ci，写成乘法以避免显式求逆。
        assert np.allclose(changes[i] @ ai,
                           oi @ transform(rotation("z", q[i])) @ changes[i+1],
                           atol=1e-12, rtol=0)
        explicit_pose = explicit_pose @ ai
    assert np.allclose(explicit_pose @ tool, dh_pose, atol=1e-12, rtol=0)
    pose = forward_closed(q)
    delta = np.max(np.abs(pose-dh_pose))
    max_closed_error = max(max_closed_error, delta)
    assert delta < 1e-12
    assert np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-12, rtol=0)
    assert abs(np.linalg.det(pose[:3, :3])-1) < 1e-12
    rpy = rpy_from_rotation(pose[:3, :3])
    assert np.allclose(rotation_from_rpy(rpy), pose[:3, :3], atol=1e-12, rtol=0)
    delta_j = np.max(np.abs(jacobian_closed(q)-jacobian(q, ideal=True)))
    max_closed_j_error = max(max_closed_j_error, delta_j)
    assert delta_j < 1e-12
print("理想URDF/DH最大矩阵元素差:", max_dh_error)
print("闭式位姿/DH最大矩阵元素差:", max_closed_error)
print("闭式/几何雅可比最大元素差:", max_closed_j_error)

# 检查正负pitch奇异姿态；只比较重建R，不比较非唯一的角度。
for pitch in [-np.pi/2, np.pi/2]:
    r_singular = rotation_from_rpy([.3, pitch, -.7])
    r_rebuilt = rotation_from_rpy(rpy_from_rotation(r_singular))
    assert np.allclose(r_rebuilt, r_singular, atol=1e-12, rtol=0)

q = np.array([0., 0., 1.6292, 0., 1.6628, 0.])
print("HOME六输入关节角(rad):", q)
print("HOME闭式六输出(m, rad):", pose_vector(q, ideal=True))
print("HOME原始URDF六输出(m, rad):", pose_vector(q))
print("HOME闭式RPY(deg):", np.rad2deg(pose_vector(q, ideal=True)[3:]))
# 第6.7.9节的解析雅可比：J的角速度行转换为RPY变化率。
roll, pitch, yaw = pose_vector(q, ideal=True)[3:]
euler_rate = np.array([[np.cos(yaw)*np.cos(pitch), -np.sin(yaw), 0],
                       [np.sin(yaw)*np.cos(pitch),  np.cos(yaw), 0],
                       [-np.sin(pitch), 0, 1]])
j_ideal = jacobian_closed(q)
j_analytic = np.vstack((j_ideal[:3], np.linalg.solve(euler_rate, j_ideal[3:])))
j_analytic_fd = np.zeros((6, 6))
for i in range(6):
    dq = np.eye(6)[i]*1e-6
    difference = pose_vector(q+dq, ideal=True)-pose_vector(q-dq, ideal=True)
    # 按最短角差处理atan2的±π分支。
    difference[3:] = (difference[3:]+np.pi) % (2*np.pi)-np.pi
    j_analytic_fd[:, i] = difference/(2e-6)
assert np.max(np.abs(j_analytic-j_analytic_fd)) < 1e-8
print("HOME解析雅可比/六输出中心差分最大差:",
      np.max(np.abs(j_analytic-j_analytic_fd)))
t0 = forward(q)[0]
j = jacobian(q)
t_stage = np.eye(4)
for i, ai in enumerate(expanded_matrices(q), 1):
    t_stage = t_stage @ ai
    print("HOME DH原点", i, "(m):", t_stage[:3, 3])
print("HOME闭式4x4模型:\n", forward_closed(q))
assert np.allclose(forward_closed(q), forward_dh(q), atol=1e-12, rtol=0)
assert np.allclose(jacobian_closed(q), jacobian(q, ideal=True), atol=1e-12, rtol=0)
# 通过中心差分核对全部六行；Rdot R^T的反对称部分给基坐标角速度。
eps = 1e-6
j_fd = np.zeros((6, 6))
for i in range(6):
    dq = np.eye(6)[i] * eps
    plus, minus = forward(q+dq)[0], forward(q-dq)[0]
    j_fd[:3, i] = (plus[:3, 3] - minus[:3, 3]) / (2*eps)
    skew = ((plus[:3, :3] - minus[:3, :3]) / (2*eps)) @ t0[:3, :3].T
    j_fd[3:, i] = np.array([skew[2, 1]-skew[1, 2],
                            skew[0, 2]-skew[2, 0],
                            skew[1, 0]-skew[0, 1]]) / 2
assert np.max(np.abs(j_fd-j)) < 1e-8
print("Jacobian中心差分最大差:", np.max(np.abs(j_fd-j)))
print("原始URDF TCP位置(m):", t0[:3, 3])
print("DH/原始URDF TCP位置差(mm):",
      (forward_dh(q)[:3, 3]-t0[:3, 3])*1000)
print("J:\n", j)

b = np.array([.01, 0, 0, 0, 0, 0])
damping = .02
system = j @ j.T + damping**2 * np.eye(6)
# NumPy solve用于复算；控制代码使用Eigen LDLT，均不显式构造逆矩阵。
y = np.linalg.solve(system, b)
raw = j.T @ y
assert np.linalg.norm(system @ y - b) < 1e-12
sigma = np.linalg.svd(j, compute_uv=False)
velocity_limit = np.array([.25]*3 + [.35]*3)
acceleration = np.array([.60]*3 + [.80]*3)
jerk = np.array([8.]*3 + [12.]*3)
lower = np.array([-3.04, -1.0471976, -3.04, -3.04, -3.04, -3.04])
upper = -lower
beta = min(1., (sigma.min()-.008)/(.06-.008))
assert sigma.min() > .008
for i in range(6):
    if abs(raw[i]) > velocity_limit[i]:
        beta = min(beta, velocity_limit[i]/abs(raw[i]))
    room = upper[i]-.08-q[i] if raw[i] >= 0 else q[i]-lower[i]-.08
    # 本演算初态r=v=0，因此stoppingDistance=0。
    beta = min(beta, np.clip(room/.10, 0, 1))
target = beta * raw
print("H:\n", system)
print("y:", y)
print("奇异值:", sigma, "beta:", beta)
print("qdot_raw(rad/s):", raw)
print("resolved twist(m/s, rad/s):", j @ target)
print("局部平移速度误差(mm/s):", (j @ target-b)[:3]*1000)

alpha = np.minimum(1., jerk*H/(2*acceleration))
ramp, speed, qn = np.zeros(6), np.zeros(6), q.copy()
for n in range(1, 5):
    u = np.clip(target, -velocity_limit, velocity_limit)
    ramp += np.clip(u-ramp, -acceleration*H, acceleration*H)
    speed += alpha * (ramp-speed)
    qn += speed * H
    dp = (forward(qn)[0][:3, 3]-t0[:3, 3])*1000
    print("点", n, "r2=", ramp[1], "v2=", speed[1],
          "累计dq2=", qn[1]-q[1], "累计TCP位移(mm)=", dp)
```

运行方式示例：

```bash
python3 /tmp/aubo_jog_math_example.py \
  /home/zlab/aubo/ros_mobile_manipulation_lab/src
```

2026-11-02从文档提取上述程序运行：100组采样的DH/理想URDF最大矩阵元素差约 `7.77e-16`，闭式位姿/DH连乘最大元素差约 `6.94e-16`，闭式/几何雅可比最大元素差约 `3.33e-16`，逐关节Ci变换关系检查通过；HOME点原始URDF雅可比与中心差分的最大数值差约 `8.57e-11`，新增的100组姿态RPY重建及pitch=±π/2分支检查通过，HOME点解析雅可比与六维输出中心差分的最大差约 `1.68e-10`；DLS残差检查通过，四点积分结果与第7.4节一致。

2026-11-04统一参数来源后重新提取并运行本节程序，全部断言通过。从当前URDF读取到 `d1,a2,a3,d4,d5,d6,lt=[0.122,0.408,0.376,0.1215,0.1025,0.094,0.120] m`；与修改前程序进行100组角度对照，原始URDF计算结果未变，DH连乘、闭式位姿及闭式雅可比在 `1e-14`容差内一致。理想DH与理想URDF最大矩阵元素差约 `7.49e-16`；HOME点理想DH减原始URDF的TCP位置差为 `(-0.000408141,0.002461937,0.002017596) mm`。这一区别来自固定旋转理想化，原始URDF仍是数值基准。

其中 `/tmp/aubo_jog_math_example.py`是自行保存上面代码的路径，不是仓库已有控制脚本。若模型、工具或参数修改，必须重新计算并更新文中的表格；离线结果吻合只表示这些计算可以复现，不表示实机执行性能已通过验证。

## 17. 实机伺服画圆

### 17.1 启动与控制链路

在已编译 `aubo_ros_control` 和 `aubo_trajectory_tracking` 的工作空间中启动。先结束已有的串口遥控 launch 或其他点动指令源，并确认机械臂停稳。`tracking_real.launch` 会启动一套 `cartesian_jog_real.launch`，执行 SDK 登录、上电和透传初始化，等待显式的运动请求。跟踪面板和 RViz 默认开启。[实机 launch](../aubo/aubo_trajectory_tracking/launch/tracking_real.launch) · [编译与启动说明](../aubo/aubo_trajectory_tracking/README.md#启动)

```bash
source /home/zlab/aubo/ros_mobile_manipulation_lab/devel/setup.bash
roslaunch aubo_trajectory_tracking tracking_real.launch robot_ip:=192.168.1.2
```

上层使用 `config:=/绝对路径/tracking.yaml` 加载自定义跟踪参数，底层使用 `jog_config:=/绝对路径/cartesian_jog.yaml`。如果已经单独启动了 `cartesian_jog_real.launch panel:=false`，且该后端是唯一的运动指令执行端，可以运行 `roslaunch aubo_trajectory_tracking tracking.launch` 接入上层。

```text
解析圆轨迹 + 实际 TCP 位置反馈
  → trajectory_tracking（名义 50 Hz，计算基坐标系下的 XYZ 线速度）
  → /cartesian_jog/command（TwistStamped，角速度字段为零）
  → aubo_cartesian_jog（姿态保持、雅可比逆解、限速及制动碰撞检查）
  → 5 ms 关节位置点 → SDK 按需组批供点 → 控制柜
  → /cartesian_jog/sdk_joint_states → KDL 正运动学 → 实际 TCP 位置
```

画圆的线速度由参考速度前馈和实际 TCP 位置纠偏组成。实机默认 `kp=1.0 s⁻¹`、`ki=kd=0`，加速度前馈时间为 `0 s`。前馈限于 `max_speed` 的 80%，默认纠偏限于 20%，合量仍受 `max_speed` 约束。关节速度、加速度、平滑和安全检查沿用第 6～8 节的底层流程。原始六轴反馈用于跟踪和新鲜度检查，补齐夹爪关节后的 `/joint_states` 用于规划场景。[跟踪节点](../aubo/aubo_trajectory_tracking/src/trajectory_tracker.cpp) · [外环控制实现](../aubo/aubo_trajectory_tracking/src/tracking_control.h)

### 17.2 圆的起点、半径和速度

预览成功时记录实际 TCP `p₀`。在 `xy` 平面上，`p₀` 位于圆周，圆心是 `p₀ − (r, 0, 0)`。`xz`、`yz` 同样沿基坐标系对应的两条轴展开，圆心偏向第一条轴的负方向。

```text
u = clamp(t / T, 0, 1)
s = 10u³ − 15u⁴ + 6u⁵
θ = 2π × cycles × s
p_ref(t) = p₀ + [r(cos θ − 1), r sin θ, 0]    # xy 平面
v_ref,max = 1.875 × 2π × cycles × r / T
```

五次时间缩放使起点和终点的参考速度、参考加速度均为零。整数圈结束时参考 TCP 回到 `p₀`。圆相对起点的最大位移是直径，参数检查要求 `2r ≤ max_extent` 且 `v_ref,max ≤ 0.8 × max_speed`。[圆轨迹与参数检查](../aubo/aubo_trajectory_tracking/src/tracking_curve.h)

| 参数 | 实机默认值 | 含义 |
| --- | --- | --- |
| `shape / plane / cycles` | `circle / xy / 1` | 基坐标系 XY 平面单圈 |
| `radius` | `0.03 m` | 半径 30 mm，最大相对位移 60 mm |
| `duration` | `40 s` | 从起点到参考轨迹闭合的时长，随后进入末点收敛 |
| `max_speed` | `0.015 m/s` | 上层合速度上限 15 mm/s，默认圆的参考峰值约 8.84 mm/s |
| `max_extent` | `0.25 m` | 允许的相对起点最大位移 |
| `max_error` | `0.04 m` | 运行时 TCP 跟踪误差超过 40 mm 则触发故障停止 |
| `settle_tolerance / settle_speed / settle_timeout` | `0.002 m / 0.003 m/s / 15 s` | 末点位置容差、速度阈值、最长收敛等待 |

表中参数加载到 `/trajectory_tracking`。[实机默认配置](../aubo/aubo_trajectory_tracking/config/tracking.yaml)

### 17.3 从预览到停止

1. 等待原始关节反馈有效、底层 `/cartesian_jog/state` 为 `DISABLED`，跟踪准备状态为 `PREVIEW_READY`。在面板选择 `circle`，设置平面、半径、圈数、总时长和速度上限。
2. 可以直接使用当前位置。如果需要换起点，先点“搜索推荐起点”，检查 RViz 紫色候选曲线，再显式点“移动到推荐起点”，等准备状态为 `ARRIVED`。
3. 点击“更新预览”。默认启用整圈可行性检查，在固定末端姿态下逐点检查连续逆解、关节限位、规划场景碰撞、奇异性及关节速度和加速度预算。检查以模型和规划场景中的障碍物为依据，执行时仍有底层制动检查。成功后记录当前实际 TCP 并冻结本轮参数，RViz 青色线显示参考圆。修改参数或改变起始姿态后重新预览。开始时还会检查 TCP 相对预览起点的偏移，默认容差为 2 mm。[起点与整圈检查](../aubo/aubo_trajectory_tracking/src/trajectory_preparation.cpp)
4. 准备状态为 `START_READY` 时点击“开始跟踪”。上层请求底层使能，进入 `ARMING`，持续发送零速度至少 0.3 s。收到新的使能状态后进入 `RUNNING`，按 ROS 时间推进圆轨迹。橙色线显示反馈重建的实际 TCP 路径。
5. 参考时间结束后进入 `SETTLING`。默认要求末点位置误差在 2 mm 内，原始和趋势 TCP 速度均不超过 3 mm/s，连续满足 0.5 s 后请求禁用。上层收到禁用成功应答后显示 `COMPLETED`。超时、反馈或底层状态过期、误差超限等故障会触发零速度与禁用请求。
6. 途中可点“停止”，面板会请求取消起点准备并停止跟踪。软件停止后，控制柜中已提交的点和减速尾段仍可能继续执行。下一轮需重新预览并显式开始。[面板与 ROS 接口](../aubo/aubo_trajectory_tracking/README.md#可视化与接口)

### 17.4 无界面操作与数据查看

无界面启动时在实机命令末尾加 `panel:=false rviz:=false`。在已加载工作空间环境的终端中，先确认参数和准备状态，预览成功且状态到达 `START_READY` 后，再单独调用开始服务。

```bash
rostopic echo -n 1 /trajectory_tracking/readiness
rosparam get /trajectory_tracking
rosservice call /trajectory_tracking/preview
rostopic echo -n 1 /trajectory_tracking/readiness
```

```bash
# 请求实机开始画圆
rosservice call /trajectory_tracking/start
```

需要中途停止画圆时执行下列命令。如果正在移动到推荐起点，调用 `/trajectory_preparation/stop`。

```bash
rosservice call /trajectory_tracking/stop
```

| 要查看的内容 | 话题或入口 |
| --- | --- |
| 准备条件、运行阶段和故障原因 | `/trajectory_tracking/readiness`、`/trajectory_tracking/state`、`/cartesian_jog/state` |
| 参考圆、实际 TCP 路径、瞬时/峰值/RMS 误差 | `/trajectory_tracking/reference_path`、`/trajectory_tracking/actual_path`、`/trajectory_tracking/metrics` |
| 外环指令、六轴样本和伺服诊断 | `/trajectory_tracking/command_telemetry`、`/trajectory_tracking/joint_samples`、`/trajectory_tracking/servo_samples` |
| 导出曲线和原始数据 | 面板“跟踪曲线 / 导出”，或使用只读实验采集器 |

观察外环指令使用 `/trajectory_tracking/command_telemetry`，因为跟踪开始时要求 `/cartesian_jog/command` 恰好有一个执行订阅者。RMS 使用各反馈时间戳对应的参考位置与实际 TCP 的三维位置差，包含末点收敛阶段。实际 TCP 由 SDK 关节反馈和 URDF 正运动学重建。[采集与对比说明](../aubo/aubo_trajectory_tracking/EXPERIMENTS.md)

### 17.5 已有实机记录

2026-11-02 的实验记录包含 12 轮有效的实机 XY 单圈，半径 120 mm、参考时长 40 s。该任务的基线为 `kp=2.0`、`ki=kd=0`、加速度前馈 `0.100 s`、`max_speed=0.07 m/s`。两轮基线的 TCP 跟踪 RMS 分别为 0.9254 mm 和 0.9676 mm，统计口径为关节反馈重建的 TCP。另一次 SDK 同步发送耗时 112.72 ms，超过 100 ms 预算并中断，之后经现场确认停稳、恢复起点并补测。基线配置可通过 `config:=` 显式加载，默认启动仍读取第 17.2 节的 30 mm 圆配置。[实验记录说明](../aubo/aubo_trajectory_tracking/EXPERIMENTS.md#自动闭环实机矩阵会请求运动) · [实验基线 YAML](../aubo/aubo_trajectory_tracking/config/tracking_experiment_baseline.yaml)
