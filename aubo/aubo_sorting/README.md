# AUBO 固定机械臂颜色 / YOLO 抓取分拣

启动入口已按核心组合、快捷预设、实测工位和 hybrid 分层整理，
先看 [launch 启动索引](launch/README.md) 选择入口。原 `roslaunch aubo_sorting 文件名.launch`
命令保持可用；XML include 请使用整理后的实际路径。

仿真 / 实机、ThingsBoard、电脑 / 手机网页统一入口为 `sorting_workstation.launch`，
`mode:=real` 直接复用眼在手外三容器工位，`mode:=existing` 连接已有分拣；
可分别开关云桥、网页、cpolar 和 rqt。日常启动与手机操作见
[ThingsBoard 与手机工作台操作指南](docs/ThingsBoard与手机工作台操作指南.md)。

当前工位的独立 SDK 视觉伺服统一使用 `roslaunch aubo_ros_control eye_to_hand_visual_servo_real.launch`；
原 `eye_to_hand_yolo_servo_test_real.launch` 保留为兼容入口，
默认低速、禁用且停在观测表面上方 15 cm，见[实机视觉伺服测试步骤](../../docs/AUBO眼在手外视觉伺服实机测试.md)。

使用 YOLO 与已有眼在手外标定，让夹爪低速朝下移动到物体上方进行对齐验证，见
[`aubo_handeye_validation`](../aubo_handeye_validation/README.md)。该入口独立于分拣循环，提供规划预览、
单次移动与停止服务，默认停在目标顶面上方 10 cm。

正式包名为 `aubo_sorting`，同时支持颜色和 YOLO。旧 `aubo_color_sorting` 包已移除，
自定义 launch 和脚本请改用 `aubo_sorting`。

```bash
# 两种入口共用 sorting.launch 和 aubo_sorting_core
roslaunch aubo_sorting color_sorting.launch
roslaunch aubo_sorting yolo_sorting.launch model_path:=/实际路径/obb.pt task_config:=/实际路径/task.yaml
```

也可继续使用 `sorting.launch detector:=color/yolo`。`config/sorting.yaml` 是共用的机械臂、
桌面和夹爪任务配置，内含红绿蓝方块示例；YOLO 应通过 `task_config` 指定实际
`sort_classes` 和 `place_targets`，不要将示例颜色当成模型类别；旧参数
`sort_colors` 仍可读取，但已弃用。
`colors_config` 指定 HSV 阈值，`yolo_config` 指定模型推理配置，`perception_config` 指定共用 3D 规则。
仿真入口按 `detector` 自动选择场景和任务配置：color 使用 `worlds/sorting.world`
中的红绿蓝方块；yolo 使用独立的 `worlds/yolo_sorting.world` 和
`config/yolo_sorting.yaml`，桌面放置带真实可乐包装贴图的易拉罐，外观资源共用
`aubo_perception/models/beverage_can`，尺寸为直径 50 mm、长 100 mm。

```bash
roslaunch aubo_sorting sorting_gazebo.launch detector:=color
roslaunch aubo_sorting yolo_sorting_gazebo.launch
# 等价入口，仍支持 world/task_config/model_path/python 等参数覆盖
roslaunch aubo_sorting sorting_gazebo.launch detector:=yolo
```

分拣仿真和实机入口默认加载 `config/sorting.rviz`。RViz 中的「分拣识别结果（颜色 / YOLO）」
统一订阅 `/sorting/debug_image`：颜色模式显示 HSV 检测框，YOLO 模式显示模型预测类别和框。
可用 `rviz_config:=/实际路径/配置.rviz` 覆盖界面；`debug_view:=true` 仍会额外打开独立图像窗口。

YOLO 示例使用 `can` 类别，罐体直径 5 cm、轴向长度 10 cm，默认平躺在桌面，类别映射到 Gazebo
模型 `beverage_can`。感知与任务同步使用竖直高度 `object_height=0.05`，中心 Z 为 0.125 m；
默认使用 OBB 短边方向抓取，不加载彩色分拣垫。默认权重 GC-yolo.pt 的类别为 bottle/can/box，无需将颜色名当作类别。
抓取感知入口显式指定 YOLO `input_mode=topic`，订阅 `/camera/color/image_raw`，
检测框发布到 `/perception/boxes`，几何层结合相机信息与 TF 后发布 `/sorting/detections`。
单独运行 `ultralytics_yolo.launch` 的离线图片模式不会影响分拣入口。
默认 C++ 任务使用实例队列，可连续抓取同一类别的多个物体；抓取插件按最近模型实例
绑定。模型是本地 SDF 几何，无需下载外部资源；
真实图像训练权重对仿真外观的识别效果需实测，必要时补充仿真训练数据。
切换场景后须重启 Gazebo。算法入口 `yolo_sorting.launch` 本身不启动或替换仿真环境。


## 眼在手外工位使用 NSG-RRT-Connect

在包含本地 `nsg_rrt_minimal` 源码、权重和 PyTorch 环境的工作空间根目录编译并启动：

```bash
source /opt/ros/noetic/setup.bash
catkin_make --pkg nsg_rrt_minimal aubo_sorting_core -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
roslaunch aubo_sorting eye_to_hand_can_sorting_real.launch use_nsg:=true
```

分拣和观察位移动仍由显式服务触发。使用 `start_robot:=false` 时，已有 MoveGroup 需用
`pipeline:=ompl_nsg` 启动。有常驻 NSG 后端时直接复用；仅缺桥接和后端时可传
`start_nsg_backend:=true`。分拣 NSG 默认使用 CUDA，可用 `nsg_device:=cpu` 切换到 CPU。
GPU 版本复用已导出的 LibTorch 模型和 CUDA Graph，通过空间碰撞采样和 MoveIt 轨迹复检后接受双段路径。
`nsg_gpu_acceleration:=false` 可在同一块 GPU 上切回 PyTorch 和完整建树，供对照测试。

| 分拣阶段 | 规划方式 |
| --- | --- |
| 命名关节位 | NSG 直接用 SRDF 六轴关节目标 |
| 高位转运到预放置点 | 对 `symmetric_place_classes` 中的类别（罐体场景配置为 `can`），在同一 MoveIt 场景中评估原方向和绕竖直轴转 180° 的方向，优先选择预计时长较短的无碰直连，再交给 NSG 规划。其余类别或无可行直连时沿用单姿态 IK |
| 预抓取 | OMPL 处理原有的全路径 `wrist1_joint` 约束 |
| 下降、抬升、放置和退离 | 原有的碰撞感知笛卡尔规划 |

桌面、料盒和相机支架由此工位的 launch 发布到同一个 PlanningScene。NSG 从每次请求的
冻结场景读取世界几何，变换到 `base_link` 后按表面积分配采样额度，生成 `2048 × 3`
米制 XYZ 输入。可在 RViz 查看 `/nsg/scene_surface_cloud`。相同几何、点数与随机种子的
连续请求复用采样结果。路径检查仍使用本次完整场景，NSG 轨迹下发前再检查最新场景、
起点和控制器插值的速度、加速度及 jerk。

`/sorting/detections` 提供抓取目标。要让桌上其他已检测物体参与避障，可将跟踪实例的稳定位姿、
尺寸和固定 ID 通过 `/apply_planning_scene` 写成 `CollisionObject`。物体移动或离开时更新或删除
该 ID。加入当前抓取件时，还应同时实现抓取阶段的接触规则，以及夹紧后的附着和放置后更新。

分拣默认传输每段五次样条的起终节点，MoveIt 沿控制器插值曲线复检。
`nsg_dense_record:=true` 可额外保存 100 Hz 预览，`nsg_compact_trajectory:=false` 可恢复稠密传输。

`nsg_time_scale` 是 NSG 轨迹的额外时长倍率，分拣默认 `1.0`。原工位请求的速度和加速度
缩放仍作用于 NSG，且轨迹受真机 V/A/J 限值约束。看任务日志 `NSG ... planning ... trajectory
... live audit and execution ...` 可以分别测全局规划、预计运动时长和执行。完整分拣周期还包括
笛卡尔动作、夹爪和感知等待。

## Hybrid 与视觉伺服应用入口

hybrid 组合入口位于 `aubo_sorting`；独立视觉伺服入口和共用底层入口位于
`aubo_ros_control`：

| 模式 | Gazebo | 真机 |
| --- | --- | --- |
| 眼在手上 hybrid | `eye_in_hand_hybrid_control_gazebo.launch` | `eye_in_hand_hybrid_control_real.launch` |
| 眼在手外 hybrid | `eye_to_hand_hybrid_control_gazebo.launch` | `eye_to_hand_hybrid_control_real.launch` |
| 眼在手上视觉伺服（`aubo_ros_control`） | `eye_in_hand_visual_servo_gazebo.launch` | `eye_in_hand_visual_servo_real.launch` |
| 眼在手外视觉伺服（`aubo_ros_control`） | `eye_to_hand_visual_servo_gazebo.launch` | `eye_to_hand_visual_servo_real.launch` |

```bash
roslaunch aubo_sorting eye_to_hand_hybrid_control_gazebo.launch
roslaunch aubo_sorting eye_in_hand_hybrid_control_gazebo.launch
roslaunch aubo_sorting eye_to_hand_hybrid_control_real.launch robot_ip:=192.168.1.2
roslaunch aubo_ros_control eye_in_hand_visual_servo_gazebo.launch
roslaunch aubo_ros_control eye_to_hand_visual_servo_gazebo.launch
```

默认 `auto_start:=false`，检查完成后再显式启用。独立视觉伺服请使用
`aubo_ros_control` 中明确区分相机安装位置的 `eye_...` 入口。
底层控制节点、配置、`visual_servo_core.launch` 与相机入口仍位于 `aubo_ros_control`。
参数和控制原理见 [混合控制说明](../aubo_ros_control/HYBRID_CONTROL.md)
与 [视觉伺服说明](../aubo_ros_control/VISUAL_SERVO.md)。

## 通用颜色 / YOLO 抓取入口

感知规则与消息定义见 [aubo_perception](../aubo_perception/README.md)。
`sorting.launch` 现在通过共用几何层接收颜色旋转框或 YOLO OBB，任务默认使用通用
C++ 入口 `sorting_task_cpp`；旧的 `color_sorting_task_cpp` 仍可作为兼容参数使用，
备用 `task_executable:=color_sorting_task.py` 使用相同参数。

```bash
# 机械臂控制器、MoveIt、相机和 TF 已运行；启动后仍等待 /sorting/start。
roslaunch aubo_sorting sorting.launch detector:=color height_mode:=table

# 深度高度 + 眼在手外 + YOLO；自定义配置须设置类别及放置位置。
roslaunch aubo_sorting sorting.launch detector:=yolo height_mode:=depth \
  camera_mount:=eye_to_hand model_path:=/absolute/path/obb.pt \
  task_config:=/absolute/path/task.yaml

# 仿真可以在原入口选择高度模式
roslaunch aubo_sorting sorting_gazebo.launch height_mode:=depth
```

`table_z` 与 `object_height` 由 launch 同时传给感知和任务；`perception_config` 提供
工作区、物高来源、类别物高或深度测量范围，`task_config` 提供 `sort_classes/place_targets`、
任务侧 `height_tolerance` 和夹爪配置。实机请设置 `use_grasp_attachment:=false`。
眼在手外的真实相机话题与默认值不同可通过 `camera_namespace:=/实际相机` 覆盖。

默认启用检测角度、保持夹爪向下。普通水平框模型须显式设置
`use_detected_angle:=false` 使用固定角度；不能将水平框假装成可靠 OBB。
自动宽度默认关闭；实测 `gripper_width_open/gripper_width_closed` 与
`gripper_open/gripper_closed` 对应关系后，使用 `use_detected_width:=true`。
`width_close_scale` 默认 0.90。当前宽度换算只用于 trajectory 夹爪后端。

实机工位使用 `place_object_yaw: 0.0`，将物体长轴沿 `target_frame=base_link` 的 X 轴放置，
与 Y 轴垂直。抓取和抬升沿用检测角度；高位转移到预放置点时转正，随后固定方向下降、松爪及退离。
夹爪沿物体短轴闭合，因此此时闭合方向沿 Y；TCP 姿态仍叠加 `grasp_rpy` 的夹爪轴标定偏置。
方向按 π 周期取最近等效姿态，减少不必要的半圈转动；不要求物体头尾朝向 +X。
`place_object_yaw` 单位为弧度，设为 `1.5707963267948966` 可沿 Y 放置；未配置时保留抓取方向。
修改后需重启任务节点生效。

原颜色节点的 `use_depth` 不再控制新入口的抓取 Z；统一使用 `height_mode`。
旧场景配置里 `projection_plane_z/object_center_z` 等仅属于旧节点的参数也不再决定新入口几何。


`aubo_sorting` 是不带移动底盘的 AUBO i5 颜色 / YOLO 分拣场景包。它保存固定平台的
参数、world 和启动入口，并组合 `aubo_perception`、`aubo_sorting_core` 与
`aubo_gazebo_plugins`。腕部 RGB-D 相机利用对齐深度图计算方块顶面的三维中心，
MoveIt 负责抓取和放置，Gazebo 通用插件提高小物体夹持稳定性。

## 启动文件职责

本包不编译任务节点；抓放算法修改见 [aubo_sorting_core](../aubo_sorting_core/README.md)。

| 文件 | 职责 |
| --- | --- |
| `launch/sorting.launch` | 算法组合入口：加载检测器、几何计算和通用分拣任务 |
| `launch/presets/color_sorting.launch` | 颜色检测的便捷入口 |
| `launch/presets/yolo_sorting.launch` | YOLO 检测的便捷入口 |
| `launch/presets/eye_*_*_sorting.launch` | 眼在手上/眼在手外 × 颜色/YOLO 四种算法入口；复用已运行的 MoveIt、相机和控制器 |
| `launch/sorting_gazebo.launch` | 固定机械臂仿真总入口：组合 Gazebo、MoveIt 和分拣算法 |
| `launch/presets/yolo_sorting_gazebo.launch` | YOLO 仿真便捷入口 |
| `launch/presets/eye_*_*_sorting_gazebo.launch` | 眼在手上/眼在手外 × 颜色/YOLO 四种 MoveIt 分拣仿真入口 |
| `launch/sorting_real.launch` | 实机共用总入口：组合硬件、MoveIt、D435i、Inspire 夹爪和分拣算法 |
| `launch/presets/eye_*_*_sorting_real.launch` | 通用实机快捷入口：眼在手上颜色 / YOLO，以及眼在手外颜色 |
| `launch/scenarios/eye_to_hand_can_sorting_real.launch` | 实测三容器工位：按类别各处理一个，保留原单罐测试文件名 |
| `launch/scenarios/eye_to_hand_yolo_sorting_real.launch` | 同一实测工位：连续实例分拣 |
| `launch/hybrid/eye_*_hybrid_control_*.launch` | 眼在手上/眼在手外 × Gazebo/实机的混合控制入口 |
| `config/`、`worlds/`、`models/` | 固定平台参数、仿真世界和分拣标记模型 |

移动单工位场景由 `aubo_mobile_sorting` 负责；工位导航与任务切换由
`aubo_mobile_nav_sorting` 负责，两者位于 `aubo_mobile_robot/`。

## 场景约束

- 机械臂底座固定在世界原点，不加载底盘、里程计或导航节点。
- 桌面高度为 `0.10 m`，桌体中心为 `[0.70, 0.0, 0.0]`，尺寸为
  `0.70 x 1.00 x 0.20 m`。
- 红、绿、蓝放置区域由 `sorting_gazebo.launch` 单独生成，不写入公共 world；因此
  视觉伺服复用同一场景时只会看到真实物块。分拣仿真可用
  `show_sorting_pads:=false` 隐藏放置区域。
- `upperArm_joint` 的 URDF 与 MoveIt 位置范围均为
  `[-1.0471976, 1.0471976] rad`，即 `[-60 deg, 60 deg]`。
- 启动时任务节点还会读取 `/robot_description` 和 MoveIt 关节限制做一次一致性检查；
  如果仍加载旧模型，任务进入 `ERROR`，不会执行运动。

通用检测器、消息、分拣状态机和插件不在本包内修改；本包只维护固定平台差异。

## 构建与启动

在工作空间根目录构建并加载环境后运行：

```bash
catkin_make
source devel/setup.bash
roslaunch aubo_sorting sorting_gazebo.launch
```

四种仿真组合可直接选择：

```bash
roslaunch aubo_sorting eye_in_hand_color_sorting_gazebo.launch
roslaunch aubo_sorting eye_in_hand_yolo_sorting_gazebo.launch model_path:=/实际路径/obb.pt
roslaunch aubo_sorting eye_to_hand_color_sorting_gazebo.launch
roslaunch aubo_sorting eye_to_hand_yolo_sorting_gazebo.launch model_path:=/实际路径/obb.pt
```

这些入口都启动固定机械臂、Gazebo、MoveIt、检测与分拣任务。眼在手上使用腕部相机
`/camera`；眼在手外使用场景内的固定相机 `/workspace_camera`，并发布相机到
`base_link` 的 TF。默认不会自动开始抓取。`sorting_gazebo.launch` 也可用
`camera_mount:=eye_to_hand detector:=yolo` 等参数组合选择模式。YOLO 仿真默认
类别为 `can`，权重须识别该类；其他模型需同步覆盖 `task_config` 和 `model_path`。

如果 MoveIt、控制器和相机已由其他 launch 启动，可使用去掉 `_gazebo` 后缀的四个
`eye_*_*_sorting.launch` 入口，仅启动感知与分拣任务。眼在手外还需先发布已标定的
`base_link` 到相机光学坐标系的 TF。

启动完成后，机械臂先进入 `observe` 观察姿态。确认调试图像和目标位置正常，再开始：

```bash
rosservice call /sorting/start
```

若预抓取到位后报 `DETECTION_FAILED`（预留目标过期、位移或检测流失效），
先检查 `/sorting/detections` 是否持续发布有效帧，并查看 `/sorting/target_cache` 中
该实例的 `age` 和 `status`。手眼相机在预抓取时可能被夹爪遮挡；C++ 连续模式使用
`queue_reserved_max_age`（默认 30 秒）限定预留目标的遮挡时间，超过后仍会拒绝下降。
参数含义与安全条件见 [实例队列说明](../aubo_sorting_core/README.md#连续感知与实例队列)。

也可以启动后自动执行：

```bash
roslaunch aubo_sorting sorting_gazebo.launch auto_start:=true
```

如需在没有彩色放置区域干扰的情况下调试分拣识别：

```bash
roslaunch aubo_sorting sorting_gazebo.launch show_sorting_pads:=false
```

无界面运行时可关闭 Gazebo、RViz 和图像窗口：

```bash
roslaunch aubo_sorting sorting_gazebo.launch \
  gui:=false rviz:=false debug_view:=false
```

## 主要接口

| 接口 | 用途 |
| --- | --- |
| `/camera/color/image_raw` | 腕部 RealSense 彩色图像 |
| `/camera/color/camera_info` | 彩色相机内参 |
| `/camera/aligned_depth_to_color/image_raw` | 与彩色图像对齐的深度图 |
| `/sorting/debug_image` | 带颜色框、定位来源和坐标的调试图像 |
| `/sorting/detections` | 目标颜色及 `base_link` 坐标 |
| `/sorting/state` | 状态机状态 |
| `/sorting/start` | 开始一轮红、绿、蓝分拣 |
| `/sorting/stop` | 停止当前任务 |
| `/sorting/move_to_observation` | 回到相机观察姿态 |
| `/sorting/open_gripper` | 打开夹爪 |
| `/sorting/home` | 回到 `down` 姿态 |

`/sorting/detections` 的消息类型统一为 `aubo_perception/DetectedObjectArray`，固定与
移动平台不再各自维护一套消息定义。

颜色阈值、工作区和投影高度在 `config/colors.yaml` 中修改；抓取高度、放置点、速度
和桌面碰撞体在 `config/sorting.yaml` 中修改。若调整桌面高度，必须同步修改这两个配置
以及 `worlds/sorting.world`，避免视觉投影面、MoveIt 碰撞体和 Gazebo 实体不一致。

## 顶面深度定位

彩色方块位于画面两侧时，相机会同时看到顶面和侧面。如果直接使用整个彩色轮廓的
二维质心，侧面会把中心点拉偏，形成“中央目标准确、两侧目标有误差”的现象。

检测器默认使用以下流程改善该问题：

1. 使用彩色图像确定每个方块的轮廓。
2. 读取与彩色图像对齐的深度值，将轮廓内像素转换到 `base_link` 三维坐标系。
3. 只保留高度接近 `projection_plane_z` 的顶面点，排除较低的侧面点。
4. 使用顶面点云稳健边界的中点作为抓取 X/Y 坐标。
5. 深度图缺失、过期或有效顶面点不足时，自动退回原来的像素射线与顶面求交方法。

调试图像中的标签会显示定位来源：

- `red-D`、`green-D`、`blue-D`：使用深度顶面定位（Depth）。
- `red-R`、`green-R`、`blue-R`：使用射线投影后备方法（Ray）。

正常运行时三个目标应显示 `-D`。如果持续显示 `-R`，应检查深度话题是否发布、深度
图尺寸是否与彩色图一致，以及图像时间戳是否相差过大。

相关参数位于 `config/colors.yaml`：

| 参数 | 默认值 | 用途 |
| --- | ---: | --- |
| `use_depth` | `true` | 启用顶面深度定位 |
| `max_depth_age` | `0.25` | 彩色图与最近深度图允许的最大时间差（秒） |
| `top_surface_tolerance` | `0.008` | 顶面高度筛选容差（米） |
| `min_top_surface_points` | `30` | 使用深度定位所需的最少顶面点数 |
| `top_surface_percentile` | `5.0` | 计算稳健边界时排除两端异常点的百分比 |
| `projection_plane_z` | `0.14` | 方块顶面在 `base_link` 下的高度（米） |

如果更换方块高度或桌面高度，需要首先更新 `projection_plane_z`；不要优先使用
`position_offset_x/y` 修正随画面位置增大的误差，因为固定偏移只能补偿所有目标
方向和大小一致的误差。

## 笛卡尔轨迹执行

抓取下降和抬升使用笛卡尔路径。任务节点会对 `compute_cartesian_path` 生成的轨迹再次
进行时间参数化，确保 `velocity_scaling` 和 `acceleration_scaling` 对这类轨迹同样
生效。日志中的 `Retimed Cartesian path ...` 会显示重新定时后的执行时长。

如果路径显示 `100%`，随后控制器报告 `GOAL_TOLERANCE_VIOLATED`，表示路径规划已经
成功，但仿真关节没有在规定时间内稳定到终点，并非视觉代码中的深度有效值检查失败。
仿真控制器的目标时间和关节容差位于 `aubo_gazebo/config/controllers.yaml`；修改后必须
完整重启 Gazebo，使控制器重新加载参数。

## 接入真实机械臂

固定 AUBO i5、RealSense D435i 和 Inspire 夹爪有四种实机入口：

```bash
# 眼在手上 + 颜色
roslaunch aubo_sorting eye_in_hand_color_sorting_real.launch \
  camera_serial_no:=实际D435i序列号 task_config:=/实际路径/颜色分拣参数.yaml
# 眼在手上 + YOLO
roslaunch aubo_sorting eye_in_hand_yolo_sorting_real.launch \
  camera_serial_no:=实际D435i序列号 model_path:=/实际路径/obb.pt \
  task_config:=/实际路径/YOLO分拣参数.yaml
# 眼在手外 + 颜色
roslaunch aubo_sorting eye_to_hand_color_sorting_real.launch \
  camera_serial_no:=实际D435i序列号 calibration_file:=/实际路径/眼在手外标定.yaml \
  task_config:=/实际路径/颜色分拣参数.yaml
# 眼在手外 + YOLO
roslaunch aubo_sorting eye_to_hand_yolo_sorting_real.launch \
  camera_serial_no:=实际D435i序列号 calibration_file:=/实际路径/眼在手外标定.yaml \
  model_path:=/实际路径/obb.pt task_config:=/实际路径/YOLO分拣参数.yaml
```

四个入口最终共用 `sorting_real.launch`，也可直接通过 `camera_mount:=eye_in_hand|eye_to_hand`
和 `detector:=color|yolo` 选择模式。D435i 驱动启用彩色图、深度图及彩色对齐深度；
其中 `eye_to_hand_yolo_sorting_real.launch` 默认复用下文实机三容器工位并连续分拣，
通过 `eye_to_hand_can_sorting_real.launch` 加载桌面、支架、容器和 `real_sort_ready` 工作观察位。
两种实机入口默认话题前缀均为 `/camera`，与随仓库标定中的
`camera_color_optical_frame` 一致；眼在手上的相机安装 TF 由腕部 URDF 发布，
眼在手外的基座到彩色光学坐标系 TF 由 `calibration_file` 发布。
两种安装方式使用不同的 URDF/SRDF，眼在手外的标定文件必须与当前安装位置相符。
按序列号指定 D435i，避免多台 RealSense 时连接到错误设备。

总入口默认启动真实控制器、MoveIt、D435i 和 Inspire 驱动，不启动 Gazebo；
如果硬件和 MoveIt 已运行，设置 `start_robot:=false`，且必须确认已加载与相机安装方式
一致的模型；眼在手外使用 `aubo_i5.xacro` / `aubo_i5.srdf`，避免腕部模型与标定 TF
同时发布相机光学帧。如果相机或夹爪驱动已单独运行，分别设置
`start_camera:=false` 或 `start_gripper:=false`，确保话题和服务名称仍与分拣配置一致。
默认不自动移动到观察位，也不自动开始分拣；验证现场后可显式调用
`/sorting/move_to_observation` 和 `/sorting/start`。实机入口默认速度比例为 0.6、加速度比例为 0.4，
可通过 `velocity_scaling`、`acceleration_scaling` 覆盖。

### 搬运路径碰撞与夹持确认

`eye_to_hand_can_sorting_real.launch` 及复用它的 YOLO 入口在自行启动控制器、
连续分拣、非实验且不启用 NSG 时，默认 `transfer_audit_retries:=2`。可设为 0 关闭，最大为 3。
每次重新规划只针对尚未执行的预放置搬运段。要求 Inspire 已确认夹持，
MoveIt 中的负载模型与记录一致，且独立检查发现路径中间有碰撞。

正常规划仍使用原配置。重试使用 `RRTConnectPayload`，将 OMPL 的
`longest_valid_segment_fraction` 从 0.005 调为 0.0005。首次优先从当前姿态求同一目标的逆解，
如仍有中途碰撞，再用原 TCP 位姿作为目标。每次重新读取夹持状态、场景和关节位置，
仅当候选路径通过碰撞、限位、约束和原目标检查，且夹持复核通过后才执行。
日志中可搜索 `Pre-place replan`。起点或终点不合法、负载模型缺失、夹持滑移、
规划失败或重试次数耗尽时任务停止。执行期间故障不会重放轨迹或自动松爪。

支架碰撞持续出现时，应核对 `camera_stand_config` 中各部件在 `base_link` 下的中心和尺寸。
默认的 `camera_stand_reference.yaml` 为参考包络。保留碰撞检查并用实测配置验证。

全开时，若独立回读略高于 1000，须同时满足全开状态、状态帧与独立读数都在
`inspire_open_tolerance` 范围内。闭合时读数超过最大限位仍判为抓取未确认。
抬升后视觉复核失败时，日志通过 `stale`、`observation_invalid`、`missing_sensor_frame`、
`wrong_frame` 分别统计过期、上游标记无效、缺少传感器坐标系和目标坐标系不符的帧数。

### 关节反馈超时后的处理

`sorting_real.launch` 同时启动实机控制器和分拣任务时，默认开启 `timeout_replan:=true`。
适用于 `ros_control` 和 `official` 两种轨迹后端。单独复用已有控制器或使用 hybrid 模式时不启用。
设置 `timeout_replan:=false` 可跳过预览，保持原来的停机退出行为。

- 硬件看门狗仍按 200 ms 默认阈值锁停。普通 MoveIt 执行超时不会单独触发重规划。
- 停止喂点并收到柜端停止和退出透传的应答后，驱动检查急停、碰撞及诊断结果。
  在 1 秒采样窗口内要求至少 4 个连续读数覆盖 100 ms，各轴相对首帧的偏差不超过 0.001 rad。
  SDK 同步调用自身可能超出采样窗口，迟到的结果会被丢弃。采样不会更新控制器反馈。
- 断开 SDK 后，硬件节点最多等 3 秒接收预览处理回执。分拣任务用超时发生时的目标、
  停稳读数和重新取得的 MoveIt 场景尝试一次规划。支持空载命名位、带腕部约束的预抓取
  和确认释放后的笛卡尔撤离。夹持、抓取下降、负载不明、手动取消或反馈不稳定时跳过。
- 查看 `[TimeoutPreview]` 日志区分已到位、跳过、规划失败和检查通过。
  通过检查的路径只发布到 `/sorting/timeout_preview`（`moveit_msgs/DisplayTrajectory`）。
  该话题随节点退出而消失。预览不下发运动，不增加分拣计数，也不解除锁停。

预览结束后整组进程仍会退出。检查通信、机械臂位置、夹爪负载和现场障碍物，
按现场恢复规程确认后再重新启动。新任务需要重新测量和规划。

桌面上用于接收物体的开口盒可以作为 MoveIt 障碍物加入：

```bash
roslaunch aubo_sorting eye_to_hand_yolo_sorting_real.launch \
  publish_sorting_box:=true sorting_box_config:=/实际路径/实测收纳盒.yaml \
  task_config:=/实际路径/实测分拣参数.yaml
```

该开关默认关闭。盒子由底板和四面侧壁组成，位置、尺寸、壁厚及旋转角可配置。
发布盒子不会自动修改放置点；需同步核对 `place_targets`、`place_clearance`、
`preplace_height` 和携物横移高度。测量方法和高度关系见
[`aubo_planning` 的桌面收纳盒说明](../aubo_planning/README.md#真机桌面收纳盒)。

通用 YOLO 配置须提供对应类别及放置点的 `task_config`；眼在手外 YOLO 实机入口
已有当前三容器工位的默认配置。仓库中的 `config/sorting.yaml`
和 `config/yolo_sorting.yaml` 是仿真尺寸与放置点示例。
实机运动前必须用实际桌高、工作区、物体尺寸、放置点和相机外参校准
`task_config`、`perception_config`，并检查规划轨迹。总入口固定使用 Inspire 夹爪
后端并关闭 Gazebo 抓取吸附。

如果控制器、MoveIt、相机和 TF 已由其他入口启动，只启动算法节点：

```bash
roslaunch aubo_sorting sorting.launch gripper_backend:=inspire \
  use_grasp_attachment:=false auto_move_to_observation:=false
```

真实相机必须发布已经对齐到彩色图的深度图；可用 `camera_namespace` 指定相机话题前缀。
眼在手外若只启动算法节点，需先自行启动标定 TF 和相机驱动，再使用
`sorting.launch camera_mount:=eye_to_hand camera_namespace:=/camera`。

### 原实机工位：三类容器分拣

本工位提供两个入口：

| 入口 | 默认任务方式 |
| --- | --- |
| `eye_to_hand_can_sorting_real.launch` | 上层优先，同层按检测置信度领取就绪物体 |
| `eye_to_hand_yolo_sorting_real.launch` | 同一工位的 YOLO 快捷入口，使用相同实例队列 |

连续分拣启动：

```bash
roslaunch aubo_sorting eye_to_hand_yolo_sorting_real.launch
rosservice call /sorting/move_to_observation '{}'
# 等待 /sorting/state 为 READY 后：
rosservice call /sorting/start '{}'
```

两个入口共享 `eye_to_hand_can_real.yaml` 中的实机抓放参数，并叠加
[`eye_to_hand_continuous_real.yaml`](config/eye_to_hand_continuous_real.yaml) 的实例队列参数。
稳定确认使用 `target_cache_min_observations: 8`；每个实例独立编号、跟踪和领取。
实机默认 `queue_selection_policy: top_first`，先排除被更高物体覆盖的目标，再从最高
表面以下 `queue_top_height_band: 0.01 m` 范围内按检测置信度选择，平分时按入队 ID。
覆盖要求 XY 投影重叠比例至少 `queue_stack_overlap: 0.15`，且表面至少高
`queue_stack_height_gap: 0.01 m`；新鲜的候选上层物体也阻挡下层，等待其稳定确认。
完成的上层不再阻挡，过期检测不继续阻挡；预抓取下降前会再次检查是否有上层覆盖。
排序使用深度表面 Z，不使用受厚度先验影响的中心 Z。其他场景默认保留 `fifo`。
`sort_classes: [bottle, can, box]` 只作为允许类别列表，不决定抓取顺序；
同一类别可以连续抓取多个实例。
缺少 bottle 不会阻塞已有 can/box，列表以外的类别不会进入待抓队列。
同一物体被预测为多个类别时，结合中心距离和世界坐标投影框重叠做合并，保留高置信度数据。
默认 `queue_merge_distance: 0.02` m、`queue_merge_overlap: 0.50`（交集 / 较小框面积），可在 rqt 空闲调参。
预抓取接近时根据机器人 TF 判断遮挡；确认自身遮挡后冻结队列，下降/夹放阶段按流程屏蔽。
遮挡检查覆盖冻结目标的可见表面中心、投影框角点及边中点，避免只挡住边缘时漏判；
连续 `queue_occlusion_clear_frames: 3` 帧无遮挡才恢复关联。
实机 `queue_reserved_anomaly_confirmations: 3`：单帧位置/类别跳变先进入关联复核，
下降前最多等待 `queue_reserved_recheck_timeout: 2.0 s`。必须在稳定半径 1.5 cm 内，
以原类别、有效几何连续收到 `queue_reserved_recovery_observations: 3` 帧才解除未确认异常。
遮挡和空帧不能解除待复核；连续异常确认后仍锁定停止，后续恢复也不会自动覆盖该故障。
无法复核时明确报 `association uncertain after recheck`，不根据可疑帧继续下降。
相机失联、TF 缺失、目标超龄或已发现的真实位移仍会阻止下降；屏蔽不会放宽这些保护。
可靠实例存在时继续领取；缺少实例才返回工作观察位 `real_sort_ready` 重建观测。
只有在观察位收到至少 5 帧、持续 2 秒的有效空检测，才结束本轮并返回 `real_observe`。
有效空检测指抓取区域内没有待处理实例，不要求容器中已经放下的物体消失。
检测失联、无效深度或抓放失败会报错，不作为分拣完成的依据。

连续配置的 `queue_place_exclusion_radius: 0.18` 覆盖当前容器的外轮廓及约 2 cm 余量，
降低已放置物体重新入队的可能；源物体应位于这些放置排除区之外。
`queue_reserved_max_age: 120` 仅给已经领取的目标保留低速预抓取期间的遮挡余量，
新目标仍受 10 秒观测时效限制，下降前仍检查有效检测流新鲜度及目标已观测位移。
默认仍等待服务触发运动。各类物体共用对应容器中心放置点，未增加自动堆叠或箱内摆放规划。

`eye_to_hand_can_sorting_real.launch` 使用原实机桌面、固定相机、Inspire 夹爪，
默认从缓冲队列连续领取允许类别中的就绪实例，确认抓取区域已空后回到 `real_observe`。
文件名保留先前单罐测试入口，允许类别列表由任务 YAML 设置。
实机入口默认 `sorting_confidence:=0.60`，同时用于 YOLO 前端和深度抓取筛选。
复用已有感知节点时，阈值由原感知进程决定。闭合力度在 `eye_to_hand_can_real.yaml`
中按类别设置，`can` 使用 250，其他类别使用 200。详见[夹爪复核说明](../aubo_sorting_core/README.md)。
工作观察/准备姿态使用更近的 `real_sort_ready`，TCP 为 `[-0.25,-0.45,0.25285] m`，
结束姿态仍为 2026-10-30 实测的 `real_observe`。新的工作姿态来自离线逆解和参考场景检查，
尚未实机执行验证；比较和检查范围见[实机工作观察位](docs/实机工作观察位.md)。
两份固定平台 SRDF 均已包含这些姿态；默认不自动运动。桌面和相机支架在任务未启动时也加入
规划场景，任务更新桌面时保留支架和容器。支架默认加载
`aubo_planning/config/camera_stand_reference.yaml`，可用 `camera_stand_config` 覆盖。
三个容器的放置点、外尺寸、底面高度、壁厚和最低放置 TCP 高度统一保存在
[`sorting_containers_real.yaml`](../aubo_planning/config/sorting_containers_real.yaml)。
任务与碰撞发布器加载同一个文件；修改放置点也会移动对应容器。

```bash
roslaunch aubo_sorting eye_to_hand_can_sorting_real.launch \
  containers_config:=$(rospack find aubo_planning)/config/sorting_containers_real.yaml \
  camera_stand_config:=$(rospack find aubo_planning)/config/camera_stand_reference.yaml
rosservice call /sorting/move_to_observation '{}'
# 等待 /sorting/state 为 READY 后：
rosservice call /sorting/start '{}'
```

实机可用 `yolo_engine:=/absolute/path/to/GC-yolo-fp16.engine` 为 GC-YOLO 启用 TensorRT。
构建 engine、检查 2D/3D 话题及复现加速对比见 [GC-YOLO TensorRT 部署与对比](../aubo_perception/models/gc_yolo/README.md)。

上面的支架文件是原工位参考包络，换工位应传入实测文件。桌面顶高为 `0.00285 m`，
XY 中心 `[-0.0442,-0.6707]`，物理尺寸 `0.74 × 0.93 × 0.20 m`，
XY 碰撞余量 `0.02 m`；当前平躺 can 的物高（直径）配置为 `0.065 m`。
`minimum_gripper_height: 0.06` 限制抓取和放置下降终点的 TCP 离桌高度，
本工位最低为 `base_link` 下 `Z=0.06285 m`。低于该值的目标会抬高，高于该值保持原高度。
它描述 `tcp_link` 控制点；可在空闲时通过 rqt“夹爪 TCP 最低离桌 / m”在线修改，
参数必须低于预抓取、最低抬升及预放置高度。
预抓取、释放和手动“夹爪全开”均使用 Inspire 最大限位，并回读实际开度确认到位后再继续。
任务参数 `gripper_open: 0.0` 由后端映射为 `move_max`，不是夹爪协议开度 0。
当前 `place_x/place_y` 命令行参数已由容器 YAML 替代。
三个容器中心分别为 bottle `[-0.40,-0.18]`、can `[-0.42,-0.3375]`、
box `[-0.42,-0.5425]`（米，`base_link`）。容器采用底板加四面侧壁，顶部开放；
外尺寸分别为 `[0.27,0.15,0.18]`、`[0.20,0.165,0.16]`、`[0.20,0.245,0.16]`。
容器底面放在 `Z=0.00285 m` 的桌面，壁厚、底厚暂按 `0.005 m`。

容器 YAML 的 `minimum_place_z: 0.18` 是 `target_frame` 下的绝对 TCP Z 下限，
本工位 `target_frame=base_link`。放置高度取
`max(table_z + 物高/2 + TCP相对中心偏移 + place_clearance, minimum_place_z, table_z + minimum_gripper_height)`。
中心抓取的偏移为 `grasp_height_offset`；表面抓取的偏移为 `物高/2 - grasp_surface_inset`，
放置保留相同的 TCP 相对物体中心关系。
它不改变抓取高度；预放置/退离 TCP 高度必须大于实际放置高度，否则在抓取前报配置错误。
该值描述 TCP，不是物体底面或箱底。
当前实机感知设置 `object_height_source: bounded_depth`，由对齐深度估计可见表面 Z，
以 `自身厚度=min(表面Z−table_z, 类别厚度上限)`、`中心Z=表面Z−自身厚度/2` 发布目标。
`class_heights` 可按类别设置厚度上限，未设置时使用 `object_height`，默认 `0.065 m`。
这是平放物体的厚度先验，不包含下面物体的支撑高度；较矮桌面目标保留实测厚度，
高于上限的目标随叠放支撑高度完整抬高。要获得准确中心，必须按实际物体厚度调整先验；
同类实例厚度不同或直立高物体不能仅凭上表面深度确定真实中心。
测量范围默认 `0.005–0.30 m`，限制的是表面到桌面的总高度，包含叠放支撑。
实机任务同时设置 `allow_stacked_objects: true`，队列和抓取都允许目标底面高于桌面；
未开启的其他场景继续校验物体是否贴桌。抓取点必须低于预抓取/最低抬升高度，
放置高度仍按目的桌面与自身厚度计算，不带入取物时的叠放支撑高度。
实机抓取默认 `grasp_height_reference: surface`、`grasp_surface_inset: 0.01 m`，
TCP Z 取 `max(实测表面Z - 0.01 + 上层Z修正, table_z + 0.06)`，不再受中心厚度先验拉低。
1 cm 是 TCP 低于可见表面的距离，不是深度图补偿；它的合适值仍需按实际手指/TCP 几何验证。
`grasp_height_offset` 仅在 `grasp_height_reference: center` 时参与抓取。
`stacked_grasp_offset_z` 是额外的上层 TCP Z 修正，默认 `0.0 m`，范围 `[-0.05,0.05] m`；
正值抬高，例如 `0.005` 为 +5 mm、`0.010` 为 +1 cm。仅在 depth 模式且允许叠放时，
估计底面 `中心Z−自身厚度/2` 比桌面至少高 `stacked_support_min_height`（默认 `0.02 m`）
才应用；该判定仍依赖厚度先验，并非直接测量隐藏支撑面。桌面物体不应用此修正。
两项参数均可在 rqt 空闲时在线应用；执行中拒绝修改。修正不改变检测坐标、深度或出队排序，
表格“抓取 TCP Z”与日志包含修正；放置保留修正后的 TCP 相对中心关系，仍不继承源支撑高度。
需要持久化时修改 `eye_to_hand_can_real.yaml`，或把 rqt 导出的实际参数合并到任务 YAML。
`/sorting/target_cache` 分别发布中心 `position[2]`、表面 `surface_z`、下降目标 `grasp_z`
和覆盖它的 `blocked_by`；`grasp_z_correction` 是该目标实际应用的上层修正。
rqt 对应显示中心、表面、抓取 TCP 高度及阻挡 ID，抓取高度单元格提示所应用的修正量。
6 cm 仍为 TCP 离桌下限，超出接近/最低抬升高度的抓取目标在运动前拒绝。
拒绝日志会显示类别、像素位置、目标坐标系，以及测量值/期望值或测量范围；
确认标定和有效深度后再调整范围。容器配置完成不代表三类物体均已实机验证。
复用已运行的节点时，按实际情况追加 `start_robot:=false start_camera:=false
start_gripper:=false start_perception:=false rviz:=false`；只看识别和场景可设置
`start_task:=false`。停止使用 `/sorting/stop`。

本轮观察位采集、TF 冲突处理与实机验证见
[`AUBO眼在手外单罐实机分拣测试`](../../docs/AUBO眼在手外单罐实机分拣测试.md)。
