# 毕业论文补充实验工具

本包将已有感知、MoveIt分拣与 `motion_planning` 的真实Python NSG服务连接起来，并记录可复算的数据。新增代码不代表实验已经完成，没有自动生成实测结果。普通分拣入口默认不开启日志、不切换规划器；本包启动入口也不会自动启动分拣或移动到观察位。

## 三项实机实验

编译后重新加载工作空间，重启实验或分拣节点。

```bash
cd /home/zlab/aubo/ros_mobile_manipulation_lab
catkin_make --pkg aubo_perception aubo_sorting_core aubo_sorting_rqt aubo_thesis_experiments
source devel/setup.bash
```

### 1. D435i 检测对比

```bash
roslaunch aubo_thesis_experiments experiment_workbench.launch start_camera:=true
```

已有 D435i 节点时使用 `start_camera:=false`。默认读取 `/camera/color/image_raw`，可用 `image_topic` 覆盖。默认权重为本机的 `yolo11n-obb.pt` 和 `GC-yolo.pt`。可用 `yolo11n_model_path`、`model_path`、`python` 和 `device` 覆盖。用于论文比较时，两份权重应来自相同类别和数据划分。

在「目标检测对比」点击「捕获一帧并比较」。两个模型接收同一原始 RGB 帧，界面并排显示框、各类别数量和单帧推理用时。第一次遇到输入分辨率时先分别预热，每次比较交替运行顺序。默认保存置信度 ≥ 0.001 的预测，预览显示 ≥ 0.25 的框。点「保存本帧」后，所选目录会新增一个样本子目录，包含原图、两张标注图和 `capture.json`。JSON 保留相机源时间戳、旋转框、置信度、权重 SHA256 和推理参数。

```bash
rosrun aubo_thesis_experiments analyze_detection.py ~/aubo_experiments/detection \
  --output ~/aubo_experiments/detection_report

rosrun aubo_thesis_experiments analyze_detection.py ~/aubo_experiments/detection \
  --labels ~/aubo_experiments/labels --classes bottle can box --confidence 0.25 --iou 0.50 \
  --output ~/aubo_experiments/detection_labeled_report
```

在原图上独立标注真值，文件名为 `<样本目录名>.txt`，类别顺序以实际标注 ID 为准。支持归一化 YOLO OBB（类别和四个顶点）和 YOLO XYWH（类别、中心点、宽高）。确认空场时保存空标签文件，缺少标签的样本仍保留在耗时统计中。报告输出每帧 CSV、算法汇总 CSV 和 JSON。有真值时另输出逐类 Precision、Recall、F1、AP50、AP50–95，匹配使用多边形 IoU 和一对一匹配。AP 受捕获时的最低置信度和最大框数限制。同一批数据使用相同模型及推理配置。

### 2. 盒子障碍与配对规划

实机规划需要 MoveIt 和原生 NSG 后端。如果尚未启动实机 ROS 工位，可在第一个终端启动规划所需的节点。

```bash
source /home/zlab/aubo/ros_mobile_manipulation_lab/devel/setup.bash
roslaunch aubo_thesis_experiments sorting_comparison_real.launch \
  start_task:=false start_perception:=false start_camera:=false start_gripper:=false rqt:=false
```

在另一个已加载相同工作空间、使用同一个 `ROS_MASTER_URI` 的终端运行工作台。若实机工位已启动，可直接从这一步开始。用 `rosservice info /get_planning_scene` 检查当前终端是否连到了 MoveIt。

```bash
roslaunch aubo_thesis_experiments experiment_workbench.launch \
  start_detection:=false start_paired_planning:=true
```

工作台先打开时可编辑盒子草稿，应用及配对规划会在对应服务就绪后可用。如果日志显示 `auto-starting new master`，请核对工位启动终端的 `ROS_MASTER_URI`。仅连接机械臂控制器时，还需要启动 ROS 工位。

1. 在「障碍物配对规划」点击「添加盒子」。在俯视图拖动盒体调整 X/Y，拖动橙色手柄调整长/宽。在侧视图拖动盒体调整 X/Z，拖动手柄调整高度。两块视图随窗口放大。滚轮以光标位置缩放，按住中键或右键拖动平移，点击「适合视图」恢复完整视野。表格可精确设置每个盒子的**中心**、长宽高和绕 Z 轴偏航，坐标与尺寸单位为 m，角度为 °，默认坐标系为 `base_link`。「读取已应用盒子」可把 MoveIt 当前的实验盒子载入表格继续编辑。
2. 按实物测量值核对尺寸和位置后，点击「应用到 PlanningScene」。程序通过 TF 转到 MoveIt 的规划坐标系，回读确认后才允许规划。分拣 RViz 配置会显示草稿盒子。已经打开的 RViz 可用 **Add → MarkerArray** 手动订阅 `/thesis_experiment/obstacle_preview`。应用后在 **MotionPlanning → Scene Geometry** 中查看碰撞盒。已有桌面、相机支架和容器保留。做无盒子对照时，移走实物、清空表格并应用。
3. 机械臂在起点停稳后点击「记录实机起点」。在 RViz 的 **MotionPlanning → Planning Request** 将 **Planning Group** 设为 `aubo_i5` 并开启 **Query Goal State**。用 **Interact** 拖动橙色目标的末端手柄，回到工作台点击「记录 RViz 终点」。工作台保存 RViz 当前六轴目标。也可以在实机停稳后使用「记录实机终点」。
4. 点击「配对规划」，两路规划使用同一完整场景、同一起终点和相同请求预算。界面显示规划耗时、关节空间路径长度或失败原因，也可将所选轨迹发布至 RViz 预览。执行记录采用各自时间化流程，NSG 保留原生样条并加入起步过渡，RRT-Connect 使用 MoveIt 时间化；两路都做轨迹复核。比较执行时长时需计入这些时间化差异。
5. 如需运动，先复位到共同起点，保持实物和规划场景一致，并让其他运动入口空闲。选择算法后点击「执行所选轨迹」并确认。第一条执行成功并停稳后，可点击「原路返回起点」并单独确认。工作台反向使用最近一次成功执行的时间化轨迹，复核当前终点、场景、碰撞和关节动力学。返回并确认在起点容差内后，再切换算法执行。
6. 点击「保存规划与执行记录」导出当前配对目录。每个算法保留原始规划、时间化轨迹和路点 CSV。正式执行记录在 `executions/`，返程记录在 `returns/`，均包含控制器原始消息、期望与实测六轴角度的 `feedback.csv` 和执行状态。可用下文的 `plot_paired_joints.py` 分析单路或对照两路。重启工作台后，可通过「打开已保存配对」选择导出目录里的 `pair.json`，继续这组实验。
7. 在「轨迹可视化」选择单个配对文件夹，或选择包含多组配对的导出目录。工作台默认预览各算法最近一次反馈完整的正向执行。更换执行记录后点「绘制轨迹」。「图形」可切换关节轨迹、关节位置误差和末端位置误差。两类误差均使用同一反馈时刻的实测量减期望量。末端位置由关节角和配对中保存的 URDF 正运动学计算，图中显示基座坐标系的 X/Y/Z 误差与三维误差范数。右侧显示所选执行的路径与跟踪参数。需要导出时点「保存图片…」，可选 PNG、PDF 或 SVG。

「图幅」可按论文的双栏通栏宽度设置毫米尺寸，预览和导出共用同一尺寸。默认宽 170 mm，末端误差图高 82 mm，两类六轴图高 105 mm。宽度应用到所有图，高度按图形单独设置。保存默认选用矢量 SVG，可插入 Word。命令行用 `--width-mm` 和 `--height-mm` 设置相同尺寸。

编译后用新版分拣 RViz 配置打开 RViz，确认 Displays 中已启用「读取实验终点」。已有 RViz 配置也可通过 **Displays → Add → aubo_thesis_experiments → GoalReader** 加入读取插件。RViz 和工作台使用同一个 ROS master。

「规划调用」记录工作台调用规划服务的往返耗时。「调用后时间化与复核」单列实验工具的后续耗时。NSG 的原生轨迹生成与原生复核已计入其规划调用。配对服务、审计节点和 NSG 场景桥在启动时初始化机器人碰撞几何，每轮仍按完整场景校验。NSG 运行目录另有 `backend_stages.json` 与 `compute_stages.json`，可核对场景转换、规划导出和审计耗时。

实验二默认速度比例为 0.50、加速度比例为 0.40，两种规划器使用相同请求值。工作台分别时间化两条路径，再用两条运动段中较长的时长作为共同目标，统一起步过渡。时间拉伸保留关节路点，并相应降低速度和加速度。两条轨迹均通过碰撞及动力学复核后才可执行。「计划执行」显示统一后的指令时长。通过「调整配对执行时长」可指定共同执行时长下限，另生成一组配对。已统一时长的配对以现有时长为最低值。命令行可用 `plan --common-duration` 或 `synchronize <配对目录> --minimum-duration 50 --output <新目录>`。新配对保留 `original_timing.json` 和 `execution_timing.json`，可核对原始时间和共同指令时长。旧轨迹及实测反馈保存在原导出目录里。

排查实机跟踪滞后时，可在启动 `sorting_comparison_real.launch` 时加上 `record_motion:=true`，并用 `motion_bag_prefix` 指定记录前缀。采集包含关节目标与反馈、软件队列、MAC 水位及驱动诊断。驱动正常关闭后会写出硬件跟踪 CSV。先用相同路径和时长记录基线，再比较每次仅改变一项设置的复测。

实验实机入口的有效关节反馈年龄阈值默认为 300 ms，可用 `feedback_timeout:=0.20` 恢复 200 ms。该值在硬件节点启动时读取。过期仍锁定停流，诊断或发点 SDK 调用失败仍可触发停机。比较执行数据时记录阈值和反馈模式。

对照主机端排队延迟时，可同时传入 `adaptive_jtc_queue:=true record_motion:=true`。启用后根据柜端已确认的水位和查询耗时调节主机待发队列上限。柜端估计余量低于 24 点时恢复 40 点上限。首次预装、柜端补点目标、5 ms 采样节拍和执行保护沿用原设置。用原配对的同一条时间化轨迹比较前后，核对 `jtc_queue_target_range_points`、路点排队时长、跟踪误差和柜端最低水位。

启动工位时可用 `trajectory_jerk_limit:=10` 为六轴指定同一试验 jerk 限值，单位 rad/s³。默认使用 `ruckig_limits.yaml` 的 1.0/1.25 rad/s³。速度和加速度倍率仍按规划请求设置。改变 jerk 配置后重新规划并保存新配对，两个算法使用同一配置。各配对会保存当时的 `ruckig` 参数。

统一时长后自动对 NSG 做跟踪时间化。以六轴和 TCP 的速度均方根为代理指标，给速度集中的运动段分配更多时间，同时在其他区段补回时间。共同指令时长、起步过渡、NSG 原关节路点和 RRT-Connect 的指令保持一致。候选须满足原请求的速度与加速度比例、样条偏差与 RMS jerk 条件，并通过冻结场景的碰撞与动力学复核。无合格候选时沿用基础的等时长轨迹，结果记在 `execution_timing.json` 的 `nsg_tracking_timing` 中。旧等时长配对可在「调整配对执行时长」填 0 生成应用新版时间化的配对。跟踪误差仍根据实机反馈计算，评估方法时把 NSG 的时间化开销单列。

### 3. 分拣算法组合

```bash
roslaunch aubo_thesis_experiments sorting_comparison_real.launch
```

在现有分拣 rqt 的「在线调参与算法」页，空闲时选择 YOLO11n-OBB 或 GC-YOLO，再选择 `ompl / RRTConnect` 或 `nsg / NSG-RRT-Connect`，点击「应用在线参数」。以服务器回读值为准，也可导出参数 YAML 保存本轮组合。检测切换后目标队列重新累积新模型观测。调好算法后按原流程回到观察位并开始分拣。入口默认速度、加速度比例均为 0.10，可通过 launch 参数覆盖。

## 第五章任务单入口

`chapter5_experiment.py` 读取《第五章实验方案》配套的七张任务表，保留原随机顺序、样件编号和布局配对。每批一个新目录，`design.json` 保存任务行、输入 CSV 和视觉权重的 SHA-256。开新批时用原始任务单目录作为输入。下例的 12 s、0.10 和 0.10 是预备批次参数，现场验收后可另建正式批次。

```bash
source /home/zlab/aubo/ros_mobile_manipulation_lab/devel/setup.bash
E=/home/zlab/aubo/arm_ws/src/motion_planning/实验
B="$E/采集批次/ch5_prepare01"
# ch5_prepare01 已建好。另建批次时替换目标目录。
rosrun aubo_thesis_experiments chapter5_experiment.py init "$E/实验任务单" "$E/采集批次/ch5_02" \
  --planning-time 12 --velocity-scale 0.10 --acceleration-scale 0.10 \
  --vision-model /home/zlab/deepL/code/ultralytics-main-modify/weights/GC-yolo.pt
rosrun aubo_thesis_experiments chapter5_experiment.py show "$B" E4-01-near
rosrun aubo_thesis_experiments chapter5_experiment.py round-command "$B" E4-01-near
```

`round-command` 打印该轮的 launch 命令。采集器把任务行和设计文件哈希写进会话的 `manifest.json`。E4 空场 C–E、E6 F1–F4 的命令只启动被动采集器，配合已启动、已启用实验事件且 run_id 一致的隔离仿真任务和方案规定的输入。F5/F6 先在仿真验证。E1/E2 仅在观察位采集。独立相机、同步标记、源图像 bag、摆放和视频复核沿用采集手册。

| 任务 | 现场填写与输出 |
|---|---|
| E1 | 300 个预定帧行已分配。每帧填写源时间、同一坐标系独立真值/预测和 `xyz_valid`。1 表示 XYZ 可测，0 表示该时点已检查但无效，空白表示待采。命令 `xyz "$B"` 按复摆汇总，并给出等权复摆均值、RMSE 和分点位四分位数。 |
| E2 | 遮挡标注表已按每轮四件建行，B1 标为主观察对象。真实身份、前中后 ID 和恢复时刻由录像与队列复核。 |
| E3 | 135 轮及样件已建行。实际抓取、类别和落箱依据视频填写，尝试层统计沿用 `evaluate_experiment.py events`。 |
| E4 | 16 轮、96 个预期物体行。现场确认 `initial_count`，若实摆与计划有差异，核对并修正物体行。填写起止时刻、终态、返位、干预和独立落箱标签。命令 `e4 "$B"` 导出逐轮 A/B 时间、布局配对结果和缺失数。 |
| E5 | 在对应已布置的 15 个宽通道、15 个窄通道场景中各跑一对。命令 `pair "$B" P01 /实际路径/request.json` 只调用 MoveIt 规划服务，两种算法共用完整起点、关节目标及验证过指纹的场景。请求若含 `scene_sha256`，启动前要求当前场景匹配。 |
| E6 | 状态与异常复核表含 30 个 F 用例及 25 个 E4 空场用例。记录输入、实际分支、停稳时刻、恢复措施与视频。反馈 JSONL 的同一 `goal_id` 可关联期望/实际位置、实际速度和控制结果。 |

每对场景的布局照片或布置记录可填入批次中 `E5_场景卡.csv` 的 `layout_ref`。将请求路径填入 `request_json` 后，可直接运行 `pair "$B" P01`。相对路径以批次目录为基准；已有场景指纹可填入 `scene_sha256` 供运行前核对。

E5 的 `request.json` 至少给出 AUBO 顺序的六轴 `start`、`goal`（rad）。起始状态的手指与附着物来自本轮冻结场景。每对单独保存在 `E5/Pxx/`，包括两个实际 ROS 请求、场景快照、计时、原始及统一时间参数化轨迹、复检结果、规划段 CSV 和批次/NSG 元数据。复用既有请求的起终点前先核对布局。冻结规划不调用检测器，视觉权重哈希标识配置；感知来源还需关联原始检测或现场会话。运行 `summary "$B"` 生成 `summary.json`，同时列出双方可用、仅一方可用、双方失败及尚未采集的对；时间和路径差只取双方通过统一复检的对。执行及跟踪列留待实际执行后填写。

### E4 阶段图和 E5 配对图

```bash
rosrun aubo_thesis_experiments chapter5_experiment.py figures "$B" "$B/补图01"
# 有两个可用规划结果的 P16 时，可指定它用于末端轨迹叠加
rosrun aubo_thesis_experiments chapter5_experiment.py figures "$B" "$B/补图02" --tcp-pair P16
```

每次使用新输出目录。图 5-11 从 `sessions/<轮号>/jsonl` 读取任务清单、事件和 `attempt_id`，按同一尝试的相邻操作边界提取预抓、下降及夹持、抬升、搬运、放置及释放、退离用时。进度从 PREGRASP 开始，领取目标至 PREGRASP 的准备时间另计。阶段箱线和散点按稀疏、近邻分组，每个阶段下方按此顺序给出完整区间的样本量。失败时已经完成的阶段保留，失败所在阶段截至 `attempt_end` 的时长在 `E4_phase_samples.csv` 的 `cutoff_s`，未观测值留空。右面板从批次轮次记录提取 A/B 时长。批次缺少可画数据时只写 CSV 和覆盖情况。

图 5-18 的中右面板只纳入两个候选均通过统一复检的场景，每条线代表一个场景。左面板默认取编号最小的可用对，`--tcp-pair` 可显式选定。完整结果和单方失败见 `E5_planning.csv` 与 `report.json`，源 TCP 坐标来自两条轨迹的 MoveIt 正运动学。图片导出 PNG 与 PDF。

### E5 分段计时与碰撞批大小补充实验

新采集的 S4 在 `result.json` 内保存计时快照，迁移批次后仍可单独汇总。规划段 CSV 的 `planning_s` 是客户端服务耗时，`moveit_planning_s` 是规划器报告值。NSG 的 `bridge_candidate_s`、`bridge_probe_s`、`bridge_dense_s` 分别计候选筛选、稀疏预检、稠密复查，`trajectory_export_s` 计工作进程轨迹导出，`moveit_audit_s` 计后端 MoveIt 复检。单位均为秒。已执行的子阶段包含在对应的总时间里；出现完整搜索重试时，后端快照对应最后返回的工作目录。直接连接、旧记录及 RRTConnect 缺少的细分项留空。`summary` 按宽/窄通道给出已测数量、中位数、四分位数和 P95。

对一个已记录的 S4 窄通道请求，可在本机运行下列离线 CUDA 回放。将 `RECORD` 设为 CSV 的 `nsg_records` 目录。工作进程固定权重、种子、起终点、场景和导出参数；每个批大小预热一次，轮换测量顺序。旧记录需要传 `--max-time` 指定原请求搜索预算。输出含全部成功/失败行、与原控制器轨迹逐值一致的次数、分段中位数和 P95。回放测量工作进程，端到端与完整碰撞复检采用上述 MoveIt 配对入口。

```bash
NSG="$(rospack find nsg_rrt_minimal)"
"$NSG/scripts/nsg_rrt_cli.py" bridge-study "$RECORD" "$B/碰撞批量01" --budgets 128 256 512 --repeats 12
```

sorting 启动参数 `nsg_bridge_dense_state_budget` 当前为 128，可设回 512。该参数控制一批候选的目标采样点数，每个候选两条边的插值分辨率和完整检查保持一致。

## 对照仓库后的结论

| 论文所需证据 | 原有实现 | 本次补充 | 仍须完成 |
|---|---|---|---|
| RGB-D抓取参数 | 已有按RGB时间匹配深度/TF、平面投影角度和米制宽度 | 独立真值CSV与误差统计 | 实际标定、真值测量、角度阈值预注册 |
| 四组合系统消融 | 有YOLO权重切换；NSG在另一仓库 | S1–S4入口、真实NSG适配、随机顺序矩阵 | 每组合重新布置同一场景并完成试验 |
| 完整碰撞复核 | NSG快速模型的`check_self`未实际启用 | 固定完整PlanningScene、整机自碰撞/环境/附着体/约束/限位复核 | 所有历史轨迹配对应场景复核；确认URDF网格和ACM正确 |
| 在线障碍输入 | 分拣有OctoMap；原NSG ROS转换未处理OctoMap | 从占据叶节点、旋转几何、网格转换保守世界AABB | 真实点云噪声、速度、遮挡与规划开销试验 |
| 运行时间和失败归因 | 有控制状态与失败提示 | 嵌套阶段、对象尝试、规划路径、关节反馈、相机内参、版本哈希日志 | 核对反馈话题；人工或独立传感器标注实际成功 |
| 携带物体几何 | Gazebo吸附与释放已实现 | 复核会检查PlanningScene已有的附着体 | Gazebo吸附不等于MoveIt附着体；仍须按实测物体形状同步场景 |

## 部署

在Linux ROS1工作空间中同时放置机器人仓库和 `motion_planning` ROS包，使用其训练环境安装PyTorch及原规划仓库依赖。保持两仓库各自的Git历史，不复制227MB权重进机器人仓库。

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
python3 -m unittest discover -s src/wheeltec_robot/aubo/aubo_thesis_experiments/test -v
```

`motion_planning/scripts/ros_planner_node.py` 的配套修改默认启用严格运行：权重不兼容/缺失、碰撞引擎初始化失败或实际机器人限位缺失时停止启动；通过 `/compute_neural_path/metadata` 公布实际权重SHA256、限位、完整配置JSON、PyTorch/NumPy版本及关键源码/碰撞资源哈希。不要用实验性C++插件替代Python NSG：原插件存在退回均匀采样/普通RRT-Connect的路径，尚不能直接当作论文NSG。

ROS/C++部分已在Linux ROS Noetic环境独立编译，并通过最小模型几何测试；完整服务联调和真实NSG仍待验证。工具按Python 3.8+使用。

已完成检查与部署机验收步骤见 [VALIDATION.md](VALIDATION.md)。

## S1–S4配对试验

| 条件 | 视觉权重 | 关节空间规划 |
|---|---|---|
| S1 | 同一CGD划分训练的YOLO11n-OBB | MoveIt RRT-Connect |
| S2 | 同一划分的GC-YOLO | MoveIt RRT-Connect |
| S3 | 同一划分的YOLO11n-OBB | 真实Python NSG |
| S4 | 同一划分的GC-YOLO | 真实Python NSG |

先启动机器人/仿真、MoveIt、相机和标定TF，关闭旧的分拣与检测节点，避免重复发布。再启动本入口。例如S4（路径按Linux部署位置替换）：

```bash
roslaunch aubo_thesis_experiments run_experiment.launch \
  condition:=S4 run_id:=batch01_hard01_seed42_r1_S4 scene_id:=hard01 \
  model_path:=/home/zlab/models/GC-yolo.pt \
  checkpoint_path:=/home/zlab/catkin_ws/src/motion_planning/motion_planning/weight/best_cvae_model.pth \
  planner_python:=/home/zlab/anaconda3/envs/planning/bin/python \
  output_dir:=/home/zlab/thesis_runs/batch01_hard01_seed42_r1_S4
```

仿真需要 `use_grasp_attachment:=true`；实物Inspire夹爪需 `gripper_backend:=inspire`。用 `camera_mount`、`table_z`、`object_height`、`task_config` 指定实际配置，桌高/物高的launch参数会覆盖任务YAML；不要直接沿用默认尺寸。`use_detected_angle`、`use_detected_width` 控制几何输出的使用，四组比较时保持一致。上面命令不自动启动动作，按原面板观察/开始。日志目录必须不存在，防止混入旧批次。

S1/S2不启动神经节点。S3/S4缺少真实NSG、权重元数据或完整复核服务时不能获得可执行候选。NSG候选先在请求时固定场景复核；任务侧在执行前再次获取场景并复核，然后才交给原MoveIt执行。

```bash
rosrun aubo_thesis_experiments make_experiment_matrix.py \
  --scenes easy01,hard01 --seeds 42,43,44,45,46 --repetitions 3 \
  --prefix batch01 --output matrix.csv
```

矩阵只是实验顺序与配对编号，不自动复位物体或启动动作。每一行前恢复物体/障碍布局，并保存场景照片或仿真状态。`run_seed`是批次标签；NSG通过launch的`seed`设定Python/NumPy/PyTorch RNG，矩阵不会自动设置OMPL进程的随机种子。未控制OMPL RNG时不要写成严格的同随机流比较。两类规划器的接近/抬升/放置Cartesian段继续共用原代码；对比的是关节空间规划阶段替换。

## 输出与统计

- `manifest.json`：任务参数、视觉权重SHA256和元数据；支持配置`~repositories`、`~hash_files`记录更多版本。机器人URDF、SRDF和MoveIt规划配置独立保存。
- `events.jsonl`：对象尝试、嵌套阶段、进度和失败类别、空场确认或超时、停止服务响应、检测和关节误差。阶段耗时用单调时钟计算，ROS时间用于与传感器对齐。
- `queue_snapshots.jsonl`：连续模式下的实例队列快照，保留编号、关联、遮挡、视觉阶段及空场窗口。空场窗口包含已经累计的有效空帧数、持续时间、最新有效帧年龄和上次重置原因。快照的 `confirmed` 表示当时满足门槛，`events.jsonl` 中 `empty_confirmation/confirmed` 表示任务线程真的选中了空场分支。
- `trajectories.jsonl`：实际准备执行的RobotTrajectory与起始RobotState。
- `audits.jsonl`：S1–S4执行前每次复核的完整场景、实际起点和候选路径，连同尝试编号及通过/拒绝结果一起记录。每一行都是独立的JSON，可提取后交给复核CLI；不依赖不同话题的接收顺序配对。
- 相邻的 `*_nsg/`：每次NSG的请求、完整固定场景、复核和响应，可追溯该候选使用的权重。

`controller_success`只表示控制流程返回成功。用 `config/attempt_annotations.csv` 对照录像或独立传感器填写类别正确、夹持成功、正确放置三个布尔标签，按 `attempt_id` 匹配；不标注时只输出控制完成率，最终分拣成功率保持空值。

```bash
rosrun aubo_thesis_experiments evaluate_experiment.py events events.jsonl \
  --annotations attempt_annotations.csv --output system_metrics.json
```

统计保留未完成尝试，不把失败样本丢掉；报告独立标注覆盖率。嵌套阶段同时给出inclusive/exclusive耗时，不能把父、子阶段直接相加。`operation`涵盖等待和恢复；`pick_place`从目标选定后开始，不包含此前检测等待。检测消息的采集到接收延迟也不等于纯网络推理耗时。

连续模式中，`reserved_target` 是已领取目标对应的外层阶段，`scene_refresh`、`scene_setup` 和 `pick_place` 会依次尝试。统计结果中的 `reservations` 将领取数、记录到抓放开始的次数、记录到启动前场景准备失败的次数及未完成阶段分开列出。`attempt_begin` 仍在抓放逻辑入口发出，旧批次也可用原口径比较。

停止事件 `stop_reply` 包含请求到达时的 `request_ros_stamp`、`request_wall_stamp`、当时的活动实例编号以及软件处理耗时。机械臂实际停稳需要关节速度反馈，状态机的 `STOPPED` 可从 `progress` 核对。

## 固定相机实机连续分拣

`run_real_experiment.launch` 复用 `aubo_sorting` 的正式实机场景及其队列叠加配置，启用实验日志和被动记录器。启动后由面板操作员发起“前往观察位”和“开始队列分拣”。速度和记录路径需要显式提供：

```bash
roslaunch aubo_thesis_experiments run_real_experiment.launch \
  run_id:=E4-pilot-01 scene_id:=fixed_cell condition:=E4_pilot \
  output_dir:=/absolute/new-directory model_path:=/absolute/GC-yolo.pt \
  velocity_scaling:=0.10 acceleration_scaling:=0.10
```

示例速度用于已有工位验收后的低速试跑。`start_robot`、`start_camera` 和 `start_gripper` 可分别设为 false 以复用对应节点，避免重复启动。记录目录必须是新目录。固定实机入口使用 `/camera` 和 Inspire 夹爪。普通条件及 S2 选择 RRTConnect，S4 默认选择当前工作空间常驻 GPU 的 Python NSG 后端。若已有经联调的 NSG 服务，可指定 `planning_service:=/thesis_experiment/nsg_plan` 和 `start_trajectory_auditor:=true`；实机运动前核对部署验收。

目前反馈误差按全部反馈采样合并统计，区别于论文按轨迹先统计再平均。默认话题与本仓库控制器一致，可用`~feedback_topic`覆盖；没有反馈就输出空值，不能填零。

## E5 同起终点的实机配对规划和六轴轨迹图

一对使用同一组六轴起终点和同一份完整 PlanningScene。默认比较顺序为 NSG、RRT-Connect，跨场景可用 `--first rrt_connect` 反向平衡。台面和障碍布置固定，规划场景须包含实物障碍。执行期间暂停其他运动入口，由操作员手动复位并分别发起两个算法的实验。

在部署机重新编译本包，加载 ROS Noetic 工作空间。先启动工位 MoveIt、实际关节反馈和场景，再启动下面两项。若已有同名审计服务，将 `start_trajectory_auditor:=false` 传给 launch。NSG 仍使用另一个工作空间里的严格 Python `/compute_neural_path` 及已验收的训练权重。

```bash
roslaunch aubo_thesis_experiments paired_planning.launch

# 另一个已加载工作空间的终端
rosrun aubo_thesis_experiments nsg_moveit_adapter.py _output_dir:="$HOME/e5_nsg_batch01"
```

分别用原操作界面将机械臂移动到现场选定的起点和终点，停稳后各执行一次 `capture`。输出目录与运行编号按实际任务单更换。规划命令只调用规划和复核服务。下面的 0.10 是低速试跑示例。

```bash
mkdir -p "$HOME/e5"
rosrun aubo_thesis_experiments paired_joint_experiment.py capture --output "$HOME/e5/start.json"
# 将机械臂移到实测终点并停稳后
rosrun aubo_thesis_experiments paired_joint_experiment.py capture --output "$HOME/e5/goal.json"
rosrun aubo_thesis_experiments paired_joint_experiment.py plan \
  --start "$HOME/e5/start.json" --goal "$HOME/e5/goal.json" --output "$HOME/e5/scene01_pair01" \
  --velocity 0.10 --acceleration 0.10 --planning-time 5
```

两路原始规划结果单独保存。原始端点与指定端点的偏差均须在 0.001 rad 以内，之后把首末路点统一到指定关节角，再使用同一套 MoveIt 时间参数化、Ruckig 和样条限额适配器，并复核时间化后的样条采样点。RRT-Connect 使用工位 OMPL YAML 中的 `RRTConnect`。`--planning-time` 是 MoveIt 请求预算，NSG 的后端超时由其部署参数控制。比较规划耗时前须核对两边的时间预算以及日志中的服务耗时、规划器报时和时间化开销。

现场核对保存的轨迹后，先把机械臂复位到同一个起点。每次实机运动单独发起，并使用新的运行编号。配对场景已启动原生 NSG 复核服务时，可以在第一条轨迹成功执行并停稳后用 `--return-from` 原路返回。程序发送之前检查同一工位的碰撞几何、关节起点和样条。实际起点容差为每轴 0.005 rad，实际角度随记录保存。

```bash
rosrun aubo_thesis_experiments paired_joint_experiment.py execute "$HOME/e5/scene01_pair01" nsg --run-id nsg01
# 确认已停稳在终点，再发起返程
rosrun aubo_thesis_experiments paired_joint_experiment.py execute "$HOME/e5/scene01_pair01" nsg --run-id back01 --return-from nsg01
rosrun aubo_thesis_experiments paired_joint_experiment.py execute "$HOME/e5/scene01_pair01" rrt_connect --run-id rrt01
```

执行走 MoveIt 的 `/execute_trajectory`。默认采集 `/aubo_i5/aubo_i5_controller/follow_joint_trajectory` 下的目标、反馈和结果，实际话题不同可用 `--controller` 指定动作命名空间。采集程序按目标 ID 匹配反馈，并核对控制器收到的路点、时间、速度和加速度与已保存轨迹一致。场景包含动态更新的 OctoMap 时，先在现场建立并保存静态障碍场景，再对同一场景做配对，场景发生变化的执行会被拒绝。样条复核采用离散采样。

每个算法目录保留原始规划响应、规划路点、时间化轨迹以及成功或失败原因。每个运行目录保留 `execution_check.json`、原始 `controller.jsonl`、`feedback.csv` 和 `execution_status.json`。图使用同一条动作反馈中的 `desired.positions` 和 `actual.positions`，时间来自控制器本轮的运行时钟，源时间戳也写入 CSV。

```bash
rosrun aubo_thesis_experiments plot_paired_joints.py "$HOME/e5/scene01_pair01" \
  --nsg-run nsg01 --rrt-run rrt01 --output "$HOME/e5/scene01_pair01_figure"
```

可将配对目录复制回分析机，用本包的 `src` 加入 `PYTHONPATH`，直接运行绘图脚本。绘图使用 Python 和 Matplotlib，末端位置计算还使用 NumPy。只有一路执行成功时，只传对应的运行编号。脚本输出六轴曲线、`source_data.csv` 和各关节 RMSE 与峰值误差 `tracking_metrics.csv`。`trajectory_metrics.csv` 记录执行时长、关节路点欧氏长度和控制器指令样条的 RMS jerk。用 `--plot joint_error` 输出六轴关节位置误差图，用 `--plot tcp_error` 输出末端位置误差图和逐时刻误差 `tcp_position_error.csv`。RMS jerk 对六轴和运动时间求均方根，排除起步过渡。图保存为 SVG、PDF 和 PNG，环境支持时也导出 600 dpi TIFF。实线为期望角，虚线为实测角。脚本检查首末反馈距指令起终点在 0.25 s 内，途中采样间隔超过 0.25 s 时断开连线。

## 三维定位、角度和宽度误差

复制 `config/localization_samples.csv`，在至少覆盖不同位置/角度/距离/类别的独立样本中记录预测与真值。坐标单位m、角度rad，预测与真值使用同一明确坐标系。真值不能直接取生成预测的同一深度值或同一标定拟合点；标定验证应使用留出观测。失败样本也保留，`valid=0`。

```bash
rosrun aubo_thesis_experiments evaluate_experiment.py localization localization_samples.csv \
  --angle-threshold-deg 5 --output localization_metrics.json
```

这里的5°是命令示例，须在实验前按任务要求确定，不能倒推已有97.4%的阈值。短边方向按π周期计算，避免把0°和180°错误视作相反抓取。输出各轴偏差/RMSE、三维距离误差、角度误差、宽度误差和几何有效覆盖率，同时报告全部样本与有效样本条件指标。

## 历史轨迹碰撞复核

```bash
rosrun aubo_thesis_experiments audit_trajectory.py saved_path.json \
  --group aubo_i5 --step 0.02 --output collision_audit.json
```

JSON至少包含完整`start_state`和`trajectory`；建议包含该次试验的完整`scene`、路径和目标约束。缺场景时复核的是当前场景，不能拿它证明历史轨迹当时有效。附着体以完整场景为准，单独写在start_state中的附着体不能代替场景同步。服务返回首次无效段、检查样本数和理由。采样间距按六维关节L2距离控制，包含实际起点到首路点；自碰撞遵守SRDF/场景ACM。它仍是离散几何检查，不是连续碰撞、制动或动态障碍安全证明。

完整OctoMap场景日志可能较大，应预留磁盘空间，并保持四组使用相同记录配置；该记录开销属于本实验入口的实际运行开销。

NSG输入采用保守AABB，旋转物体和网格可能明显膨胀，影响成功率/耗时；超过障碍上限会明确失败，不静默丢弃OctoMap叶节点。物体接触、携带物体、机器人自过滤、障碍物新鲜度、执行中更新/停止策略仍须在真实平台验证。

## 论文中仍不能直接填结果的部分

相机内外参与留出标定残差、定位/开度真值、四组合实测结果、真实障碍闭环测试、全量历史场景对应、训练划分泄漏审计和原始CSV版本差异，都需要真实材料或实际运行。新增工具只补采集与验证能力，不把旧的270次视觉试验或预规划回放改称已完成四组合在线实验。
