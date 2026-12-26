# AUBO 视觉、规划验证与实机分拣实验

## 关节回放和表 8 复核

独立界面使用 `roslaunch aubo_thesis_experiments replay_workbench.launch`。仅分析数据可在本包目录运行 `python scripts/replay_workbench.py --offline`。详见[实机试次、误差计算和报告说明](REPLAY_AUDIT.md)。

## 统一启动

在已编译的工作空间中，每个新终端先加载一次环境。

```bash
cd /home/zlab/aubo/ros_mobile_manipulation_lab
source devel/setup.bash
```

下面的命令按用途**任选一条**。切换实验前先正常结束上一组进程，避免重复打开相机或启动两个机械臂驱动。

| 实验 | 启动命令 | 启动内容 |
| --- | --- | --- |
| 1 · 视觉和规划验证 | `roslaunch aubo_thesis_experiments experiment.launch exp:=1` | D435i、双模型检测、工作台、配对规划和轨迹复核服务。默认不启动机械臂，规划服务等待已有 MoveIt |
| 1 · 同时启动实机规划工位 | `roslaunch aubo_thesis_experiments experiment.launch exp:=1 start_robot:=true` | 额外启动实机驱动、MoveIt、NSG 后端、场景及 RViz。相机只启动一次，不启动夹爪和分拣任务 |
| 2 · 实机分拣与记录 | `roslaunch aubo_thesis_experiments experiment.launch exp:=2` | 实机驱动、MoveIt、相机、夹爪、检测、分拣队列、RViz、RQt 和记录器。动作由操作员在面板发起 |

省略 `exp` 时默认使用 `1`。只做视觉时可加 `start_paired_planning:=false`。仅做规划时可加 `start_detection:=false`，相机也默认关闭。已有相机节点或只处理视频时加 `start_camera:=false`。已有实机工位时让各终端使用同一个 `ROS_MASTER_URI`，并设 `start_robot:=false`。分拣复用已有夹爪时再加 `start_gripper:=false`。

### 数据保存在哪里

工作台使用本机时间，格式为前缀加连字符和 14 位年月日时分秒。以下为目录示例。

| 数据 | 默认目录 | 如何保存和读取 |
| --- | --- | --- |
| 视觉 | `~/aubo_experiments/detection/detection-20261214093000/` | 每次保存单帧、录制源视频、定帧统计、视频对比或补存临时结果时分别建目录。统计与对比批次可在「视觉数据绘图」读取 `frames.csv` |
| 规划 | `~/aubo_experiments/planning/planning-20261214093500/` | 点击「保存规划与执行记录」导出。用「打开已保存配对」选择 `pair.json`，或在「轨迹可视化」读取目录 |
| 分拣 | `~/aubo_experiments/sorting/sorting-20261214094000/jsonl/` | 启动时自动记录。在「结果核对与绘图」读取 `events.jsonl`，逐次核对写入 `attempt_reviews.csv` |

视觉和规划在同一秒内多次保存时依次追加 `-02`、`-03`，保留已有数据。旧的 `stats_*`、`video_*` 和 `pair-*` 仍可读取。分拣沿用启动时生成的 `run_id`，同一次启动内多次分拣共用该编号。手工指定的运行编号和命令行工具的显式输出路径保持原样。

### 算法对比图配色

工作台预览和导出图片共用同一套配色。**红色**（`#C52F3E`）表示 GC-YOLO 或 NSG-RRT-Connect，**蓝色**（`#2166AC`）表示 YOLO11n-OBB 或 RRT-Connect。切换运行顺序或只显示一种算法时，颜色保持不变。

数量分布图用同色深浅表示每帧数量，描边标出与参考数量相符的区间。两种算法的预测和实测曲线均为实线，参考数量、期望角和误差零线均为虚线。逐帧数量图用蓝色圆点和红色方点区分重合的预测。原有图片保留原样，重新读取历史批次即可按新配色导出。

### 首次编译与离线检查

```bash
cd /home/zlab/aubo/ros_mobile_manipulation_lab
catkin_make --pkg aubo_perception aubo_sorting_core aubo_sorting_rqt aubo_thesis_experiments
source devel/setup.bash

# 仅展开节点清单，不连接相机或机械臂
roslaunch --nodes aubo_thesis_experiments experiment.launch exp:=1
roslaunch --nodes aubo_thesis_experiments experiment.launch exp:=2
```

## 实验 1 · 视觉和规划验证

### D435i 双模型视觉对比

```bash
roslaunch aubo_thesis_experiments experiment.launch exp:=1
```

推荐先在「目标检测对比」选择「交替计时」，设置 300 帧并点「相机定帧统计」。完成后点「查看本批图表」。例如固定摆放 3 瓶、3 罐、3 盒时，在「视觉数据绘图」输入 `3 3 3`，点「应用数量」，需要保留时点「保存参考数」。更换摆放数量后另建批次。

统一入口默认使用第一块 GPU（`device:=0`），可改为 `device:=cpu`。原有 `experiment_workbench.launch` 仍可直接使用，单独调用时默认使用 CPU、复用相机且关闭配对规划。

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

#### 固定帧数，只统计

重启检测节点和工作台后，在「目标检测对比」页选择「交替计时」或「双模型并发」，填写帧数（默认 300）。选择「相机定帧统计」缓存接下来的 N 帧原始 RGB，或「视频前 N 帧统计」读取文件开头 N 帧。源视频过短、相机断流、时间戳重复或倒退会报错。640×480 的 RGB 原图每 300 帧约占 264 MiB，程序在预计用量超过空闲内存一半时停止采集。

收满后自动退订相机或关闭视频。两个模型先对第一帧额外预热 3 轮，再对整批同帧预测。首次遇到新分辨率时检测节点还会自行预热。交替计时逐帧轮换模型先后顺序，适合比较独立耗时。并发模式测共享硬件下的表现。预测服务只返回检测框和元数据，界面只刷新进度和数字。相机原图在统计后释放，无视频、标注图或逐帧 JSON。需要留图复核时请事先录制原视频并用同一文件比较。MJPG 视频经过有损压缩，和相机原图是不同输入。

默认每批在保存目录下新建 `detection-年月日时分秒`，从同一份预测按 0.25 和 0.60 分别筛选。只在批次完成后写出 `summary.json`。

| 文件 | 内容 |
|---|---|
| `frames.csv` | 每帧 × 两模型 × 两阈值，各一行。按阈值分组统计，避免重复计数。相机保存源时间戳，视频按帧号和标称帧率生成相对时间。 |
| `detections.csv` | 每个原始预测框一行，保留推理最低置信度以上的结果，可复算其他阈值。 |
| `models.csv` | 每模型每阈值一行。各类框数、出现帧数、三类各一框帧数、同一类多个框的帧数、平均置信度、耗时均值、中位数与 P95。多框是否为误检要对照实物。 |
| `summary.json` | 权重、推理配置、序号跳变次数、采集或解码、预热、含 ROS 通信的整批预测和总耗时。单模型计时覆盖一次 `model.predict` 调用。双模型耗时以同帧两个调用完成为准。 |

#### 选择是否保存和离线绘图

「目标检测对比」默认勾选「自动保存定帧及视频对比结果」。取消勾选后，结果写入临时目录。完成后点「查看本批图表」预览，需要保留时回检测页点「保存本批数据…」并选择目录。该按钮保存最近完成的一批，请在开始下一批前补存。正常关闭工作台会清除临时结果。主动录制的源视频和时间戳始终保存在指定目录，单帧仍由「保存本帧」控制。

「视觉数据绘图」可直接读取历史批次，也可单独启动，无需 ROS master、相机和检测服务。

```bash
source /home/zlab/aubo/ros_mobile_manipulation_lab/devel/setup.bash
rosrun aubo_thesis_experiments experiment_workbench.py --vision-plots
```

默认搜索 `~/aubo_experiments/detection`。可在 `--vision-plots` 后加批次目录，或在页面选择目录并点「读取数据」。选 CSV 或 JSON 时读取其所在目录的 `frames.csv` 和可用的 `summary.json`。切换批次、置信度阈值和图表即可预览，点「保存图片…」才导出 PNG（600 dpi）或 PDF。图片和数据分别保存。

按模型和阈值分别计算，每个类别都以本批全部帧为分母，包含零框帧。同一帧出现三瓶时，瓶类的三框区间增加一帧。普通批次可查看各类框数分布、逐帧框数、预测耗时及平均置信度。空检测帧的置信度留空。若批次还含配套的 `evaluation/reference.csv` 和 `evaluation/frames.csv`，可查看每帧匹配件数、逐件匹配率、漏检与多检联合分布。整帧全对要求每件参考物体均匹配且没有多余框。更换摆放后需重新建立逐件参考和匹配记录。

有逐件标注时，图上自动列出每类参考件数。没有逐件标注时，如果整批场景的实物数量固定，可在「每帧应有数量」分别填写瓶、罐、盒的数量，没有的类别填 0。点「应用数量」只刷新当前预览，三项都留空可查看原始分布。点「保存参考数」在本批目录写入 `reference_counts.json`，下次读取时自动恢复。临时批次需回检测页保存本批数据。切换置信度阈值共用同一组数量。

分布图左侧列出每类应有数量，描边标出与该数量相符的色块，右侧给出帧占比及相符帧数／总帧数。合并区间不描边，仍按原始数量算比例。「数量相符」只要求该类框数等于参考件数。「全部匹配」要求该类每件实物都匹配到一个框，允许额外的框。「该类全对」要求两者同时成立。

「逐帧预测耗时」按单次 `model.predict` 调用统计均值和 P95，含预处理、网络推理和后处理。定帧批次的图下方列出各段用时，其中「预测含通信」包含两个模型及结果传输，「其他」包括汇总和写表。0.25 和 0.60 共用同一次预测。实机采集耗时取决于相机帧率，比较单模型速度时建议选择「交替计时」并核对设备，使用本机第一张显卡时给启动命令加上 `device:=0`。

#### 视频录制与双模型逐帧对比

重启上面的实验工作台和检测节点。在「目标检测对比」页选择「双模型并发」，点击「录制视频」，结束时点「结束录制并对比」。已有视频可直接「导入视频对比」，此时可用 `start_camera:=false`。建议先试录 10 秒，检查回放、磁盘空间和帧时间，再录正式场景。录制与推理分开进行，每帧只解码一次，两份结果到齐后才读下一帧。点「中止对比」会保留部分文件，完成的批次才有 `summary.json`。

建议一段 60 秒的预实验按每段 10 秒安排空场、单件轮换、多件分散、同类近邻、局部遮挡、撤去遮挡。另记实际切换帧号，重复实验更换布局。统计独立样本数时按摆放或片段分组，同一物体连续出现的帧高度相关。

保存目录默认是 `~/aubo_experiments/detection`，每次录制和对比分别建新子目录。

| 文件 | 用途 |
|---|---|
| `detection-*/source.avi`、`timestamps.csv`、`recording.json` | 未画框的 MJPG 视频、逐帧相机源时间戳和序号、录制队列溢出数。检查序号和时间间隔判断其他丢帧。 |
| `detection-*/comparison.avi` | 左 YOLO11n-OBB，右 GC-YOLO，叠加源帧号、框数和预测耗时。 |
| `frames.csv`、`models.csv` | 每帧每模型一行及每模型汇总。默认统计 ≥ 0.25 的框、分类型数量、置信度和耗时。空检测帧的平均置信度留空。累计框数包含跨帧重复出现的物体。 |
| `detections.csv`、`captures/frame_*/capture.json` | 逐框原始预测，默认最低置信度 0.001。中心和宽高用像素，角度用弧度。 |
| `summary.json` | 源视频路径、帧率、权重哈希、推理配置、均值、中位数、P95、双模型处理帧率。 |
| `samples/frame_*.png` | 约每秒保存一张解码后的原图，用于独立标注。 |

帧号从 0 开始。录制按 D435i 默认 30 FPS 封装，导入使用视频标称帧率，`time_s` 为帧号除以标称帧率。实测时间以录制时的 `timestamps.csv` 为准。录制只含 RGB，三维定位另录深度和 TF。双模型并发时共享硬件，`pair_fps` 由双模型预测平均耗时换算，计时排除预热、解码、绘图、ROS 传输和保存。测单模型耗时可选择「交替计时」重新导入原视频。两种模式分开报告。

在 `samples` 中放置与原图同名的 YOLO OBB 标签，空场用空文件。将下例目录换成本次输出目录。仅有标签的帧参与精度统计。将 0.25 改为 0.60 并更换输出目录可复算实机阈值下的指标。

```bash
# 替换为包含 comparison.avi 的对比批次目录
V=~/aubo_experiments/detection/detection-20261214093000
rosrun aubo_thesis_experiments analyze_detection.py "$V/captures" \
  --labels "$V/samples" --classes bottle can box --confidence 0.25 --iou 0.50 \
  --output "$V/report_025"
```

### 盒子障碍与配对规划

只做配对规划且尚未启动实机工位时，下面一条命令会启动实机驱动和规划工作台。需要同时做视觉实验时去掉 `start_detection:=false`。

```bash
roslaunch aubo_thesis_experiments experiment.launch exp:=1 start_robot:=true start_detection:=false
```

统一入口通过 `sorting_comparison_real.launch planning_only:=true` 加载工位，使用该文件的驱动配置。如果 MoveIt 和原生 NSG 后端已在运行，省略 `start_robot:=true`。可用 `rosservice info /get_planning_scene` 检查连接。等待期间可以编辑盒子草稿，服务就绪后才能应用场景和规划。原有分步启动方式仍可使用，此时不要再叠加统一入口。

1. 在「障碍物配对规划」点击「添加盒子」。在俯视图拖动盒体调整 X/Y，拖动橙色手柄调整长/宽。在侧视图拖动盒体调整 X/Z，拖动手柄调整高度。两块视图随窗口放大。滚轮以光标位置缩放，按住中键或右键拖动平移，点击「适合视图」恢复完整视野。表格可精确设置每个盒子的**中心**、长宽高和绕 Z 轴偏航，坐标与尺寸单位为 m，角度为 °，默认坐标系为 `base_link`。「读取已应用盒子」可把 MoveIt 当前的实验盒子载入表格继续编辑。
2. 按实物测量值核对尺寸和位置后，点击「应用到 PlanningScene」。程序通过 TF 转到 MoveIt 的规划坐标系，回读确认后才允许规划。分拣 RViz 配置会显示草稿盒子。已经打开的 RViz 可用 **Add → MarkerArray** 手动订阅 `/thesis_experiment/obstacle_preview`。应用后在 **MotionPlanning → Scene Geometry** 中查看碰撞盒。已有桌面、相机支架和容器保留。做无盒子对照时，移走实物、清空表格并应用。
3. 机械臂在起点停稳后点击「记录实机起点」。在 RViz 的 **MotionPlanning → Planning Request** 将 **Planning Group** 设为 `aubo_i5` 并开启 **Query Goal State**。用 **Interact** 拖动橙色目标的末端手柄，回到工作台点击「记录 RViz 终点」。工作台保存 RViz 当前六轴目标。也可以在实机停稳后使用「记录实机终点」。
4. 点击「配对规划」，两路规划使用同一完整场景、同一起终点和相同请求预算。界面显示规划耗时、关节空间路径长度或失败原因，也可将所选轨迹发布至 RViz 预览。执行记录采用各自时间化流程，NSG 保留原生样条并加入起步过渡，RRT-Connect 使用 MoveIt 时间化；两路都做轨迹复核。比较执行时长时需计入这些时间化差异。
5. 如需运动，先复位到共同起点，保持实物和规划场景一致，并让其他运动入口空闲。选择算法后点击「执行所选轨迹」并确认。第一条执行成功并停稳后，可点击「原路返回起点」并单独确认。工作台反向使用最近一次成功执行的时间化轨迹，复核当前终点、场景、碰撞和关节动力学。返回并确认在起点容差内后，再切换算法执行。
6. 点击「保存规划与执行记录」导出当前配对目录。每个算法保留原始规划、时间化轨迹和路点 CSV。正式执行记录在 `executions/`，返程记录在 `returns/`，均包含控制器原始消息、期望与实测六轴角度的 `feedback.csv` 和执行状态。可用下文的 `plot_paired_joints.py` 分析单路或对照两路。重启工作台后，可通过「打开已保存配对」选择导出目录里的 `pair.json`，继续这组实验。
7. 在「轨迹可视化」选择单个配对文件夹，或选择包含多组配对的导出目录。工作台默认预览各算法最近一次反馈完整的正向执行。更换执行记录后点「绘制轨迹」。「图形」可切换关节轨迹、关节位置误差和末端位置误差。两类误差均使用同一反馈时刻的实测量减期望量。末端位置由关节角和配对中保存的 URDF 正运动学计算，图中显示基座坐标系的 X/Y/Z 误差与三维误差范数。右侧显示所选执行的路径与跟踪参数。需要导出时点「保存图片…」，可选 PNG 或 PDF。

「图幅」可按论文的双栏通栏宽度设置毫米尺寸，预览和导出共用同一尺寸。默认宽 170 mm，末端误差图高 82 mm，两类六轴图高 105 mm。宽度应用到所有图，高度按图形单独设置。默认保存为 600 dpi PNG，也可选择矢量 PDF。命令行用 `--width-mm` 和 `--height-mm` 设置相同尺寸。

编译后用新版分拣 RViz 配置打开 RViz，确认 Displays 中已启用「读取实验终点」。已有 RViz 配置也可通过 **Displays → Add → aubo_thesis_experiments → GoalReader** 加入读取插件。RViz 和工作台使用同一个 ROS master。

「规划调用」记录工作台调用规划服务的往返耗时。「调用后时间化与复核」单列实验工具的后续耗时。NSG 的原生轨迹生成与原生复核已计入其规划调用。配对服务、审计节点和 NSG 场景桥在启动时初始化机器人碰撞几何，每轮仍按完整场景校验。NSG 运行目录另有 `backend_stages.json` 与 `compute_stages.json`，可核对场景转换、规划导出和审计耗时。

实验二默认速度比例为 0.50、加速度比例为 0.40，两种规划器使用相同请求值。工作台分别时间化两条路径，再用两条运动段中较长的时长作为共同目标，统一起步过渡。时间拉伸保留关节路点，并相应降低速度和加速度。两条轨迹均通过碰撞及动力学复核后才可执行。「计划执行」显示统一后的指令时长。通过「调整配对执行时长」可指定共同执行时长下限，另生成一组配对。已统一时长的配对以现有时长为最低值。命令行可用 `plan --common-duration` 或 `synchronize <配对目录> --minimum-duration 50 --output <新目录>`。新配对保留 `original_timing.json` 和 `execution_timing.json`，可核对原始时间和共同指令时长。旧轨迹及实测反馈保存在原导出目录里。

新配对中，若原生 NSG 的中间停点拉长了共同执行时长，工作台先尝试用 MoveIt 时间化连续通过路点。该方案保留 NSG 所有关节路点，将路点之间的样条偏离限制在关节空间 0.02 rad 内。候选必须缩短等时长，并通过原场景碰撞和动力学复核。采用该方案时，NSG 的原生指令另存到 `nsg/native_timing.json`。已有配对打开后可点「缩短并统一时长」，或用 `synchronize <配对目录> --shorten --output <新目录>` 重新计算，不继承上一组的共同执行时长下限。

`sorting_comparison_real.launch` 默认录制运动数据。默认记录前缀为 `~/aubo_motion`，可通过 `motion_bag_prefix` 修改或通过 `record_motion:=false` 关闭。采集包含关节目标与反馈、软件队列、MAC 水位及驱动诊断。驱动正常关闭后会写出硬件跟踪 CSV。先用相同路径和时长记录基线，再比较每次仅改变一项设置的复测。

实验实机入口的有效关节反馈年龄阈值默认为 300 ms，可用 `feedback_timeout:=0.20` 恢复 200 ms。该值在硬件节点启动时读取。过期仍锁定停流，诊断或发点 SDK 调用失败仍可触发停机。比较执行数据时记录阈值和反馈模式。

实验实机入口默认启用自适应主机队列，根据柜端已确认的水位和查询耗时调节主机待发队列上限。柜端估计余量低于 24 点时恢复 40 点上限。首次预装、柜端补点目标、5 ms 采样节拍和执行保护沿用原设置。对照时可用 `adaptive_jtc_queue:=false`，让同一条时间化轨迹使用固定队列上限，核对 `jtc_queue_target_range_points`、路点排队时长、跟踪误差和柜端最低水位。

实验实机入口的六轴试验 jerk 限值默认为 10 rad/s³。可用 `trajectory_jerk_limit:=yaml` 恢复 `ruckig_limits.yaml` 的 1.0/1.25 rad/s³。速度和加速度倍率仍按规划请求设置。改变 jerk 配置后重新规划并保存新配对，两个算法使用同一配置。各配对会保存当时的 `ruckig` 参数。

统一时长后自动重新分配 NSG 的运动时间。候选给速度集中的路段分配更多时间，在其他区段补回时间。排序优先尝试更强的时间重分配，并要求六轴和 TCP 的速度均方根与速度峰值均不升高。若 RMS jerk 超过基础等时长 NSG 轨迹的 1.2 倍，至少一项速度 RMS 需下降约 2%，且至少一项速度峰值需下降约 5%。RMS jerk 的上限为该基础轨迹的 4 倍。每个候选仍须遵循原请求的动力学约束，并通过冻结场景碰撞复核。共同指令时长和既有几何路径用于配对，RRT-Connect 使用统一后的原指令。结果写入 `execution_timing.json` 的 `nsg_tracking_timing`。已有等时长配对可在「调整配对执行时长」填 0 保存新版配对。跟踪误差由新一轮实机反馈计算。

## 实验 2 · 实机分拣与记录

```bash
roslaunch aubo_thesis_experiments experiment.launch exp:=2
```

1. 在 RQt 点「选择算法」，选择 YOLO11n-OBB 或 GC-YOLO，再选 `ompl / RRTConnect` 或 `nsg / NSG-RRT-Connect`。点「应用在线参数」并核对顶部回读值。默认倍率为 0.50 / 0.50。
2. 点「前往观察位」，等待目标队列稳定，核对场景和目标后点「开始队列分拣」。切换模型后需要重新累积观测。
3. 点「结果核对与绘图」，在「运行记录」查看阶段和失败原因。在「逐次核对」结合现场或录像标记类别、抓取和放置结果。控制器执行成功不能证明物体已正确落箱。
4. 日常试跑默认精简记录。需要完整轨迹时在命令末尾加 `record_mode:=full`。可用 `scene_id:=near` 等标签区分布局，标签不改变工位几何。

统一入口复用 `run_real_experiment.launch`，支持其原有参数。单独启动 `sorting_comparison_real.launch` 不包含分拣实验记录器。更多选项见[固定相机实机连续分拣](#固定相机实机连续分拣)。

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

### 预抓取轨迹复核

实机交互试跑中，本次启动的 MoveIt 使用 OMPL 的 `longest_valid_segment_fraction=0.005`。
`maximum_waypoint_distance=0.0` 取消额外的固定间距限制，避免过密的路点导致五次样条整段降速。
执行前的独立场景复核仍使用 `trajectory_audit_step=0.02`，速度、加速度和加加速度限制保持不变。
空爪接近目标时，若受腕关节约束的 OMPL 轨迹在途中碰撞或违反路径约束，默认最多额外规划两次。
每次重新检查预留目标、更新起点、重新获取场景，并按原目标和约束完整复核。只执行通过复核的轨迹。
可用 `pregrasp_audit_retries:=0` 关闭，支持 0 到 3。固定对照实验默认关闭重规划，复用外部 MoveIt 时不改其参数。

起点、首路点衔接、终点、关节限位、场景读取或执行异常均停止。已夹持时不自动重试或释放。
即使采用精简记录，也可在 `events.jsonl` 中搜索 `audit_replan` 和 `SCENE_AUDIT_FAILED`，
查看被拒轨迹的采样位置、碰撞对或关节约束信息。轨迹段从 0 开始，0 表示实测起点到首路点。

日常实机试跑默认使用精简模式。下表列出两个模式的区别，后面的文件清单按完整模式说明。

| 记录模式 | 保存内容 | 用途 |
| --- | --- | --- |
| `record_mode:=compact` | 任务配置与哈希、一次相机内参、算法及倍率变更、抓放尝试、阶段起止与耗时、失败、空场、停止响应、控制器结果 | 分拣过程回看、人工核对、成功率和阶段耗时绘图 |
| `record_mode:=full` | 上述记录和逐帧检测、队列快照、关节反馈、轨迹、复核场景、机器人描述 | 目标跟踪、停止延迟、关节误差、轨迹复查和正式实验 |

精简模式下，记录器不订阅高频明细。检测、队列和执行前复核仍按原配置工作。省略的明细无法事后恢复。人工核对结果由「结果核对与绘图」窗口另存到同目录的 `attempt_reviews.csv`。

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

日常使用 `experiment.launch exp:=2`。如需在控制台单独展开分拣参数，可改用下方脚本。第一条 rosrun 仅离线展开参数，第二条启动实机分拣工作台和记录器，由操作者在面板发起动作。不要和原 roslaunch 入口同时启动。

```bash
source /home/zlab/aubo/ros_mobile_manipulation_lab/devel/setup.bash
rosrun aubo_thesis_experiments sorting_console.py E4-PILOT --dump-params
rosrun aubo_thesis_experiments sorting_console.py E4-PILOT
```

场景名可省略，默认 `fixed_cell`。也可将 `E4-PILOT` 换为本轮布局编号，例如 `E4-01-near`。可追加 `--full` 保存轨迹等明细。该入口沿用交互式 `E4_pilot` 配置，不会自动修改第五章任务单。运行目录位于 `~/aubo_experiments/sorting/<运行编号>/`，实验数据在其 `jsonl/` 目录。

各分拣记录入口都合并标准输出中整行匹配的 `Error in XmlRpcDispatch::work: error in poll (-1).`。按进程保留首条，持续发生时每 10 秒输出累计次数，退出时补记未报告的计数。控制台也会过滤本机 RRTConnect 的固定 `hello world` 测试行，保留警告、标准错误和原始 rosout 日志。直接用 `roslaunch` 时，原生节点的统计保存在本次 ROS 日志目录，默认可从 `~/.ros/log/latest/xmlrpc_poll.jsonl` 查看。可传 `filter_xmlrpc:=false` 查看原始输出。`sorting_console.py` 则在外层统一处理，将同名诊断文件写在实验运行目录。只有捕获到该错误时才会生成文件。诊断包含时间、PID、次数及可读取的进程名、文件描述符数和软上限。它不包含系统调用的 errno，无法仅据此判定网络故障。

即使在精简模式下，记录器收到控制器拒绝结果及匹配的目标时，也会将该条轨迹作为 `controller_rejected_trajectory` 写入 `events.jsonl`。用 `goal_id` 与 `controller_result.error_string` 对照，可定位越限的关节和时间。

若控制器返回错误或拒绝执行，记录器将最近收到的最多 5 条硬件诊断摘要保存在 `events.jsonl` 中对应的 `controller_result.recent_flow_diagnostics`。检查采样时间、反馈年龄、指令队列、TCP 往返时间和重传计数，结合 `algorithm_history.csv` 确认故障发生时的实际倍率。控制器成功时不写入这些摘要。如果没有收到诊断消息，该字段为空缺。确认触发原因时以首条 `AuboJTC` 或 `AuboHW` 错误及控制器结果为准。

`run_real_experiment.launch` 复用 `aubo_sorting` 实机场景及队列配置，启动实机驱动、感知、夹爪、RQt、RViz 和实验记录器。启动后由面板操作员发起「前往观察位」和「开始队列分拣」。速度和加速度倍率默认均为 0.50。命令行显式传入的倍率优先，包括旧任务单中的 0.10。

```bash
roslaunch aubo_thesis_experiments run_real_experiment.launch
```

各分拣记录入口都按启动时的本机时间生成 `sorting-年月日时分秒`，例如 `sorting-20261214085424`。一次启动对应一个运行编号，同一进程内多次点击分拣共用该编号。已有目录不会覆盖。

选择实验 2 用 `experiment.launch exp:=2`。`run_id:=2` 会将运行编号固定为 `2`。如果 `~/aubo_experiments/sorting/2/jsonl` 已存在，即使事件文件为空，记录器也会退出，roslaunch 随后关闭整组节点。日常重启时省略 `run_id` 和 `output_dir` 即可自动生成新目录。

结束实验时，关闭 RQt 分拣主面板或在启动终端按一次 Ctrl+C，等 roslaunch 输出 `done` 后再启动下一轮。分拣任务或记录器进程退出也会触发整组关闭。面板打开的核对窗口会一起退出。只关 RViz 或单个核对窗口不会结束实验。使用 `rqt:=false` 时请从启动终端退出。其他终端已启动并由本轮复用的节点和 ROS master 保持运行。

默认使用 `arm_backend:=ros_control`。切换到 [AUBO 轨迹控制器移植版](../aubo_official_controller/README.md) 时，在启动命令中传入 `arm_backend:=official`，使用 `sorting_console.py` 时传入 `--arm-backend official`。两种模式复用同一套 MoveIt 规划限值和 SDK 通信。移植版取消正在执行的轨迹时会锁停并退出整组实机节点。实验清单中的 `metadata.arm_backend` 标明所选后端，复用外部驱动时记为 `external`。

| launch 参数 | 默认行为 | 什么时候填写 |
| --- | --- | --- |
| `run_id` | 自动生成 | 任务单有指定的唯一编号时传入 |
| `arm_backend` | `ros_control` | 用 `official` 测试移植的 AUBO 轨迹执行。切换前先退出本轮 |
| `scene_id` | `fixed_cell` | 按布局分组时加 `scene_id:=E4-01-near` 等标签，同一布局重复试验可复用。标签不会改变实际障碍物或分拣参数 |
| `record_mode` | 日常 `E4_pilot` 试跑用 `compact`，带任务单或其他实验条件默认 `full` | 需要逐帧检测、队列、关节和轨迹明细时加 `record_mode:=full` |
| `optimize_transfers` | 默认跟随 `interactive`，交互式试跑开启 | 做原始 OMPL 对照时加 `optimize_transfers:=false` |
| `adaptive_jtc_queue` | 默认关闭 | 仅在本入口启动驱动时生效。控制柜缓存充足时减少主机待发点，缓存不足或状态不可靠时恢复原储备。改变此参数需重新启动驱动 |

启用后，使用本机 OMPL 且开启执行前复核时，预计用时至少 8 秒的预抓取和预放置动作会再规划一次。第二次从当前关节角求解同一个末端位姿。只有关节总行程不增加、扣除额外搜索时间仍可节省超过 0.25 秒，且通过原目标位姿、关节约束和场景碰撞复核时，才选用新轨迹。候选不合格时仍须复核原轨迹，原轨迹也不通过则停止该动作。NSG、外部规划服务和直线升降段沿用原流程。

精简和完整记录均在 `events.jsonl` 写入 `kind=transfer_choice`。按 `attempt_id` 和 `description` 查看每次比较。状态 `shorter` 表示采用新轨迹，`original` 表示保留原轨迹，`reason` 说明原因。用 `original_s - selected_s - elapsed_s` 估计本段扣除搜索开销后的节省秒数，保留原轨迹时会是负数。这里的轨迹时间来自规划结果，统计单次抓放实际耗时应使用 `kind=stage_end` 且 `stage=pick_place` 的 `elapsed_s`。

默认试跑条件 `E4_pilot` 启用界面选择，初始为 GC-YOLO 和 RRTConnect，加载 OMPL、NSG 及轨迹复核服务。点「选择算法」即可设置检测模型、规划管线及具体算法，再点「应用在线参数」。核对面板顶部实际值后再开始本轮。任务单、外部规划服务和 S1–S4 条件默认沿用各自的启动配置。S1、S3 默认使用 YOLO11n-OBB，S2、S4 默认使用 GC-YOLO。

记录目录默认是 `~/aubo_experiments/sorting/<运行编号>/jsonl`，每次启动使用新目录。`manifest.json` 记录启动配置和权重哈希，`algorithm_history.csv` 记录服务器首次回传以及检测模型、规划管线、算法或两项倍率的变更，时间为记录器收到消息的系统时间。外部规划服务需结合启动配置核对。复用已启动的组件时，可按需传入 `start_robot:=false`、`start_camera:=false` 或 `start_gripper:=false`。复用 MoveIt 时可选算法取决于该进程已加载的管线。

目前反馈误差按全部反馈采样合并统计，区别于论文按轨迹先统计再平均。默认话题与本仓库控制器一致，可用`~feedback_topic`覆盖；没有反馈就输出空值，不能填零。

### 分拣中出现反馈延迟或跟踪超差

实机入口的精简模式只在内存中统计关节反馈。`events.jsonl` 中每条 `controller_result.sampled_tracking` 包含反馈样本数、最大绝对位置误差（rad）、关节名、时间和当时的目标速度（rad/s）。它是采样峰值，控制器在两次采样之间也可能触发保护。记录器会从 `/rosout` 保存收到的首条驱动错误为 `hardware_fault`，附最近 5 条流控诊断。若节点退出过快，仍需查同一轮的 `rosout.log`。

| 观察结果 | 核对方法 |
| --- | --- |
| `feedback_timeout` | 查看 `feedback_source`、`feedback_age_max_ms`、`feedback_query_max_ms` 和 `tcp_retransmissions_window`。先在静止条件下排查反馈链路、网口两端协商状态、线缆和主机调度。仅凭一次超时不能认定网络断开 |
| `path_tolerance` 或动作结果 `-4` | 核对驱动报错轴、目标速度、实测位置、待发队列时间和控制柜缓冲点数。先检查实际工具质量、重心和控制柜配置，再检查延迟、机械阻力及负载变化 |

当前实机默认路径容差为 0.15 rad，反馈超时为 200 ms。记录器在观测到误差达到 0.12 rad 或反馈年龄达到超时值的 75% 时提示，预警不改变运动指令，也不保证先于保护触发。遇到预警应按工位规程暂停排查。锁停后不得自动续跑。确认设备及所持工件状态、排除故障并由操作员复位后，先低速验证单个动作。验证队列策略时固定速度、负载和路径，观察误差、反馈延迟和供点中断，避免同时改变速度倍率。切换队列策略无法修复反馈超时。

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

可将配对目录复制回分析机，用本包的 `src` 加入 `PYTHONPATH`，直接运行绘图脚本。绘图使用 Python 和 Matplotlib，末端位置计算还使用 NumPy。只有一路执行成功时，只传对应的运行编号。脚本输出六轴曲线、`source_data.csv` 和各关节 RMSE 与峰值误差 `tracking_metrics.csv`。`trajectory_metrics.csv` 记录执行时长、关节路点欧氏长度和控制器指令样条的 RMS jerk。用 `--plot joint_error` 输出六轴关节位置误差图，用 `--plot tcp_error` 输出末端位置误差图和逐时刻误差 `tcp_position_error.csv`。RMS jerk 对六轴和运动时间求均方根，排除起步过渡。图保存为 PDF 和 600 dpi PNG，环境支持时也导出 600 dpi TIFF。虚线为期望角，实线为实测角。脚本检查首末反馈距指令起终点在 0.25 s 内，途中采样间隔超过 0.25 s 时断开连线。

## E5 实机误差与表 8 复算

[离线复算说明](REPLAY_AUDIT.md)包含[60 次配对清单](config/e5_schedule.csv)、单条控制器日志恢复、批量误差统计、失败与缺失记录核对、六轴误差曲线及逐次 RMSE 分布图。入口 scripts/replay_audit.py 不发起机器人动作。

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
