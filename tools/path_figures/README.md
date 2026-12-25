# AUBO-i5 末端规划路径论文图

本工具离线读取规划记录，使用 NumPy 正运动学、STL 网格和正交投影出图。无需启动 ROS、Gazebo、RViz 或连接机器人，不调用规划、控制和执行接口。

## 中文绘图界面

双击“启动绘图界面.bat”，默认打开 56046 示例。也可以将 JSON 文件或 E5 配对目录拖到该入口或窗口。桌面版在原有依赖之外使用 PyQt5。已配置本机 Anaconda 环境。在新电脑上可用 `python -m pip install -r requirements-gui.txt` 安装后运行 `python path_gui.py`。

1. 点击“打开 JSON”选择规划结果，或用“E5 目录”选择包含 pair.json 的实验文件夹。文件名两侧的按钮可以切换同目录的 JSON 文件。仅读取离线数据，不会发送机械臂控制指令。
2. 左侧选择算法、姿态显示和图中文字语言。多姿态模式可调整中间姿态的数量和深浅。切换到三帧分图会自动选择单算法。只有一种算法成功时，界面只开放该算法。
3. 拖动预览图调整方位角和仰角，松开后稍等即可看到新图。也可输入角度、选择预设视角或切换局部和全景。点击“默认”恢复初始视角。预览为 180 dpi。
4. 勾选格式、选择分辨率，点击“导出论文图片”。每次写入独立的时间戳子目录，附带路点 CSV 和参数 JSON。点击右下角“打开输出目录”查看最近一次导出。PDF 和 SVG 的文字、路径为矢量，三维场景采用指定分辨率的嵌入图。

## 在一幅图里叠加多个机械臂姿态

双击“多姿态绘图.bat”即可生成含 2 个和 3 个中间姿态的两版局部图，也可以把配对目录或算例 JSON 拖到这个入口。原有“一键绘图.bat”继续用于绘制单一起始姿态。

```shell
python plot_paths.py --lang zh --focus --intermediate 2
python plot_paths.py --lang zh --focus --intermediate 3
```

--intermediate 指定中间姿态的数量。正整数 N 表示每个算法显示起始姿态、N 个中间姿态和目标姿态。省略或设为 0 时仅显示起始姿态。该选项与分帧模式 --mode sequence 分开使用。去掉 --focus 可展示全景。

每种算法按各自末端三维折线的累计弧长等分，依次取最接近分点且互不重复的原始路点，保留对应的六轴构型。弧长比例不代表执行时间。输出 JSON 的 pose_indices_zero_based 记录路点编号，从 0 开始，与 CSV 对应。底座仅绘制一次，各姿态按图层叠加，重叠处的前后关系仅用于展示。

建议图注为“相同场景下两种规划算法的末端路径与机械臂关键构型。青绿色、蓝灰色和紫红色机械臂分别表示起始、中间和目标构型。圆点、菱形和方块分别标示相应的末端位置。中间构型按各自路径的末端累计弧长选取。”

## 快速使用

Windows 下双击“一键绘图.bat”生成示例的中文局部图和全景图。把新的算例 JSON 或 E5 配对目录拖到该文件上，即可处理新数据。输出在本目录的 figures 文件夹，同编号、模式及语言的图会更新。切换角度时可用 --output 保存到其他目录。

在本目录打开终端也可运行下列命令。缺少依赖时先执行 `python -m pip install -r requirements.txt`。本机验证使用 Python 3.12、NumPy 1.26、SciPy 1.13、Matplotlib 3.8 和 Numba 0.59。中文需要微软雅黑、黑体、Noto Sans CJK SC 或宋体。

```shell
python plot_paths.py --lang zh --focus
python plot_paths.py --lang zh
python plot_paths.py --method nsg --mode sequence --focus --lang zh
python plot_paths.py --method rrt_connect --focus --lang zh
python plot_paths.py --focus
python plot_paths.py --azim 62 --elev 43 --dpi 180 --formats png --output preview
python plot_paths.py --help
python -m unittest -v
```

- --method 可选 nsg 或 rrt_connect。默认显示文件内的算法。单算法模式输出 89 mm 宽的图，双图或三帧图宽 170 mm。
- --focus 从投影平面截取包含完整路径和所展示机械臂的局部区域，外围障碍物可能被裁切。省略它可查看完整场景。方位角 --azim 和仰角 --elev 的单位均为度，默认为 38 和 60。每幅组合图共享投影、视野及比例尺。
- --mode sequence 与 --method 一起使用。中间帧取末端折线累计长度最接近总长度一半的原始路点。标题数字从 1 开始计数，分母是总路点数，不能解读为运动时间。只提供两个路点时请用默认模式。
- --lang zh 为中文，默认英文。--formats png pdf svg tiff 可以按需组合，默认前三项。PNG 默认 600 dpi。PDF、SVG 中路径和文字是矢量对象，机械臂和场景为嵌入的光栅图。另存的 CSV 含从 0 开始的路点编号、末端位置（米）与六轴关节角（弧度）。同名 JSON 记录视角、范围和帧编号。
- 工程版直接读取 aubo_description 下的 meshes。独立版使用本目录的 meshes 副本。也可以用 --meshes 指向包含 aubo_i5 和 jiazhua 的网格目录。

## 输入和数据边界

1. 规划工程的 gazebo-case-v1 JSON。支持单算法文件或同时含 path、comparison_path 的配对文件。路径为 N×6 弧度数组。按 joint_order 检查六轴顺序，并核对成功状态、路点数和共同起终点。障碍物按 [类型, x, y, z, a, b, c] 读取，全零行是填充。类型 0 表示三边长为 a、b、c 的长方体，1 表示半径为 a 的球体，2 表示高度为 a、半径为 b 的竖直圆柱。单位为米。
2. WheelTec 的 aubo_thesis_experiments 配对实验目录。运行 `python plot_paths.py "配对实验目录" --lang zh --focus`。目录中应有 pair.json、planning_status.json、obstacles.json 和 nsg、rrt_connect 子目录内的 planned_waypoints.csv。只画一种算法可指定 --method。obstacles.json 保存规划器使用的轴对齐包围盒，故图中显示包围盒。要求使用 base_link 或工程中与其重合的 world 坐标系。更换基座变换、机械臂或夹爪后需要同步修改正运动学和坐标变换。

示例来自规划工程 regenerated_paths_gazebo_full 的 Hard 组第 1 个配对算例 56046，省去了无关的本机路径字段。RRT-Connect 有 464 个路点，NSG-RRT-Connect 有 441 个。两者均为保存的规划结果。截图中的障碍物布局与该算例高度吻合，但局部曲线有差别，无法认定为同一次执行。

末端取 gripper_link 的原点，沿腕部局部 z 轴偏移 0.12 m。逐点计算后按记录顺序连接，无样条拟合、滤波或路径简化。模型显示固定开度的夹爪。为便于阅读，路径画在最上层，机械臂前方的障碍物作半透明处理。二维投影中的交叠不能作为碰撞或安全间距的判据。单个算例图不能证明算法总体性能。

## 单一起始姿态图的建议图注

相同起终构型及障碍物场景下两种算法的机械臂末端规划路径。（a）RRT-Connect；（b）NSG-RRT-Connect。两图采用相同的正交投影视角和比例尺，机械臂均处于起始构型。圆点和方块分别表示末端起点与终点。

局部图可在图注末尾加上“图中仅展示路径附近的局部工作空间”。
