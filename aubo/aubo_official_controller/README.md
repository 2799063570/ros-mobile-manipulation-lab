# AUBO i5 轨迹控制器移植版

本包从本机 `arm_ws/src/aubo_robot/aubo_controller` 1.3.3 移植了 `src/joint_trajectory_action.cpp` 的目标处理方式和 `script/aubo_controller/aubo_robot_simulator` 的五次插值算法。原始许可见 [LICENSE](LICENSE)。这是本仓库维护的适配版本。原目录没有可独立启动的实机驱动，本包直接链接 `aubo_ros_control` 的硬件接口库，使用本仓库的 `aubo_sdk`。编译和启动均无需加载 `arm_ws`。

## 选择后端

在工作空间根目录编译一次。切换前先退出上一轮，等待 roslaunch 完成关闭。下面两条检查命令只解析配置。

```bash
catkin_make --pkg aubo_official_controller -j3
source devel/setup.bash
roslaunch --nodes aubo_thesis_experiments experiment.launch exp:=2 arm_backend:=ros_control
roslaunch --nodes aubo_thesis_experiments experiment.launch exp:=2 arm_backend:=official
```

实机分拣时只启动一组。分拣和观察位运动由操作者从面板发起。

```bash
roslaunch aubo_thesis_experiments experiment.launch exp:=2 arm_backend:=official
```

`arm_backend` 也适用于 `run_real_experiment.launch`、`sorting_real.launch`、`aubo_real_bringup.launch` 和 `aubo_control.launch`。已有驱动时，`start_robot:=false` 只复用当前工位。旧版 `run_experiment.launch` 本身不启动机械臂，需在启动工位时选后端。

| 选项 | 运行进程 | 适用范围 |
| --- | --- | --- |
| `ros_control`（默认） | `aubo_ros_control/aubo_hw_node` 和 controller spawner | 原有 GuardedJointTrajectoryController，支持原有示教器及混合控制入口 |
| `official` | `aubo_official_controller/aubo_joint_trajectory_action` | 实机 i5 MoveIt 轨迹。一个进程负责 action、插值和硬件读写，不启动 controller_manager |

两条路径保留 ROS 节点名 `/aubo_i5/aubo_hw_node`、动作 `/aubo_i5/aubo_i5_controller/follow_joint_trajectory`、关节状态 `/aubo_i5/joint_states` 和原硬件诊断。可用 `rosparam get /aubo_i5/aubo_hw_node/arm_backend` 核对选择。只有原后端提供 JTC 的 `state` 话题及控制器管理服务。

## 适配范围

- 轨迹需包含六个关节的位置、速度、加速度和递增时间戳，起止速度为零。支持关节重排和首点延迟。初始点与反馈、保持命令的偏差均不得超过 0.01 rad。零时刻首点从当前保持命令衔接。控制器拒绝并发目标、过期目标和自定义 action 容差。
- 保留 MoveIt 的时间参数。在统一的 5 ms 时间轴上插值，不做二次速度缩放。提交前检查采样点的范围、速度和加速度，检查超时（20 ms）时拒绝目标。沿用本仓库硬件接口的进程锁、反馈超时保护、供点和停机逻辑。终点位置误差上限取官方默认值 0.002 rad 和本地目标容差中的较小值，同时检查实测速度。
- 分拣任务的笛卡尔下探、抬升和撤离在发送前检查五次插值段内的速度和加速度峰值。必要时等比例延长时间，保持关节位置和曲线形状，首点预留至少 0.2 秒衔接上一段保持命令。控制器仍独立校验实际采样点。越限日志包含关节、轨迹时间、测量项、数值和上限，校验超时单独报告。
- **取消执行中的目标、收到执行停止事件或出现跟踪故障时，移植版会锁定供点并退出实机节点，整组 launch 随之退出。** 恢复前须核对现场和夹持状态，重新启动。需要频繁暂停、继续或切换到伺服模式时选用原后端。
- 两个后端使用同一套 MoveIt 关节限值。对照时固定模型、规划器、起点与速度倍率，可通过 `manifest.json` 的 `metadata.arm_backend` 分组。比较 `events.jsonl` 的 `transfer_choice.selected_s` 和对应 `execution` 阶段耗时，区分轨迹本身耗时与额外执行延迟。

## 离线测试

在启用 `CATKIN_ENABLE_TESTING` 的构建目录编译 `official_action_test` 后运行 `rostest aubo_official_controller action.test`。测试用模拟关节反馈覆盖插值、目标拒绝、取消、跟踪超差和终点超时，不启动硬件驱动。离线回放只能确认计算和接口行为，实际执行速度、误差与停机响应仍需实机验证。
