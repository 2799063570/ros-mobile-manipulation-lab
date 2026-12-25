# E5 实机回放与表 8 复算

replay_audit.py 是离线程序。它不连接 ROS、不下发目标、不修改源记录。输入是本包 paired_joint_experiment.py 保存的 E5 文件。默认清单只有计划编号，没有实测数据。旧论文的汇总值、截图、规划轨迹或仿真不能恢复实机编码器读数。

## 1　已有记录先做恢复

在包根目录运行，或在已编译并加载的工作空间用 rosrun aubo_thesis_experiments replay_audit.py 代替下列 python3 scripts/replay_audit.py。Python 3.8 及以上可复算表格，出图另需 Matplotlib。Windows PowerShell 下先设定 $env:PYTHONPATH="src"，下列路径按实际目录替换。

~~~bash
export PYTHONPATH="$PWD/src:$PYTHONPATH"
python3 scripts/replay_audit.py recover "$HOME/e5/hard03/nsg/executions/r01" \
  --output "$HOME/e5_recovered_hard03_nsg_r01"
~~~

单次恢复读运行目录的 controller.jsonl 和该方法目录的 timing.json。它按动作 ID 筛选反馈，核对实际下发轨迹，按源时间戳排序并将关节重排为统一顺序。输出 feedback.csv 和 recovery.json，含源文件 SHA256、反馈样本数、控制器结果和采样间隔。无需原执行状态，不能据此补写成功。若控制器未记录期望位置与实际位置，或时间基准无效，需回查原始记录。

## 2　新试验的编号与采集

可直接复制 config/e5_schedule.csv 作为试验清单，或用以下命令生成新文件。所有输出必须使用新路径。

~~~bash
python3 scripts/replay_audit.py schedule --easy 5 --hard 5 --repeats 3 --seed 42 \
  --output "$HOME/e5_schedule.csv"
~~~

十个场景各规划一对路径，每个方法重复三次，合计 60 行。场景顺序由种子打乱，配对内两种执行顺序交替。先根据独立于运行结果的标准选定场景、难度和任务，保存原始清单。编号本身不能证明难度。旧记录可另建相同表头的清单，pair_id 与 run_id 必须对应实际目录名。同一个 pair_id 与 repeat 应各有一行 nsg、rrt_connect。缺失或失败的试次仍保留，重试另编号。

沿用 README 中 E5 的现场复核、手动复位、规划和单次执行流程。每个 pair_id 只保存一对固定的时间化轨迹，各次重复使用该对轨迹。规划输出目录名取 pair_id，执行时 --run-id 取该行的 run_id。执行顺序按清单，由现场操作员逐次确认。程序不会自动复位、执行或重试。首行对应的一个示例目录如下。

~~~text
e5/
  hard03/
    pair.json
    nsg/
      timing.json
      executions/r01/
        controller.jsonl
        execution_status.json
        feedback.csv
    rrt_connect/
      timing.json
      executions/r01/...
~~~

采集前核对实际关节反馈是否来自实机编码器、控制器是否发布同一动作的期望值和实测值、两个时间字段是否递增。记录机型、反馈话题、负载、速度和加速度缩放、时间参数化设置、实际日期与执行顺序。保留状态日志、原始反馈与必要的录像。use_sim_time=false 本身不证明实机来源。E5 使用本包既有的 MoveIt 时间参数化流程，补测时应按实际设置写论文，不能默认沿用旧文中的五次多项式描述。

## 3　批量复算

~~~bash
python3 scripts/replay_audit.py analyze "$HOME/e5" --schedule "$HOME/e5_schedule.csv" \
  --output "$HOME/e5_report_01"
~~~

- 默认读原始日志重建反馈，保留于报告的 recovered 子目录。若原反馈 CSV 也存在，逐行核对。缺原日志时，只有主动使用 --allow-csv 才允许使用完整 E5 格式的反馈和执行状态，来源显示 csv_only。损坏或冲突的原始日志不能用 CSV 静默覆盖。
- 批量统计要求配对元数据、执行状态、MoveIt 和控制器匹配结果。仅采纳成功且覆盖完整的试次。默认首末容许缺口及途中最大间隔为 0.25 s，可在试验前根据反馈频率通过 --max-gap 收紧。不会放宽原 E5 的首末覆盖标志。剔除同一目标 ID 且首帧源时间戳相同的重复记录。无插值、无平滑、无事后平移对齐。
- --no-plots 可仅输出数值。退出码 0 表示至少有一条可用记录，1 表示已输出审计表但无可用记录，2 表示命令或输入错误。成功生成报告不代表试验全部完成。
- 检查 audit.json 的各组试次数与清单外目录。trials.csv 记录每一行的结果、原因、控制器代码、数据来源、文件哈希、覆盖范围、是否入表和是否配对。missing 为目录缺失，incomplete 为缺执行状态，invalid 为无法读取状态，failed 表示执行程序返回失败（可能在下发前），success 仍需检查 usable。按原日志区分启动前拒绝、实际执行失败和仅记录异常。不要把缺测当作运动失败，也不要为历史四次失败推测原因。
- per_run.csv 为每次每轴结果。table8.csv 的 all_usable 包括各方法可用试次，paired 取同一场景同一重复两种方法都可用的交集。建议正文对比使用 paired，并报告计划数、实际下发数、失败数、有效数和配对数。pairs 是不同场景配对目录数，runs 是该方法的有效运行数。
- joint_errors.pdf / .png 为清单中第一对有效记录的六轴误差，example_errors.csv 保留对应的指令、反馈和误差，audit.json 给出试次 ID。无有效配对时不会绘制该图。run_rmse.pdf / .png 展示全部可用试次的逐次 RMSE 分布，每点代表一次运行。

## 4　论文的统计口径

每条反馈用同一时间点的 actual − desired 得到带符号误差 e，单位 rad。每轴分别计算 RMSE = √(Σe²/N)、MAE = Σ|e|/N、绝对误差第 95 百分位（由小到大第 ceil(0.95N) 项）和 max |e|。N 为有效采样数。所有原始有效反馈均计入，含控制器完成前可能出现的末端保持段。

table8.csv 中 rmse_rad 合并该组全部样本，长轨迹权重较高。all_joints 合并六轴所有标量样本。run_rmse_mean_rad 是各次 RMSE 的等权平均，run_rmse_sd_rad 是逐次样本标准差，单次留空。建议分别注明这两种口径，不能混写。重复执行同一路径不等同于新增独立场景。

peak_over_rmse 直接由未舍入的统计量相除，零误差时留空。sqrt2_compatible_4dp 检查保留四位小数后是否与 √2 比例相容，显示为零的 RMSE 留空。该列只用于定位需核对的试次，不参与筛选，不能用来推断误差成因。补测和历史记录应分开出报告。
