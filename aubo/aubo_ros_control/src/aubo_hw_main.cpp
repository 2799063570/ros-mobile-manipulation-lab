/**
 * @file aubo_hw_main.cpp
 * @brief AUBO ros_control 硬件接口节点入口（优化版）
 *
 * 启动流程：
 *  1. 初始化 ROS 节点
 *  2. 构造并初始化 AuboHardwareInterface
 *     - init() 内部完成：连接重试、启动、TCP2CANBUS 进入、喂点线程启动
 *  3. 构造 controller_manager
 *  4. AsyncSpinner 处理回调
 *  5. 主循环：read() → cm.update() → write()
 *     注意：状态读取由内部 timerCallback (50 Hz) 负责，
 *           主循环主要驱动 controller_manager 更新和命令写入队列
 *
 * 用法：
 *  roslaunch aubo_ros_control aubo_control.launch \
 *    server_host:=192.168.1.2 \
 *    control_frequency:=200.0
 *
 *  teach_pendant 模式：
 *  roslaunch aubo_ros_control teach_pendant.launch \
 *    server_host:=192.168.1.2
 */

#include <ros/ros.h>
#include <ros/package.h>
#include <controller_manager/controller_manager.h>

#include <unistd.h>
#include <cmath>
#include <clocale>

#include "aubo_ros_control/aubo_hardware_interface.h"
#include "aubo_ros_control/fixed_step_clock.h"

int main(int argc, char** argv)
{
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "aubo_hw_node");
    ros::NodeHandle nh;
    ros::NodeHandle nh_priv("~");

    ROS_INFO("[aubo_hw_node] 节点启动...");

    // ------------------------------------------------------------------
    // 控制频率（主循环驱动 controller_manager）
    // 轨迹固定按 5 ms 采样。实际生产还受软件队列容量约束，
    // 避免主机与控制柜时基微小偏差不断累积成等待时间。
    // ------------------------------------------------------------------
    double control_freq = aubo_ros_control::DEFAULT_CONTROL_FREQUENCY_HZ;
    nh_priv.param<double>("control_frequency", control_freq,
                          aubo_ros_control::DEFAULT_CONTROL_FREQUENCY_HZ);
    if (!std::isfinite(control_freq) ||
        std::fabs(control_freq - aubo_ros_control::DEFAULT_CONTROL_FREQUENCY_HZ) > 1e-6)
    {
        ROS_FATAL("[aubo_hw_node] TCP2CANBUS 固定 5 ms/点，control_frequency 必须为 200 Hz");
        return -1;
    }

    bool enable_motion_control = true;
    nh_priv.param<bool>("enable_motion_control", enable_motion_control, true);
    ROS_INFO("[aubo_hw_node] 上层运动控制: %s",
             enable_motion_control ? "开启" : "关闭（示教器模式）");

    const std::string sdk_package_path = ros::package::getPath("aubo_sdk");
    if (!sdk_package_path.empty())
    {
        if (::chdir(sdk_package_path.c_str()) != 0)
        {
            ROS_WARN("[aubo_hw_node] 切换到 aubo_sdk 目录失败，将继续使用当前工作目录。");
        }
    }
    else
    {
        ROS_WARN("[aubo_hw_node] 未找到 aubo_sdk 包路径，无法切换工作目录。");
    }

    ROS_INFO("[aubo_hw_node] 控制频率: %.1f Hz (%.2f ms)",
             control_freq, 1000.0 / control_freq);

    // ------------------------------------------------------------------
    // 硬件接口初始化
    // ------------------------------------------------------------------
    aubo_ros_control::AuboHardwareInterface aubo_hw(nh_priv);

    if (!aubo_hw.init())
    {
        ROS_FATAL("[aubo_hw_node] 硬件接口初始化失败！");
        return -1;
    }

    // ------------------------------------------------------------------
    // controller_manager
    // ------------------------------------------------------------------
    controller_manager::ControllerManager cm(&aubo_hw, nh);
    aubo_hw.setupHybridControl(nh);

    // ------------------------------------------------------------------
    // AsyncSpinner 处理 controller_manager 的服务回调
    // ------------------------------------------------------------------
    ros::AsyncSpinner spinner(2);
    spinner.start();

    // ------------------------------------------------------------------
    // 主控制循环
    // read()   — 实际状态已由 timerCallback 50Hz 填充到缓冲区
    // update() — 运行控制器算法，写命令到 joint_position_cmd_
    // write()  — 将每个 5 ms 命令（包括保持点）推入 ros_motion_queue_
    // 队列满时先暂停生成，轨迹相位不前进；不丢点也不重复补偿等待的墙钟时间。
    // ------------------------------------------------------------------
    using SampleClock = aubo_ros_control::FixedStepClock;
    auto last_wakeup = SampleClock::Clock::now();
    SampleClock sample_clock(last_wakeup);
    ros::Time sample_time = ros::Time::now();
    const ros::Duration sample_period(0.005);
    // Do not replay an arbitrarily old backlog after a process/OS stall.
    int mac_target_scalars = aubo_ros_control::DEFAULT_MAC_BUF_SIZE;
    nh_priv.param<int>("mac_buffer_target", mac_target_scalars, mac_target_scalars);
    const std::size_t max_catchup_samples = mac_target_scalars / aubo_ros_control::NUM_JOINTS;

    ROS_INFO("[aubo_hw_node] 进入主控制循环 (%.0f Hz)...", control_freq);

    while (ros::ok() && aubo_hw.isConnected())
    {
        std::this_thread::sleep_until(sample_clock.deadline());
        const auto woke = SampleClock::Clock::now();
        const auto due = sample_clock.pending(woke);
        const ros::Duration wall_period(std::chrono::duration<double>(woke - last_wakeup).count());
        last_wakeup = woke;
        if (due > max_catchup_samples)
        {
            ROS_ERROR("[aubo_hw_node] 控制循环落后 %zu 个 5 ms 采样，超过恢复上限；停止并要求重启", due);
            break;
        }
        for (std::size_t tick = 0; tick < due && ros::ok() && aubo_hw.isConnected(); ++tick)
        {
            aubo_hw.updateHybridControl();
            if (!aubo_hw.canGenerateJtcSample())
            {
                sample_clock.defer(SampleClock::Clock::now());
                break;
            }
            sample_time += sample_period;
            // JTC uptime advances one 5 ms sample only when we have capacity.
            // ROS stamps remain wall time for feedback and new goal headers.
            const auto wall_time = ros::Time::now();
            aubo_hw.read(wall_time, sample_period);
            cm.update(wall_time, sample_period);
            // write uses period only to report actual host scheduling stalls.
            aubo_hw.write(sample_time, tick == 0 ? wall_period : sample_period);
            sample_clock.advance();
        }
    }

    aubo_hw.updateHybridControl();
    if (ros::ok() && !aubo_hw.isConnected())
        // requestExecutionStop() clears the same flag as an SDK disconnect.
        ROS_ERROR("[aubo_hw_node] 控制已停止，退出控制循环。请查看上方 AuboJTC 或 AuboHW 的首条故障日志。");

    ROS_INFO("[aubo_hw_node] 节点停止，执行安全关闭...");
    aubo_hw.shutdown();

    return 0;
}
