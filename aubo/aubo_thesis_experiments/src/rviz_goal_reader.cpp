#include <aubo_thesis_experiments/ReadRvizGoal.h>
#include <moveit/motion_planning_rviz_plugin/motion_planning_display.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz/display.h>
#include <rviz/display_context.h>
#include <rviz/display_group.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace aubo_thesis_experiments
{
namespace
{
using moveit_rviz_plugin::MotionPlanningDisplay;

void collectMotionDisplays(rviz::DisplayGroup* root, std::vector<MotionPlanningDisplay*>& displays)
{
  for (int index = 0; index < root->numDisplays(); ++index)
  {
    auto* display = root->getDisplayAt(index);
    if (!display->isEnabled())
      continue;
    if (auto* motion = dynamic_cast<MotionPlanningDisplay*>(display))
      displays.push_back(motion);
    else if (auto* group = dynamic_cast<rviz::DisplayGroup*>(display))
      collectMotionDisplays(group, displays);
  }
}
}  // namespace

class RvizGoalReader : public rviz::Display
{
protected:
  void onEnable() override
  {
    // RViz services on this queue run in the GUI thread, alongside display updates.
    service_ = update_nh_.advertiseService("/thesis_experiment/read_rviz_goal", &RvizGoalReader::read, this);
  }

  void onDisable() override
  {
    service_.shutdown();
  }

private:
  bool read(ReadRvizGoal::Request&, ReadRvizGoal::Response& response)
  {
    try
    {
      std::vector<MotionPlanningDisplay*> displays;
      collectMotionDisplays(context_->getRootDisplayGroup(), displays);
      if (displays.size() != 1)
        throw std::runtime_error("请在该 RViz 窗口启用一个 MotionPlanning 显示");
      auto* motion = displays.front();
      if (motion->getCurrentPlanningGroup() != "aubo_i5")
        throw std::runtime_error("请把 RViz 的 Planning Group 设为 aubo_i5");
      if (!motion->subProp("Planning Request")->subProp("Query Goal State")->getValue().toBool())
        throw std::runtime_error("请开启 MotionPlanning → Planning Request → Query Goal State");
      const auto& handler = motion->getQueryGoalStateHandler();
      const auto& interaction = motion->getRobotInteraction();
      if (!handler || !interaction)
        throw std::runtime_error("等待 RViz 加载机械臂模型");
      for (const auto& eef : interaction->getActiveEndEffectors())
        if (handler->inError(eef))
          throw std::runtime_error("当前拖动目标的逆运动学无解，请移动目标手柄后重试");
      const auto state = handler->getState();
      if (!state)
        throw std::runtime_error("RViz 还没有可读取的目标姿态");
      const auto* arm = state->getJointModelGroup("aubo_i5");
      if (!arm || arm->getVariableCount() != 6 || !state->satisfiesBounds(arm))
        throw std::runtime_error("RViz 目标不满足六轴关节限位");
      response.goal.name = arm->getVariableNames();
      state->copyJointGroupPositions(arm, response.goal.position);
      for (double angle : response.goal.position)
        if (!std::isfinite(angle))
          throw std::runtime_error("RViz 目标包含无效关节角度");
      response.goal.header.stamp = ros::Time::now();
      response.success = true;
    }
    catch (const std::exception& error)
    {
      response.success = false;
      response.message = error.what();
    }
    return true;
  }

  ros::ServiceServer service_;
};
}  // namespace aubo_thesis_experiments

PLUGINLIB_EXPORT_CLASS(aubo_thesis_experiments::RvizGoalReader, rviz::Display)
