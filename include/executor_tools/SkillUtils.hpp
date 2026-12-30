#pragma once

#include <algorithm>
#include <chrono>
#include <memory>
#include <thread>

#include "executor_interfaces/action/execute_task.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace executor_tools {

using ExecuteTask = executor_interfaces::action::ExecuteTask;
using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteTask>;

inline bool isGoalCancelled(const std::shared_ptr<GoalHandle> &gh) {
  return !rclcpp::ok() || !gh || !gh->is_active() || gh->is_canceling();
}

inline bool isGoalRunning(const std::shared_ptr<GoalHandle> &gh) {
  return !isGoalCancelled(gh);
}

inline bool sleepInterruptible(
    std::chrono::milliseconds total,
    const std::shared_ptr<GoalHandle> &gh,
    std::chrono::milliseconds step = std::chrono::milliseconds(50)) {
  if (isGoalCancelled(gh)) {
    return false;
  }
  if (total <= std::chrono::milliseconds::zero()) {
    return true;
  }

  const auto deadline = std::chrono::steady_clock::now() + total;
  while (true) {
    if (isGoalCancelled(gh)) {
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return true;
    }
    const auto remaining =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    const auto slice = std::min(step, remaining);
    if (slice > std::chrono::milliseconds::zero()) {
      std::this_thread::sleep_for(slice);
    } else {
      break;
    }
  }
  return !isGoalCancelled(gh);
}

}  // namespace executor_tools
