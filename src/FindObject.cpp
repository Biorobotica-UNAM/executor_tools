#include "executor_tools/FindObject.hpp"
#include "executor_tools/Result.hpp"
#include "executor_tools/SkillUtils.hpp"

#include <algorithm>
#include <chrono>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>

using namespace std::chrono_literals;

namespace {
std::string owlPromptFromObjectName(std::string name) {
  std::replace(name.begin(), name.end(), '_', ' ');
  return name;
}
}  // namespace

// ─────────────────────────────────────────────────────────────
//  Constructor
// ─────────────────────────────────────────────────────────────

FindObject::FindObject(const rclcpp::Node::SharedPtr &node,
                       const std::shared_ptr<Hardware> &hardware,
                       const std::shared_ptr<Vision> &vision,
                       const std::shared_ptr<Knowledge> &knowledge)
    : node_(node), hardware_(hardware), vision_(vision), knowledge_(knowledge) {
}

// ─────────────────────────────────────────────────────────────
//  run
// ─────────────────────────────────────────────────────────────

Result FindObject::run(const std::string &argument,
                       const std::shared_ptr<GoalHandle> &gh) {
  if (executor_tools::isGoalCancelled(gh))
    return {false, "FAILED", "goal_inactive", ErrorCode::CANCELLED};

  publishFeedback(gh, FindObjectState::READY, argument);

  std::string query_name;
  std::string object_index;

  if (!parseArgument(argument, query_name, object_index)) {
    publishFeedback(gh, FindObjectState::FAILED, "invalid_argument");
    return {false, "FAILED", "invalid_argument", ErrorCode::INVALID_ARGUMENT};
  }

  for (const auto &[pan, tilt] : scan_poses_) {
    if (executor_tools::isGoalCancelled(gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    publishFeedback(gh, FindObjectState::MOVING_HEAD);
    hardware_->MoveHead({pan, tilt});
    if (!executor_tools::sleepInterruptible(7000ms, gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    publishFeedback(gh, FindObjectState::STABILIZING);
    if (!executor_tools::sleepInterruptible(500ms, gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    publishFeedback(gh, FindObjectState::DETECTING);

    // ── EMPTY CHAIR ────────────────────────────────────

    if (query_name == "seat") {
      geometry_msgs::msg::PointStamped seat_point;

      if (detectEmptyChair(seat_point)) {
        publishFeedback(gh, FindObjectState::LOOKING_AT_TARGET);

        for (int i = 0; i < 5; ++i) {
          if (executor_tools::isGoalCancelled(gh))
            return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
          hardware_->LookAt(seat_point);
          std::this_thread::sleep_for(20ms);
        }

        if (!executor_tools::sleepInterruptible(5000ms, gh))
          return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

        publishFeedback(gh, FindObjectState::SUCCESS, "empty_chair");
        return {true, "SUCCESS", "empty_chair_found", ErrorCode::NONE};
      }
    }

    // ── OWL OBJECTS ────────────────────────────────────

    else {
      geometry_msgs::msg::PoseStamped object_pose, object_nav;
      std::string detected_name;
      const std::string owl_query = owlPromptFromObjectName(query_name);

      if (vision_->GetOwlPose(owl_query, object_pose, object_nav,
                              detected_name)) {
        RCLCPP_INFO(
            node_->get_logger(),
            "[FindObject] Detected '%s' (query='%s') at scan pose (pan=%.2f, tilt=%.2f): "
            "manip=[%.3f, %.3f, %.3f] nav=[%.3f, %.3f]",
            detected_name.c_str(), owl_query.c_str(), pan, tilt,
            object_pose.pose.position.x, object_pose.pose.position.y,
            object_pose.pose.position.z, object_nav.pose.position.x,
            object_nav.pose.position.y);

        // Save the pose obtained at the calibrated MoveHead(pan, tilt) scan
        // pose where TF matches the physical head joints. Do not overwrite it
        // after LookAt, because LookAt moves the head via goal_pose without
        // updating the TF pan/tilt used by BboxToPose.
        publishFeedback(gh, FindObjectState::UPDATING, detected_name);
        updateObjectState(query_name, object_index, detected_name,
                          object_pose, object_nav);

        publishFeedback(gh, FindObjectState::SUCCESS, detected_name);
        return {true, "SUCCESS", detected_name + "_found", ErrorCode::NONE};
      }
    }
  }

  publishFeedback(gh, FindObjectState::FAILED, query_name);
  return {false, "FAILED", query_name + "_not_found", ErrorCode::NOT_FOUND};
}

// ─────────────────────────────────────────────────────────────
//  detectEmptyChair
// ─────────────────────────────────────────────────────────────

bool FindObject::detectEmptyChair(geometry_msgs::msg::PointStamped &point) {
  auto result = vision_->FindSeat();

  if (!result.first)
    return false;

  point = result.second;
  return true;
}

// ─────────────────────────────────────────────────────────────
//  refreshCenteredObjectPose
// ─────────────────────────────────────────────────────────────

bool FindObject::refreshCenteredObjectPose(
    const std::string &query_name, geometry_msgs::msg::PoseStamped &out_pose,
    geometry_msgs::msg::PoseStamped &out_nav, std::string &out_detected_name,
    const std::shared_ptr<GoalHandle> &gh) {
  for (int attempt = 1; attempt <= 3; ++attempt) {
    if (executor_tools::isGoalCancelled(gh))
      return false;

    if (vision_->GetOwlPose(query_name, out_pose, out_nav, out_detected_name,
                            2s)) {
      RCLCPP_INFO(
          node_->get_logger(),
          "[FindObject] Refreshed centered object pose for '%s' as '%s' "
          "(attempt %d)",
          query_name.c_str(), out_detected_name.c_str(), attempt);
      return true;
    }

    RCLCPP_WARN(node_->get_logger(),
                "[FindObject] Could not refresh centered object pose for '%s' "
                "(attempt %d)",
                query_name.c_str(), attempt);
    if (!executor_tools::sleepInterruptible(200ms, gh))
      return false;
  }

  return false;
}

// ─────────────────────────────────────────────────────────────
//  parseArgument
// ─────────────────────────────────────────────────────────────

bool FindObject::parseArgument(const std::string &argument,
                               std::string &out_name,
                               std::string &out_index) const {
  const std::size_t sep = argument.rfind('_');

  if (sep == std::string::npos || sep == 0 || sep + 1 == argument.size())
    return false;

  out_name = argument.substr(0, sep);
  out_index = argument.substr(sep + 1);
  return true;
}

// ─────────────────────────────────────────────────────────────
//  updateObjectState
// ─────────────────────────────────────────────────────────────

void FindObject::updateObjectState(
    const std::string &category, const std::string &index,
    const std::string &name, const geometry_msgs::msg::PoseStamped &pose,
    const geometry_msgs::msg::PoseStamped &nav) {
  const auto &p = pose.pose.position;
  const auto &q = pose.pose.orientation;

  nlohmann::json manipulation = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};

  const auto &np = nav.pose.position;
  const auto &nq = nav.pose.orientation;
  nlohmann::json navigation = {np.x, np.y, np.z, nq.x, nq.y, nq.z, nq.w};

  const bool ok_name =
      knowledge_->update_world_state(category, index, "name", name);
  const bool ok_manip = knowledge_->update_world_state(
      category, index, "manipulation", manipulation.dump());
  const bool ok_nav = knowledge_->update_world_state(
      category, index, "navigation", navigation.dump());

  if (!ok_name || !ok_manip || !ok_nav) {
    RCLCPP_ERROR(
        node_->get_logger(),
        "[FindObject] Failed to update world_state for '%s_%s' (name=%d manip=%d nav=%d)",
        category.c_str(), index.c_str(), ok_name, ok_manip, ok_nav);
  }
}

// ─────────────────────────────────────────────────────────────
//  publishFeedback
// ─────────────────────────────────────────────────────────────

void FindObject::publishFeedback(const std::shared_ptr<GoalHandle> &gh,
                                 FindObjectState state,
                                 const std::string &detail) {
  if (!gh->is_active())
    return;

  std::string msg = "[find_object] " + stateName(state);
  if (!detail.empty())
    msg += ": " + detail;

  auto fb = std::make_shared<ExecuteTask::Feedback>();
  fb->feedback.message = msg;
  gh->publish_feedback(fb);

  RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
}

// ─────────────────────────────────────────────────────────────
//  stateName
// ─────────────────────────────────────────────────────────────

std::string FindObject::stateName(FindObjectState s) {
  switch (s) {
  case FindObjectState::READY:
    return "READY";
  case FindObjectState::MOVING_HEAD:
    return "MOVING_HEAD";
  case FindObjectState::STABILIZING:
    return "STABILIZING";
  case FindObjectState::DETECTING:
    return "DETECTING";
  case FindObjectState::LOOKING_AT_TARGET:
    return "LOOKING_AT_TARGET";
  case FindObjectState::UPDATING:
    return "UPDATING";
  case FindObjectState::SUCCESS:
    return "SUCCESS";
  case FindObjectState::FAILED:
    return "FAILED";
  default:
    return "UNKNOWN";
  }
}
