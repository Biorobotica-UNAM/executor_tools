#include "executor_tools/FindPose.hpp"
#include "executor_tools/Result.hpp"
#include "executor_tools/SkillUtils.hpp"

#include <chrono>
#include <cmath>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>

#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

namespace {

// Distancia de separacion (standoff) frente a la persona por defecto en metros.
// Se sobrescribe con el parametro ROS "approach.person_distance_m".
constexpr double kDefaultPersonStandoffM = 0.80;

geometry_msgs::msg::PoseStamped
navigationPoseFromPoint(const geometry_msgs::msg::PointStamped &point,
                        double standoff_m) {
  const double px = point.point.x;
  const double py = point.point.y;
  const double dist = std::sqrt(px * px + py * py);

  double nav_x = 0.0;
  double nav_y = 0.0;
  if (dist > standoff_m) {
    const double ratio = (dist - standoff_m) / dist;
    nav_x = px * ratio;
    nav_y = py * ratio;
  }

  const double yaw = std::atan2(py, px);

  geometry_msgs::msg::PoseStamped nav;
  nav.header = point.header;
  nav.pose.position.x = nav_x;
  nav.pose.position.y = nav_y;
  nav.pose.position.z = 0.0;
  nav.pose.orientation.x = 0.0;
  nav.pose.orientation.y = 0.0;
  nav.pose.orientation.z = std::sin(yaw / 2.0);
  nav.pose.orientation.w = std::cos(yaw / 2.0);

  return nav;
}

} // namespace

// ─────────────────────────────────────────────────────────────
//  Constructor
// ─────────────────────────────────────────────────────────────

FindPose::FindPose(const rclcpp::Node::SharedPtr &node,
                   const std::shared_ptr<Hardware> &hardware,
                   const std::shared_ptr<HRI> &hri,
                   const std::shared_ptr<Knowledge> &knowledge)
    : node_(node),
      hardware_(hardware),
      hri_(hri),
      knowledge_(knowledge) {
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  if (!node_->has_parameter("approach.person_distance_m")) {
    node_->declare_parameter<double>("approach.person_distance_m",
                                     kDefaultPersonStandoffM);
  }
}

// ─────────────────────────────────────────────────────────────
//  run
// ─────────────────────────────────────────────────────────────

Result FindPose::run(const std::string &argument,
                     const std::shared_ptr<GoalHandle> &gh) {
  if (executor_tools::isGoalCancelled(gh))
    return {false, "FAILED", "goal_inactive", ErrorCode::CANCELLED};

  publishFeedback(gh, FindPoseState::READY, argument);

  if (argument.empty()) {
    publishFeedback(gh, FindPoseState::FAILED, "empty_argument");
    return {false, "FAILED", "empty_argument", ErrorCode::INVALID_ARGUMENT};
  }

  std::string action_type;
  std::string human_index;
  parseArgument(argument, action_type, human_index);

  for (const auto &[pan, tilt] : scan_poses_) {
    if (executor_tools::isGoalCancelled(gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    publishFeedback(gh, FindPoseState::MOVING_HEAD);
    hardware_->MoveHead({pan, tilt});
    if (!executor_tools::sleepInterruptible(1500ms, gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    publishFeedback(gh, FindPoseState::STABILIZING);
    if (!executor_tools::sleepInterruptible(500ms, gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    publishFeedback(gh, FindPoseState::DETECTING, action_type);

    std::string out_direction;
    geometry_msgs::msg::PointStamped out_point;

    const bool success =
        hri_->FindPose(action_type, "any", out_direction, out_point);

    if (executor_tools::isGoalCancelled(gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    if (success) {

      RCLCPP_INFO(
      node_->get_logger(),
      "[find_pose] received point: frame=%s x=%.3f y=%.3f z=%.3f",
      out_point.header.frame_id.c_str(),
      out_point.point.x,
      out_point.point.y,
      out_point.point.z);

      publishFeedback(gh, FindPoseState::LOOKING_AT_TARGET, out_direction);
      hardware_->LookAt(out_point);
      if (!executor_tools::sleepInterruptible(1500ms, gh))
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

      publishFeedback(gh, FindPoseState::UPDATING, out_direction);
      const double person_standoff_m =
          node_->has_parameter("approach.person_distance_m")
              ? node_->get_parameter("approach.person_distance_m").as_double()
              : kDefaultPersonStandoffM;
      const auto nav = navigationPoseFromPoint(out_point, person_standoff_m);

      RCLCPP_INFO(
      node_->get_logger(),
      "[find_pose] navigation pose: x=%.3f y=%.3f z=%.3f q=[%.3f %.3f %.3f %.3f]",
      nav.pose.position.x,
      nav.pose.position.y,
      nav.pose.position.z,
      nav.pose.orientation.x,
      nav.pose.orientation.y,
      nav.pose.orientation.z,
      nav.pose.orientation.w);

      updateHumanPose(action_type, human_index, out_direction, out_point, nav);
      updateCustomerMapPose(human_index, out_point);

      publishFeedback(gh, FindPoseState::SUCCESS, out_direction);
      return {true, "SUCCESS",
              "human_" + action_type + "_" + human_index + "_found_at_" +
                  out_direction,
              ErrorCode::NONE};
    }
  }

  publishFeedback(gh, FindPoseState::FAILED, action_type);
  return {false, "FAILED", action_type + "_pose_not_found", ErrorCode::NOT_FOUND};
}

// ─────────────────────────────────────────────────────────────
//  parseArgument
// ─────────────────────────────────────────────────────────────

bool FindPose::parseArgument(const std::string &argument,
                             std::string &out_action,
                             std::string &out_index) const {
  const std::size_t sep = argument.rfind('_');

  if (sep == std::string::npos || sep == 0 || sep + 1 == argument.size()) {
    out_action = argument;
    out_index = "1";
    return false;
  }

  out_action = argument.substr(0, sep);
  out_index = argument.substr(sep + 1);
  return true;
}

// ─────────────────────────────────────────────────────────────
//  updateHumanPose
// ─────────────────────────────────────────────────────────────

void FindPose::updateHumanPose(const std::string &action_type,
                               const std::string &index,
                               const std::string &direction,
                               const geometry_msgs::msg::PointStamped &point,
                               const geometry_msgs::msg::PoseStamped &nav) {
  const std::string category = "customer";

  nlohmann::json position = {point.point.x, point.point.y, point.point.z};
  const auto &np = nav.pose.position;
  const auto &nq = nav.pose.orientation;
  nlohmann::json navigation = {np.x, np.y, np.z, nq.x, nq.y, nq.z, nq.w};

  //knowledge_->update_world_state(category, index, "action", action_type);
  //knowledge_->update_world_state(category, index, "direction_zone", direction);
  //knowledge_->update_world_state(category, index, "frame_id",
                                 //point.header.frame_id.empty() ? "base_link"
                                                               //: point.header.frame_id);
  //knowledge_->update_world_state(category, index, "position", position.dump());
  knowledge_->update_world_state(category, index, "navigation",
                                 navigation.dump());
  //knowledge_->update_world_state(
      //category, index, "navigation_frame",
      //nav.header.frame_id.empty() ? "base_link" : nav.header.frame_id);
}

void FindPose::updateCustomerMapPose(
    const std::string &index,
    const geometry_msgs::msg::PointStamped &point) {
  if (!knowledge_) {
    return;
  }

  geometry_msgs::msg::PointStamped point_in_map = point;
  if (point_in_map.header.frame_id.empty()) {
    point_in_map.header.frame_id = "base_link";
  }

  try {
    if (point_in_map.header.frame_id != "map") {
      const auto transform = tf_buffer_->lookupTransform(
          "map", point_in_map.header.frame_id, tf2::TimePointZero, 500ms);
      geometry_msgs::msg::PointStamped transformed_point;
      tf2::doTransform(point_in_map, transformed_point, transform);
      point_in_map = transformed_point;
    }

    nlohmann::json map_pose = {
        point_in_map.point.x, point_in_map.point.y, 0.0, 0.0, 0.0, 0.0, 1.0};
    knowledge_->update_world_state("customer", index, "map_pose",
                                   map_pose.dump());

    RCLCPP_INFO(node_->get_logger(),
                "[find_pose] stored customer_%s map_pose: [%.3f %.3f 0.000]",
                index.c_str(),
                point_in_map.point.x,
                point_in_map.point.y);
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN(node_->get_logger(),
                "[find_pose] could not transform detected point from '%s' to map: %s",
                point_in_map.header.frame_id.c_str(),
                ex.what());
  }
}

// ─────────────────────────────────────────────────────────────
//  publishFeedback
// ─────────────────────────────────────────────────────────────

void FindPose::publishFeedback(const std::shared_ptr<GoalHandle> &gh,
                               FindPoseState state, const std::string &detail) {
  if (!gh->is_active())
    return;

  std::string msg = "[find_pose] " + stateName(state);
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

std::string FindPose::stateName(FindPoseState s) {
  switch (s) {
  case FindPoseState::READY:
    return "READY";
  case FindPoseState::MOVING_HEAD:
    return "MOVING_HEAD";
  case FindPoseState::STABILIZING:
    return "STABILIZING";
  case FindPoseState::DETECTING:
    return "DETECTING";
  case FindPoseState::LOOKING_AT_TARGET:
    return "LOOKING_AT_TARGET";
  case FindPoseState::UPDATING:
    return "UPDATING";
  case FindPoseState::SUCCESS:
    return "SUCCESS";
  case FindPoseState::FAILED:
    return "FAILED";
  default:
    return "UNKNOWN";
  }
}
