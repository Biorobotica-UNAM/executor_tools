#include "executor_tools/SaveLoc.hpp"
#include "executor_tools/SkillUtils.hpp"

#include <algorithm>
#include <cctype>
#include <utility>
#include <chrono>
#include <cmath>
#include <thread>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/exceptions.h"

using namespace std::chrono_literals;

namespace {
// ── Parámetros de la rutina de inicialización ───────────────────
constexpr double kInitMoveDistanceM  = 0.50;        // 50 cm hacia adelante
constexpr double kInitMoveSpeedMs    = 0.15;        // velocidad lineal (m/s)
constexpr double kInitRotationRad    = 2.0 * M_PI;  // 360°
constexpr double kInitAngularSpeedRs = 0.6;         // velocidad angular (rad/s)
constexpr auto   kControlLoopPeriod  = 50ms;        // ~20 Hz
constexpr auto   kTfTimeout          = 200ms;
}  // namespace

SaveLoc::SaveLoc(const rclcpp::Node::SharedPtr &node,
                 const std::shared_ptr<Navigation> &navigation,
                 const std::shared_ptr<Hardware> &hardware)
    : node_(node),
      navigation_(navigation),
      hardware_(hardware)
{
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

Result SaveLoc::run(const std::string &location_name,
                    const std::shared_ptr<GoalHandle> &gh) {
  if (executor_tools::isGoalCancelled(gh)) {
    return {false, "FAILED", "goal_handle_inactive", ErrorCode::CANCELLED};
  }

  const std::string name = trim(location_name);
  publishFeedback(gh, SaveLocState::READY, name);

  if (name.empty()) {
    publishFeedback(gh, SaveLocState::FAILED, "empty_location_name");
    return {false, "FAILED", "not_saved:empty_location_name", ErrorCode::INVALID_ARGUMENT};
  }

  publishFeedback(gh, SaveLocState::SAVING, name);
  
  const std::string normalized_name = normalize(name);
  const bool save_customer_pose = normalized_name.rfind("customer", 0) == 0;
  const bool save_kitchen_bar = normalized_name == "kitchen_bar";
  const bool run_initial_position = normalized_name == "initial_position";

  // ── CASO A: GUARDAR PUNTO SEGURO DE RETORNO AL CLIENTE ──────────
  if (save_customer_pose) {
    geometry_msgs::msg::Pose robot_pose;

    try {
      const auto tf =
          tf_buffer_->lookupTransform("map", "base_link",
                                      tf2::TimePointZero, kTfTimeout);

      robot_pose.position.x = tf.transform.translation.x;
      robot_pose.position.y = tf.transform.translation.y;
      robot_pose.position.z = tf.transform.translation.z;
      robot_pose.orientation = tf.transform.rotation;

      RCLCPP_INFO(
          node_->get_logger(),
          "[saveloc] Saving current robot pose as safe return point for '%s': [%.3f %.3f %.3f]",
          name.c_str(),
          robot_pose.position.x,
          robot_pose.position.y,
          robot_pose.position.z);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(
          node_->get_logger(),
          "[saveloc] Failed to get robot pose for customer return point '%s': %s",
          name.c_str(),
          ex.what());
      publishFeedback(gh, SaveLocState::FAILED, "tf_lookup_failed");
      return {false, "FAILED", "not_saved:tf_lookup_failed", ErrorCode::TF_ERROR};
    }

    const bool saved = navigation_->SavePoseLocation(name, robot_pose);
    if (saved) {
      publishFeedback(gh, SaveLocState::SUCCESS, name);
      return {true, "SUCCESS", "saved:" + name, ErrorCode::NONE};
    }

    publishFeedback(gh, SaveLocState::FAILED, "pose_save_failed");
    return {false, "FAILED", "not_saved:" + name, ErrorCode::NAVIGATION_FAILED};
  }
  
  // ── CASO B: CASO ESPECIAL KITCHEN_BAR (+90° a la Izquierda) ──────
  else if (save_kitchen_bar) {
    geometry_msgs::msg::Pose robot_pose;

    try {
      auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero, 200ms);

      robot_pose.position.x = tf.transform.translation.x;
      robot_pose.position.y = tf.transform.translation.y;
      robot_pose.position.z = tf.transform.translation.z;

      tf2::Quaternion q_orig(
          tf.transform.rotation.x,
          tf.transform.rotation.y,
          tf.transform.rotation.z,
          tf.transform.rotation.w);

      tf2::Quaternion q_rot;
      q_rot.setRPY(0.0, 0.0, 1.57079632679);

      tf2::Quaternion q_new = q_orig * q_rot;
      q_new.normalize();

      robot_pose.orientation.x = q_new.x();
      robot_pose.orientation.y = q_new.y();
      robot_pose.orientation.z = q_new.z();
      robot_pose.orientation.w = q_new.w();

      RCLCPP_INFO(node_->get_logger(), 
                  "[saveloc] Intercepted 'kitchen_bar'. Rotated robot pose +90 deg over Z axis.");

    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(node_->get_logger(), "[saveloc] Failed to get robot pose for kitchen_bar: %s", ex.what());
      publishFeedback(gh, SaveLocState::FAILED, "tf_lookup_failed");
      return {false, "FAILED", "not_saved:tf_lookup_failed", ErrorCode::TF_ERROR};
    }

    const bool saved = navigation_->SavePoseLocation(name, robot_pose);

    if (!saved) {
      publishFeedback(gh, SaveLocState::FAILED, "pose_save_failed");
      return {false, "FAILED", "not_saved:" + name, ErrorCode::NAVIGATION_FAILED};
    }

    publishFeedback(
        gh,
        SaveLocState::SAVING,
        "kitchen_bar:moving_forward_50cm");

    if (!moveForward(kInitMoveDistanceM, kInitMoveSpeedMs, gh)) {
      hardware_->MoveBase(0.0, 0.0, 0.0);
      if (executor_tools::isGoalCancelled(gh)) {
        publishFeedback(gh, SaveLocState::FAILED, "goal_cancelled");
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
      }
      publishFeedback(
          gh,
          SaveLocState::FAILED,
          "kitchen_bar_move_failed");
      return {false, "FAILED", "kitchen_bar_move_failed", ErrorCode::HARDWARE_ERROR};
    }

    hardware_->MoveBase(0.0, 0.0, 0.0);

    publishFeedback(gh, SaveLocState::SUCCESS, name);
    return {true, "SUCCESS", "saved:" + name, ErrorCode::NONE};

    if (saved) {
      publishFeedback(gh, SaveLocState::SUCCESS, name);
      return {true, "SUCCESS", "saved:" + name};
    }

    publishFeedback(gh, SaveLocState::FAILED, "pose_save_failed");
    return {false, "FAILED", "not_saved:" + name};
  }

  // ── CASO B2: INITIAL_POSITION (guardar pose + rutina de inicialización) ──
  else if (run_initial_position) {
    geometry_msgs::msg::Pose robot_pose;

    try {
      auto tf = tf_buffer_->lookupTransform(
          "map", "base_link", tf2::TimePointZero, 200ms);

      robot_pose.position.x = tf.transform.translation.x;
      robot_pose.position.y = tf.transform.translation.y;
      robot_pose.position.z = tf.transform.translation.z;

      robot_pose.orientation.x = tf.transform.rotation.x;
      robot_pose.orientation.y = tf.transform.rotation.y;
      robot_pose.orientation.z = tf.transform.rotation.z;
      robot_pose.orientation.w = tf.transform.rotation.w;

    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(
          node_->get_logger(),
          "[saveloc] Failed to get robot pose for initial_position: %s",
          ex.what());

      publishFeedback(gh, SaveLocState::FAILED, "tf_lookup_failed");
      return {false, "FAILED", "not_saved:tf_lookup_failed", ErrorCode::TF_ERROR};
    }

    const bool saved = navigation_->SavePoseLocation(name, robot_pose);

    if (saved) {
      publishFeedback(gh, SaveLocState::SUCCESS, name);
      return {true, "SUCCESS", "saved:" + name, ErrorCode::NONE};
    }

    publishFeedback(gh, SaveLocState::FAILED, "pose_save_failed");
    return {false, "FAILED", "not_saved:" + name, ErrorCode::NAVIGATION_FAILED};
  }

  // ── CASO C: UBICACIÓN ESTÁNDAR (AddLocation ordinario) ───────────
  const bool saved = navigation_->AddLocation(name);
  if (saved) {
    publishFeedback(gh, SaveLocState::SUCCESS, name);
    return {true, "SUCCESS", "saved:" + name, ErrorCode::NONE};
  }

  publishFeedback(gh, SaveLocState::FAILED, name);
  return {false, "FAILED", "not_saved:" + name, ErrorCode::NAVIGATION_FAILED};
}

bool SaveLoc::moveForward(double distance_m, double speed_ms,
                          const std::shared_ptr<GoalHandle> &gh) {
  geometry_msgs::msg::TransformStamped start_tf;
  try {
    start_tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero, kTfTimeout);
  } catch (const tf2::TransformException &ex) {
    RCLCPP_ERROR(node_->get_logger(),
                 "[saveloc] initial_position: failed to read starting pose: %s", ex.what());
    return false;
  }

  const double start_x = start_tf.transform.translation.x;
  const double start_y = start_tf.transform.translation.y;

  double traveled = 0.0;
  while (traveled < distance_m) {
    if (executor_tools::isGoalCancelled(gh)) {
      hardware_->MoveBase(0.0, 0.0, 0.0);
      return false;
    }

    hardware_->MoveBase(speed_ms, 0.0, 0.0);
    if (!executor_tools::sleepInterruptible(kControlLoopPeriod, gh)) {
      hardware_->MoveBase(0.0, 0.0, 0.0);
      return false;
    }

    try {
      auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero, kTfTimeout);
      const double dx = tf.transform.translation.x - start_x;
      const double dy = tf.transform.translation.y - start_y;
      traveled = std::sqrt(dx * dx + dy * dy);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[saveloc] initial_position: tf lookup failed while moving forward: %s", ex.what());
      return false;
    }
  }

  return true;
}

bool SaveLoc::rotateInPlace(double angle_rad, double angular_speed_rs,
                            const std::shared_ptr<GoalHandle> &gh) {
  auto read_yaw = [this]() {
    auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero, kTfTimeout);
    tf2::Quaternion q(
        tf.transform.rotation.x,
        tf.transform.rotation.y,
        tf.transform.rotation.z,
        tf.transform.rotation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
  };

  double last_yaw;
  try {
    last_yaw = read_yaw();
  } catch (const tf2::TransformException &ex) {
    RCLCPP_ERROR(node_->get_logger(),
                 "[saveloc] initial_position: failed to read starting yaw: %s", ex.what());
    return false;
  }

  double accumulated = 0.0;
  while (accumulated < angle_rad) {
    if (executor_tools::isGoalCancelled(gh)) {
      hardware_->MoveBase(0.0, 0.0, 0.0);
      return false;
    }

    hardware_->MoveBase(0.0, 0.0, angular_speed_rs);
    if (!executor_tools::sleepInterruptible(kControlLoopPeriod, gh)) {
      hardware_->MoveBase(0.0, 0.0, 0.0);
      return false;
    }

    double yaw;
    try {
      yaw = read_yaw();
    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[saveloc] initial_position: tf lookup failed while rotating: %s", ex.what());
      return false;
    }

    double delta = yaw - last_yaw;
    // Normaliza el salto -pi/pi de la representación de yaw
    while (delta > M_PI)  delta -= 2.0 * M_PI;
    while (delta < -M_PI) delta += 2.0 * M_PI;

    accumulated += std::fabs(delta);
    last_yaw = yaw;
  }

  return true;
}

void SaveLoc::publishFeedback(const std::shared_ptr<GoalHandle> &gh,
                              SaveLocState state,
                              const std::string &detail) const {
  if (!gh->is_active()) {
    return;
  }

  std::string msg = "[saveloc] " + stateName(state);
  if (!detail.empty()) {
    msg += ": " + detail;
  }

  auto fb = std::make_shared<ExecuteTask::Feedback>();
  fb->feedback.message = msg;
  gh->publish_feedback(fb);

  RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
}

std::string SaveLoc::stateName(SaveLocState state) {
  switch (state) {
    case SaveLocState::READY:   return "READY";
    case SaveLocState::SAVING:  return "SAVING";
    case SaveLocState::SUCCESS: return "SUCCESS";
    case SaveLocState::FAILED:  return "FAILED";
    default:                    return "UNKNOWN";
  }
}

std::string SaveLoc::trim(std::string value) {
  auto is_not_space = [](unsigned char c) {
    return !std::isspace(c);
  };

  value.erase(value.begin(),
              std::find_if(value.begin(), value.end(), is_not_space));
  value.erase(std::find_if(value.rbegin(), value.rend(), is_not_space).base(),
              value.end());
  return value;
}

std::string SaveLoc::normalize(std::string value) {
  value = trim(std::move(value));
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) {
                   return static_cast<char>(std::tolower(c));
                 });
  return value;
}
