#include "executor_tools/GoTo.hpp"
#include "executor_tools/SkillUtils.hpp"
#include <algorithm>
#include <cctype>

namespace {
std::string classifyNavigationErrorCode(const std::string& msg) {
    std::string lower = msg;
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (lower.find("unknown") != std::string::npos ||
        lower.find("not_found") != std::string::npos ||
        lower.find("not found") != std::string::npos) {
        return ErrorCode::UNKNOWN_LOCATION;
    }
    if (lower.find("bumper") != std::string::npos) {
        return ErrorCode::BUMPER;
    }
    if (lower.find("timeout") != std::string::npos) {
        return ErrorCode::TIMEOUT;
    }
    if (lower.find("service") != std::string::npos ||
        lower.find("unavailable") != std::string::npos) {
        return ErrorCode::SERVICE_UNAVAILABLE;
    }
    return ErrorCode::NAVIGATION_FAILED;
}
}  // namespace

// =========================================================
// Constructor
// =========================================================
GoTo::GoTo(const rclcpp::Node::SharedPtr&     node,
		   const std::shared_ptr<Hardware>&   hardware,
           const std::shared_ptr<Navigation>& navigation)
: node_(node), hardware_(hardware), navigation_(navigation)
{}

// =========================================================
// run
// =========================================================
Result GoTo::run(const std::string&                 location_name,
                 const std::shared_ptr<GoalHandle>& gh)
{
    if (executor_tools::isGoalCancelled(gh))
        return {false, "FAILED", "goal_handle_inactive", ErrorCode::CANCELLED};

    if (location_name.empty()) {
        publishFeedback(gh, GoToState::FAILED, "empty_location");
        return {false, "FAILED", "empty_location", ErrorCode::INVALID_ARGUMENT};
    }

    // ── READY ─────────────────────────────────────────────
    publishFeedback(gh, GoToState::READY, location_name);

	// ── MOVING_TORSO ─────────────────────────────────────
    publishFeedback(gh, GoToState::MOVING_TORSO);
    hardware_->MoveHead({0.0, 0.0}, std::chrono::seconds(2));
    if (executor_tools::isGoalCancelled(gh)) {
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
    }
    bool torso_moved = hardware_->MoveTorso(0.3);
    if (!torso_moved) {
        RCLCPP_WARN(node_->get_logger(),
                    "[go_to] MoveTorso failed before navigating to '%s'; continuing navigation anyway.",
                    location_name.c_str());
    }
    if (executor_tools::isGoalCancelled(gh)) {
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
    }

	// ── MOVING_ARMS ─────────────────────────────────────
    publishFeedback(gh, GoToState::MOVING_ARMS);
	bool left_arm_moved = hardware_->MoveLeftArm({LEFT_ARM_NAVIGATING[0], LEFT_ARM_NAVIGATING[1], LEFT_ARM_NAVIGATING[2],
													LEFT_ARM_NAVIGATING[3], LEFT_ARM_NAVIGATING[4], LEFT_ARM_NAVIGATING[5]});
	if (!left_arm_moved) {
        RCLCPP_WARN(node_->get_logger(),
                    "[go_to] MoveLeftArm failed before navigating to '%s'; continuing navigation anyway.",
                    location_name.c_str());
    }
    if (executor_tools::isGoalCancelled(gh)) {
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
    }
	bool right_arm_moved = hardware_->MoveRightArm({RIGHT_ARM_NAVIGATING[0], RIGHT_ARM_NAVIGATING[1], RIGHT_ARM_NAVIGATING[2],
													RIGHT_ARM_NAVIGATING[3], RIGHT_ARM_NAVIGATING[4], RIGHT_ARM_NAVIGATING[5]});
	if (!right_arm_moved) {
        RCLCPP_WARN(node_->get_logger(),
                    "[go_to] MoveRightArm failed before navigating to '%s'; continuing navigation anyway.",
                    location_name.c_str());
    }

    if (executor_tools::isGoalCancelled(gh)) {
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
    }

    // ── NAVIGATING ────────────────────────────────────────
    publishFeedback(gh, GoToState::NAVIGATING, location_name);

    auto nav_result = navigation_->GoToDetailed(location_name);

    if (executor_tools::isGoalCancelled(gh)) {
        navigation_->CancelNavigation();
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
    }

    // ── SUCCESS / FAILED ──────────────────────────────────
    if (nav_result.success) {
        publishFeedback(gh, GoToState::SUCCESS, location_name);
        return {true, "SUCCESS", "arrived_at: " + location_name + ": " + nav_result.message, ErrorCode::NONE};
    } else {
        publishFeedback(gh, GoToState::FAILED, location_name + ": " + nav_result.message);
        return {false, "FAILED", "navigation_failed: " + location_name + ": " + nav_result.message,
                classifyNavigationErrorCode(nav_result.message)};
    }
}

// =========================================================
// publishFeedback
// =========================================================
void GoTo::publishFeedback(const std::shared_ptr<GoalHandle>& gh,
                           GoToState                          state,
                           const std::string&                 detail)
{
    if (!gh->is_active()) return;

    std::string msg = "[go_to] " + stateName(state);
    if (!detail.empty()) msg += ": " + detail;

    auto fb = std::make_shared<ExecuteTask::Feedback>();
    fb->feedback.message = msg;
    gh->publish_feedback(fb);

    RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
}

// =========================================================
// stateName
// =========================================================
std::string GoTo::stateName(GoToState s)
{
    switch (s) {
        case GoToState::READY:      return "READY";
		case GoToState::MOVING_TORSO: return "MOVING_TORSO";
		case GoToState::MOVING_ARMS: return "MOVING_ARMS";
        case GoToState::NAVIGATING: return "NAVIGATING";
        case GoToState::SUCCESS:    return "SUCCESS";
        case GoToState::FAILED:     return "FAILED";
        default:                    return "UNKNOWN";
    }
}
