#include "executor_tools/Take.hpp"
#include "executor_tools/SkillUtils.hpp"

// ─────────────────────────────────────────────────────────────
//  Constructor
// ─────────────────────────────────────────────────────────────
Take::Take(
    const rclcpp::Node::SharedPtr&        node,
    const std::shared_ptr<Manipulation>&  manipulation,
    const std::shared_ptr<Hardware>&      hardware,
    const std::shared_ptr<Knowledge>&     knowledge,
    const std::shared_ptr<HRI>&           hri)
: node_(node),
  manipulation_(manipulation),
  hardware_(hardware),
  knowledge_(knowledge),
  hri_(hri),
  visual_grasp_approach_(
      std::make_unique<VisualGraspApproach>(node, manipulation, hardware))
{
    if (!node_->has_parameter("take.enable_left_arm")) {
        node_->declare_parameter<bool>("take.enable_left_arm", enable_left_arm_);
    }
    if (!node_->has_parameter("take.enable_right_arm")) {
        node_->declare_parameter<bool>("take.enable_right_arm", enable_right_arm_);
    }
    enable_left_arm_  = node_->get_parameter("take.enable_left_arm").as_bool();
    enable_right_arm_ = node_->get_parameter("take.enable_right_arm").as_bool();
}

// ─────────────────────────────────────────────────────────────
//  run
// ─────────────────────────────────────────────────────────────
Result Take::run(
    const std::string&                 argument,
    const std::shared_ptr<GoalHandle>& gh)
{
    if (executor_tools::isGoalCancelled(gh))
        return {false, "FAILED", "goal_inactive", ErrorCode::CANCELLED};

    // ── READY ─────────────────────────────────────────────────
    publishFeedback(gh, TakeState::READY, argument);

    // ── GETTING_TARGET ────────────────────────────────────────
    publishFeedback(gh, TakeState::GETTING_TARGET);

    std::string category_name;
    std::string object_index;
    std::string hand;
    std::string arm_group;
    std::vector<std::string> joint_names;
    std::vector<double> waypoints;

    if (!parseArgument(argument, category_name, object_index))
    {
        publishFeedback(gh, TakeState::FAILED, "invalid_argument");
        return {false, "FAILED", "invalid_argument", ErrorCode::INVALID_ARGUMENT};
    }

    json target_data = knowledge_->get_world_state(
                            category_name, object_index, "manipulation");

    if (target_data.empty())
    {
        publishFeedback(gh, TakeState::FAILED, "invalid_manipulation_data");
        return {false, "FAILED", "invalid_manipulation_data", ErrorCode::NOT_FOUND};
    }

    // Fetch object name for grasp-type selection
    json object_name_json = knowledge_->get_world_state(
                                category_name, object_index, "name");

    const std::string object_name = object_name_json.is_string()
                                        ? object_name_json.get<std::string>()
                                        : "";

    if (object_name.empty())
        RCLCPP_WARN(node_->get_logger(),
            "Object name not found for '%s_%s' — defaulting to grab tip.",
            category_name.c_str(), object_index.c_str());
    else
        RCLCPP_INFO(node_->get_logger(),
            "Object name: '%s'", object_name.c_str());

    RCLCPP_INFO(node_->get_logger(),
        "Pose JSON: %s", target_data.dump().c_str());

    // ── VERIFYING_VACANCY ─────────────────────────────────────
    publishFeedback(gh, TakeState::VERIFYING_VACANCY);

    json left_object  = knowledge_->get_world_state("robot", "", "left_hand");
    json right_object = knowledge_->get_world_state("robot", "", "right_hand");

    if (left_object.empty() || right_object.empty())
    {
        publishFeedback(gh, TakeState::FAILED, "invalid_vacancy_data");
        return {false, "FAILED", "invalid_vacancy_data", ErrorCode::ARM_UNAVAILABLE};
    }

    const std::string target_id = category_name + "_" + object_index;
    const std::string left_val  = left_object.get<std::string>();
    const std::string right_val = right_object.get<std::string>();

    if (left_val == target_id || right_val == target_id)
    {
        arm_group = (left_val == target_id) ? "left_arm_group" : "right_arm_group";

        publishFeedback(gh, TakeState::VERIFYING_VACANCY, "already_holding_object");

        // ── PLANNING_RETRACT (early path) ─────────────────────
        publishFeedback(gh, TakeState::PLANNING_RETRACT);

        const auto home = retractPose(arm_group);

        if (!hri_->Say("Already holding, retracting"))
            publishFeedback(gh, TakeState::PLANNING_RETRACT, "say_failed");

        std::string msg;
        bool ok = manipulation_->PlanTrajectory(
                        home, arm_group, selectTip(object_name, arm_group),
                        joint_names, waypoints, msg);

        if (!ok)
            return {false, "FAILED", msg, ErrorCode::PLANNING_FAILED};

        // ── EXECUTING_RETRACT (early path) ────────────────────
        publishFeedback(gh, TakeState::EXECUTING_RETRACT);

        ok = manipulation_->FollowTrajectory(
                    arm_group, joint_names, waypoints, msg);
        if (!ok)
            return {false, "FAILED", msg, ErrorCode::HARDWARE_ERROR};

        // ── PREPARING_TRANSPORT (early path) ──────────────────
        publishFeedback(gh, TakeState::PREPARING_TRANSPORT);

        bool torso_ok = hardware_->MoveTorso(0.3);
        bool arm_ok   = (arm_group == "left_arm_group")
            ? hardware_->MoveLeftArm({
                TRANSPORT_POSE[0], TRANSPORT_POSE[1], TRANSPORT_POSE[2],
                TRANSPORT_POSE[3], TRANSPORT_POSE[4], TRANSPORT_POSE[5]})
            : hardware_->MoveRightArm({
                TRANSPORT_POSE[0], TRANSPORT_POSE[1], TRANSPORT_POSE[2],
                TRANSPORT_POSE[3], TRANSPORT_POSE[4], TRANSPORT_POSE[5]});

        if (!arm_ok || !torso_ok)
            return {false, "FAILED", "transport_pose_failed", ErrorCode::HARDWARE_ERROR};

        if (executor_tools::isGoalCancelled(gh))
            return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

        // ── SUCCESS (early path) ──────────────────────────────
        publishFeedback(gh, TakeState::SUCCESS, arm_group);
        return {true, "SUCCESS", arm_group + "_already_holding", ErrorCode::NONE};
    }

    // ── PREPARING_EXTEND ──────────────────────────────────────
    publishFeedback(gh, TakeState::PREPARING_EXTEND);

    const double x_coord     = target_data[0].get<double>();
    const double y_coord     = target_data[1].get<double>();
    const double abs_y_coord = std::abs(y_coord);

    if (node_->has_parameter("take.enable_left_arm")) {
        enable_left_arm_ = node_->get_parameter("take.enable_left_arm").as_bool();
    }
    if (node_->has_parameter("take.enable_right_arm")) {
        enable_right_arm_ = node_->get_parameter("take.enable_right_arm").as_bool();
    }

	if (category_name == "groceries")
    {
        if (!selectArm(arm_group, hand,
                       right_object.get<std::string>(),
                       left_object.get<std::string>(),
                       y_coord))
        {
            publishFeedback(gh, TakeState::FAILED, "arm_not_available");
            return {false, "FAILED", "arm_not_available", ErrorCode::ARM_UNAVAILABLE};
        }

        publishFeedback(gh, TakeState::REPORTING_OCCUPANCY);

        bool report_ok = knowledge_->update_world_state(
                            "robot", "",
                            hand, category_name + "_" + object_index);

        if (!report_ok)
        {
            publishFeedback(gh, TakeState::FAILED, "report_object_failed");
            return {false, "FAILED", "report_object_failed", ErrorCode::SERVICE_UNAVAILABLE};
        }

        publishFeedback(gh, TakeState::SUCCESS, arm_group);
        return {true, "SUCCESS", arm_group + "_take_completed", ErrorCode::NONE};
    }

    if (category_name == "basket")
    {
        if (!hri_->Say("Taking basket"))
            publishFeedback(gh, TakeState::PREPARING_EXTEND, "say_failed");

        // Angular movement
        MoveBase(0.0, 1.5708, 0.0, 0.3);

        // Lateral approach
        MoveBase(-1.0 * SIDE_DISTANCE, 0.0, 0.15, 0.0);

        // Drive the selected arm straight to the predefined basket pose
        bool left_arm_ok = hardware_->MoveLeftArm({
                BASKET_LEFT_POSE[0], BASKET_LEFT_POSE[1], BASKET_LEFT_POSE[2],
                BASKET_LEFT_POSE[3], BASKET_LEFT_POSE[4], BASKET_LEFT_POSE[5]});
        bool right_arm_ok = hardware_->MoveRightArm({
                BASKET_RIGHT_POSE[0], BASKET_RIGHT_POSE[1], BASKET_RIGHT_POSE[2],
                BASKET_RIGHT_POSE[3], BASKET_RIGHT_POSE[4], BASKET_RIGHT_POSE[5]});

        if (!right_arm_ok || !left_arm_ok)
        {
            publishFeedback(gh, TakeState::FAILED, "basket_arm_pose_failed");
            return {false, "FAILED", "basket_arm_pose_failed", ErrorCode::HARDWARE_ERROR};
        }

        if (executor_tools::isGoalCancelled(gh))
            return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

        // Lower the torso to grip/lift the basket
        if (!hardware_->MoveTorso(BASKET_TORSO_HEIGHT_DOWN))
        {
            publishFeedback(gh, TakeState::FAILED, "basket_torso_failed");
            return {false, "FAILED", "basket_torso_failed", ErrorCode::HARDWARE_ERROR};
        }

        // Lateral approach
        MoveBase(SIDE_DISTANCE, 0.0, 0.15, 0.0);

        publishFeedback(gh, TakeState::SUCCESS, arm_group);
        return {true, "SUCCESS", arm_group + "_take_completed", ErrorCode::NONE};
    }

    if (x_coord > x_high_limit || x_coord < x_low_limit) {
        RCLCPP_WARN(node_->get_logger(),
            "[take] Pose X out of range: x=%.3f (limits=[%.3f, %.3f]), y=%.3f",
            x_coord, x_low_limit, x_high_limit, y_coord);
        publishFeedback(gh, TakeState::FAILED, "pose_out_of_range");
        return {false, "FAILED", "pose_out_of_range", ErrorCode::POSE_OUT_OF_RANGE};
    }

    const bool y_in_left_range  = (y_coord >= y_low_limit && y_coord <= y_high_limit);
    const bool y_in_right_range = (-y_coord >= y_low_limit && -y_coord <= y_high_limit);
    const bool y_in_range =
        (enable_left_arm_ && y_in_left_range) ||
        (enable_right_arm_ && y_in_right_range);

    if (!y_in_range) {
        RCLCPP_WARN(node_->get_logger(),
            "[take] Pose Y out of range: |y|=%.3f (y=%.3f, limits=[%.3f, %.3f], left_enabled=%d, right_enabled=%d), x=%.3f",
            abs_y_coord, y_coord, y_low_limit, y_high_limit,
            enable_left_arm_, enable_right_arm_, x_coord);
        publishFeedback(gh, TakeState::FAILED, "pose_out_of_range");
        return {false, "FAILED", "pose_out_of_range", ErrorCode::POSE_OUT_OF_RANGE};
    }

    if (!selectArm(arm_group, hand,
                   right_object.get<std::string>(),
                   left_object.get<std::string>(),
                   y_coord))
    {
        publishFeedback(gh, TakeState::FAILED, "arm_not_available");
        return {false, "FAILED", "arm_not_available", ErrorCode::ARM_UNAVAILABLE};
    }

    // selectTip is now valid — arm_group is set
    const std::string tip = selectTip(object_name, arm_group);

    RCLCPP_INFO(node_->get_logger(),
        "Selected arm: %s | tip: %s | target Y = %.3f",
        arm_group.c_str(), tip.c_str(), y_coord);

    if (!hri_->Say("Preparing take"))
        publishFeedback(gh, TakeState::PREPARING_EXTEND, "say_failed");

    bool prepare_torso_ok = hardware_->MoveTorso(0.3);
    bool prepare_arm_ok   = (arm_group == "left_arm_group")
        ? hardware_->MoveLeftArm({
            PREPARE_POSE[0], PREPARE_POSE[1], PREPARE_POSE[2],
            PREPARE_POSE[3], PREPARE_POSE[4], PREPARE_POSE[5]})
        : hardware_->MoveRightArm({
            PREPARE_POSE[0], PREPARE_POSE[1], PREPARE_POSE[2],
            PREPARE_POSE[3], PREPARE_POSE[4], PREPARE_POSE[5]});

    if (!prepare_arm_ok || !prepare_torso_ok)
    {
        publishFeedback(gh, TakeState::FAILED, "invalid_preparation_pose");
        return {false, "FAILED", "invalid_preparation_pose", ErrorCode::HARDWARE_ERROR};
    }

    // ── OPENNING_GRIPPER ──────────────────────────────────────
    publishFeedback(gh, TakeState::OPENNING_GRIPPER);

    bool gripper_ok = (arm_group == "left_arm_group")
        ? hardware_->MoveLeftGripper("open")
        : hardware_->MoveRightGripper("open");

    if (!gripper_ok)
    {
        publishFeedback(gh, TakeState::OPENNING_GRIPPER, "gripper_open_failed");
        return {false, "FAILED", "gripper_open_failed", ErrorCode::HARDWARE_ERROR};
    }

    // ── PLANNING_EXTEND ───────────────────────────────────────
    publishFeedback(gh, TakeState::PLANNING_EXTEND);

    std::string msg;
    auto pose_opt = jsonToPose(target_data, node_->get_clock());

    if (!pose_opt)
    {
        publishFeedback(gh, TakeState::FAILED, "invalid_manipulation_pose");
        return {false, "FAILED", "invalid_manipulation_pose", ErrorCode::INVALID_ARGUMENT};
    }

    auto object_exclusion_pose = pose_opt.value();
    auto target_pose = object_exclusion_pose;

    RCLCPP_INFO(node_->get_logger(),
        "Detected object pose for take:\n"
        "  frame_id: %s\n"
        "  position:    [%.3f, %.3f, %.3f]\n"
        "  orientation: [%.3f, %.3f, %.3f, %.3f]",
        target_pose.header.frame_id.c_str(),
        target_pose.pose.position.x,
        target_pose.pose.position.y,
        target_pose.pose.position.z,
        target_pose.pose.orientation.x,
        target_pose.pose.orientation.y,
        target_pose.pose.orientation.z,
        target_pose.pose.orientation.w);

    if (!hri_->Say("Planning trajectory"))
        publishFeedback(gh, TakeState::PLANNING_EXTEND, "say_failed");

    auto grasp_plan = visual_grasp_approach_->planPregrasp(
        object_name,
        object_exclusion_pose,
        arm_group,
        tip);

    if (!grasp_plan.success)
        return {false, "FAILED", grasp_plan.message, ErrorCode::PLANNING_FAILED};

    target_pose = grasp_plan.grasp_pose;
    joint_names = grasp_plan.joint_names;
    waypoints = grasp_plan.waypoints;
    const auto approach_joint_names = grasp_plan.joint_names;
    const auto approach_waypoints = grasp_plan.waypoints;

    if (executor_tools::isGoalCancelled(gh))
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    // ── EXECUTING_EXTEND ──────────────────────────────────────
    publishFeedback(gh, TakeState::EXECUTING_EXTEND);

    bool ok = visual_grasp_approach_->executePregrasp(
                arm_group, grasp_plan);

    if (!ok)
        return {false, "FAILED", grasp_plan.message, ErrorCode::HARDWARE_ERROR};

    if (executor_tools::isGoalCancelled(gh))
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    // ── MOVING_FORWARD ───────────────────────────────────────
    publishFeedback(gh, TakeState::MOVING_FORWARD);

    ok = visual_grasp_approach_->executeFinalApproach(
            arm_group,
            tip,
            grasp_plan,
            [gh]() { return executor_tools::isGoalRunning(gh); });

    if (!ok)
        return {false, "FAILED", grasp_plan.message,
                executor_tools::isGoalCancelled(gh) ? ErrorCode::CANCELLED : ErrorCode::HARDWARE_ERROR};

    // ── CLOSING_GRIPPER ───────────────────────────────────────
    publishFeedback(gh, TakeState::CLOSING_GRIPPER);

    gripper_ok = (arm_group == "left_arm_group")
        ? hardware_->MoveLeftGripper("close")
        : hardware_->MoveRightGripper("close");

    if (!gripper_ok)
    {
        publishFeedback(gh, TakeState::FAILED, "gripper_close_failed");
        return {false, "FAILED", "gripper_close_failed", ErrorCode::HARDWARE_ERROR};
    }

    if (!executor_tools::sleepInterruptible(std::chrono::milliseconds(2000), gh))
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
    

    // ── REPORTING_OCCUPANCY ───────────────────────────────────
    publishFeedback(gh, TakeState::REPORTING_OCCUPANCY);

    bool report_ok = knowledge_->update_world_state(
                        "robot", "",
                        hand, category_name + "_" + object_index);

    if (!report_ok)
    {
        publishFeedback(gh, TakeState::FAILED, "report_object_failed");
        return {false, "FAILED", "report_object_failed", ErrorCode::SERVICE_UNAVAILABLE};
    }

	// ── MOVING_BACKWARD ──────────────────────────────────────────
    publishFeedback(gh, TakeState::MOVING_BACKWARD);

    if (!visual_grasp_approach_->retreatFinalApproach(
            grasp_plan,
            [gh]() { return executor_tools::isGoalRunning(gh); }))
    {
        return {false, "FAILED", grasp_plan.message,
                executor_tools::isGoalCancelled(gh) ? ErrorCode::CANCELLED : ErrorCode::HARDWARE_ERROR};
    }

    // ── PLANNING_RETRACT ──────────────────────────────────────
    publishFeedback(gh, TakeState::PLANNING_RETRACT);

    const auto home = retractPose(arm_group);

    if (!hri_->Say("Planning retract"))
        publishFeedback(gh, TakeState::PLANNING_RETRACT, "say_failed");

    std::vector<double> reverse_waypoints;
    ok = visual_grasp_approach_->buildReverseTrajectory(
            arm_group,
            approach_joint_names,
            approach_waypoints,
            reverse_waypoints);

    if (ok)
    {
        joint_names = approach_joint_names;
        waypoints = reverse_waypoints;
        msg = "Using reversed approach trajectory for retract";
        RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
    }
    else
    {
        RCLCPP_WARN(node_->get_logger(),
            "Could not build reversed approach trajectory. Falling back to MoveIt retract planning with carried-object exclusion.");

        // Respaldo: si por alguna razon no se puede invertir la trayectoria,
        // usamos el plan de MoveIt con una exclusion local alrededor del objeto
        // agarrado para evitar falsos contactos con el gripper.
        auto retract_exclusion_pose = target_pose;
        RCLCPP_INFO(node_->get_logger(),
            "Planning retract fallback with carried-object exclusion center=[%.3f %.3f %.3f] radius_xy=%.3f height_z=%.3f",
            retract_exclusion_pose.pose.position.x,
            retract_exclusion_pose.pose.position.y,
            retract_exclusion_pose.pose.position.z,
            0.26,
            0.40);

        ok = manipulation_->PlanTrajectory(
                    home, arm_group, tip,
                    joint_names, waypoints, msg,
                    true, retract_exclusion_pose, 0.26, 0.40);

        if (!ok)
        {
            RCLCPP_WARN(node_->get_logger(),
                "Retract fallback planning failed with primary exclusion (%s). Retrying with wider carried-object exclusion radius_xy=%.3f height_z=%.3f",
                msg.c_str(),
                0.34,
                0.50);

            ok = manipulation_->PlanTrajectory(
                        home, arm_group, tip,
                        joint_names, waypoints, msg,
                        true, retract_exclusion_pose, 0.34, 0.50);
        }
    }

    if (!ok)
        return {false, "FAILED", msg, ErrorCode::PLANNING_FAILED};

    if (executor_tools::isGoalCancelled(gh))
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    // ── EXECUTING_RETRACT ─────────────────────────────────────
    publishFeedback(gh, TakeState::EXECUTING_RETRACT);

    ok = manipulation_->FollowTrajectory(
                arm_group, joint_names, waypoints, msg);

    if (!ok)
        return {false, "FAILED", msg, ErrorCode::HARDWARE_ERROR};

    // ── PREPARING_TRANSPORT ───────────────────────────────────
    publishFeedback(gh, TakeState::PREPARING_TRANSPORT);

    bool torso_ok = hardware_->MoveTorso(0.3);
    bool arm_ok   = (arm_group == "left_arm_group")
        ? hardware_->MoveLeftArm({
            TRANSPORT_POSE[0], TRANSPORT_POSE[1], TRANSPORT_POSE[2],
            TRANSPORT_POSE[3], TRANSPORT_POSE[4], TRANSPORT_POSE[5]})
        : hardware_->MoveRightArm({
            TRANSPORT_POSE[0], TRANSPORT_POSE[1], TRANSPORT_POSE[2],
            TRANSPORT_POSE[3], TRANSPORT_POSE[4], TRANSPORT_POSE[5]});

    if (!torso_ok || !arm_ok)
        return {false, "FAILED", "transport_pose_failed", ErrorCode::HARDWARE_ERROR};

    if (executor_tools::isGoalCancelled(gh))
        return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    // ── SUCCESS ───────────────────────────────────────────────
    publishFeedback(gh, TakeState::SUCCESS, arm_group);
    return {true, "SUCCESS", arm_group + "_take_completed", ErrorCode::NONE};
}

// ─────────────────────────────────────────────────────────────
//  parseArgument
// ─────────────────────────────────────────────────────────────
bool Take::parseArgument(
    const std::string& argument,
    std::string& out_name,
    std::string& out_index) const
{
    const std::size_t sep = argument.rfind('_');

    if (sep == std::string::npos || sep == 0 || sep + 1 == argument.size())
        return false;

    out_name  = argument.substr(0, sep);
    out_index = argument.substr(sep + 1);
    return true;
}

// ─────────────────────────────────────────────────────────────
//  jsonToPose
// ─────────────────────────────────────────────────────────────
std::optional<geometry_msgs::msg::PoseStamped> Take::jsonToPose(
    const json& data,
    rclcpp::Clock::SharedPtr clock)
{
    if (!data.is_array() || data.size() != 7)
        return std::nullopt;

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp    = clock->now();
    pose.header.frame_id = "base_link";

    pose.pose.position.x    = data[0].get<double>();
    pose.pose.position.y    = data[1].get<double>();
    pose.pose.position.z    = data[2].get<double>();
    pose.pose.orientation.x = data[3].get<double>();
    pose.pose.orientation.y = data[4].get<double>();
    pose.pose.orientation.z = data[5].get<double>();
    pose.pose.orientation.w = data[6].get<double>();

    return pose;
}

// ─────────────────────────────────────────────────────────────
//  selectArm
// ─────────────────────────────────────────────────────────────
bool Take::selectArm(
    std::string& arm_group,
    std::string& hand,
    const std::string& right_obj,
    const std::string& left_obj,
    const double y_coord) const
{
    const bool left_available  = enable_left_arm_  && (left_obj == "nothing");
    const bool right_available = enable_right_arm_ && (right_obj == "nothing");

    arm_group = (y_coord >= 0.0) ? "left_arm_group" : "right_arm_group";

    if (arm_group == "left_arm_group" && left_available) {
        hand = "left_hand";
        return true;
    } else if (arm_group == "left_arm_group" && !left_available) {
        arm_group = "right_arm_group";
    }

    if (arm_group == "right_arm_group" && right_available) {
        hand = "right_hand";
        return true;
    } else if (arm_group == "right_arm_group" && !right_available) {
        if (left_available) {
            arm_group = "left_arm_group";
            hand = "left_hand";
            return true;
        }
        return false;
    }

    return false;
}

// ─────────────────────────────────────────────────────────────
//  selectTip
// ─────────────────────────────────────────────────────────────
std::string Take::selectTip(
    const std::string& object_name,
    const std::string& arm_group) const
{
    const bool is_pinch = PINCH_OBJECTS.count(object_name) > 0;

    if (arm_group == "left_arm_group")
        return is_pinch ? "left_pinch_object_link" : "left_grab_object_link";
    else
        return is_pinch ? "right_pinch_object_link" : "right_grab_object_link";
}

// ─────────────────────────────────────────────────────────────
//  retractPose
// ─────────────────────────────────────────────────────────────
geometry_msgs::msg::PoseStamped Take::retractPose(
    const std::string& arm) const
{
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id    = "base_link";
    pose.pose.position.x    =  0.4;
    pose.pose.position.y    = (arm == "right_arm_group") ? -0.25 : 0.25;
    pose.pose.position.z    =  1.0;
    pose.pose.orientation.x =  0.0;
    pose.pose.orientation.y = -0.707;
    pose.pose.orientation.z =  0.0;
    pose.pose.orientation.w =  0.707;
    return pose;
}

void Take::MoveBase(double distance, double angle,
                         double linear_speed, double angular_speed)
{
    // duration needed to cover whichever is the "limiting" motion
    double linear_time  = (linear_speed  > 0.0) ? std::abs(distance / linear_speed)  : 0.0;
    double angular_time = (angular_speed > 0.0) ? std::abs(angle     / angular_speed) : 0.0;
    double duration_s   = std::max(linear_time, angular_time);

    double vy = (distance != 0.0) ? std::copysign(linear_speed, distance)  : 0.0;
    double wz = (angle    != 0.0) ? std::copysign(angular_speed, angle)   : 0.0;

    rclcpp::Rate rate(30.0);
    const auto   start    = node_->now();

    while (rclcpp::ok() &&
           (node_->now() - start).seconds() < duration_s)
    {
        hardware_->MoveBase(0.0, vy, wz);

        rate.sleep();
    }

    hardware_->MoveBase(0.0, 0.0, 0.0);
}

// ─────────────────────────────────────────────────────────────
//  publishFeedback
// ─────────────────────────────────────────────────────────────
void Take::publishFeedback(
    const std::shared_ptr<GoalHandle>& gh,
    TakeState                          state,
    const std::string&                 detail)
{
    if (!gh->is_active())
        return;

    std::string msg = "[take] " + stateName(state);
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
std::string Take::stateName(TakeState s)
{
    switch (s)
    {
        case TakeState::READY:               return "READY";
        case TakeState::GETTING_TARGET:      return "GETTING_TARGET";
        case TakeState::VERIFYING_VACANCY:   return "VERIFYING_VACANCY";
        case TakeState::PREPARING_EXTEND:    return "PREPARING_EXTEND";
        case TakeState::OPENNING_GRIPPER:    return "OPENNING_GRIPPER";
        case TakeState::PLANNING_EXTEND:     return "PLANNING_EXTEND";
        case TakeState::EXECUTING_EXTEND:    return "EXECUTING_EXTEND";
		case TakeState::MOVING_FORWARD:     return "MOVING_FORWARD";
        case TakeState::CLOSING_GRIPPER:     return "CLOSING_GRIPPER";
        case TakeState::REPORTING_OCCUPANCY: return "REPORTING_OCCUPANCY";
		case TakeState::MOVING_BACKWARD:        return "MOVING_BACKWARD";
        case TakeState::PLANNING_RETRACT:    return "PLANNING_RETRACT";
        case TakeState::EXECUTING_RETRACT:   return "EXECUTING_RETRACT";
        case TakeState::PREPARING_TRANSPORT: return "PREPARING_TRANSPORT";
        case TakeState::SUCCESS:             return "SUCCESS";
        case TakeState::FAILED:              return "FAILED";
        default:                             return "UNKNOWN";
    }
}
