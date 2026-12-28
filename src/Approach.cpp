#include "executor_tools/Approach.hpp"
#include "executor_tools/SkillUtils.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <thread>
#include <vector>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "hardware_tools/Hardware.hpp"
#include "navigation_tools/Navigation.hpp"
#include "vision_tools/Vision.hpp"

using namespace std::chrono_literals;

namespace {
constexpr double kReferenceConsistencyWarnM = 0.10;
constexpr double kObjectLateralSpeedMps = 0.05;
constexpr double kSafeDropFinalCorrectionToleranceM = 0.04;
constexpr double kSafeDropFinalCorrectionMaxM = 0.40;
constexpr double kSafeDropFinalCorrectionSpeedMps = 0.05;

std::string toLowerCopy(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

bool containsToken(const std::string &value, const std::string &token) {
    return toLowerCopy(value).find(token) != std::string::npos;
}

// Knowledge puede guardar objetos como "cutlery_1", "left_cutlery_1" o
// simplemente "cutlery"; normalizamos esas variantes antes de comparar.
std::string stripHandPrefix(const std::string &value) {
    if (value.rfind("left_", 0) == 0) {
        return value.substr(5);
    }
    if (value.rfind("right_", 0) == 0) {
        return value.substr(6);
    }
    return value;
}

std::string stripNumericSuffix(const std::string &value) {
    const auto sep = value.rfind('_');
    if (sep != std::string::npos && sep + 1 < value.size() &&
        std::all_of(value.begin() + sep + 1, value.end(),
                    [](unsigned char c) { return std::isdigit(c); })) {
        return value.substr(0, sep);
    }
    return value;
}

// Drop guarda en safe_drop_1 que objeto/mano motivaron el acercamiento.
// Approach usa este matcher para confirmar que esa mano sigue trayendo el
// mismo objeto antes de mover lateralmente la base.
bool objectTokenMatches(const std::string &expected, const std::string &held) {
    const std::string expected_norm = stripHandPrefix(toLowerCopy(expected));
    const std::string held_norm = stripHandPrefix(toLowerCopy(held));
    if (expected_norm.empty() || held_norm.empty() || held_norm == "nothing") {
        return false;
    }
    return expected_norm == held_norm ||
           expected_norm == stripNumericSuffix(held_norm) ||
           stripNumericSuffix(expected_norm) == held_norm;
}

bool isPersonCategory(const std::string &category) {
    return category == "customer" || category == "guest" ||
           category == "host" || category == "user" ||
           category == "person" || category == "anybody" ||
           category == "human" || category == "someone";
}

bool isPlausibleFacePose(const geometry_msgs::msg::PoseStamped &pose) {
    if (pose.header.frame_id.empty() || pose.header.frame_id == "base_link" ||
        pose.header.frame_id == "base_footprint") {
        return pose.pose.position.z >= 0.65 && pose.pose.position.z <= 2.30;
    }
    return true;
}

void parseTargetArgument(const std::string &argument,
                         std::string &category,
                         std::string &id) {
    const std::size_t sep = argument.rfind('_');
    if (sep != std::string::npos && sep + 1 < argument.size()) {
        const std::string suffix = argument.substr(sep + 1);
        const bool is_numeric = std::all_of(
            suffix.begin(), suffix.end(),
            [](unsigned char c) { return std::isdigit(c); });
        if (is_numeric || suffix == "last") {
            category = argument.substr(0, sep);
            id = suffix;
        } else {
            category = argument;
            id = "last";
        }
    } else {
        category = argument;
        id = "last";
    }

    if (category == "person" || category == "anybody" ||
        category == "human" || category == "someone") {
        category = "guest";
    }
}

bool isValidNavigationArray(const nlohmann::json &nav_array) {
    if (!nav_array.is_array() || nav_array.size() < 7) {
        return false;
    }
    for (std::size_t i = 0; i < 7; ++i) {
        if (nav_array[i].is_number() &&
            std::abs(nav_array[i].get<double>()) > 1e-6) {
            return true;
        }
    }
    return false;
}

nlohmann::json poseToJsonArray(const geometry_msgs::msg::Pose &pose) {
    return nlohmann::json::array({
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w
    });
}

nlohmann::json resolveTargetNavigation(
    const std::string &argument,
    std::string &category,
    std::string &id,
    const std::shared_ptr<Knowledge> &knowledge,
    const std::shared_ptr<Vision> &vision,
    const std::shared_ptr<Hardware> &hardware,
    const rclcpp::Logger &logger) {
    parseTargetArgument(argument, category, id);

    RCLCPP_INFO(logger, "[Approach] Querying Knowledge for key: %s%s%s",
                category.c_str(), id.empty() ? "" : "_", id.c_str());

    nlohmann::json nav_array =
        knowledge->get_world_state(category, id, "navigation");
    if (isValidNavigationArray(nav_array)) {
        return nav_array;
    }

    // Fallback 1: buscar por nombre o en otras categorías de personas dentro de world_state
    const nlohmann::json world = knowledge->get_world_state("world");
    if (world.is_object()) {
        const std::string norm_arg = toLowerCopy(argument);
        const std::string norm_cat = toLowerCopy(category);
        for (auto it = world.begin(); it != world.end(); ++it) {
            if (!it.value().is_object() || !it.value().contains(it.key())) {
                continue;
            }
            const auto &entries = it.value()[it.key()];
            if (!entries.is_array()) {
                continue;
            }
            for (auto rit = entries.rbegin(); rit != entries.rend(); ++rit) {
                if (!rit->is_object() || !rit->contains("navigation")) {
                    continue;
                }
                const auto &cand_nav = (*rit)["navigation"];
                if (!isValidNavigationArray(cand_nav)) {
                    continue;
                }
                const std::string cand_name =
                    rit->value("name", std::string(""));
                const bool name_matches =
                    !cand_name.empty() &&
                    (toLowerCopy(cand_name) == norm_arg ||
                     toLowerCopy(cand_name) == norm_cat);
                const bool generic_person_match =
                    isPersonCategory(category) && isPersonCategory(it.key());
                if (name_matches || generic_person_match) {
                    category = it.key();
                    id = std::to_string(rit->value("number", 1));
                    RCLCPP_INFO(
                        logger,
                        "[Approach] Resolved '%s' via Knowledge search -> %s_%s",
                        argument.c_str(), category.c_str(), id.c_str());
                    return cand_nav;
                }
            }
        }
    }

    // Fallback 2: Detección visual autónoma si Knowledge no tiene pose previa
    if (vision && category != "safe_drop") {
        if (isPersonCategory(category)) {
            RCLCPP_WARN(
                logger,
                "[Approach] No valid pose in Knowledge for '%s'; raising head and attempting direct visual person detection...",
                argument.c_str());
            if (hardware) {
                hardware->MoveHead({0.0, -0.15}, 3s);
                std::this_thread::sleep_for(300ms);
            }
            Vision::PersonDetection det;
            if (vision->DetectPersonPose(det) && det.success) {
                nav_array = poseToJsonArray(det.nav.pose);
                knowledge->update_world_state(
                    category, id.empty() ? "last" : id, "navigation",
                    nav_array.dump());
                RCLCPP_INFO(
                    logger,
                    "[Approach] Direct visual person detection succeeded for '%s'",
                    argument.c_str());
                return nav_array;
            }
        } else {
            RCLCPP_WARN(
                logger,
                "[Approach] No valid pose in Knowledge for '%s'; attempting direct visual object detection...",
                argument.c_str());
            geometry_msgs::msg::PoseStamped pose, nav;
            std::string detected_name;
            if (vision->GetOwlPose(category, pose, nav, detected_name)) {
                nav_array = poseToJsonArray(nav.pose);
                RCLCPP_INFO(
                    logger,
                    "[Approach] Direct visual object detection succeeded for '%s' (%s)",
                    argument.c_str(), detected_name.c_str());
                return nav_array;
            }
        }
    }

    return nlohmann::json();
}
}

// =========================================================
// Constructor
// =========================================================
Approach::Approach(const rclcpp::Node::SharedPtr &node,
                   const std::shared_ptr<Hardware> &hardware,
                   const std::shared_ptr<Vision> &vision,
                   const std::shared_ptr<Knowledge> &knowledge,
                   const std::shared_ptr<Navigation> &navigation) 
    : node_(node), hardware_(hardware), vision_(vision), 
      knowledge_(knowledge), navigation_(navigation)
{
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    navigation_status_sub_ =
        node_->create_subscription<actionlib_msgs::msg::GoalStatus>(
            "/navigation/status",
            rclcpp::QoS(10).durability_volatile(),
            std::bind(&Approach::navigationStatusCallback,
                      this,
                      std::placeholders::_1));
    collision_risk_sub_ =
        node_->create_subscription<std_msgs::msg::Bool>(
            "/navigation/navigation/potential_fields/collision_risk",
            rclcpp::SensorDataQoS(),
            std::bind(&Approach::collisionRiskCallback,
                      this,
                      std::placeholders::_1));
    collision_risk_global_sub_ =
        node_->create_subscription<std_msgs::msg::Bool>(
            "/navigation/potential_fields/collision_risk",
            rclcpp::SensorDataQoS(),
            std::bind(&Approach::collisionRiskCallback,
                      this,
                      std::placeholders::_1));
    simple_move_status_sub_ =
        node_->create_subscription<actionlib_msgs::msg::GoalStatus>(
            "/navigation/simple_move/goal_reached",
            rclcpp::QoS(10).durability_volatile(),
            std::bind(&Approach::simpleMoveStatusCallback,
                      this,
                      std::placeholders::_1));

    nav_stop_pub_ =
        node_->create_publisher<std_msgs::msg::Empty>(
            "/navigation/stop", rclcpp::QoS(10));
    simple_move_stop_pub_ =
        node_->create_publisher<std_msgs::msg::Empty>(
            "/navigation/simple_move/stop", rclcpp::QoS(10));
    nav_ctrl_stop_pub_ =
        node_->create_publisher<std_msgs::msg::Bool>(
            "/navigation/navigation_ctrl/stop", rclcpp::QoS(10));

    auto declare_or_get_double = [this](const std::string &name,
                                        double default_value) {
        if (!node_->has_parameter(name)) {
            node_->declare_parameter<double>(name, default_value);
        }
        return node_->get_parameter(name).as_double();
    };

    auto declare_or_get_string = [this](const std::string &name,
                                        const std::string &default_value) {
        if (!node_->has_parameter(name)) {
            node_->declare_parameter<std::string>(name, default_value);
        }
        return node_->get_parameter(name).as_string();
    };

    auto declare_or_get_bool = [this](const std::string &name,
                                      bool default_value) {
        if (!node_->has_parameter(name)) {
            node_->declare_parameter<bool>(name, default_value);
        }
        return node_->get_parameter(name).as_bool();
    };

    object_lateral_offset_m_ =
        declare_or_get_double("approach.object_lateral_offset_m", 0.18);
    centered_y_threshold_m_ =
        declare_or_get_double("approach.centered_y_threshold_m", 0.15);
    person_distance_m_ =
        declare_or_get_double("approach.person_distance_m", 0.80);
    person_partial_distance_m_ =
        declare_or_get_double("approach.person_partial_distance_m", 2.5);
    person_partial_min_remaining_m_ =
        declare_or_get_double("approach.person_partial_min_remaining_m", person_distance_m_);
    person_partial_timeout_s_ =
        declare_or_get_double("approach.person_partial_timeout_s", 45.0);
    preferred_arm_ =
        declare_or_get_string("approach.preferred_arm", "left");
    enable_right_arm_ =
        declare_or_get_bool("approach.enable_right_arm", false);
    enable_left_arm_ =
        declare_or_get_bool("approach.enable_left_arm", true);
}

// =========================================================
// run (Extracción, Proyección y Navegación Bloqueante)
// =========================================================
Result Approach::run(const std::string &argument,
                     const std::shared_ptr<GoalHandle> &gh) 
{
  if (executor_tools::isGoalCancelled(gh))
    return {false, "FAILED", "goal_handle_inactive", ErrorCode::CANCELLED};

  publishFeedback(gh, ApproachState::READY, argument);

  if (argument.empty()) {
    publishFeedback(gh, ApproachState::FAILED, "empty_argument");
    return {false, "FAILED", "empty_argument", ErrorCode::INVALID_ARGUMENT};
  }

  // ── STEP 1 & 2: PARSEO DINÁMICO Y RESOLUCIÓN DE OBJETIVO ──────
  publishFeedback(gh, ApproachState::LOADING, argument);

  std::string category = "";
  std::string id = "";
  nlohmann::json nav_array = resolveTargetNavigation(
      argument, category, id, knowledge_, vision_, hardware_, node_->get_logger());

  if (!isValidNavigationArray(nav_array)) {
      RCLCPP_ERROR(node_->get_logger(), 
                   "[Approach] Empty or invalid navigation array for target: %s_%s", 
                   category.c_str(), id.c_str());
      publishFeedback(gh, ApproachState::FAILED, "invalid_knowledge_data");
      return {false, "FAILED", "invalid_knowledge_data", ErrorCode::NOT_FOUND};
  }

  // ── STEP 3: CONSTRUCCIÓN DEL MENSAJE LOCAL (base_link) ────────
  geometry_msgs::msg::PoseStamped local_pose;
  local_pose.header.frame_id = "base_link";
  local_pose.header.stamp = rclcpp::Time(0);

  geometry_msgs::msg::PoseStamped global_pose;
  try {
      local_pose.pose.position.x = nav_array[0].get<double>();
      local_pose.pose.position.y = nav_array[1].get<double>();
      local_pose.pose.position.z = nav_array[2].get<double>();
      local_pose.pose.orientation.x = nav_array[3].get<double>();
      local_pose.pose.orientation.y = nav_array[4].get<double>();
      local_pose.pose.orientation.z = nav_array[5].get<double>();
      local_pose.pose.orientation.w = nav_array[6].get<double>();
  } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(node_->get_logger(), "[Approach] TF translation crashed: %s", ex.what());
      publishFeedback(gh, ApproachState::FAILED, "tf_transform_error");
      return {false, "FAILED", "tf_transform_error", ErrorCode::TF_ERROR};
  } catch (const std::exception &ex) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[Approach] Invalid navigation data for target %s_%s: %s",
                   category.c_str(), id.c_str(), ex.what());
      publishFeedback(gh, ApproachState::FAILED, "invalid_knowledge_data");
      return {false, "FAILED", "invalid_knowledge_data", ErrorCode::NOT_FOUND};
  }

  RCLCPP_INFO(node_->get_logger(),
              "[Approach] Knowledge navigation interpreted in base_link: x=%.3f y=%.3f z=%.3f",
              local_pose.pose.position.x,
              local_pose.pose.position.y,
              local_pose.pose.position.z);

  // ── STEP 4: TRANSFORMACIÓN A MAPA PARA NAVEGACIÓN ─────────────
  try {
      global_pose = tf_buffer_->transform(local_pose, "map", 500ms);
      global_pose.header.stamp = node_->now();
  } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(node_->get_logger(), "[Approach] TF translation crashed: %s", ex.what());
      publishFeedback(gh, ApproachState::FAILED, "tf_transform_error");
      return {false, "FAILED", "tf_transform_error", ErrorCode::TF_ERROR};
  }

  try {
      auto map_pose_now = global_pose;
      map_pose_now.header.stamp = rclcpp::Time(0);
      const auto base_roundtrip =
          tf_buffer_->transform(map_pose_now, "base_link", 200ms);
      const double roundtrip_dx =
          base_roundtrip.pose.position.x - local_pose.pose.position.x;
      const double roundtrip_dy =
          base_roundtrip.pose.position.y - local_pose.pose.position.y;
      const double roundtrip_error =
          std::sqrt(roundtrip_dx * roundtrip_dx + roundtrip_dy * roundtrip_dy);

      if (roundtrip_error > kReferenceConsistencyWarnM) {
          RCLCPP_WARN(node_->get_logger(),
                      "[Approach] Reference mismatch at start: base->map->base error %.3f m",
                      roundtrip_error);
      } else {
          RCLCPP_INFO(node_->get_logger(),
                      "[Approach] Reference check OK at start: base->map->base error %.3f m",
                      roundtrip_error);
      }
  } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN(node_->get_logger(),
                  "[Approach] Could not run initial base/map reference check: %s",
                  ex.what());
  }

  RCLCPP_INFO(node_->get_logger(), "=================================================");
  RCLCPP_INFO(node_->get_logger(), "[Approach] TARGET REFERENCES READY");
  RCLCPP_INFO(node_->get_logger(), "-> Base Target X/Y: %.3f / %.3f m",
              local_pose.pose.position.x,
              local_pose.pose.position.y);
  RCLCPP_INFO(node_->get_logger(), "-> Map Target X/Y:  %.3f / %.3f m",
              global_pose.pose.position.x,
              global_pose.pose.position.y);
  RCLCPP_INFO(node_->get_logger(), "=================================================");

  // ── STEP 5: EJECUCIÓN ASÍNCRONA Y FEEDBACK DE NAVEGACIÓN ─────
  publishFeedback(gh, ApproachState::APPROACHING, "Publishing navigation goal via tool...");

  RCLCPP_INFO(
    node_->get_logger(),
    "[Approach] Sending navigation goal:"
    "\n  frame_id = %s"
    "\n  stamp    = %.3f"
    "\n  x        = %.3f"
    "\n  y        = %.3f"
    "\n  z        = %.3f"
    "\n  qx qy qz qw = %.3f %.3f %.3f %.3f",
    global_pose.header.frame_id.c_str(),
    rclcpp::Time(global_pose.header.stamp).seconds(),
    global_pose.pose.position.x,
    global_pose.pose.position.y,
    global_pose.pose.position.z,
    global_pose.pose.orientation.x,
    global_pose.pose.orientation.y,
    global_pose.pose.orientation.z,
    global_pose.pose.orientation.w);

  const bool is_person_target = isPersonCategory(category);
  const bool is_safe_drop_target = category == "safe_drop";
  const bool is_object_target = isObjectTarget(category, id);

  geometry_msgs::msg::PoseStamped global_manip_pose;
  bool has_global_manip_pose = false;
  if (is_object_target && knowledge_) {
      const auto manip_array = knowledge_->get_world_state(category, id, "manipulation");
      if (isValidNavigationArray(manip_array)) {
          geometry_msgs::msg::PoseStamped local_manip;
          local_manip.header.frame_id = "base_link";
          local_manip.header.stamp = rclcpp::Time(0);
          local_manip.pose.position.x = manip_array[0].get<double>();
          local_manip.pose.position.y = manip_array[1].get<double>();
          local_manip.pose.position.z = manip_array[2].get<double>();
          local_manip.pose.orientation.x = manip_array[3].get<double>();
          local_manip.pose.orientation.y = manip_array[4].get<double>();
          local_manip.pose.orientation.z = manip_array[5].get<double>();
          local_manip.pose.orientation.w = manip_array[6].get<double>();
          try {
              global_manip_pose = tf_buffer_->transform(local_manip, "map", 500ms);
              global_manip_pose.header.stamp = node_->now();
              has_global_manip_pose = true;
          } catch (const tf2::TransformException &ex) {
              RCLCPP_WARN(node_->get_logger(),
                          "[Approach] Could not transform initial object manipulation pose to map: %s",
                          ex.what());
          }
      }
  }

  // Para persona, global_pose ya tiene el offset de approach.person_distance_m (default 0.80m)
  // frente a la persona (NavPose(pose, person_distance_m)), por lo que una tolerancia de 0.20m
  // al goal deja al robot cerca de la distancia configurada sin invadir su espacio.
  // Para objetos y safe_drop, el goal de navegacion ya tiene offset de 0.30m,
  // por lo que usamos 0.08m para evitar salir inmediatamente por TF fallback sin avanzar en X.
  const double kArrivalTolerance =
      is_person_target
          ? 0.20
          : ((is_safe_drop_target || is_object_target) ? 0.08 : 0.35);

  geometry_msgs::msg::PoseStamped odom_goal_pose;
  bool has_odom_goal = false;
  if (is_person_target) {
      try {
          local_pose.header.stamp = rclcpp::Time(0);
          odom_goal_pose = tf_buffer_->transform(local_pose, "odom", 500ms);
          odom_goal_pose.header.stamp = node_->now();
          has_odom_goal = true;
      } catch (const tf2::TransformException &ex) {
          RCLCPP_WARN(node_->get_logger(),
                      "[Approach] Could not transform fixed person goal to odom: %s",
                      ex.what());
      }
  }

  const double initial_local_distance =
      std::hypot(local_pose.pose.position.x, local_pose.pose.position.y);
  if (is_person_target && initial_local_distance <= kArrivalTolerance) {
      RCLCPP_INFO(
          node_->get_logger(),
          "[Approach] Target person '%s' already within arrival tolerance (%.3f m <= %.3f m); approach not needed, orienting in place.",
          argument.c_str(), initial_local_distance, kArrivalTolerance);
      std::string orient_detail;
      confirmAndOrientToPerson(category, id, global_pose, gh, false, orient_detail);
      std::string detail = "already_within_person_tolerance; approach_not_needed_already_close";
      if (!orient_detail.empty()) {
          detail += "; " + orient_detail;
      }
      publishFeedback(gh, ApproachState::SUCCESS, detail);
      return {true, "SUCCESS", detail, ErrorCode::NONE};
  }

  auto waitHeadStable = [this, &gh](double target_pan, double target_tilt, int max_wait_ms = 800) {
      if (!hardware_) {
          return;
      }
      hardware_->MoveHead({target_pan, target_tilt}, 3s);
      if (!executor_tools::sleepInterruptible(350ms, gh)) {
          return;
      }
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::milliseconds(max_wait_ms);
      double prev_pan = hardware_->GetCurrentPose("head", 0);
      double prev_tilt = hardware_->GetCurrentPose("head", 1);
      int stable_samples = 0;
      while (executor_tools::isGoalRunning(gh) && std::chrono::steady_clock::now() < deadline) {
          if (!executor_tools::sleepInterruptible(50ms, gh)) {
              return;
          }
          const double cur_pan = hardware_->GetCurrentPose("head", 0);
          const double cur_tilt = hardware_->GetCurrentPose("head", 1);
          const double delta =
              std::max(std::abs(cur_pan - prev_pan), std::abs(cur_tilt - prev_tilt));
          const double goal_err =
              std::max(std::abs(cur_pan - target_pan), std::abs(cur_tilt - target_tilt));
          if (delta < 0.015 && goal_err < 0.12) {
              if (++stable_samples >= 2) {
                  return;
              }
          } else {
              stable_samples = 0;
          }
          prev_pan = cur_pan;
          prev_tilt = cur_tilt;
      }
  };

  auto updatePersonKnowledgeFromMapGoal =
      [this, &category, &id](const geometry_msgs::msg::PoseStamped &map_goal) {
          if (!knowledge_) {
              return;
          }
          try {
              auto map_pose_now = map_goal;
              map_pose_now.header.stamp = rclcpp::Time(0);
              const auto remaining_in_base =
                  tf_buffer_->transform(map_pose_now, "base_link", 200ms);
              const auto updated_json = poseToJsonArray(remaining_in_base.pose);
              knowledge_->update_world_state(
                  category, id.empty() ? "last" : id, "navigation",
                  updated_json.dump());
          } catch (const tf2::TransformException &ex) {
              RCLCPP_WARN(
                  node_->get_logger(),
                  "[Approach] Could not refresh remaining person goal in Knowledge: %s",
                  ex.what());
          }
      };

  // Para personas lejanas (> 1.50 m al punto de standoff, ~2.30 m a la persona),
  // la estimacion inicial de profundidad suele sobreestimar la distancia o tomar
  // puntos de la pared detras de la persona. Hacemos una primera etapa que se
  // detiene antes de entrar en la zona de obstaculos de la persona para
  // re-detectarla visualmente a corta-media distancia y corregir el goal final.
  constexpr double kTwoStagePersonThresholdM = 1.50;
  bool in_person_stage1 = false;
  geometry_msgs::msg::PoseStamped active_goal_pose = global_pose;
  geometry_msgs::msg::PoseStamped active_odom_goal_pose = odom_goal_pose;
  bool has_active_odom_goal = has_odom_goal;

  if (is_person_target && initial_local_distance > kTwoStagePersonThresholdM) {
      const double stage1_backoff_m =
          std::clamp(initial_local_distance * 0.35, 0.65, 1.00);
      const double stage1_dist =
          std::max(0.50, initial_local_distance - stage1_backoff_m);
      const double ratio = stage1_dist / initial_local_distance;

      geometry_msgs::msg::PoseStamped stage1_local_pose = local_pose;
      stage1_local_pose.header.stamp = rclcpp::Time(0);
      stage1_local_pose.pose.position.x = local_pose.pose.position.x * ratio;
      stage1_local_pose.pose.position.y = local_pose.pose.position.y * ratio;
      stage1_local_pose.pose.position.z = 0.0;

      try {
          active_goal_pose = tf_buffer_->transform(stage1_local_pose, "map", 500ms);
          active_goal_pose.header.stamp = node_->now();
          in_person_stage1 = true;
          try {
              stage1_local_pose.header.stamp = rclcpp::Time(0);
              active_odom_goal_pose =
                  tf_buffer_->transform(stage1_local_pose, "odom", 500ms);
              active_odom_goal_pose.header.stamp = node_->now();
              has_active_odom_goal = true;
          } catch (const tf2::TransformException &) {
              has_active_odom_goal = false;
          }
          RCLCPP_INFO(
              node_->get_logger(),
              "[Approach] Far person target (initial_goal_dist=%.2f m > %.2f m): starting Stage 1 approach to %.2f m (backoff %.2f m before final goal) to refine pose.",
              initial_local_distance, kTwoStagePersonThresholdM, stage1_dist, stage1_backoff_m);
      } catch (const tf2::TransformException &ex) {
          RCLCPP_WARN(
              node_->get_logger(),
              "[Approach] Could not transform Stage 1 person pose to map (%s); using direct goal.",
              ex.what());
          active_goal_pose = global_pose;
          active_odom_goal_pose = odom_goal_pose;
          has_active_odom_goal = has_odom_goal;
          in_person_stage1 = false;
      }
  }

  auto transitionFromPersonStage1 =
      [&](bool stopped_by_obstacle, std::string &out_finish_detail) -> bool {
          stopNavigation();
          in_person_stage1 = false;

          if (stopped_by_obstacle) {
              RCLCPP_INFO(
                  node_->get_logger(),
                  "[Approach] Stage 1 stopped due to obstacle in front of robot; person is already close, orienting in place.");
              std::string orient_detail;
              confirmAndOrientToPerson(category, id, global_pose, gh, false, orient_detail);
              out_finish_detail = "person_obstacle_confirmed; stage1_obstacle";
              if (!orient_detail.empty()) {
                  out_finish_detail += "; " + orient_detail;
              }
              return true;
          }

          // Orientar hacia la direccion esperada de la persona antes de re-detectar
          double rem_dist_to_final = 0.0;
          try {
              auto map_pose_now = global_pose;
              map_pose_now.header.stamp = rclcpp::Time(0);
              const auto final_in_base =
                  tf_buffer_->transform(map_pose_now, "base_link", 150ms);
              rem_dist_to_final = std::hypot(
                  final_in_base.pose.position.x, final_in_base.pose.position.y);
              if (rem_dist_to_final > 0.12) {
                  const double yaw_to_final = std::atan2(
                      final_in_base.pose.position.y, final_in_base.pose.position.x);
                  if (std::abs(yaw_to_final) > 0.12) {
                      rotateBaseInPlace(yaw_to_final, gh);
                  }
              }
          } catch (const tf2::TransformException &) {
          }

          if (node_->has_parameter("approach.person_distance_m")) {
              person_distance_m_ =
                  node_->get_parameter("approach.person_distance_m").as_double();
          }

          bool re_detected = false;
          Vision::PersonDetection stage1_det;
          if (vision_ && executor_tools::isGoalRunning(gh)) {
              publishFeedback(gh, ApproachState::APPROACHING,
                              "stage1_reached_refining_person_pose");
              waitHeadStable(0.0, -0.15, 800);
              re_detected =
                  vision_->DetectPersonPose(stage1_det, 2s) && stage1_det.success;
              if (!re_detected && executor_tools::isGoalRunning(gh)) {
                  waitHeadStable(0.0, 0.0, 600);
                  re_detected =
                      vision_->DetectPersonPose(stage1_det, 2s) && stage1_det.success;
              }
          }

          if (re_detected) {
              const double person_dist = std::hypot(
                  stage1_det.pose.pose.position.x,
                  stage1_det.pose.pose.position.y);
              const double person_yaw = std::atan2(
                  stage1_det.pose.pose.position.y,
                  stage1_det.pose.pose.position.x);
              const double max_plausible_dist =
                  std::max(2.2, rem_dist_to_final + person_distance_m_ + 0.55);

              RCLCPP_INFO(
                  node_->get_logger(),
                  "[Approach] Stage 1 visual re-detection: person_dist=%.2f m yaw=%.2f rad (desired=%.2f m, max_plausible=%.2f m)",
                  person_dist, person_yaw, person_distance_m_, max_plausible_dist);

              if (person_dist <= person_distance_m_ + 0.20) {
                  if (std::abs(person_yaw) > 0.10) {
                      rotateBaseInPlace(person_yaw, gh);
                  }
                  if (hardware_) {
                      if (isPlausibleFacePose(stage1_det.pose)) {
                          hardware_->LookAt(stage1_det.pose);
                      } else {
                          RCLCPP_WARN(
                              node_->get_logger(),
                              "[Approach] Skipping Stage 1 LookAt on implausible face pose frame='%s' pos=[%.3f %.3f %.3f]; keeping head forward",
                              stage1_det.pose.header.frame_id.c_str(),
                              stage1_det.pose.pose.position.x,
                              stage1_det.pose.pose.position.y,
                              stage1_det.pose.pose.position.z);
                          hardware_->MoveHead({0.0, -0.10}, 3s);
                      }
                  }
                  if (knowledge_) {
                      const auto updated_nav = poseToJsonArray(stage1_det.nav.pose);
                      knowledge_->update_world_state(
                          category, id.empty() ? "last" : id, "navigation",
                          updated_nav.dump());
                  }
                  out_finish_detail = "arrived_by_tf_fallback; stage1_already_at_target_distance";
                  return true;
              }

              if (person_dist <= max_plausible_dist) {
                  try {
                      auto refined_local = stage1_det.nav;
                      refined_local.header.frame_id = "base_link";
                      refined_local.header.stamp = rclcpp::Time(0);
                      global_pose = tf_buffer_->transform(refined_local, "map", 500ms);
                      global_pose.header.stamp = node_->now();
                      try {
                          refined_local.header.stamp = rclcpp::Time(0);
                          odom_goal_pose =
                              tf_buffer_->transform(refined_local, "odom", 500ms);
                          odom_goal_pose.header.stamp = node_->now();
                          has_odom_goal = true;
                      } catch (const tf2::TransformException &) {
                          has_odom_goal = false;
                      }
                      if (knowledge_) {
                          const auto updated_nav = poseToJsonArray(stage1_det.nav.pose);
                          knowledge_->update_world_state(
                              category, id.empty() ? "last" : id, "navigation",
                              updated_nav.dump());
                      }
                      RCLCPP_INFO(
                          node_->get_logger(),
                          "[Approach] Stage 1 updated final person goal in map to [%.3f, %.3f]",
                          global_pose.pose.position.x, global_pose.pose.position.y);
                  } catch (const tf2::TransformException &ex) {
                      RCLCPP_WARN(
                          node_->get_logger(),
                          "[Approach] Stage 1 could not transform refined person nav pose: %s",
                          ex.what());
                  }
              } else {
                  RCLCPP_WARN(
                      node_->get_logger(),
                      "[Approach] Stage 1 visual detection jumped too far (%.2f m > %.2f m, likely background wall); ignoring depth update.",
                      person_dist, max_plausible_dist);
              }
          } else {
              // Si no pudimos confirmar visualmente en Stage 1 y el goal venia de lejos,
              // recortamos 0.25 m al tramo restante para no invadir el espacio de la
              // persona en caso de sobreestimacion inicial.
              try {
                  auto map_pose_now = global_pose;
                  map_pose_now.header.stamp = rclcpp::Time(0);
                  auto rem_in_base =
                      tf_buffer_->transform(map_pose_now, "base_link", 200ms);
                  const double rem_d = std::hypot(
                      rem_in_base.pose.position.x, rem_in_base.pose.position.y);
                  if (rem_d <= 0.35) {
                      std::string orient_detail;
                      confirmAndOrientToPerson(category, id, global_pose, gh, false,
                                               orient_detail);
                      out_finish_detail = "arrived_by_tf_fallback; stage1_close_enough_without_redetect";
                      return true;
                  }
                  const double safe_rem_d = std::max(0.25, rem_d - 0.25);
                  const double scale = safe_rem_d / rem_d;
                  rem_in_base.pose.position.x *= scale;
                  rem_in_base.pose.position.y *= scale;
                  rem_in_base.header.stamp = rclcpp::Time(0);
                  global_pose = tf_buffer_->transform(rem_in_base, "map", 300ms);
                  global_pose.header.stamp = node_->now();
                  try {
                      rem_in_base.header.stamp = rclcpp::Time(0);
                      odom_goal_pose =
                          tf_buffer_->transform(rem_in_base, "odom", 300ms);
                      odom_goal_pose.header.stamp = node_->now();
                      has_odom_goal = true;
                  } catch (const tf2::TransformException &) {
                      has_odom_goal = false;
                  }
              } catch (const tf2::TransformException &) {
              }
          }

          active_goal_pose = global_pose;
          active_odom_goal_pose = odom_goal_pose;
          has_active_odom_goal = has_odom_goal;
          clearCollisionRiskFlag();
          resetNavigationStatus();
          navigation_->Go(active_goal_pose);
          return false;
      };

  resetNavigationStatus();
  navigation_->Go(active_goal_pose);

  auto start_nav_time = std::chrono::steady_clock::now();
  const auto kMaxNavDuration = 90s;
  int last_reported_nav_status = -2;
  std::string last_reported_nav_text;

  RCLCPP_INFO(node_->get_logger(),
              "[Approach] Entering tracking loop. Monitoring navigation status and distance to goal...");

  while (executor_tools::isGoalRunning(gh)) {
      const auto nav_status = navigationStatusSnapshot();

      if (nav_status.has_status &&
          (nav_status.code != last_reported_nav_status ||
           nav_status.text != last_reported_nav_text)) {
          std::string detail = std::string("navigation_status=") +
                               navigationStatusName(nav_status.code);
          if (!nav_status.text.empty()) {
              detail += ": " + nav_status.text;
          }
          publishFeedback(gh, ApproachState::APPROACHING, detail);
          last_reported_nav_status = nav_status.code;
          last_reported_nav_text = nav_status.text;
      }

      if (nav_status.done) {
          {
              RCLCPP_INFO(
              node_->get_logger(),
              "[Approach] nav_status.done=true"
              " code=%d (%s)"
              " success=%d"
              " text='%s'",
              nav_status.code,
              navigationStatusName(nav_status.code),
              nav_status.success,
              nav_status.text.c_str());
              std::lock_guard<std::mutex> lock(navigation_status_mutex_);
              waiting_navigation_status_ = false;
          }

          std::string detail = std::string("navigation_status=") +
                               navigationStatusName(nav_status.code);
          if (!nav_status.text.empty()) {
              detail += ": " + nav_status.text;
          }

	          if (nav_status.success) {
	              RCLCPP_INFO(node_->get_logger(),
	                          "[Approach] Navigation reported success: %s",
	                          detail.c_str());
                  if (is_person_target) {
                      if (in_person_stage1) {
                          std::string stage1_finish_detail;
                          if (transitionFromPersonStage1(false, stage1_finish_detail)) {
                              publishFeedback(gh, ApproachState::SUCCESS, stage1_finish_detail);
                              return {true, "SUCCESS", stage1_finish_detail, ErrorCode::NONE};
                          }
                          continue;
                      }
                      stopNavigation();
                      std::string orient_detail;
                      confirmAndOrientToPerson(category, id, global_pose, gh, false,
                                               orient_detail);
                      if (!orient_detail.empty()) {
                          detail += "; " + orient_detail;
                      }
                      publishFeedback(gh, ApproachState::SUCCESS, detail);
                      return {true, "SUCCESS", detail, ErrorCode::NONE};
                  }
	              std::string final_correction_detail;
	              if (!applySafeDropFinalCorrection(category, id, global_pose, gh,
	                                                final_correction_detail)) {
	                  return {false, "FAILED", final_correction_detail, ErrorCode::NAVIGATION_FAILED};
	              }
	              if (!final_correction_detail.empty()) {
	                  detail += "; " + final_correction_detail;
	              }
	              std::string lateral_detail;
	              if (!applyObjectLateralAdjustment(category, id, global_pose, gh,
	                                                lateral_detail)) {
	                  return {false, "FAILED", lateral_detail, ErrorCode::NAVIGATION_FAILED};
	              }
              if (!lateral_detail.empty()) {
                  detail += "; " + lateral_detail;
              }
              if (is_object_target && has_global_manip_pose && knowledge_) {
                  try {
                      auto map_manip_now = global_manip_pose;
                      map_manip_now.header.stamp = rclcpp::Time(0);
                      const auto updated_manip_base =
                          tf_buffer_->transform(map_manip_now, "base_link", 200ms);
                      const auto updated_json = poseToJsonArray(updated_manip_base.pose);
                      knowledge_->update_world_state(
                          category, id.empty() ? "last" : id, "manipulation",
                          updated_json.dump());
                      RCLCPP_INFO(
                          node_->get_logger(),
                          "[Approach] Updated object manipulation pose in base_link after approach: x=%.3f y=%.3f z=%.3f",
                          updated_manip_base.pose.position.x,
                          updated_manip_base.pose.position.y,
                          updated_manip_base.pose.position.z);
                  } catch (const tf2::TransformException &ex) {
                      RCLCPP_WARN(
                          node_->get_logger(),
                          "[Approach] Could not update object manipulation pose in Knowledge: %s",
                          ex.what());
                  }
              }
              publishFeedback(gh, ApproachState::SUCCESS, detail);
              return {true, "SUCCESS", detail, ErrorCode::NONE};
          }

          if (is_person_target) {
              double rem_final_dist = 999.0;
              try {
                  const auto tf_robot =
                      tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero, 50ms);
                  rem_final_dist = std::hypot(
                      global_pose.pose.position.x - tf_robot.transform.translation.x,
                      global_pose.pose.position.y - tf_robot.transform.translation.y);
              } catch (const tf2::TransformException &) {
              }

              if (in_person_stage1 && rem_final_dist <= 1.60) {
                  std::string stage1_finish_detail;
                  if (transitionFromPersonStage1(nav_status.collision_risk, stage1_finish_detail)) {
                      publishFeedback(gh, ApproachState::SUCCESS, stage1_finish_detail);
                      return {true, "SUCCESS", stage1_finish_detail, ErrorCode::NONE};
                  }
                  continue;
              }

              if (rem_final_dist <= 1.15) {
                  RCLCPP_INFO(
                      node_->get_logger(),
                      "[Approach] Navigation aborted near person goal (rem_dist=%.3f m, %s); stopping and orienting to person instead of replanning.",
                      rem_final_dist, detail.c_str());
                  stopNavigation();
                  std::string orient_detail;
                  confirmAndOrientToPerson(category, id, global_pose, gh, false, orient_detail);
                  std::string ok_detail = "person_obstacle_confirmed: " + orient_detail;
                  publishFeedback(gh, ApproachState::SUCCESS, ok_detail);
                  return {true, "SUCCESS", ok_detail, ErrorCode::NONE};
              }

              RCLCPP_WARN(
                  node_->get_logger(),
                  "[Approach] Full navigation failed for person '%s' at rem_dist=%.2f m (%s); updating remaining pose in Knowledge and falling back to runPartial...",
                  argument.c_str(), rem_final_dist, detail.c_str());
              updatePersonKnowledgeFromMapGoal(global_pose);
              return runPartial(argument, gh);
          }

          RCLCPP_ERROR(node_->get_logger(),
                       "[Approach] Navigation reported failure: %s",
                       detail.c_str());
          publishFeedback(gh, ApproachState::FAILED, detail);
          return {false, "FAILED", detail, ErrorCode::NAVIGATION_FAILED};
      }

      try {
          auto tf_robot = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero, 50ms);
          double current_rx = tf_robot.transform.translation.x;
          double current_ry = tf_robot.transform.translation.y;

          double dx = active_goal_pose.pose.position.x - current_rx;
          double dy = active_goal_pose.pose.position.y - current_ry;
          double distance_to_goal = std::sqrt(dx * dx + dy * dy);

          double odom_distance_to_goal = distance_to_goal;
          if (is_person_target && has_active_odom_goal) {
              try {
                  const auto tf_robot_odom = tf_buffer_->lookupTransform(
                      "odom", "base_link", tf2::TimePointZero, 50ms);
                  const double odx = active_odom_goal_pose.pose.position.x -
                                     tf_robot_odom.transform.translation.x;
                  const double ody = active_odom_goal_pose.pose.position.y -
                                     tf_robot_odom.transform.translation.y;
                  odom_distance_to_goal = std::hypot(odx, ody);
              } catch (const tf2::TransformException &) {
              }
          }

          const double effective_distance =
              is_person_target ? std::min(distance_to_goal, odom_distance_to_goal)
                               : distance_to_goal;

          const double final_map_distance =
              std::hypot(global_pose.pose.position.x - current_rx,
                         global_pose.pose.position.y - current_ry);

          auto map_pose_now = active_goal_pose;
          map_pose_now.header.stamp = rclcpp::Time(0);
          const auto target_in_base =
              tf_buffer_->transform(map_pose_now, "base_link", 50ms);
          const double base_projected_distance =
              std::sqrt(target_in_base.pose.position.x *
                            target_in_base.pose.position.x +
                        target_in_base.pose.position.y *
                            target_in_base.pose.position.y);
          const double reference_distance_error =
              std::abs(distance_to_goal - base_projected_distance);

          RCLCPP_INFO_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 2000,
              "[Approach] Reference check: map_dist=%.3f m odom_dist=%.3f m base_projected_dist=%.3f m diff=%.3f m",
              distance_to_goal, odom_distance_to_goal, base_projected_distance,
              reference_distance_error);

          if (reference_distance_error > kReferenceConsistencyWarnM) {
              RCLCPP_WARN_THROTTLE(
                  node_->get_logger(), *node_->get_clock(), 2000,
                  "[Approach] Map/base reference mismatch while approaching: %.3f m",
                  reference_distance_error);
          }

          const double yaw_to_active_goal = std::atan2(
              target_in_base.pose.position.y, target_in_base.pose.position.x);
          const bool goal_generally_ahead =
              target_in_base.pose.position.x > -0.10 &&
              std::abs(yaw_to_active_goal) < 1.10;

          const bool obstacle_detected_near_person =
              is_person_target && goal_generally_ahead &&
              (((effective_distance <= 0.85 || final_map_distance <= 1.10) &&
                nav_status.collision_risk) ||
               ((effective_distance <= 1.00 || final_map_distance <= 1.25) &&
                containsToken(nav_status.text, "obstacles")));

          if (obstacle_detected_near_person) {
              RCLCPP_WARN(
                  node_->get_logger(),
                  "[Approach] Obstacle detected near person goal (effective_dist=%.3f m, final_dist=%.3f m, stage1=%d, collision_risk=%d, text='%s'); stopping to confirm person...",
                  effective_distance,
                  final_map_distance,
                  in_person_stage1,
                  nav_status.collision_risk,
                  nav_status.text.c_str());

              if (in_person_stage1) {
                  std::string stage1_finish_detail;
                  if (transitionFromPersonStage1(true, stage1_finish_detail)) {
                      {
                          std::lock_guard<std::mutex> lock(navigation_status_mutex_);
                          waiting_navigation_status_ = false;
                      }
                      publishFeedback(gh, ApproachState::SUCCESS, stage1_finish_detail);
                      return {true, "SUCCESS", stage1_finish_detail, ErrorCode::NONE};
                  }
                  continue;
              }

              stopNavigation();
              publishFeedback(gh, ApproachState::APPROACHING,
                              "obstacle_near_person_confirming");

              std::string confirm_detail;
              confirmAndOrientToPerson(category, id, global_pose, gh,
                                       false, confirm_detail);
              {
                  std::lock_guard<std::mutex> lock(navigation_status_mutex_);
                  waiting_navigation_status_ = false;
              }
              const std::string detail =
                  "person_obstacle_confirmed: " + confirm_detail;
              publishFeedback(gh, ApproachState::SUCCESS, detail);
              return {true, "SUCCESS", detail, ErrorCode::NONE};
          }

          const double active_arrival_tolerance =
              (is_person_target && in_person_stage1) ? 0.25 : kArrivalTolerance;

          if (effective_distance <= active_arrival_tolerance) {
              if (is_person_target && in_person_stage1) {
                  RCLCPP_INFO(
                      node_->get_logger(),
                      "[Approach] Stage 1 person waypoint reached (effective_distance=%.3f m <= %.3f m); refining person pose...",
                      effective_distance, active_arrival_tolerance);
                  std::string stage1_finish_detail;
                  if (transitionFromPersonStage1(false, stage1_finish_detail)) {
                      {
                          std::lock_guard<std::mutex> lock(navigation_status_mutex_);
                          waiting_navigation_status_ = false;
                      }
                      publishFeedback(gh, ApproachState::SUCCESS, stage1_finish_detail);
                      return {true, "SUCCESS", stage1_finish_detail, ErrorCode::NONE};
                  }
                  continue;
              }

              {
                  RCLCPP_INFO(
                  node_->get_logger(),
                  "[Approach] TF check:"
                  " effective_distance=%.4f (map=%.4f odom=%.4f)"
                  " tolerance=%.4f",
                  effective_distance,
                  distance_to_goal,
                  odom_distance_to_goal,
                  kArrivalTolerance);
                  std::lock_guard<std::mutex> lock(navigation_status_mutex_);
                  waiting_navigation_status_ = false;
              }
              RCLCPP_WARN(
              node_->get_logger(),
              "[Approach] EXITING BY TF FALLBACK!"
              " effective_distance=%.4f <= tolerance=%.4f — stopping nav.",
              effective_distance,
              kArrivalTolerance);

              stopNavigation();

              std::string detail = "arrived_by_tf_fallback";
              if (is_person_target) {
                  std::string orient_detail;
                  confirmAndOrientToPerson(category, id, global_pose, gh, false,
                                           orient_detail);
                  if (!orient_detail.empty()) {
                      detail += "; " + orient_detail;
                  }
                  publishFeedback(gh, ApproachState::SUCCESS, detail);
                  return {true, "SUCCESS", detail, ErrorCode::NONE};
              }
              std::string final_correction_detail;
              if (!applySafeDropFinalCorrection(category, id, global_pose, gh,
                                                final_correction_detail)) {
                  return {false, "FAILED", final_correction_detail, ErrorCode::NAVIGATION_FAILED};
              }
              if (!final_correction_detail.empty()) {
                  detail += "; " + final_correction_detail;
              }
              std::string lateral_detail;
              if (!applyObjectLateralAdjustment(category, id, global_pose, gh,
                                                lateral_detail)) {
                  return {false, "FAILED", lateral_detail, ErrorCode::NAVIGATION_FAILED};
              }
              if (!lateral_detail.empty()) {
                  detail += "; " + lateral_detail;
              }
              if (is_object_target && has_global_manip_pose && knowledge_) {
                  try {
                      auto map_manip_now = global_manip_pose;
                      map_manip_now.header.stamp = rclcpp::Time(0);
                      const auto updated_manip_base =
                          tf_buffer_->transform(map_manip_now, "base_link", 200ms);
                      const auto updated_json = poseToJsonArray(updated_manip_base.pose);
                      knowledge_->update_world_state(
                          category, id.empty() ? "last" : id, "manipulation",
                          updated_json.dump());
                      RCLCPP_INFO(
                          node_->get_logger(),
                          "[Approach] Updated object manipulation pose in base_link after approach: x=%.3f y=%.3f z=%.3f",
                          updated_manip_base.pose.position.x,
                          updated_manip_base.pose.position.y,
                          updated_manip_base.pose.position.z);
                  } catch (const tf2::TransformException &ex) {
                      RCLCPP_WARN(
                          node_->get_logger(),
                          "[Approach] Could not update object manipulation pose in Knowledge: %s",
                          ex.what());
                  }
              }
              publishFeedback(gh, ApproachState::SUCCESS, detail);
              return {true, "SUCCESS", detail, ErrorCode::NONE};
          }
      } 
      catch (const tf2::TransformException &ex) {
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                               "[Approach] Waiting for localization update: %s", ex.what());
      }

      if (std::chrono::steady_clock::now() - start_nav_time > kMaxNavDuration) {
          {
              std::lock_guard<std::mutex> lock(navigation_status_mutex_);
              waiting_navigation_status_ = false;
          }
          stopNavigation();
          RCLCPP_ERROR(node_->get_logger(), "[Approach] Critical Error: Navigation timeout reached!");
          publishFeedback(gh, ApproachState::FAILED, "navigation_timeout");
          return {false, "FAILED", "navigation_timeout", ErrorCode::TIMEOUT};
      }

      if (!executor_tools::sleepInterruptible(100ms, gh)) {
          break;
      }
  }

  // goal cancelado desde afuera
  {
      std::lock_guard<std::mutex> lock(navigation_status_mutex_);
      waiting_navigation_status_ = false;
  }
  stopNavigation();
  return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
}

Result Approach::runPartial(const std::string &argument,
                            const std::shared_ptr<GoalHandle> &gh)
{
  if (executor_tools::isGoalCancelled(gh))
    return {false, "FAILED", "goal_handle_inactive", ErrorCode::CANCELLED};

  publishFeedback(gh, ApproachState::READY, "partial:" + argument);

  std::string category;
  std::string id;
  parseTargetArgument(argument, category, id);

  if (!isPersonCategory(category)) {
      publishFeedback(gh, ApproachState::FAILED, "partial_only_for_person_targets");
      return {false, "FAILED", "partial_only_for_person_targets", ErrorCode::INVALID_ARGUMENT};
  }

  publishFeedback(gh, ApproachState::LOADING, argument);

  const nlohmann::json nav_array = resolveTargetNavigation(
      argument, category, id, knowledge_, vision_, hardware_, node_->get_logger());
  if (!isValidNavigationArray(nav_array)) {
      publishFeedback(gh, ApproachState::FAILED, "invalid_knowledge_data");
      return {false, "FAILED", "invalid_knowledge_data", ErrorCode::NOT_FOUND};
  }

  geometry_msgs::msg::PoseStamped target_local_pose;
  target_local_pose.header.frame_id = "base_link";
  target_local_pose.header.stamp = node_->now();

  try {
      target_local_pose.pose.position.x = nav_array[0].get<double>();
      target_local_pose.pose.position.y = nav_array[1].get<double>();
      target_local_pose.pose.position.z = nav_array[2].get<double>();
      target_local_pose.pose.orientation.x = nav_array[3].get<double>();
      target_local_pose.pose.orientation.y = nav_array[4].get<double>();
      target_local_pose.pose.orientation.z = nav_array[5].get<double>();
      target_local_pose.pose.orientation.w = nav_array[6].get<double>();
  } catch (const std::exception &ex) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[Approach] Invalid partial navigation data for target %s_%s: %s",
                   category.c_str(), id.c_str(), ex.what());
      publishFeedback(gh, ApproachState::FAILED, "invalid_knowledge_data");
      return {false, "FAILED", "invalid_knowledge_data", ErrorCode::NOT_FOUND};
  }

  if (node_->has_parameter("approach.person_partial_min_remaining_m")) {
      person_partial_min_remaining_m_ =
          node_->get_parameter("approach.person_partial_min_remaining_m").as_double();
  }

  const double target_distance =
      std::sqrt(target_local_pose.pose.position.x *
                    target_local_pose.pose.position.x +
                target_local_pose.pose.position.y *
                    target_local_pose.pose.position.y);

  if (target_distance <= person_partial_min_remaining_m_) {
      publishFeedback(gh, ApproachState::SUCCESS, "partial_goal_already_close; approach_not_needed_already_close");
      return {true, "SUCCESS", "partial_goal_already_close; approach_not_needed_already_close", ErrorCode::NONE};
  }

  const double partial_distance =
      std::min(person_partial_distance_m_,
               std::max(0.0, target_distance - person_partial_min_remaining_m_));

  if (partial_distance <= 0.0) {
      publishFeedback(gh, ApproachState::SUCCESS, "partial_goal_already_close; approach_not_needed_already_close");
      return {true, "SUCCESS", "partial_goal_already_close; approach_not_needed_already_close", ErrorCode::NONE};
  }

  geometry_msgs::msg::PoseStamped partial_local_pose = target_local_pose;
  const double ratio = partial_distance / target_distance;
  partial_local_pose.pose.position.x = target_local_pose.pose.position.x * ratio;
  partial_local_pose.pose.position.y = target_local_pose.pose.position.y * ratio;
  partial_local_pose.pose.position.z = 0.0;
  partial_local_pose.header.stamp = rclcpp::Time(0);

  geometry_msgs::msg::PoseStamped target_global_pose;
  bool has_target_global_pose = false;
  try {
      auto full_local_now = target_local_pose;
      full_local_now.header.stamp = rclcpp::Time(0);
      target_global_pose = tf_buffer_->transform(full_local_now, "map", 500ms);
      target_global_pose.header.stamp = node_->now();
      has_target_global_pose = true;
  } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN(node_->get_logger(),
                  "[Approach] Partial could not transform full target pose to map: %s",
                  ex.what());
  }

  auto refreshRemainingPersonPoseInKnowledge = [this, &category, &id,
                                                &target_global_pose,
                                                has_target_global_pose]() {
      if (!has_target_global_pose || !knowledge_) {
          return;
      }
      try {
          auto map_pose_now = target_global_pose;
          map_pose_now.header.stamp = rclcpp::Time(0);
          const auto remaining_in_base =
              tf_buffer_->transform(map_pose_now, "base_link", 200ms);
          const auto updated_json = poseToJsonArray(remaining_in_base.pose);
          knowledge_->update_world_state(
              category, id.empty() ? "last" : id, "navigation",
              updated_json.dump());
          RCLCPP_INFO(
              node_->get_logger(),
              "[Approach] Partial updated remaining person navigation pose in base_link: [%.3f, %.3f]",
              remaining_in_base.pose.position.x,
              remaining_in_base.pose.position.y);
      } catch (const tf2::TransformException &ex) {
          RCLCPP_WARN(
              node_->get_logger(),
              "[Approach] Partial could not update remaining person pose in Knowledge: %s",
              ex.what());
      }
  };

  geometry_msgs::msg::PoseStamped partial_global_pose;
  try {
      partial_global_pose = tf_buffer_->transform(partial_local_pose, "map", 500ms);
      partial_global_pose.header.stamp = node_->now();
  } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[Approach] Partial TF translation crashed: %s",
                   ex.what());
      publishFeedback(gh, ApproachState::FAILED, "tf_transform_error");
      return {false, "FAILED", "tf_transform_error", ErrorCode::TF_ERROR};
  }

  RCLCPP_INFO(node_->get_logger(),
              "[Approach] Partial person approach for %s: target_dist=%.3f m partial=%.3f m remaining=%.3f m",
              argument.c_str(),
              target_distance,
              partial_distance,
              target_distance - partial_distance);
  publishFeedback(gh, ApproachState::APPROACHING, "partial_navigation_goal");

  resetNavigationStatus();
  navigation_->Go(partial_global_pose);

  const double kArrivalTolerance = 0.15;
  const auto start_nav_time = std::chrono::steady_clock::now();
  const auto max_duration =
      std::chrono::duration<double>(std::max(1.0, person_partial_timeout_s_));
  int last_reported_nav_status = -2;
  std::string last_reported_nav_text;

  while (executor_tools::isGoalRunning(gh)) {
      const auto nav_status = navigationStatusSnapshot();

      if (nav_status.has_status &&
          (nav_status.code != last_reported_nav_status ||
           nav_status.text != last_reported_nav_text)) {
          std::string detail = std::string("partial_navigation_status=") +
                               navigationStatusName(nav_status.code);
          if (!nav_status.text.empty()) {
              detail += ": " + nav_status.text;
          }
          publishFeedback(gh, ApproachState::APPROACHING, detail);
          last_reported_nav_status = nav_status.code;
          last_reported_nav_text = nav_status.text;
      }

      if (nav_status.done) {
          {
              std::lock_guard<std::mutex> lock(navigation_status_mutex_);
              waiting_navigation_status_ = false;
          }

          std::string detail = std::string("partial_navigation_status=") +
                               navigationStatusName(nav_status.code);
          if (!nav_status.text.empty()) {
              detail += ": " + nav_status.text;
          }

          refreshRemainingPersonPoseInKnowledge();

          if (nav_status.success) {
              stopNavigation();
              publishFeedback(gh, ApproachState::SUCCESS, detail);
              return {true, "SUCCESS", detail, ErrorCode::NONE};
          }

          publishFeedback(gh, ApproachState::FAILED, detail);
          return {false, "FAILED", detail, ErrorCode::NAVIGATION_FAILED};
      }

      try {
          const auto tf_robot =
              tf_buffer_->lookupTransform("map", "base_link",
                                          tf2::TimePointZero, 50ms);
          const double dx =
              partial_global_pose.pose.position.x - tf_robot.transform.translation.x;
          const double dy =
              partial_global_pose.pose.position.y - tf_robot.transform.translation.y;
          const double distance_to_goal = std::sqrt(dx * dx + dy * dy);

          if ((distance_to_goal <= 0.85 && nav_status.collision_risk) ||
              (distance_to_goal <= 1.00 &&
               containsToken(nav_status.text, "obstacles"))) {
              {
                  std::lock_guard<std::mutex> lock(navigation_status_mutex_);
                  waiting_navigation_status_ = false;
              }
              RCLCPP_WARN(
                  node_->get_logger(),
                  "[Approach] Partial approach detected obstacle near partial goal (dist=%.3f m); stopping safely.",
                  distance_to_goal);
              stopNavigation();
              refreshRemainingPersonPoseInKnowledge();
              publishFeedback(gh, ApproachState::SUCCESS,
                              "partial_arrived_by_tf_fallback");
              return {true, "SUCCESS", "partial_arrived_by_tf_fallback", ErrorCode::NONE};
          }

          if (distance_to_goal <= kArrivalTolerance) {
              {
                  std::lock_guard<std::mutex> lock(navigation_status_mutex_);
                  waiting_navigation_status_ = false;
              }
              RCLCPP_WARN(node_->get_logger(),
                          "[Approach] Partial EXITING BY TF FALLBACK!"
                          " distance=%.4f <= tolerance=%.4f — stopping nav.",
                          distance_to_goal,
                          kArrivalTolerance);

              // FIX: ídem al run() — el goal parcial sigue activo en el nav
              // stack. Publicamos la pose actual como nuevo goal para detenerlo.
              stopNavigation();
              refreshRemainingPersonPoseInKnowledge();

              publishFeedback(gh, ApproachState::SUCCESS,
                              "partial_arrived_by_tf_fallback");
              return {true, "SUCCESS", "partial_arrived_by_tf_fallback", ErrorCode::NONE};
          }
      } catch (const tf2::TransformException &ex) {
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                               "[Approach] Partial waiting for localization update: %s",
                               ex.what());
      }

      if (std::chrono::steady_clock::now() - start_nav_time > max_duration) {
          {
              std::lock_guard<std::mutex> lock(navigation_status_mutex_);
              waiting_navigation_status_ = false;
          }
          stopNavigation();
          publishFeedback(gh, ApproachState::FAILED, "partial_navigation_timeout");
          return {false, "FAILED", "partial_navigation_timeout", ErrorCode::TIMEOUT};
      }

      if (!executor_tools::sleepInterruptible(100ms, gh)) {
          break;
      }
  }

  // goal cancelado desde afuera
  {
      std::lock_guard<std::mutex> lock(navigation_status_mutex_);
      waiting_navigation_status_ = false;
  }
  stopNavigation();
  return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};
}

// =========================================================
// stopNavigation
// =========================================================
void Approach::stopNavigation()
{
    std_msgs::msg::Empty empty_msg;
    if (nav_stop_pub_) {
        nav_stop_pub_->publish(empty_msg);
    }
    if (simple_move_stop_pub_) {
        simple_move_stop_pub_->publish(empty_msg);
    }
    if (nav_ctrl_stop_pub_) {
        std_msgs::msg::Bool stop_bool;
        stop_bool.data = true;
        nav_ctrl_stop_pub_->publish(stop_bool);
    }
    if (hardware_) {
        hardware_->MoveBase(0.0, 0.0, 0.0);
    }
    RCLCPP_INFO(node_->get_logger(),
                "[Approach] stopNavigation: sent stop signals to mvn_pln and simple_move and zeroed base velocity.");
}

// =========================================================
// Métodos Auxiliares
// =========================================================
void Approach::publishFeedback(const std::shared_ptr<GoalHandle>& gh, ApproachState state, const std::string& detail) {
    if (!gh || !gh->is_active()) return;
    std::string msg = "[approach] " + stateName(state);
    if (!detail.empty()) msg += ": " + detail;
    auto fb = std::make_shared<ExecuteTask::Feedback>();
    fb->feedback.message = msg;
    gh->publish_feedback(fb);
    RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
}

std::string Approach::stateName(ApproachState s) {
    switch (s) {
        case ApproachState::READY:       return "READY";
        case ApproachState::LOADING:     return "LOADING";
        case ApproachState::APPROACHING: return "APPROACHING";
        case ApproachState::SUCCESS:     return "SUCCESS";
        case ApproachState::FAILED:      return "FAILED";
        default:                         return "UNKNOWN";
    }
}

const char *Approach::navigationStatusName(int status) {
    switch (status) {
        case actionlib_msgs::msg::GoalStatus::PENDING:    return "PENDING";
        case actionlib_msgs::msg::GoalStatus::ACTIVE:     return "ACTIVE";
        case actionlib_msgs::msg::GoalStatus::PREEMPTED:  return "PREEMPTED";
        case actionlib_msgs::msg::GoalStatus::SUCCEEDED:  return "SUCCEEDED";
        case actionlib_msgs::msg::GoalStatus::ABORTED:    return "ABORTED";
        case actionlib_msgs::msg::GoalStatus::REJECTED:   return "REJECTED";
        case actionlib_msgs::msg::GoalStatus::PREEMPTING: return "PREEMPTING";
        case actionlib_msgs::msg::GoalStatus::RECALLING:  return "RECALLING";
        case actionlib_msgs::msg::GoalStatus::RECALLED:   return "RECALLED";
        case actionlib_msgs::msg::GoalStatus::LOST:       return "LOST";
        default:                                          return "UNKNOWN";
    }
}

bool Approach::isTerminalNavigationStatus(int status) {
    switch (status) {
        case actionlib_msgs::msg::GoalStatus::SUCCEEDED:
        case actionlib_msgs::msg::GoalStatus::PREEMPTED:
        case actionlib_msgs::msg::GoalStatus::ABORTED:
        case actionlib_msgs::msg::GoalStatus::REJECTED:
        case actionlib_msgs::msg::GoalStatus::RECALLED:
        case actionlib_msgs::msg::GoalStatus::LOST:
            return true;
        default:
            return false;
    }
}

bool Approach::isObjectTarget(const std::string &category,
                              const std::string &id) const {
    const auto manipulation =
        knowledge_->get_world_state(category, id, "manipulation");
    return manipulation.is_array() && manipulation.size() >= 7;
}

bool Approach::applyObjectLateralAdjustment(
    const std::string &category,
    const std::string &id,
    const geometry_msgs::msg::PoseStamped &global_pose,
    const std::shared_ptr<GoalHandle> &gh,
    std::string &detail) {
    detail.clear();

    if (!isObjectTarget(category, id) || object_lateral_offset_m_ <= 0.0) {
        return true;
    }

    const bool is_drop_target = category == "safe_drop";
    double target_y = 0.0;
    try {
        auto map_pose_now = global_pose;
        map_pose_now.header.stamp = rclcpp::Time(0);
        const auto target_in_base =
            tf_buffer_->transform(map_pose_now, "base_link", 200ms);
        target_y = target_in_base.pose.position.y;
    } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN(node_->get_logger(),
                    "[Approach] Lateral adjustment TF lookup failed (%s); falling back to initial pose",
                    ex.what());
        if (!is_drop_target) {
            const auto manipulation =
                knowledge_->get_world_state(category, id, "manipulation");
            if (manipulation.is_array() && manipulation.size() >= 2 &&
                manipulation[1].is_number()) {
                target_y = manipulation[1].get<double>();
            }
        }
    }

    const auto right_object =
        knowledge_->get_world_state("robot", "", "right_hand");
    const auto left_object =
        knowledge_->get_world_state("robot", "", "left_hand");

    if (!right_object.is_string() || !left_object.is_string()) {
        detail = "object_lateral_adjustment_skipped_invalid_hand_state";
        RCLCPP_WARN(node_->get_logger(),
                    "[Approach] Object lateral adjustment skipped: invalid hand state");
        publishFeedback(gh, ApproachState::APPROACHING, detail);
        return true;
    }

    const std::string right_value = right_object.get<std::string>();
    const std::string left_value = left_object.get<std::string>();
    const bool right_free = right_value == "nothing" || right_value.empty();
    const bool left_free = left_value == "nothing" || left_value.empty();
    const bool right_occupied = !right_free;
    const bool left_occupied = !left_free;

    bool use_right_hand = false;
    bool drop_context_selected = false;
    const char *selection_reason = "free hand";

    if (is_drop_target) {
        // Para drop el ajuste lateral se alinea con la mano que trae el objeto;
        // es la contraparte de take, donde se prefiere la mano libre.
        selection_reason = "held object";
        if (!right_occupied && !left_occupied) {
            detail = "object_lateral_adjustment_skipped_no_held_object";
            RCLCPP_WARN(
                node_->get_logger(),
                "[Approach] Drop lateral adjustment skipped: no held object");
            publishFeedback(gh, ApproachState::APPROACHING, detail);
            return true;
        }

        const auto drop_hand =
            knowledge_->get_world_state(category, id, "drop_hand");
        const auto drop_object =
            knowledge_->get_world_state(category, id, "drop_object");
        // Este es el handoff Drop -> Approach: Drop escribe drop_hand/drop_object
        // justo antes de fallar por rango o planear, y Approach usa esos campos
        // para alinear con el brazo que realmente trae el objeto a soltar.
        if (drop_hand.is_string()) {
            const std::string hand = toLowerCopy(drop_hand.get<std::string>());
            const std::string object =
                drop_object.is_string() ? drop_object.get<std::string>() : "";
            const bool left_matches =
                hand == "left_hand" && left_occupied &&
                (object.empty() || objectTokenMatches(object, left_value));
            const bool right_matches =
                hand == "right_hand" && right_occupied &&
                (object.empty() || objectTokenMatches(object, right_value));

            if (left_matches || right_matches) {
                use_right_hand = right_matches;
                selection_reason = "drop requested object";
                drop_context_selected = true;
            } else if (!object.empty()) {
                RCLCPP_WARN(
                    node_->get_logger(),
                    "[Approach] Drop lateral context ignored: hand=%s object=%s left=%s right=%s",
                    hand.c_str(), object.c_str(),
                    left_value.c_str(), right_value.c_str());
            }
        }

        if (drop_context_selected) {
            // Ya sabemos que brazo trae el objeto que Drop intento soltar.
        } else if (right_occupied && left_occupied) {
            const auto target_name =
                knowledge_->get_world_state(category, id, "name");
            const bool is_container_target =
                target_name.is_string() &&
                (containsToken(target_name.get<std::string>(), "container") ||
                 containsToken(target_name.get<std::string>(), "contenedor") ||
                 containsToken(target_name.get<std::string>(), "bote"));

            if (!is_container_target) {
                detail = "object_lateral_adjustment_skipped_ambiguous_held_hand";
                RCLCPP_WARN(
                    node_->get_logger(),
                    "[Approach] Drop lateral adjustment skipped: both hands are occupied");
                publishFeedback(gh, ApproachState::APPROACHING, detail);
                return true;
            }

            // Si las dos manos estan ocupadas y el destino es contenedor,
            // escogemos una mano fija para no bloquear el flujo por ambiguedad.
            use_right_hand = false;
            selection_reason = "container fallback held object";
        } else {
            use_right_hand = right_occupied;
        }
    } else {
        if (node_->has_parameter("approach.preferred_arm")) {
            preferred_arm_ = node_->get_parameter("approach.preferred_arm").as_string();
        }
        if (node_->has_parameter("approach.enable_right_arm")) {
            enable_right_arm_ = node_->get_parameter("approach.enable_right_arm").as_bool();
        }
        if (node_->has_parameter("approach.enable_left_arm")) {
            enable_left_arm_ = node_->get_parameter("approach.enable_left_arm").as_bool();
        }

        const bool right_available = right_free && enable_right_arm_;
        const bool left_available = left_free && enable_left_arm_;

        if (!right_available && !left_available) {
            detail = "object_lateral_adjustment_skipped_no_available_hand";
            RCLCPP_WARN(node_->get_logger(),
                        "[Approach] Object lateral adjustment skipped: no free/available hand");
            publishFeedback(gh, ApproachState::APPROACHING, detail);
            return true;
        }

        if (right_available && left_available) {
            if (preferred_arm_ == "left") {
                use_right_hand = false;
                selection_reason = "preferred left arm";
            } else if (preferred_arm_ == "right") {
                use_right_hand = true;
                selection_reason = "preferred right arm";
            } else {
                // "closest" (por defecto):
                // En Justina, base_link tiene +Y a la izquierda y -Y a la derecha.
                // Brazo izquierdo en Y > 0 (+0.22m), brazo derecho en Y < 0 (-0.22m).
                // Si target_y >= 0.0, el objeto está a la izquierda o centrado -> brazo izquierdo está más cerca.
                // Si target_y < 0.0, el objeto está a la derecha -> brazo derecho está más cerca.
                use_right_hand = (target_y < 0.0);
                selection_reason = use_right_hand ? "closer arm (right)" : "closer arm (left)";
            }
        } else if (left_available) {
            use_right_hand = false;
            selection_reason = "only left hand available";
        } else {
            use_right_hand = true;
            selection_reason = "only right hand available";
        }
    }

    const bool already_aligned_with_selected_arm =
        is_drop_target
            ? (std::abs(target_y) > centered_y_threshold_m_)
            : (use_right_hand ? (target_y < -centered_y_threshold_m_)
                              : (target_y > centered_y_threshold_m_));
    if (already_aligned_with_selected_arm) {
        detail = "object_lateral_adjustment_skipped_not_centered";
        RCLCPP_INFO(node_->get_logger(),
                    "[Approach] Object lateral adjustment skipped: target y=%.3f m already aligned for %s (threshold=%.3f m)",
                    target_y,
                    use_right_hand ? "right_hand" : "left_hand",
                    centered_y_threshold_m_);
        publishFeedback(gh, ApproachState::APPROACHING, detail);
        return true;
    }

    double distance_m =
        use_right_hand ? object_lateral_offset_m_ : -object_lateral_offset_m_;
    if (!is_drop_target) {
        const double desired_y =
            use_right_hand ? -object_lateral_offset_m_ : object_lateral_offset_m_;
        const double raw_shift = target_y - desired_y;
        const double sign = raw_shift >= 0.0 ? 1.0 : -1.0;
        const double mag = std::clamp(std::abs(raw_shift), 0.05, 0.25);
        distance_m = sign * mag;
    }
    const char *selected_hand = use_right_hand ? "right_hand" : "left_hand";
    const char *direction = distance_m > 0.0 ? "left" : "right";

    detail = std::string("object_lateral_adjustment_") + selected_hand +
             "_move_" + direction;

    RCLCPP_INFO(node_->get_logger(),
                "[Approach] Object centered at y=%.3f m. Using %s (%s), moving base %s %.3f m",
                target_y,
                selected_hand,
                selection_reason,
                direction,
                std::abs(distance_m));
    publishFeedback(gh, ApproachState::APPROACHING, detail);

    if (!moveBaseLaterally(distance_m, gh)) {
        detail = "object_lateral_adjustment_cancelled";
        publishFeedback(gh, ApproachState::FAILED, detail);
        return false;
    }

    detail += "_done";
    publishFeedback(gh, ApproachState::APPROACHING, detail);
    return true;
}

bool Approach::moveBaseLaterally(
    double distance_m,
    const std::shared_ptr<GoalHandle> &gh) const {
    if (!hardware_ || distance_m == 0.0) {
        return true;
    }

    const double direction = distance_m > 0.0 ? 1.0 : -1.0;
    const double duration_s = std::abs(distance_m) / kObjectLateralSpeedMps;
    const auto start_time = std::chrono::steady_clock::now();
    rclcpp::Rate rate(30.0);

    while (rclcpp::ok() &&
           std::chrono::duration<double>(
               std::chrono::steady_clock::now() - start_time).count() <
               duration_s) {
        if (executor_tools::isGoalCancelled(gh)) {
            hardware_->MoveBase(0.0, 0.0, 0.0);
            return false;
        }

        hardware_->MoveBase(0.0, direction * kObjectLateralSpeedMps, 0.0);
        rate.sleep();
    }

    hardware_->MoveBase(0.0, 0.0, 0.0);
    return true;
}

bool Approach::applySafeDropFinalCorrection(
    const std::string &category,
    const std::string &id,
    const geometry_msgs::msg::PoseStamped &global_pose,
    const std::shared_ptr<GoalHandle> &gh,
    std::string &detail) {
    detail.clear();
    const bool is_safe_drop = (category == "safe_drop");
    const bool is_object = !is_safe_drop && isObjectTarget(category, id);
    if (!is_safe_drop && !is_object) {
        return true;
    }

    // La marca de navegacion puede quedarse corta por criterios del planner;
    // para safe_drop y objetos damos un ultimo pulso local antes del ajuste lateral.
    geometry_msgs::msg::PoseStamped target_in_base;
    try {
        auto map_pose_now = global_pose;
        map_pose_now.header.stamp = rclcpp::Time(0);
        target_in_base = tf_buffer_->transform(map_pose_now, "base_link", 200ms);
    } catch (const tf2::TransformException &ex) {
        detail = is_safe_drop ? "safe_drop_final_correction_tf_failed"
                              : "object_final_correction_tf_failed";
        RCLCPP_WARN(node_->get_logger(),
                    "[Approach] Final correction skipped: %s",
                    ex.what());
        publishFeedback(gh, ApproachState::APPROACHING, detail);
        return true;
    }

    const double dx = target_in_base.pose.position.x;
    const double dy = target_in_base.pose.position.y;
    const double residual = std::hypot(dx, dy);

    if (is_object) {
        // Para objetos, global_pose (nav) se calcula a 0.30 m del objeto.
        // Dejar dx ~ 0.15 m al punto nav coloca el objeto a ~0.45 m de base_link.
        constexpr double kDesiredObjectNavResidualX = 0.15;
        constexpr double kObjectForwardTriggerX = 0.18;
        constexpr double kObjectMaxForwardStepM = 0.20;
        RCLCPP_INFO(
            node_->get_logger(),
            "[Approach] Object final residual after navigation: dx=%.3f dy=%.3f dist=%.3f",
            dx, dy, residual);
        if (dx <= kObjectForwardTriggerX || dx > 0.45) {
            detail = "object_final_correction_not_needed";
            publishFeedback(gh, ApproachState::APPROACHING, detail);
            return true;
        }
        const double forward_step =
            std::clamp(dx - kDesiredObjectNavResidualX, 0.0, kObjectMaxForwardStepM);
        detail = "object_final_correction";
        RCLCPP_INFO(
            node_->get_logger(),
            "[Approach] Advancing base %.3f m forward to place object within grasp range",
            forward_step);
        publishFeedback(gh, ApproachState::APPROACHING, detail);
        if (!moveBaseRelative(forward_step, 0.0, gh)) {
            detail = "object_final_correction_cancelled";
            publishFeedback(gh, ApproachState::FAILED, detail);
            return false;
        }
        detail = "object_final_correction_done";
        publishFeedback(gh, ApproachState::APPROACHING, detail);
        return true;
    }

    RCLCPP_INFO(node_->get_logger(),
                "[Approach] Safe-drop final residual after navigation: dx=%.3f dy=%.3f dist=%.3f",
                dx, dy, residual);

    if (residual <= kSafeDropFinalCorrectionToleranceM) {
        detail = "safe_drop_final_correction_not_needed";
        publishFeedback(gh, ApproachState::APPROACHING, detail);
        return true;
    }

    if (residual > kSafeDropFinalCorrectionMaxM) {
        detail = "safe_drop_final_correction_residual_too_large";
        RCLCPP_WARN(node_->get_logger(),
                    "[Approach] Safe-drop final residual %.3f m exceeds %.3f m",
                    residual, kSafeDropFinalCorrectionMaxM);
        publishFeedback(gh, ApproachState::FAILED, detail);
        return false;
    }

    detail = "safe_drop_final_correction";
    publishFeedback(gh, ApproachState::APPROACHING, detail);
    if (!moveBaseRelative(dx, dy, gh)) {
        detail = "safe_drop_final_correction_cancelled";
        publishFeedback(gh, ApproachState::FAILED, detail);
        return false;
    }

    detail = "safe_drop_final_correction_done";
    publishFeedback(gh, ApproachState::APPROACHING, detail);
    return true;
}

bool Approach::moveBaseRelative(
    double dx_m,
    double dy_m,
    const std::shared_ptr<GoalHandle> &gh) const {
    if (!hardware_) {
        return true;
    }

    const double distance = std::hypot(dx_m, dy_m);
    if (distance <= 0.0) {
        return true;
    }

    const double duration_s = distance / kSafeDropFinalCorrectionSpeedMps;
    const double vx = dx_m / duration_s;
    const double vy = dy_m / duration_s;
    const auto start_time = std::chrono::steady_clock::now();
    rclcpp::Rate rate(30.0);

    while (rclcpp::ok() &&
           std::chrono::duration<double>(
               std::chrono::steady_clock::now() - start_time).count() <
               duration_s) {
        if (executor_tools::isGoalCancelled(gh)) {
            hardware_->MoveBase(0.0, 0.0, 0.0);
            return false;
        }

        hardware_->MoveBase(vx, vy, 0.0);
        rate.sleep();
    }

    hardware_->MoveBase(0.0, 0.0, 0.0);
    return true;
}

bool Approach::rotateBaseInPlace(
    double yaw_rad,
    const std::shared_ptr<GoalHandle> &gh) const {
    if (!hardware_ || std::abs(yaw_rad) < 0.08) {
        return true;
    }

    constexpr double kRotateAngularSpeedRadps = 0.35;
    const double direction = yaw_rad > 0.0 ? 1.0 : -1.0;
    const double duration_s = std::abs(yaw_rad) / kRotateAngularSpeedRadps;
    const auto start_time = std::chrono::steady_clock::now();
    rclcpp::Rate rate(30.0);

    while (rclcpp::ok() &&
           std::chrono::duration<double>(
               std::chrono::steady_clock::now() - start_time).count() <
               duration_s) {
        if (executor_tools::isGoalCancelled(gh)) {
            hardware_->MoveBase(0.0, 0.0, 0.0);
            return false;
        }
        hardware_->MoveBase(0.0, 0.0, direction * kRotateAngularSpeedRadps);
        rate.sleep();
    }

    hardware_->MoveBase(0.0, 0.0, 0.0);
    return true;
}

bool Approach::confirmAndOrientToPerson(
    const std::string &category,
    const std::string &id,
    const geometry_msgs::msg::PoseStamped &global_pose,
    const std::shared_ptr<GoalHandle> &gh,
    bool require_visual_confirmation,
    std::string &detail) {
    detail.clear();
    if (executor_tools::isGoalCancelled(gh)) {
        detail = "goal_cancelled";
        return false;
    }

    const bool had_collision_risk = navigationStatusSnapshot().collision_risk;

    // 1. Orientar hacia la dirección del punto fijo en base_link (solo giro en el lugar)
    double dist_in_base = 0.0;
    try {
        auto map_pose_now = global_pose;
        map_pose_now.header.stamp = rclcpp::Time(0);
        const auto target_in_base =
            tf_buffer_->transform(map_pose_now, "base_link", 100ms);
        dist_in_base = std::hypot(
            target_in_base.pose.position.x,
            target_in_base.pose.position.y);
        if (dist_in_base > 0.12) {
            const double yaw_to_target = std::atan2(
                target_in_base.pose.position.y,
                target_in_base.pose.position.x);
            if (std::abs(yaw_to_target) > 0.12) {
                RCLCPP_INFO(
                    node_->get_logger(),
                    "[Approach] Rotating base in place %.2f rad toward fixed person target...",
                    yaw_to_target);
                rotateBaseInPlace(yaw_to_target, gh);
            }
        }
    } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN(node_->get_logger(),
                    "[Approach] Could not compute initial yaw to fixed person goal: %s",
                    ex.what());
    }

    if (node_->has_parameter("approach.person_distance_m")) {
        person_distance_m_ = node_->get_parameter("approach.person_distance_m").as_double();
    }
    const double desired_person_distance = person_distance_m_;
    constexpr double kPersonAdvanceSpeedMps = 0.15;

    auto waitHeadStable = [&](double target_pan, double target_tilt, int max_wait_ms = 800) {
        if (!hardware_) {
            return;
        }
        hardware_->MoveHead({target_pan, target_tilt}, 3s);
        if (!executor_tools::sleepInterruptible(350ms, gh)) {
            return;
        }
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(max_wait_ms);
        double prev_pan = hardware_->GetCurrentPose("head", 0);
        double prev_tilt = hardware_->GetCurrentPose("head", 1);
        int stable_samples = 0;
        while (executor_tools::isGoalRunning(gh) && std::chrono::steady_clock::now() < deadline) {
            if (!executor_tools::sleepInterruptible(50ms, gh)) {
                return;
            }
            const double cur_pan = hardware_->GetCurrentPose("head", 0);
            const double cur_tilt = hardware_->GetCurrentPose("head", 1);
            const double delta =
                std::max(std::abs(cur_pan - prev_pan), std::abs(cur_tilt - prev_tilt));
            const double goal_err =
                std::max(std::abs(cur_pan - target_pan), std::abs(cur_tilt - target_tilt));
            if (delta < 0.015 && goal_err < 0.12) {
                if (++stable_samples >= 2) {
                    return;
                }
            } else {
                stable_samples = 0;
            }
            prev_pan = cur_pan;
            prev_tilt = cur_tilt;
        }
    };

    auto advanceForwardSmoothly = [&](double advance_m) {
        if (!hardware_ || advance_m <= 0.05) {
            return;
        }
        clearCollisionRiskFlag();
        const double clamped_advance = std::min(0.30, advance_m);
        const double duration_s = clamped_advance / kPersonAdvanceSpeedMps;
        const auto start_time = std::chrono::steady_clock::now();
        rclcpp::Rate rate(30.0);
        RCLCPP_INFO(
            node_->get_logger(),
            "[Approach] Advancing base %.2f m forward to reach ~%.2f m from person...",
            clamped_advance, desired_person_distance);
        while (rclcpp::ok() &&
               std::chrono::duration<double>(
                   std::chrono::steady_clock::now() - start_time).count() <
                   duration_s) {
            if (executor_tools::isGoalCancelled(gh) ||
                navigationStatusSnapshot().collision_risk) {
                break;
            }
            hardware_->MoveBase(kPersonAdvanceSpeedMps, 0.0, 0.0);
            rate.sleep();
        }
        hardware_->MoveBase(0.0, 0.0, 0.0);
    };

    // 2. Confirmar visualmente si la persona está frente al robot y afinar orientación/distancia
    if (vision_) {
        waitHeadStable(0.0, -0.15, 800);
        Vision::PersonDetection confirmed_det;
        bool detected =
            vision_->DetectPersonPose(confirmed_det, 2s) && confirmed_det.success;
        if (!detected && executor_tools::isGoalRunning(gh)) {
            waitHeadStable(0.0, 0.0, 600);
            detected =
                vision_->DetectPersonPose(confirmed_det, 2s) && confirmed_det.success;
        }

        if (detected) {
            const double person_dist = std::hypot(
                confirmed_det.pose.pose.position.x,
                confirmed_det.pose.pose.position.y);
            const double person_yaw = std::atan2(
                confirmed_det.pose.pose.position.y,
                confirmed_det.pose.pose.position.x);

            RCLCPP_INFO(
                node_->get_logger(),
                "[Approach] Confirmed person visually at dist=%.2f m yaw=%.2f rad (target=%.2f m, had_collision_risk=%d)",
                person_dist, person_yaw, desired_person_distance, had_collision_risk);

            if (std::abs(person_yaw) > 0.10) {
                rotateBaseInPlace(person_yaw, gh);
            }
            if (!had_collision_risk &&
                person_dist > desired_person_distance + 0.10 &&
                person_dist <= desired_person_distance + 0.45) {
                advanceForwardSmoothly(person_dist - desired_person_distance);
            }
            if (hardware_) {
                if (isPlausibleFacePose(confirmed_det.pose)) {
                    hardware_->LookAt(confirmed_det.pose);
                } else {
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "[Approach] Skipping final LookAt on implausible face pose frame='%s' pos=[%.3f %.3f %.3f]; keeping head forward",
                        confirmed_det.pose.header.frame_id.c_str(),
                        confirmed_det.pose.pose.position.x,
                        confirmed_det.pose.pose.position.y,
                        confirmed_det.pose.pose.position.z);
                    hardware_->MoveHead({0.0, -0.10}, 3s);
                }
            }
            if (knowledge_ && person_dist <= desired_person_distance + 1.00) {
                const auto updated_nav = poseToJsonArray(confirmed_det.nav.pose);
                knowledge_->update_world_state(
                    category, id.empty() ? "last" : id, "navigation",
                    updated_nav.dump());
            }
            detail = "person_confirmed_and_oriented_" + std::to_string(desired_person_distance).substr(0, 3) + "m";
            return true;
        }
    }

    if (require_visual_confirmation) {
        detail = "obstacle_not_confirmed_as_person";
        return false;
    }

    if (hardware_) {
        hardware_->MoveHead({0.0, -0.10}, 3s);
    }

    detail = "oriented_to_fixed_person_goal";
    return true;
}

void Approach::resetNavigationStatus() {
    std::lock_guard<std::mutex> lock(navigation_status_mutex_);
    waiting_navigation_status_ = true;
    seen_navigation_progress_ = false;
    navigation_done_ = false;
    navigation_success_ = false;
    has_navigation_status_ = false;
    collision_risk_detected_ = false;
    navigation_status_code_ = -1;
    navigation_status_text_.clear();
}

void Approach::clearCollisionRiskFlag() {
    std::lock_guard<std::mutex> lock(navigation_status_mutex_);
    collision_risk_detected_ = false;
}

Approach::NavigationStatusSnapshot Approach::navigationStatusSnapshot() {
    std::lock_guard<std::mutex> lock(navigation_status_mutex_);
    return {
        has_navigation_status_,
        navigation_done_,
        navigation_success_,
        collision_risk_detected_,
        navigation_status_code_,
        navigation_status_text_};
}

void Approach::collisionRiskCallback(
    const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg || !msg->data) {
        return;
    }
    std::lock_guard<std::mutex> lock(navigation_status_mutex_);
    if (!waiting_navigation_status_ || navigation_done_) {
        return;
    }
    collision_risk_detected_ = true;
}

void Approach::simpleMoveStatusCallback(
    const actionlib_msgs::msg::GoalStatus::SharedPtr msg) {
    if (!msg) {
        return;
    }
    if (msg->status == actionlib_msgs::msg::GoalStatus::ABORTED &&
        msg->text == "collision_risk") {
        std::lock_guard<std::mutex> lock(navigation_status_mutex_);
        if (waiting_navigation_status_ && !navigation_done_) {
            collision_risk_detected_ = true;
        }
    }
}

void Approach::navigationStatusCallback(
    const actionlib_msgs::msg::GoalStatus::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(navigation_status_mutex_);

    // FIX: si ya completamos (done_=true), ignorar mensajes posteriores.
    // Sin esta guarda, el idle PENDING que publica el nav después de un
    // SUCCEEDED/ABORTED sobreescribe code_ y text_ antes de que el main
    // loop tome el snapshot, produciendo resultados con status incorrecto.
    if (!waiting_navigation_status_ || navigation_done_) {
        return;
    }

    RCLCPP_INFO(
        node_->get_logger(),
        "[Approach] navigationStatusCallback:"
        " status=%d (%s)"
        " waiting=%d"
        " seen_progress=%d"
        " done=%d"
        " success=%d"
        " text='%s'",
        msg->status,
        navigationStatusName(msg->status),
        waiting_navigation_status_,
        seen_navigation_progress_,
        navigation_done_,
        navigation_success_,
        msg->text.c_str());

    has_navigation_status_ = true;
    navigation_status_code_ = msg->status;
    navigation_status_text_ = msg->text;

    if (msg->status == actionlib_msgs::msg::GoalStatus::PENDING ||
        msg->status == actionlib_msgs::msg::GoalStatus::ACTIVE) {
        seen_navigation_progress_ = true;
    }

    if (seen_navigation_progress_ && isTerminalNavigationStatus(msg->status)) {
        navigation_done_ = true;
        navigation_success_ =
            (msg->status == actionlib_msgs::msg::GoalStatus::SUCCEEDED);
    }
}
