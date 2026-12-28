#include "executor_tools/FindPerson.hpp"
#include "executor_tools/SkillUtils.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <nlohmann/json.hpp>
#include <sstream>
#include <thread>

using namespace std::chrono_literals;

namespace {
bool parseFaceCenter(const std::string &coords, double &cx, double &cy) {
  std::stringstream ss(coords);
  std::string tok;
  double bbox[4] = {};
  for (int i = 0; i < 4; ++i) {
    if (!std::getline(ss, tok, ','))
      return false;
    try {
      bbox[i] = std::stod(tok);
    } catch (...) {
      return false;
    }
  }
  cx = (bbox[0] + bbox[2]) * 0.5;
  cy = (bbox[1] + bbox[3]) * 0.5;
  return true;
}

bool isPlausibleFacePoint(const geometry_msgs::msg::PointStamped &pt) {
  if (pt.header.frame_id.empty() || pt.header.frame_id == "base_link" ||
      pt.header.frame_id == "base_footprint") {
    return pt.point.z >= 0.65 && pt.point.z <= 2.30;
  }
  return true;
}
} // namespace

// ============================================================
// Constructor
// ============================================================

FindPerson::FindPerson(const rclcpp::Node::SharedPtr &node,
                       const std::shared_ptr<Hardware> &hardware,
                       const std::shared_ptr<Vision> &vision,
                       const std::shared_ptr<Knowledge> &knowledge)
    : node_(node), hardware_(hardware), vision_(vision), knowledge_(knowledge) {
}

// ============================================================
// run
// ============================================================

Result FindPerson::run(const std::string &argument,
                       const std::shared_ptr<GoalHandle> &gh) {
  if (executor_tools::isGoalCancelled(gh))
    return {false, "FAILED", "goal_handle_inactive", ErrorCode::CANCELLED};

  if (argument.empty()) {
    publishFeedback(gh, FindPersonState::FAILED, "empty_argument");
    return {false, "FAILED", "empty_argument", ErrorCode::INVALID_ARGUMENT};
  }

  publishFeedback(gh, FindPersonState::READY, argument);

  const bool anybody = argument.rfind("anybody", 0) == 0;

  std::string category;
  std::string person_index;

  if (anybody) {
    category = "guest";
    const std::string prefix = "anybody_";
    if (argument.rfind(prefix, 0) == 0 && argument.size() > prefix.size()) {
      person_index = argument.substr(prefix.size());
    } else {
      person_index = std::to_string(getNextGuestIndex());
    }
  } else {
    const std::size_t sep = argument.rfind('_');

    if (sep == std::string::npos) {
      category = argument;
      person_index = "1";
    } else {
      category = argument.substr(0, sep);
      person_index = argument.substr(sep + 1);
    }
  }

  RCLCPP_INFO(node_->get_logger(),
              "[FindPerson] argument='%s' anybody=%s category='%s' index='%s'",
              argument.c_str(), anybody ? "true" : "false",
              category.c_str(), person_index.c_str());

  // ── Scan positions ───────────────────────────────────────

  struct ScanPoint {
    double pan;
    double tilt;
  };
  std::vector<ScanPoint> scan_points;

  if (anybody) {
    constexpr double kDegToRad = 0.017453292519943295;
    for (double tilt_deg : {0.0, -10.0, -20.0, -30.0}) {
      scan_points.push_back({0.0, tilt_deg * kDegToRad});
    }
    for (double pan : {-0.5, 0.5}) {
      for (double tilt_deg : {-10.0, -20.0}) {
        scan_points.push_back({pan, tilt_deg * kDegToRad});
      }
    }
  } else {
    constexpr double kDegToRad = 0.017453292519943295;
    for (double tilt_deg : {-15.0, -30.0}) {
      for (double pan : {0.0, -0.6, 0.6}) {
        scan_points.push_back({pan, tilt_deg * kDegToRad});
      }
    }
  }

  // ── Scanning loop ────────────────────────────────────────

  for (const auto &sp : scan_points) {
    if (executor_tools::isGoalCancelled(gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    std::string found_name;

    const bool found = scanPosition(sp.pan, sp.tilt, anybody, argument,
                                    category, person_index, found_name, gh);

    if (executor_tools::isGoalCancelled(gh))
      return {false, "FAILED", "goal_cancelled", ErrorCode::CANCELLED};

    if (found) {
      publishFeedback(gh, FindPersonState::SUCCESS, found_name);
      return {true, "SUCCESS", "person_found: " + found_name, ErrorCode::NONE};
    }
  }

  // ── Nobody found after full sweep ────────────────────────

  hardware_->MoveHead({0.0, 0.0});
  publishFeedback(gh, FindPersonState::FAILED, argument);
  return {false, "FAILED", "person_not_found: " + argument, ErrorCode::NOT_FOUND};
}

// ============================================================
// waitForHeadStable
// ============================================================
//
// Espera activa hasta que la cabeza deje de moverse, leyendo la
// posición real con Hardware::GetCurrentPose("head", joint).
//
//   joint 0 → pan   (rad)
//   joint 1 → tilt  (rad)
//
// Lógica:
//   1. Sleep mínimo kMinSettleMs para dar tiempo al servo de arrancar
//      el movimiento antes de empezar a muestrear (evita salida falsa
//      inmediata si la articulación aún no empezó a moverse).
//   2. Poll cada kPollMs ms. Si el delta entre la muestra anterior y la
//      actual es < tolerance_rad en AMBOS ejes durante stable_needed
//      muestras consecutivas → cabeza estable → return true.
//   3. Si se supera timeout_ms → warning + return true (no abortar).
//   4. Si el goal se cancela → return false.

bool FindPerson::waitForHeadStable(const std::shared_ptr<GoalHandle> &gh,
                                   int    timeout_ms,
                                   double tolerance_rad,
                                   int    stable_needed) {
  constexpr int kPollMs     = 80;   // intervalo de muestreo (ms)
  constexpr int kMinSettleMs = 150; // tiempo mínimo antes de empezar a muestrear

  // Pausa mínima para que el servo arranque el movimiento
  if (!executor_tools::sleepInterruptible(std::chrono::milliseconds(kMinSettleMs), gh))
    return false;

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  double prev_pan  = hardware_->GetCurrentPose("head", 0);
  double prev_tilt = hardware_->GetCurrentPose("head", 1);
  int    stable_count = 0;

  while (std::chrono::steady_clock::now() < deadline) {
    if (executor_tools::isGoalCancelled(gh))
      return false;

    if (!executor_tools::sleepInterruptible(std::chrono::milliseconds(kPollMs), gh))
      return false;

    const double cur_pan  = hardware_->GetCurrentPose("head", 0);
    const double cur_tilt = hardware_->GetCurrentPose("head", 1);

    const double delta_pan  = std::abs(cur_pan  - prev_pan);
    const double delta_tilt = std::abs(cur_tilt - prev_tilt);
    const double delta      = std::max(delta_pan, delta_tilt);

    RCLCPP_DEBUG(node_->get_logger(),
                 "[FindPerson] waitForHeadStable: pan=%.4f tilt=%.4f "
                 "delta=%.4f rad (stable %d/%d)",
                 cur_pan, cur_tilt, delta, stable_count, stable_needed);

    if (delta < tolerance_rad) {
      if (++stable_count >= stable_needed) {
        RCLCPP_DEBUG(node_->get_logger(),
                     "[FindPerson] Head stable: pan=%.4f tilt=%.4f "
                     "(delta=%.4f < %.4f rad, %d consecutive samples)",
                     cur_pan, cur_tilt, delta, tolerance_rad, stable_needed);
        return true;
      }
    } else {
      stable_count = 0;
    }

    prev_pan  = cur_pan;
    prev_tilt = cur_tilt;
  }

  RCLCPP_WARN(node_->get_logger(),
              "[FindPerson] waitForHeadStable: timeout after %d ms — continuing anyway",
              timeout_ms);
  return true; // timeout no es error fatal
}

// ============================================================
// scanPosition
// ============================================================

bool FindPerson::scanPosition(double pan, double tilt, bool anybody,
                              const std::string &target,
                              const std::string &category,
                              const std::string &person_index,
                              std::string &found_name,
                              const std::shared_ptr<GoalHandle> &gh) {
  // ── 1. Move head ──────────────────────────────────────────
  publishFeedback(gh, FindPersonState::SCANNING);
  RCLCPP_INFO(node_->get_logger(),
              "[FindPerson] scanPosition pan=%.3f tilt=%.3f (%.1f deg) target='%s'",
              pan, tilt, tilt * 57.29577951308232, target.c_str());

  hardware_->MoveHead({pan, tilt});

  if (!waitForHeadStable(gh))
    return false;

  // ── 2. Detección inicial ──────────────────────────────────
  publishFeedback(gh, FindPersonState::DETECTING);

  Vision::PersonDetection detection;
  constexpr auto kDetectPoseTimeout = 2s;

  if (!vision_->DetectPersonPose(detection, kDetectPoseTimeout)) {
    RCLCPP_WARN(node_->get_logger(),
                "[FindPerson] DetectPersonPose failed at pan=%.3f tilt=%.3f",
                pan, tilt);
    return false;
  }

  if (executor_tools::isGoalCancelled(gh))
    return false;

  RCLCPP_INFO(node_->get_logger(),
              "[FindPerson] DetectPersonPose OK bbox='%s' pose_frame='%s' pos=[%.3f %.3f %.3f]",
              detection.coords.c_str(),
              detection.pose.header.frame_id.c_str(),
              detection.pose.pose.position.x,
              detection.pose.pose.position.y,
              detection.pose.pose.position.z);

  // ── 3. Centering loop (closed-loop) ───────────────────────
  publishFeedback(gh, FindPersonState::LOOK_AT_TARGET);

  constexpr int    kMaxCenterIter      = 2;
  constexpr double kImageCenterX       = 320.0;
  constexpr double kImageCenterY       = 240.0;
  constexpr double kCenterThresholdPxX = 70.0;
  constexpr double kCenterThresholdPxY = 40.0;

  Vision::PersonDetection current_detection = detection;

  double init_cx = kImageCenterX;
  double init_cy = kImageCenterY;
  const bool has_init_center =
      parseFaceCenter(current_detection.coords, init_cx, init_cy);
  const bool already_centered =
      has_init_center &&
      std::abs(init_cx - kImageCenterX) < kCenterThresholdPxX &&
      std::abs(init_cy - kImageCenterY) < kCenterThresholdPxY;

  if (already_centered) {
    RCLCPP_INFO(node_->get_logger(),
                "[FindPerson] Face already centered (cx=%.1f cy=%.1f), skipping LookAt",
                init_cx, init_cy);
  } else {
    bool moved_by_look_at = false;
    for (int iter = 0; iter < kMaxCenterIter; ++iter) {
      if (executor_tools::isGoalCancelled(gh))
        return false;

      // ── 3a. LookAt con la pose del frame actual ───────────
      geometry_msgs::msg::PointStamped look_point;
      look_point.header = current_detection.pose.header;
      look_point.point  = current_detection.pose.pose.position;

      if (!isPlausibleFacePoint(look_point)) {
        RCLCPP_WARN(node_->get_logger(),
                    "[FindPerson] Skipping LookAt on implausible face point frame='%s' pos=[%.3f %.3f %.3f]",
                    look_point.header.frame_id.c_str(),
                    look_point.point.x, look_point.point.y, look_point.point.z);
        break;
      }

      moved_by_look_at = true;
      hardware_->LookAt(look_point);

      RCLCPP_INFO(node_->get_logger(),
                  "[FindPerson] Centering iter=%d LookAt pos=[%.3f %.3f %.3f]",
                  iter,
                  look_point.point.x,
                  look_point.point.y,
                  look_point.point.z);

      // ── 3b. Esperar estabilización real antes de re-detectar
      if (!waitForHeadStable(gh))
        return false;

      if (!executor_tools::sleepInterruptible(1000ms, gh))
        return false;

      // ── 3c. Re-detect con cabeza quieta ───────────────────
      Vision::PersonDetection refined;
      if (!vision_->DetectPersonPose(refined, 2s)) {
        RCLCPP_WARN(node_->get_logger(),
                    "[FindPerson] Re-detect failed on centering iter=%d, using last valid pose",
                    iter);
        if (moved_by_look_at) {
          RCLCPP_WARN(node_->get_logger(),
                      "[FindPerson] Restoring head to scan pose (pan=%.3f tilt=%.3f) after LookAt lost face",
                      pan, tilt);
          hardware_->MoveHead({pan, tilt}, 3s);
          if (!waitForHeadStable(gh))
            return false;
        }
        break;
      }

      if (executor_tools::isGoalCancelled(gh))
        return false;

      const double current_dist = std::hypot(
          current_detection.pose.pose.position.x,
          current_detection.pose.pose.position.y);
      const double refined_dist = std::hypot(
          refined.pose.pose.position.x,
          refined.pose.pose.position.y);

      if (current_dist > 0.2 && refined_dist > current_dist + 0.45) {
        RCLCPP_WARN(
            node_->get_logger(),
            "[FindPerson] Centering iter=%d refined pose jumped far (%.2f m -> %.2f m); keeping closer pose to avoid background wall",
            iter, current_dist, refined_dist);
        current_detection.coords = refined.coords;
      } else {
        current_detection = refined;
      }

      // ── 3d. Comprobar si la cara ya está centrada ─────────
      double face_center_x = kImageCenterX;
      double face_center_y = kImageCenterY;
      parseFaceCenter(refined.coords, face_center_x, face_center_y);

      const double error_x = std::abs(face_center_x - kImageCenterX);
      const double error_y = std::abs(face_center_y - kImageCenterY);
      RCLCPP_INFO(node_->get_logger(),
                  "[FindPerson] Centering iter=%d face_center=[%.1f, %.1f] error=[%.1f, %.1f] px",
                  iter, face_center_x, face_center_y, error_x, error_y);

      if (error_x < kCenterThresholdPxX && error_y < kCenterThresholdPxY) {
        RCLCPP_INFO(node_->get_logger(),
                    "[FindPerson] Face centered (error=[%.1f, %.1f] < [%.1f, %.1f] px), stopping early",
                    error_x, error_y, kCenterThresholdPxX, kCenterThresholdPxY);
        break;
      }
    }
  }

  const geometry_msgs::msg::PoseStamped target_pose = current_detection.pose;

  if (executor_tools::isGoalCancelled(gh))
    return false;

  // ── 4. Refresh del frame cacheado en face_recog ───────────
  bool refreshed = false;
  std::string centered_coords;
  float centered_z = 0.0f;

  for (int attempt = 1; attempt <= 5; ++attempt) {
    if (executor_tools::isGoalCancelled(gh))
      return false;
    if (vision_->DetectPerson("", centered_coords, centered_z, 1s)) {
      refreshed = true;
      RCLCPP_INFO(node_->get_logger(),
                  "[FindPerson] Refreshed face frame before identify/register: bbox='%s' attempt=%d",
                  centered_coords.c_str(), attempt);
      break;
    }
    RCLCPP_DEBUG(node_->get_logger(),
                 "[FindPerson] Could not refresh centered face frame (attempt %d)", attempt);
    if (!executor_tools::sleepInterruptible(200ms, gh))
      return false;
  }

  if (!refreshed) {
    RCLCPP_WARN(node_->get_logger(),
                "[FindPerson] Using previous detection cache for register because centered refresh failed");
  }

  // ── 5. Identify ───────────────────────────────────────────
  publishFeedback(gh, FindPersonState::IDENTIFYING);

  std::string identified_name;
  const bool identified = vision_->IdentifyPerson(identified_name);

  if (identified) {
    if (!anybody && identified_name != target) {
      auto stored_json = knowledge_->get_world_state(category, person_index, "name");
      const bool has_reference =
          stored_json.is_string() && !stored_json.get<std::string>().empty();

      if (has_reference && identified_name != stored_json.get<std::string>()) {
        RCLCPP_INFO(node_->get_logger(),
                    "[FindPerson] Identified '%s', not target '%s' (expected: '%s') — skipping",
                    identified_name.c_str(), target.c_str(),
                    stored_json.get<std::string>().c_str());
        return false;
      }

      if (!has_reference) {
        RCLCPP_INFO(node_->get_logger(),
                    "[FindPerson] No face reference stored for '%s' — accepting identified '%s'",
                    target.c_str(), identified_name.c_str());
      }
    }

    if (anybody) {
      found_name = generatePersonName(std::stoull(person_index));
      RCLCPP_INFO(node_->get_logger(),
                  "[FindPerson] Identified existing '%s', storing as slot '%s'",
                  identified_name.c_str(), found_name.c_str());

      publishFeedback(gh, FindPersonState::REGISTERING, found_name);
      if (vision_->RegisterPerson(found_name)) {
        RCLCPP_INFO(node_->get_logger(), "[FindPerson] Person registered/overwritten as: %s",
                    found_name.c_str());
      } else {
        RCLCPP_WARN(node_->get_logger(),
                    "[FindPerson] Could not register/overwrite face for '%s'; continuing with knowledge update",
                    found_name.c_str());
      }
    } else {
      found_name = identified_name;
      RCLCPP_INFO(node_->get_logger(), "[FindPerson] Person identified: %s", found_name.c_str());
    }

    publishFeedback(gh, FindPersonState::DESCRIBING);

    std::string description = "person";
    if (vision_->DescribePerson(found_name, description)) {
      RCLCPP_INFO(node_->get_logger(), "[FindPerson] Description: %s", description.c_str());
    } else {
      RCLCPP_WARN(node_->get_logger(),
                  "[FindPerson] DescribePerson failed for '%s'; saving pose with fallback description",
                  found_name.c_str());
      description = "person";
    }
    publishFeedback(gh, FindPersonState::UPDATING, found_name);
    updatePersonState(category, person_index, found_name, target_pose,
                      current_detection.nav, description, true);

    return true;
  }

  // ── 6. Person NOT in the DB ───────────────────────────────

  if (!anybody) {
    RCLCPP_INFO(node_->get_logger(),
                "[FindPerson] Unknown person at this position — skipping");
    return false;
  }

  publishFeedback(gh, FindPersonState::REGISTERING);
  const std::string new_name = generatePersonName(std::stoull(person_index));

  if (vision_->RegisterPerson(new_name)) {
    found_name = new_name;
    RCLCPP_INFO(node_->get_logger(), "[FindPerson] Person registered as: %s", found_name.c_str());
  } else {
    RCLCPP_ERROR(node_->get_logger(),
                 "[FindPerson] Registration failed for '%s'", new_name.c_str());
    found_name = new_name;
  }

  publishFeedback(gh, FindPersonState::DESCRIBING);

  std::string description = "person";
  if (vision_->DescribePerson(found_name, description)) {
    RCLCPP_INFO(node_->get_logger(), "[FindPerson] Description: %s", description.c_str());
  } else {
    RCLCPP_WARN(node_->get_logger(),
                "[FindPerson] DescribePerson failed for '%s'; saving pose with fallback description",
                found_name.c_str());
    description = "person";
  }
  publishFeedback(gh, FindPersonState::UPDATING, found_name);
  updatePersonState(category, person_index, found_name, target_pose,
                    current_detection.nav, description, anybody);

  return true;
}

// ============================================================
// updatePersonState
// ============================================================

void FindPerson::updatePersonState(const std::string &category,
                                   const std::string &index,
                                   const std::string &name,
                                   const geometry_msgs::msg::PoseStamped &pose,
                                   const geometry_msgs::msg::PoseStamped &nav,
                                   const std::string &description,
                                   bool overwrite_name) {
  std::vector<std::string> tokens;
  std::stringstream ss(description);
  std::string token;
  while (std::getline(ss, token, ',')) {
    token.erase(0, token.find_first_not_of(" "));
    token.erase(token.find_last_not_of(" ") + 1);
    if (!token.empty())
      tokens.push_back(token);
  }

  nlohmann::json desc_json = tokens;

  const auto &np = nav.pose.position;
  const auto &nq = nav.pose.orientation;
  nlohmann::json nav_json = {np.x, np.y, np.z, nq.x, nq.y, nq.z, nq.w};

  bool update_ok = true;

  if (overwrite_name) {
    const bool ok = knowledge_->update_world_state(category, index, "name", name);
    update_ok = update_ok && ok;
    if (!ok) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[FindPerson] Failed to update knowledge: %s_%s name=%s",
                   category.c_str(), index.c_str(), name.c_str());
    }
  }

  const bool description_ok =
      knowledge_->update_world_state(category, index, "description", desc_json.dump());
  update_ok = update_ok && description_ok;

  const bool navigation_ok =
      knowledge_->update_world_state(category, index, "navigation", nav_json.dump());
  update_ok = update_ok && navigation_ok;

  if (update_ok) {
    RCLCPP_INFO(node_->get_logger(),
                "[FindPerson] Knowledge updated for %s_%s as '%s'",
                category.c_str(), index.c_str(), name.c_str());
  }
}

// ============================================================
// getNextGuestIndex / generatePersonName
// ============================================================

uint64_t FindPerson::getNextGuestIndex() {
  static std::atomic<uint64_t> counter{0};
  return ++counter;
}

std::string FindPerson::generatePersonName(uint64_t index) {
  return "guest_" + std::to_string(index);
}

// ============================================================
// publishFeedback / stateName
// ============================================================

void FindPerson::publishFeedback(const std::shared_ptr<GoalHandle> &gh,
                                 FindPersonState state,
                                 const std::string &detail) {
  if (!gh || !gh->is_active())
    return;

  std::string msg = "[find_person] " + stateName(state);
  if (!detail.empty())
    msg += ": " + detail;

  auto fb = std::make_shared<ExecuteTask::Feedback>();
  fb->feedback.message = msg;
  gh->publish_feedback(fb);

  RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
}

std::string FindPerson::stateName(FindPersonState s) {
  switch (s) {
  case FindPersonState::READY:              return "READY";
  case FindPersonState::SCANNING:           return "SCANNING";
  case FindPersonState::DETECTING:          return "DETECTING";
  case FindPersonState::CALCULATING_POSE:   return "CALCULATING_POSE";
  case FindPersonState::LOOK_AT_TARGET:     return "LOOK_AT_TARGET";
  case FindPersonState::IDENTIFYING:        return "IDENTIFYING";
  case FindPersonState::REGISTERING:        return "REGISTERING";
  case FindPersonState::DESCRIBING:         return "DESCRIBING";
  case FindPersonState::UPDATING:           return "UPDATING";
  case FindPersonState::SUCCESS:            return "SUCCESS";
  case FindPersonState::FAILED:             return "FAILED";
  default:                                  return "UNKNOWN";
  }
}
