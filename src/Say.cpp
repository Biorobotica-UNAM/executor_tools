/**
 * @brief FSM that retrieves a phrase from the knowledge bank and speaks it.
 *
 * Flow: READY → LOADING → SPEAKING → SUCCESS | FAILED
 *
 * Design patterns applied:
 *   Facade          (GoF Structural) — delegates to Knowledge and HRI.
 *   Template Method (GoF Behavioral) — run() defines the invariant FSM
 *                                      sequence; each private step supplies
 *                                      only what varies.
 * Principles applied:
 *   SRP  — one class, one responsibility: orchestrate the say pipeline.
 *   DIP  — depends on HRI / Knowledge abstractions, not on rclcpp internals.
 *
 * BioRobotics Laboratory, Facultad de Ingenieria, UNAM
 */

#include "executor_tools/Say.hpp"
#include "executor_tools/SkillUtils.hpp"
#include <algorithm> 
#include <array>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <string>

namespace {

constexpr const char * kFollowToPrefix = "instruct_follow_to_";

std::string currentDayOfWeekUtterance() {
    static constexpr std::array<const char*, 7> kDays = {
        "Sunday", "Monday", "Tuesday", "Wednesday",
        "Thursday", "Friday", "Saturday"
    };

    const auto now = std::chrono::system_clock::now();
    const std::time_t now_time = std::chrono::system_clock::to_time_t(now);

    std::tm local_time{};
    localtime_r(&now_time, &local_time);

    const int day_index = local_time.tm_wday;
    if (day_index < 0 || day_index >= static_cast<int>(kDays.size())) {
        return "I could not determine the day of the week.";
    }

    return std::string("Today is ") + kDays[day_index] + ".";
}

// Local time shifted by `day_offset` days (0 = today, 1 = tomorrow).
bool localTimeWithOffset(int day_offset, std::tm & out) {
    std::time_t t = std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now()) + static_cast<std::time_t>(day_offset) * 86400;
    return localtime_r(&t, &out) != nullptr;
}

std::string ordinal(int n) {
    const int mod100 = n % 100;
    const char * suffix = "th";
    if (mod100 < 11 || mod100 > 13) {
        switch (n % 10) {
            case 1: suffix = "st"; break;
            case 2: suffix = "nd"; break;
            case 3: suffix = "rd"; break;
            default: break;
        }
    }
    return std::to_string(n) + suffix;
}

std::string dateUtterance(const char * prefix, int day_offset) {
    static constexpr std::array<const char*, 7> kDays = {
        "Sunday", "Monday", "Tuesday", "Wednesday",
        "Thursday", "Friday", "Saturday"
    };
    static constexpr std::array<const char*, 12> kMonths = {
        "January", "February", "March", "April", "May", "June", "July",
        "August", "September", "October", "November", "December"
    };
    std::tm tm{};
    if (!localTimeWithOffset(day_offset, tm)) {
        return "I could not determine the date.";
    }
    return std::string(prefix) + kDays[tm.tm_wday] + ", " +
           kMonths[tm.tm_mon] + " " + ordinal(tm.tm_mday) + ".";
}

// Phrases whose content depends on the clock cannot live in the YAML.
// Returns an empty string when `phrase_key` is not one of them.
std::string dynamicTimeUtterance(const std::string & phrase_key) {
    if (phrase_key == "day_today") {
        return dateUtterance("Today is ", 0);
    }
    if (phrase_key == "day_tomorrow") {
        return dateUtterance("Tomorrow is ", 1);
    }
    if (phrase_key == "day_of_month") {
        std::tm tm{};
        if (!localTimeWithOffset(0, tm)) {
            return "I could not determine the day of the month.";
        }
        return "Today is the " + ordinal(tm.tm_mday) + " of the month.";
    }
    if (phrase_key == "current_time") {
        std::tm tm{};
        if (!localTimeWithOffset(0, tm)) {
            return "I could not determine the time.";
        }
        const int hour12 = (tm.tm_hour % 12 == 0) ? 12 : tm.tm_hour % 12;
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%d:%02d", hour12, tm.tm_min);
        return std::string("The time is ") + buf + (tm.tm_hour < 12 ? " AM." : " PM.");
    }
    return "";
}

std::string followToDestinationUtterance(const std::string& phrase_key) {
    if (phrase_key.rfind(kFollowToPrefix, 0U) != 0U ||
        phrase_key.size() <= std::char_traits<char>::length(kFollowToPrefix)) {
        return "";
    }

    return "Say CONTINUE and I will start following you to " +
           phrase_key.substr(std::char_traits<char>::length(kFollowToPrefix)) +
           ". I will stop when we arrive.";
}

} // namespace

// =========================================================
// Constructor
// =========================================================
Say::Say(const rclcpp::Node::SharedPtr&    node,
         const std::shared_ptr<HRI>&       hri,
         const std::shared_ptr<Knowledge>& knowledge)
: node_(node), hri_(hri), knowledge_(knowledge)
{}

// =========================================================
// run — Con Fallback y Limpieza de Guiones Bajos
// =========================================================
Result Say::run(const std::string&                 phrase_key,
                const std::shared_ptr<GoalHandle>& gh)
{
    if (executor_tools::isGoalCancelled(gh))
        return {false, "FAILED", "goal_handle_inactive", ErrorCode::CANCELLED};

    if (phrase_key.empty()) {
        publishFeedback(gh, SayState::FAILED, "empty_phrase");
        return {false, "FAILED", "empty_phrase", ErrorCode::INVALID_ARGUMENT};
    }

    // ── READY ─────────────────────────────────────────────
    publishFeedback(gh, SayState::READY, phrase_key);

    // ── LOADING ───────────────────────────────────────────
    // Knowledge::get_phrase() busca la key en phrases/,
    // selecciona una frase aleatoria y resuelve {placeholders}
    // contra el world state. Devuelve la cadena lista para TTS.
    publishFeedback(gh, SayState::LOADING);

    std::string utterance;
    if (phrase_key == "day_of_week") {
        utterance = currentDayOfWeekUtterance();
    } else if (phrase_key.rfind(kFollowToPrefix, 0U) == 0U) {
        utterance = followToDestinationUtterance(phrase_key);
    } else if (const std::string dyn = dynamicTimeUtterance(phrase_key); !dyn.empty()) {
        utterance = dyn;
    } else {
        utterance = knowledge_->get_phrase(phrase_key, "");
    }

    // --- EFECTO FALLBACK ---
    if (utterance.empty()) {
        // Si el Knowledge no encontró la llave, asumimos que 'phrase_key' 
        // es el texto directo que se quiere mandar a reproducir.
        RCLCPP_INFO(node_->get_logger(), 
                    "Say: Key '%s' not found in YAML. Using raw argument as fallback.", 
                    phrase_key.c_str());
        utterance = phrase_key; 
    }

    // --- LIMPIEZA DE GUIONES BAJOS ---
    // Reemplaza cada '_' por un espacio ' ' directamente sobre la cadena final
    std::replace(utterance.begin(), utterance.end(), '_', ' ');

    // Se dejó un solo log limpio con la cadena final procesada
    RCLCPP_INFO(node_->get_logger(), "Say: '%s'", utterance.c_str());

    // ── SPEAKING ──────────────────────────────────────────
    publishFeedback(gh, SayState::SPEAKING, utterance);

    const bool ok = hri_->Say(utterance);

    // ── SUCCESS / FAILED ──────────────────────────────────
    if (ok) {
        publishFeedback(gh, SayState::SUCCESS, utterance);
        return {true, "SUCCESS", "uttered: " + utterance, ErrorCode::NONE};
    }

    publishFeedback(gh, SayState::FAILED, "tts_failed");
    return {false, "FAILED", "tts_failed: " + utterance, ErrorCode::SERVICE_UNAVAILABLE};
}

// =========================================================
// publishFeedback
// =========================================================
void Say::publishFeedback(const std::shared_ptr<GoalHandle>& gh,
                          SayState                           state,
                          const std::string&                 detail)
{
    if (!gh->is_active()) return;

    std::string msg = "[say] " + stateName(state);
    if (!detail.empty()) msg += ": " + detail;

    auto fb = std::make_shared<ExecuteTask::Feedback>();
    fb->feedback.message = msg;
    gh->publish_feedback(fb);

    RCLCPP_INFO(node_->get_logger(), "%s", msg.c_str());
}

// =========================================================
// stateName
// =========================================================
std::string Say::stateName(SayState s)
{
    switch (s) {
        case SayState::READY:    return "READY";
        case SayState::LOADING:  return "LOADING";
        case SayState::SPEAKING: return "SPEAKING";
        case SayState::SUCCESS:  return "SUCCESS";
        case SayState::FAILED:   return "FAILED";
        default:                 return "UNKNOWN";
    }
}
