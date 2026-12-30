#pragma once

#include <string>

namespace ErrorCode
{
inline constexpr const char* NONE                = "NONE";
inline constexpr const char* NOT_FOUND           = "NOT_FOUND";
inline constexpr const char* POSE_OUT_OF_RANGE   = "POSE_OUT_OF_RANGE";
inline constexpr const char* DOOR_CLOSED         = "DOOR_CLOSED";
inline constexpr const char* BUMPER              = "BUMPER";
inline constexpr const char* UNKNOWN_LOCATION    = "UNKNOWN_LOCATION";
inline constexpr const char* NO_SPEECH           = "NO_SPEECH";
inline constexpr const char* TIMEOUT             = "TIMEOUT";
inline constexpr const char* CANCELLED           = "CANCELLED";
inline constexpr const char* ARM_UNAVAILABLE     = "ARM_UNAVAILABLE";
inline constexpr const char* SERVICE_UNAVAILABLE = "SERVICE_UNAVAILABLE";
inline constexpr const char* INVALID_ARGUMENT    = "INVALID_ARGUMENT";
inline constexpr const char* RESOURCE_BUSY       = "RESOURCE_BUSY";
inline constexpr const char* HARDWARE_ERROR      = "HARDWARE_ERROR";
inline constexpr const char* NAVIGATION_FAILED   = "NAVIGATION_FAILED";
inline constexpr const char* PLANNING_FAILED     = "PLANNING_FAILED";
inline constexpr const char* TF_ERROR            = "TF_ERROR";
inline constexpr const char* UNKNOWN_ACTION      = "UNKNOWN_ACTION";
inline constexpr const char* EXCEPTION           = "EXCEPTION";
inline constexpr const char* UNKNOWN_ERROR       = "UNKNOWN_ERROR";
}  // namespace ErrorCode

struct Result
{
    bool        success;   // true = SUCCESS, false = FAILURE
    std::string state;     // último estado de la FSM ("SUCCESS", "FAILED", ...)
    std::string message;   // contexto para el supervisor (qué pasó y por qué)
    std::string error_code{""}; // código estructurado (ErrorCode::*)
};
