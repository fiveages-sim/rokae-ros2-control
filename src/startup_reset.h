#pragma once

#include "shutdown_guard.h"
#include <chrono>
#include <stdexcept>
#include <string>

namespace rokae_ros2_control::detail {
constexpr int kStartupResetRefused = 4;
enum class StartupResetOutcome { complete, refused, failed, timed_out, unavailable };

// The helper finishes and exits before the driver creates its SDK connection.
// A timeout/failure never authorizes starting the new realtime session.
StartupResetOutcome resetBeforeStartup(
    const ShutdownEndpoint& endpoint,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(5000),
    std::string executable = {});

enum class StartupResetDecision { complete, refused };

// Kept independent of SDK types so refusal and postconditions can be tested
// without connecting a robot. The process wrapper must skip SDK destructors
// on refusal: disconnect/destruction can stop another client's NRT motion.
template<class Backend>
StartupResetDecision resetStartupSession(Backend& backend) {
    if (!backend.claimIfIdleOrRealtime()) return StartupResetDecision::refused;
    backend.stopRealtimeMove();
    backend.stopStateStream();
    backend.setIdle();
    backend.powerOff();
    if (!backend.confirmIdleAndOff()) {
        throw std::runtime_error("startup reset did not confirm Idle and power-off");
    }
    backend.disconnect();
    return StartupResetDecision::complete;
}
} // namespace rokae_ros2_control::detail
