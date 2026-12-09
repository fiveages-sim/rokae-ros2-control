#pragma once

#include <rokae/data_types.h>
#include <array>
#include <cmath>
#include <cctype>
#include <functional>
#include <optional>
#include <sstream>
#include <system_error>

namespace rokae_ros2_control::detail {

using CartesianStiffness = std::array<double, 6>;
inline constexpr CartesianStiffness kCartesianImpedanceMax{3000, 3000, 3000, 300, 300, 300};

template<class Values>
bool validCartesianImpedance(const Values &values) {
    if (values.size() != kCartesianImpedanceMax.size()) return false;
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (!std::isfinite(values[i]) || values[i] <= 0.0 || values[i] > kCartesianImpedanceMax[i]) {
            return false;
        }
    }
    return true;
}

// Hardware parameters are strings; accept comma- or whitespace-separated
// values, optionally in brackets, but do not ignore malformed suffixes.
inline std::optional<CartesianStiffness> parseCartesianImpedance(const std::string &text) {
    std::istringstream in(text);
    in >> std::ws;
    const bool bracketed = in.peek() == '[';
    if (bracketed) in.get();
    const bool comma_separated = text.find(',') != std::string::npos;

    CartesianStiffness values{};
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (!(in >> values[i])) return std::nullopt;
        if (i + 1 < values.size()) {
            if (comma_separated) {
                char separator{};
                if (!(in >> separator) || separator != ',') return std::nullopt;
            } else if (!std::isspace(in.peek())) {
                return std::nullopt;
            }
        }
    }
    if (bracketed) {
        char end{};
        if (!(in >> end) || end != ']') return std::nullopt;
    }
    in >> std::ws;
    if (!in.eof() || !validCartesianImpedance(values)) return std::nullopt;
    return values;
}

template<class Controller>
void startCartesianImpedance(Controller &controller, const CartesianStiffness &stiffness,
                             const std::function<rokae::JointPosition()> &callback) {
    constexpr std::array<double, 16> identity_frame{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    };
    std::error_code ec;
    controller.setFcCoor(identity_frame, rokae::FrameType::world, ec);
    if (ec) throw std::system_error(ec, "setFcCoor(world)");
    controller.setCartesianImpedance(stiffness, ec);
    if (ec) throw std::system_error(ec, "setCartesianImpedance");
    // xCore negotiates the command format in startMove using the registered callback type.
    controller.setControlLoop(callback, 50, true);
    controller.startMove(rokae::RtControllerMode::cartesianImpedance);
}

} // namespace rokae_ros2_control::detail
