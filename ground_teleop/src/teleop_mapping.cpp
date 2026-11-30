// SPDX-License-Identifier: MPL-2.0
#include "ground_teleop/teleop_mapping.hpp"

#include <cmath>

namespace ground_teleop {

TeleopCommand map_joy(const std::vector<float> &axes, const std::vector<int> &buttons, const TeleopConfig &config) {
    TeleopCommand command{false, 0.0, 0.0, ""};
    const int n_axes = static_cast<int>(axes.size());
    const int n_buttons = static_cast<int>(buttons.size());
    if (config.deadman_button < 0 || config.deadman_button >= n_buttons) {
        command.error = "deadman_button " + std::to_string(config.deadman_button) + " out of range, joy has " + std::to_string(n_buttons) + " buttons";
        return command;
    }
    if (config.x_axis < 0 || config.x_axis >= n_axes || config.y_axis < 0 || config.y_axis >= n_axes) {
        command.error = "x_axis " + std::to_string(config.x_axis) + " or y_axis " + std::to_string(config.y_axis) + " out of range, joy has " + std::to_string(n_axes) + " axes";
        return command;
    }
    if (buttons[config.deadman_button] == 0) {
        return command;
    }
    const double x = axes[config.x_axis];
    const double y = axes[config.y_axis];
    if (!std::isfinite(x) || !std::isfinite(y)) {
        command.error = "non-finite stick value";
        return command;
    }
    command.deadman_held = true;
    command.x_mps = config.x_axis_sign * x * config.velocity_max_mps;
    command.y_mps = config.y_axis_sign * y * config.velocity_max_mps;
    //A diagonal reaches sqrt(2) times the maximum: cap the norm
    const double norm = std::hypot(command.x_mps, command.y_mps);
    if (norm > config.velocity_max_mps) {
        command.x_mps *= config.velocity_max_mps / norm;
        command.y_mps *= config.velocity_max_mps / norm;
    }
    return command;
}

}  // namespace ground_teleop
