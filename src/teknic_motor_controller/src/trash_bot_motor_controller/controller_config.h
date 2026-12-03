// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef TEKNIC_CONTROLLER_CONFIG_H
#define TEKNIC_CONTROLLER_CONFIG_H

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

struct ControllerConfig {
    double max_velocity = 0.0;
    double max_acceleration = 0.0;
    double max_torque_percentage = 0.0;
    std::int64_t motor_count = 2;
    std::vector<std::int64_t> gear_ratio{1, 1};
    double wheel_base = 0.0;
    double wheel_radius = 0.0;

    void validate() const {
        if (!std::isfinite(max_velocity) || max_velocity < 0.0 ||
            !std::isfinite(max_acceleration) || max_acceleration < 0.0 ||
            !std::isfinite(max_torque_percentage) ||
            max_torque_percentage < 0.0 || max_torque_percentage > 100.0 ||
            motor_count < 2 || motor_count % 2 != 0 ||
            gear_ratio.size() != 2 || gear_ratio[0] <= 0 || gear_ratio[1] <= 0 ||
            !std::isfinite(wheel_base) || wheel_base < 0.0 ||
            !std::isfinite(wheel_radius) || wheel_radius < 0.0) {
            throw std::invalid_argument("Invalid controller configuration");
        }
    }
};

#endif
