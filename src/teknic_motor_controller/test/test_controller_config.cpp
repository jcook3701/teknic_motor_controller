// SPDX-License-Identifier: GPL-3.0-or-later
#include "controller_config.h"
#include <gtest/gtest.h>
#include <limits>

TEST(ControllerConfig, AcceptsLegacyConfiguration) {
    ControllerConfig config;
    config.max_velocity = 1000.0;
    config.max_acceleration = 10.0;
    config.max_torque_percentage = 100.0;
    config.gear_ratio = {4, 1};
    config.wheel_base = 0.8636;
    config.wheel_radius = 0.127;
    EXPECT_NO_THROW(config.validate());
}

TEST(ControllerConfig, RejectsInvalidGearRatio) {
    ControllerConfig config;
    config.gear_ratio = {};
    EXPECT_THROW(config.validate(), std::invalid_argument);
    config.gear_ratio = {4, 0};
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(ControllerConfig, RejectsInvalidLimits) {
    ControllerConfig config;
    config.max_velocity = std::numeric_limits<double>::infinity();
    EXPECT_THROW(config.validate(), std::invalid_argument);
    config.max_velocity = 0.0;
    config.max_torque_percentage = 101.0;
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(ControllerConfig, RejectsInvalidMotorCount) {
    ControllerConfig config;
    config.motor_count = 3;
    EXPECT_THROW(config.validate(), std::invalid_argument);
}
