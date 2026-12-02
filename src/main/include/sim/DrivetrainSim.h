// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <functional>

#include <frc/geometry/Rotation2d.h>

#include "mayhem/sim/phoenix6_robot.hpp"

namespace sim {

/**
 * The drivetrain in simulation: Mayhem's phoenix6::DrivetrainSim (Phoenix's requests and odometry
 * on simulated time) on this robot's PhysicsWorld chassis, with the TunerConstants modules. It
 * ticks on the world's control tick while it exists, and a pose reset places the simulated robot
 * there.
 */
class DrivetrainSim final : public mayhem::sim::phoenix6::DrivetrainSim {
 public:
  explicit DrivetrainSim(std::function<frc::Rotation2d()> operatorForward);
  ~DrivetrainSim();
  DrivetrainSim(const DrivetrainSim&) = delete;
  DrivetrainSim& operator=(const DrivetrainSim&) = delete;
};

}  // namespace sim
