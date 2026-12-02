// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "sim/DrivetrainSim.h"

#include <type_traits>
#include <utility>

#include "sim/PhysicsWorld.h"
#include "subsystems/swerve/generated/TunerConstants.h"

namespace sim {

namespace {

namespace p6 = mayhem::sim::phoenix6;

mayhem::sim::swerve::DrivetrainConstants Constants() {
  using Module = std::remove_cvref_t<decltype(TunerConstants::FrontLeft)>;
  // Voltage closed loops; the drive request does not enable FOC (no Phoenix Pro license).
  return p6::DrivetrainConstantsFrom<Module>(
      {&TunerConstants::FrontLeft, &TunerConstants::FrontRight, &TunerConstants::BackLeft,
       &TunerConstants::BackRight},
      TunerConstants::kSpeedAt12Volts.value(), false, mayhem::sim::DcMotor::KrakenX60());
}

}  // namespace

DrivetrainSim::DrivetrainSim(std::function<frc::Rotation2d()> operatorForward)
    : p6::DrivetrainSim(
          []() -> mayhem::sim::SwerveSim& { return PhysicsWorld::Get().Swerve(); }, Constants(),
          std::move(operatorForward),
          // The robot was placed at the reset pose (unless a test keeps its own placement).
          [](const frc::Pose2d& pose) { PhysicsWorld::Get().OnOdometryReset(pose); }) {
  PhysicsWorld::Get().SetControlTick([this](double fpgaSeconds) { ControlTick(fpgaSeconds); });
}

DrivetrainSim::~DrivetrainSim() {
  if (PhysicsWorld::Exists()) {
    PhysicsWorld::Get().SetControlTick({});
  }
}

}  // namespace sim
