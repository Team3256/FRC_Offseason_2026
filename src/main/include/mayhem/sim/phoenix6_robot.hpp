#pragma once
// mayhem::sim Phoenix 6 robot harness (C++20, Phoenix 6 v26 + WPILib 2026): the parts of a
// simulated robot every Phoenix robot writes the same way, so a robot project keeps only its own
// mechanisms and its game.
//
// MotorBank: the robot's real TalonFX objects, each on a TalonFx emulator configured from the same
// TalonFXConfiguration, grouped by the mechanism (plant) they drive.
//
//   mayhem::sim::phoenix6::MotorBank<Mechanism> motors;
//   motors.Attach(Mechanism::kPivot, talon, config, DcMotor::KrakenX60(), DcMotor::KrakenX60Foc());
//   // each robot loop:  motors.ReadControls();
//   // each 1 ms step:   if (disabled) motors.Neutral();  motors.Step(Mechanism::kPivot, plant, dt, bus);
//
// ReadControls resolves Follower / StrictFollower leaders, and runs DynamicMotionMagicVoltage (which
// FromApplied does not take) as Motion Magic with the request's cruise and acceleration.
//
// DrivetrainSim: Phoenix's SwerveDrivetrain runs its requests and odometry on a 250 Hz thread that
// reads status signals on the wall clock, which cannot follow stepped time. In simulation the
// drivetrain hands its requests here instead; call ControlTick every 4 ms of simulated time. It
// updates a WPILib pose estimator from the simulated modules and gyro (Phoenix's default standard
// deviations), then applies the current request with SwerveRequestEmulator.
#include "mayhem/sim/phoenix6.hpp"
#include "mayhem/sim/swerve.hpp"
#include "mayhem/sim/swerve_requests.hpp"
#include "mayhem/sim/talonfx.hpp"
#include "mayhem/sim/wpilib_sim.hpp"

#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/DynamicMotionMagicVoltage.hpp>
#include <ctre/phoenix6/swerve/SwerveDrivetrain.hpp>
#include <frc/estimator/SwerveDrivePoseEstimator.h>
#include <frc/kinematics/SwerveDriveKinematics.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace mayhem::sim::phoenix6 {

template <class Mechanism>
class MotorBank {
 public:
  struct Entry {
    ctre::phoenix6::hardware::TalonFX* device;
    int id;
    Mechanism mechanism;
    TalonFx emulator;
    bool follower = false;
  };

  /** Simulates {@code device} (configured like the real one) as part of {@code mechanism}. */
  TalonFx& Attach(Mechanism mechanism, ctre::phoenix6::hardware::TalonFX& device,
                  const ctre::phoenix6::configs::TalonFXConfiguration& config, const DcMotor& trapezoidal,
                  const DcMotor& foc) {
    m_entries.push_back(std::make_unique<Entry>(
        Entry{&device, device.GetDeviceID(), mechanism, TalonFx{trapezoidal, foc, FromPhoenix(config)}}));
    return m_entries.back()->emulator;
  }

  Entry* Find(const ctre::phoenix6::hardware::TalonFX& device) const {
    for (const auto& m : m_entries) {
      if (m->device == &device) return m.get();
    }
    return nullptr;
  }

  /** The emulator standing in for {@code device}; throws if it was never attached. */
  const TalonFx& Motor(const ctre::phoenix6::hardware::TalonFX& device) const {
    const auto* m = Find(device);
    if (!m) throw std::logic_error("MotorBank: motor was never attached");
    return m->emulator;
  }

  /** TalonFX::SetPosition (a config call, not a control request). */
  void SetMechanismPosition(const ctre::phoenix6::hardware::TalonFX& device, double rotations) {
    if (auto* m = Find(device)) m->emulator.SetMechanismPosition(rotations);
  }

  /** Reads every motor's applied control into its emulator (once per robot loop). */
  void ReadControls() {
    for (auto& m : m_entries) {
      const auto applied = m->device->GetAppliedControl();
      if (!applied) continue;
      auto request = FromApplied(*applied);
      // Dynamic Motion Magic (the profile in the request): its cruise and acceleration into the
      // emulated Talon's profile, then plain Motion Magic to the position.
      if (const auto* dyn =
              dynamic_cast<const ctre::phoenix6::controls::DynamicMotionMagicVoltage*>(applied.get())) {
        auto cfg = m->emulator.Config();
        cfg.mmCruiseVelocity = dyn->Velocity.value();
        cfg.mmAcceleration = dyn->Acceleration.value();
        m->emulator.Configure(cfg);
        request = MotionMagicVoltage{dyn->Position.value(), dyn->FeedForward.value(), dyn->Slot, dyn->EnableFOC};
      }
      if (!request) continue;
      int leaderId = -1;
      if (const auto* f = std::get_if<Follower>(&*request)) {
        leaderId = f->leaderId;
      } else if (const auto* s = std::get_if<StrictFollower>(&*request)) {
        leaderId = s->leaderId;
      }
      m->follower = leaderId >= 0;
      if (m->follower) {
        for (auto& other : m_entries) {
          if (other->id == leaderId && other.get() != m.get()) m->emulator.SetLeader(&other->emulator);
        }
      }
      m->emulator.SetControl(*request);
    }
  }

  /** Every motor to neutral (a disabled or browned-out robot), whatever it was last told. */
  void Neutral() {
    for (auto& m : m_entries) m->emulator.SetControl(NeutralOut{});
  }

  /**
   * One physics step of {@code plant} (Arm, Elevator, Flywheel, Roller...) driven by every motor of
   * {@code mechanism}: leaders first, so a follower copies its leader's output from this step.
   */
  template <class Plant>
  void Step(Mechanism mechanism, Plant& plant, double dt, double bus) {
    double torque = 0, damping = 0;
    const double position = plant.RotorPosition(), velocity = plant.RotorVelocity();
    for (bool followers : {false, true}) {
      for (auto& m : m_entries) {
        if (m->mechanism == mechanism && m->follower == followers) {
          torque += m->emulator.Step(dt, bus, position, velocity);
          damping += m->emulator.RotorDamping();
        }
      }
    }
    plant.Step(dt, torque, damping);
  }

  /** {@code current} plus every motor's supply current, added in attach order (signed: regen). */
  double AddSupplyCurrent(double current) const {
    for (const auto& m : m_entries) current += m->emulator.SupplyCurrent();
    return current;
  }

  /** The motor voltage of the mechanism's leader (its first non-follower), or 0. */
  double LeaderVoltage(Mechanism mechanism) const {
    for (const auto& m : m_entries) {
      if (m->mechanism == mechanism && !m->follower) return m->emulator.MotorVoltage();
    }
    return 0;
  }

  /** Characterization: a mechanism's Motion Magic cruise / acceleration on its emulated Talons. */
  void SetMotionMagic(Mechanism mechanism, double cruise, double acceleration) {
    for (auto& m : m_entries) {
      if (m->mechanism == mechanism) {
        auto cfg = m->emulator.Config();
        cfg.mmCruiseVelocity = cruise;
        cfg.mmAcceleration = acceleration;
        m->emulator.Configure(cfg);
      }
    }
  }

  /** Largest stator current of a mechanism's motors as a fraction of their limit (0..1). */
  double StatorFraction(Mechanism mechanism) const {
    double worst = 0;
    for (const auto& m : m_entries) {
      if (m->mechanism == mechanism) {
        const auto& cfg = m->emulator.Config();
        const double limit = cfg.statorLimitEnable ? cfg.statorLimit : 1e9;
        worst = std::max(worst, std::abs(m->emulator.StatorCurrent()) / limit);
      }
    }
    return worst;
  }

  const std::vector<std::unique_ptr<Entry>>& Entries() const { return m_entries; }

 private:
  std::vector<std::unique_ptr<Entry>> m_entries;
};

/** Sets every swerve module's motors to neutral (disabled or browned out). */
inline void NeutralSwerve(SwerveSim& swerve) {
  for (std::size_t i = 0; i < swerve.ModuleCount(); i++) {
    swerve.DriveMotor(i).SetControl(NeutralOut{});
    swerve.SteerMotor(i).SetControl(NeutralOut{});
  }
}

/** roboRIO brownout: motor outputs are disabled below the threshold until the bus recovers. */
class Brownout {
 public:
  explicit Brownout(double volts = 4.75, double hysteresis = 0.5) : m_volts{volts}, m_hysteresis{hysteresis} {}
  /** Updates from the bus voltage; true while browned out. */
  bool Update(double bus) {
    if (bus < m_volts) {
      m_active = true;
      m_ever = true;
    } else if (bus > m_volts + m_hysteresis) {
      m_active = false;
    }
    return m_active;
  }
  bool Active() const { return m_active; }
  bool Ever() const { return m_ever; }

 private:
  double m_volts, m_hysteresis;
  bool m_active = false, m_ever = false;
};

/**
 * The drivetrain constants Phoenix's generated TunerConstants describe: module positions, gearing,
 * wheel radius and speed at 12 V, from the four SwerveModuleConstants.
 */
template <class ModuleConstants>
swerve::DrivetrainConstants DrivetrainConstantsFrom(const std::array<const ModuleConstants*, 4>& modules,
                                                    double speedAt12Volts, bool enableFoc, const DcMotor& driveMotor) {
  swerve::DrivetrainConstants c;
  for (const auto* m : modules) c.modulePositions.push_back({m->LocationX.value(), m->LocationY.value()});
  const auto& m = *modules[0];
  c.speedAt12Volts = speedAt12Volts;
  c.driveGearing = m.DriveMotorGearRatio;
  c.steerGearing = m.SteerMotorGearRatio;
  c.couplingRatio = m.CouplingGearRatio;
  c.wheelRadius = m.WheelRadius.value();
  c.enableFoc = enableFoc;
  c.driveMotor = driveMotor;
  return c;
}

class DrivetrainSim {
 public:
  using SwerveDriveState = ctre::phoenix6::swerve::impl::SwerveDrivetrainImpl::SwerveDriveState;

  /**
   * @param swerve the simulated chassis (looked up on every use: the world may be rebuilt).
   * @param operatorForward Phoenix's operator forward direction (field-centric requests).
   * @param onReset called by ResetPose with the reset pose (a sim that places the robot there).
   */
  DrivetrainSim(std::function<SwerveSim&()> swerve, const swerve::DrivetrainConstants& constants,
                std::function<frc::Rotation2d()> operatorForward,
                std::function<void(const frc::Pose2d&)> onReset = {})
      : m_swerve{std::move(swerve)},
        m_operatorForward{std::move(operatorForward)},
        m_onReset{std::move(onReset)},
        m_kinematics{Location(constants, 0), Location(constants, 1), Location(constants, 2), Location(constants, 3)},
        m_estimator{m_kinematics,    Gyro(),         Positions(), ToPose2d(m_swerve().Pose()),
                    {0.1, 0.1, 0.1}, {0.9, 0.9, 0.9}},
        m_emulator{constants} {
    m_state.ModuleStates.resize(4);
    m_state.ModuleTargets.resize(4);
    m_state.ModulePositions.resize(4);
    UpdateState(0);
  }

  /** The request Phoenix would re-apply every 4 ms (converted now; requests are plain data). */
  void SetControl(const ctre::phoenix6::swerve::requests::SwerveRequest& request) {
    if (auto converted = FromRequest(request)) m_request = std::move(*converted);
  }

  /** Every 4 ms of simulated time: odometry from the modules and gyro, then the request. */
  void ControlTick(double fpgaSeconds) {
    m_estimator.UpdateWithTime(units::second_t{fpgaSeconds}, Gyro(), Positions());
    UpdateState(fpgaSeconds);
    swerve::ControlParameters params;
    params.poseX = m_state.Pose.X().value();
    params.poseY = m_state.Pose.Y().value();
    params.heading = m_state.Pose.Rotation().Radians().value();
    params.operatorForwardDirection = m_operatorForward().Radians().value();
    params.timestamp = fpgaSeconds;
    params.updatePeriod = kOdometryPeriod;
    params.currentSpeeds = {m_state.Speeds.vx.value(), m_state.Speeds.vy.value(), m_state.Speeds.omega.value()};
    m_emulator.Apply(m_request, m_swerve(), params);
  }

  const SwerveDriveState& State() const { return m_state; }

  void ResetPose(const frc::Pose2d& pose) {
    if (m_onReset) m_onReset(pose);
    m_estimator.ResetPosition(Gyro(), Positions(), pose);
    m_state.Pose = pose;
  }

  /** Phoenix: the robot's heading becomes the operator's forward direction plus {@code rotation}. */
  void SeedFieldCentric(const frc::Rotation2d& rotation) {
    const frc::Pose2d pose{m_estimator.GetEstimatedPosition().Translation(), m_operatorForward() + rotation};
    m_estimator.ResetPosition(Gyro(), Positions(), pose);
    m_state.Pose = pose;
  }

  void AddVisionMeasurement(const frc::Pose2d& pose, double fpgaSeconds,
                            std::optional<std::array<double, 3>> stdDevs) {
    if (stdDevs) {
      m_estimator.AddVisionMeasurement(pose, units::second_t{fpgaSeconds},
                                       wpi::array<double, 3>{(*stdDevs)[0], (*stdDevs)[1], (*stdDevs)[2]});
    } else {
      m_estimator.AddVisionMeasurement(pose, units::second_t{fpgaSeconds});
    }
    m_state.Pose = m_estimator.GetEstimatedPosition();
  }

 private:
  static constexpr double kOdometryPeriod = 1.0 / 250;

  static frc::Translation2d Location(const swerve::DrivetrainConstants& c, std::size_t i) {
    return {units::meter_t{c.modulePositions.at(i)[0]}, units::meter_t{c.modulePositions.at(i)[1]}};
  }

  frc::Rotation2d Gyro() const { return frc::Rotation2d{units::radian_t{m_swerve().GyroYaw()}}; }

  wpi::array<frc::SwerveModulePosition, 4> Positions() const {
    auto& swerve = m_swerve();
    wpi::array<frc::SwerveModulePosition, 4> out{wpi::empty_array};
    for (std::size_t i = 0; i < 4; i++) {
      out[i] = {units::meter_t{swerve.ModuleDrivePosition(i)},
                frc::Rotation2d{units::radian_t{swerve.ModuleSteerAngle(i)}}};
    }
    return out;
  }

  void UpdateState(double fpgaSeconds) {
    auto& swerve = m_swerve();
    wpi::array<frc::SwerveModuleState, 4> states{wpi::empty_array};
    for (std::size_t i = 0; i < 4; i++) {
      states[i] = {units::meters_per_second_t{swerve.ModuleDriveVelocity(i)},
                   frc::Rotation2d{units::radian_t{swerve.ModuleSteerAngle(i)}}};
      m_state.ModuleStates[i] = states[i];
    }
    const auto positions = Positions();
    for (std::size_t i = 0; i < 4; i++) m_state.ModulePositions[i] = positions[i];
    const auto& targets = m_emulator.TargetStates();
    for (std::size_t i = 0; i < 4 && i < targets.size(); i++) {
      m_state.ModuleTargets[i] = {units::meters_per_second_t{targets[i].speed},
                                  frc::Rotation2d{units::radian_t{targets[i].angle}}};
    }
    m_state.Pose = m_estimator.GetEstimatedPosition();
    m_state.Speeds = m_kinematics.ToChassisSpeeds(states);
    m_state.RawHeading = Gyro();
    m_state.Timestamp = units::second_t{fpgaSeconds};
    m_state.OdometryPeriod = units::second_t{kOdometryPeriod};
    m_state.SuccessfulDaqs++;
  }

  std::function<SwerveSim&()> m_swerve;
  std::function<frc::Rotation2d()> m_operatorForward;
  std::function<void(const frc::Pose2d&)> m_onReset;
  frc::SwerveDriveKinematics<4> m_kinematics;
  frc::SwerveDrivePoseEstimator<4> m_estimator;
  swerve::SwerveRequestEmulator m_emulator;
  swerve::SwerveRequest m_request = swerve::Idle{};
  SwerveDriveState m_state{};
};

}  // namespace mayhem::sim::phoenix6
