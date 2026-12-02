#pragma once
// mayhem::games::rebuilt2026: the FRC 2026 REBUILT game for mayhem::sim. Header-only, C++17.
//
// The field as built and the game as refereed, so a robot's simulated match plays out the way a
// real one would:
// - Geometry from the official FE-2026 field CAD (as AdvantageScope ships it) and the game
//   manual (TU22). The HUB is the CAD itself for FUEL (rebuilt2026_hub_mesh.hpp: funnel, roof,
//   internal walls, ramps, the FUEL counter's plates and lane dividers, the exit slots), so a
//   ball falls through the opening, rolls down the ramps, is driven through the counter by its
//   wheels and leaves through the four exits into the NEUTRAL ZONE on its own. Robots meet the
//   HUB's solid 47 in body.
// - Scoring the way the manual defines it (6.5.1): a FUEL counts when it passes the counter's
//   sensors, not when it enters the opening. It is worth 1 point if that HUB is active then, or
//   was within the last 3 s (6.5: processing time), and nothing otherwise (still counted).
// - The match timeline (6.4.1, Table 6-3): AUTO 20 s, TELEOP 140 s as TRANSITION 10 s, SHIFTS 1-4
//   of 25 s, END GAME 30 s. The alliance that scored more FUEL in AUTO (the 3 s after AUTO count)
//   is inactive in SHIFT 1, then the HUBs alternate; a tie is the FMS's pick (seeded).
// - TOWER points (6.5.2) at the manual's assessment moments, from levels the robot reports.
// - The OUTPOST (5.9.2): the CHUTE (15 degree tunnel, 24 FUEL staged behind a door the HUMAN
//   PLAYER opens), the CORRAL robots push FUEL into through the bottom opening, a HUMAN PLAYER who
//   reloads the CHUTE from the CORRAL or throws FUEL over the wall (G425).
// - FUEL that leaves the FIELD any other way is put back near where it left by FIELD STAFF (6.8).
// - Staging (6.3.4) from the CAD: the NEUTRAL ZONE grid, 24 per DEPOT, 24 per CHUTE.
//
// Frame: WPILib field frame, blue ALLIANCE WALL at x = 0; red is blue turned 180 degrees about the
// field centre. Values marked [EST] are not in the manual or the CAD; everything else is.
//
// Use: Game game({}, score); add your robot to game.Fuel() (AddRobot, AddIntake); SetMode(mode, t)
// when the DriverStation mode changes; every 1 ms step your robots against game.FieldTerrain()
// and game.RobotObstacles(), then game.Step(dt, t). FUEL sleeps at rest (BallParams::sleep), so
// a full field costs only the balls that are moving.
#include "mayhem/games/rebuilt2026_hub_mesh.hpp"
#include "mayhem/sim/field.hpp"
#include "mayhem/sim/game_pieces.hpp"
#include "mayhem/sim/mesh.hpp"
#include "mayhem/sim/rng.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mayhem::games::rebuilt2026 {

using sim::Vec2;
using sim::Vec3;

inline constexpr double kInch = 0.0254;
inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kFieldLength = 16.541;  // welded AprilTag layout, 651.2 in
inline constexpr double kFieldWidth = 8.069;    // 317.7 in

/** A blue-half point on `red`'s half (turned 180 degrees about the field centre). */
inline Vec2 Side(bool red, double x, double y) { return red ? Vec2{kFieldLength - x, kFieldWidth - y} : Vec2{x, y}; }

/** The ALLIANCE WALLS and guardrails. */
namespace walls {
inline constexpr double kAllianceWallHeight = 1.9909;  // CAD: OUTPOST / TOWER WALL top rail
inline constexpr double kGuardrailHeight = 0.5229;     // CAD: configurable guardrail (20 in polycarbonate)
inline constexpr double kThickness = 0.05;
}  // namespace walls

/** The HUB (5.4), blue; hub-local coordinates: x toward the NEUTRAL ZONE, y left, z up. */
namespace hub {
inline constexpr double kCenterX = 4.6256, kCenterY = 4.0345;  // CAD HUB BASE centre (AprilTags agree)
inline constexpr double kHalf = 0.5973;                       // 47 in body (outer faces of the panels)
inline constexpr double kBodyTop = 1.2732;                    // side panels
inline constexpr double kTop = 1.5102;                        // diffusers (the lit band)
inline constexpr double kRimHeight = 72 * kInch;              // front edge of the 41.7 in hexagonal opening
inline constexpr double kOpeningAcrossFlats = 41.7 * kInch;
inline constexpr double kFunnelBaseZ = 1.4018;                // bottom of the funnel (GE-26315)
inline constexpr double kExitBottom = 0.7652, kExitTop = 0.9906;  // the four exits in the rear face
// The FUEL counter (GE-26400): four lanes down a 21 degree plate, two driven 2 in wheels a side.
inline constexpr std::array<double, 4> kLaneCenterY{-0.4179, -0.1338, 0.1338, 0.4179};
inline constexpr double kCounterHalfWidth = 0.527;  // side plates
inline constexpr double kLaneSlope = 0.3836;        // dz/dx down the bottom plate (21.0 degrees)
/** The sensors: where a ball passes the counter wheels (between the two wheel rows). */
inline constexpr double kSensorX = (cad::kCounterWheelX0 + cad::kCounterWheelX1) / 2;
inline constexpr double kCounterZ0 = cad::kCounterWheelZ0 - 0.10, kCounterZ1 = cad::kCounterWheelZ1 + 0.10;
/** The lane dividers' noses (GE-26404 pairs, centre lines) facing the incoming balls. */
inline constexpr double kDividerNoseX = 0.3511;
inline constexpr std::array<double, 3> kDividerY{-0.2675, 0, 0.2675};
/** Surface speed of the counter wheels [EST] and the most they change a ball's speed [EST]. */
inline constexpr double kWheelSpeed = 1.6, kWheelGrip = 18.0;

inline Vec2 Center(bool red) { return Side(red, kCenterX, kCenterY); }
/** Field point -> `red`'s hub-local frame. */
inline Vec3 ToLocal(bool red, const Vec3& p) {
  const Vec2 c = Center(red);
  const double s = red ? -1 : 1;
  return {s * (p[0] - c[0]), s * (p[1] - c[1]), p[2]};
}
/** Hub-local direction -> field direction. */
inline Vec3 DirectionToField(bool red, const Vec3& d) {
  const double s = red ? -1 : 1;
  return {s * d[0], s * d[1], d[2]};
}
}  // namespace hub

/** The BUMPS (5.5): two 15 degree ramps meeting at a ridge, either side of each HUB. */
namespace bump {
inline constexpr double kDepth = 1.1276;          // 44.4 in, along x
inline constexpr double kWidth = 1.8562;          // 73 in, along y
inline constexpr double kHeight = 0.1654;         // 6.513 in
inline constexpr double kEdgeHeight = 0.0154;     // CAD: the plastic's edge
inline constexpr std::array<double, 2> kCenterY{2.5123, 5.5567};
inline std::vector<Vec2> Profile() {
  const double h = kDepth / 2;
  return {{-h, 0}, {-h + 0.004, kEdgeHeight}, {0, kHeight}, {h - 0.004, kEdgeHeight}, {h, 0}};
}
}  // namespace bump

/** The TRENCHES (5.6): an arm robots drive under, on a 47 in deep body against the bump. */
namespace trench {
inline constexpr double kArmBottom = 0.5652, kArmTop = 0.6668;  // 22.25 in clearance; 4 in tube
inline constexpr double kArmHalfX = 0.0508;                     // main tube, about the HUB's x
inline constexpr double kOpening = 1.2786;                      // 50.34 in from the guardrail
inline constexpr double kBodyWidth = 0.3048;                    // skirts: opening to bump
inline constexpr double kBodyHeight = 0.5038;
inline constexpr double kRiserHalfX = 0.0762, kRiserHeight = 0.743;  // the arm's pivot riser
inline constexpr double kHeight = 1.0223;                            // 40.25 in (AprilTag mounts)
inline constexpr double kTagMountHalfX = 0.0344, kTagMountY0 = 0.4983, kTagMountY1 = 0.7904;
}  // namespace trench

/** The TOWER (5.8), blue: on the ALLIANCE WALL, centred on AprilTag 31. */
namespace tower {
inline constexpr double kCenterY = 3.7457;
inline constexpr double kUprightX0 = 1.0176, kUprightX1 = 1.1067;  // 3.5 in deep
inline constexpr double kUprightHalfThickness = 0.01905;           // 1.5 in
inline constexpr double kUprightOffsetY = 0.4287;                  // 32.25 in apart (inner faces)
inline constexpr double kUprightHeight = 1.832;
inline constexpr double kRungX = 1.062, kRungRadius = 0.0211;      // 1.66 in OD
inline constexpr double kRungHalfLength = 0.5969;
inline constexpr std::array<double, 3> kRungZ{0.6858, 1.1430, 1.6002};  // LOW, MID, HIGH (27/45/63 in)
inline constexpr double kSupportX1 = 1.0128, kSupportZ0 = 0.8922, kSupportZ1 = 0.9366;
inline constexpr double kBaseX0 = 0, kBaseX1 = 1.1446, kBaseHalfY = 0.4953, kBaseHeight = 0.0051;
inline constexpr double kWallHalfY = 0.6255;  // 49.25 in TOWER WALL
}  // namespace tower

/** The DEPOT (5.7), blue: 3 in steel barriers, 1.125 in with hook fastener. */
namespace depot {
inline constexpr double kY0 = 5.4315, kY1 = 6.4983, kDepth = 0.6858, kBarrier = 0.0762, kHeight = 0.0286;
}  // namespace depot

/** The OUTPOST (5.9.2), blue; outpost-local: x from the FIELD face of the wall (negative behind it). */
namespace outpost {
inline constexpr double kCenterY = 0.666;            // AprilTag 29
inline constexpr double kOpeningHalfWidth = 0.4064;  // 32 in (the CHUTE's is 31.8 in)
inline constexpr double kCorralOpeningZ0 = 0.0476, kCorralOpeningZ1 = 0.2254;
inline constexpr double kPipeHalfWidth = 0.0211;     // 1-1/4 in Sch 40 divider
inline constexpr double kChuteOpeningZ0 = 28.1 * kInch, kChuteOpeningZ1 = 28.1 * kInch + 7 * kInch;
inline constexpr double kChuteSlope = 0.26795;       // tan 15 degrees, rising away from the FIELD
inline constexpr double kChuteHalfWidth = 0.3556;    // 28 in inside the sides
inline constexpr double kChuteLength = 0.79;
inline constexpr int kChuteCapacity = 25;
inline constexpr double kCorralX0 = -0.9542, kCorralX1 = -0.0492;
inline constexpr double kCorralHalfWidth = 0.4540;   // 35.8 in
inline constexpr double kCorralWallHeight = 0.2064;  // 8.13 in
/** The CORRAL floor: the exchange ramp, rising toward the FIELD (x, height). */
/** Exchange ramp under the CORRAL opening (outpost-local x, z): it rises toward the field and ends
 *  in a 1.9 in lip at the wall's field face. */
inline std::vector<Vec2> CorralFloor() {
  return {{-0.759, 0}, {-0.758, 0.0052}, {-0.0492, 0.0476}, {0, 0.0476}, {0.0005, 0}};
}
/** The 24 staged CHUTE FUEL (CAD), outpost-local (x, y from centre, z). */
inline std::vector<Vec3> StagedChute() {
  std::vector<Vec3> out;
  const double xs[5] = {-0.0698, -0.217, -0.3642, -0.5114, -0.6389};
  for (int row = 0; row < 5; ++row) {
    const int n = row == 4 ? 4 : 5;
    for (int k = 0; k < n; ++k) {
      const double y = (row == 4 ? -0.2288 : -0.305) + 0.1524 * k;
      out.push_back({xs[row], y, 0.7137 + kChuteSlope * -xs[row] + 0.0778});
    }
  }
  return out;
}
/** Outpost-local -> field (blue: x as is; red: from the red wall). */
inline Vec3 ToField(bool red, double x, double y, double z) {
  const Vec2 p = Side(red, x, kCenterY + y);
  return {p[0], p[1], z};
}
}  // namespace outpost

/** FUEL (5.10.1): 5.91 in high-density foam, 0.203-0.227 kg. */
namespace fuel {
inline constexpr double kRadius = 5.91 / 2 * kInch;
inline constexpr double kMass = 0.215;
inline constexpr int kTotal = 504, kPerDepot = 24, kPerChute = 24, kMaxPreload = 8;
inline sim::BallParams Params() {
  sim::BallParams b;
  b.radius = kRadius;
  b.mass = kMass;
  b.restitution = 0.55;     // foam on carpet [EST]
  b.rollingFriction = 0.06; // foam on carpet [EST]
  b.dragCd = 0.50;          // sphere, Re ~ 1e5
  b.magnus = 0.25;          // [EST]
  b.sleep = true;           // hundreds of resting balls cost nothing
  b.sleepSpeed = 0.01;      // a ball creeping slower than 1 cm/s for 0.25 s is at rest
  b.sleepTime = 0.25;
  return b;
}
}  // namespace fuel

/** Point values (Table 6-4) and BONUS RP thresholds (Table 6-5). */
namespace points {
inline constexpr int kFuel = 1;
inline constexpr int kTowerAutoL1 = 15, kTowerAutoMaxRobots = 2;
inline constexpr std::array<int, 4> kTowerTeleop{0, 10, 20, 30};
enum class Event { Regional, DistrictChampionship, Championship };
struct Thresholds { int energized, supercharged, traversal; };
inline Thresholds BonusThresholds(Event e) {
  switch (e) {
    case Event::DistrictChampionship: return {240, 360, 50};
    case Event::Championship: return {360, 500, 50};
    default: return {100, 360, 50};
  }
}
}  // namespace points

/** The match (6.4, Table 6-3), seconds. */
namespace timing {
inline constexpr double kAuto = 20, kTeleop = 140, kTransition = 10, kShift = 25, kEndGame = 30;
inline constexpr double kGrace = 3;  // FUEL still counts this long after a HUB deactivates (6.5)
}  // namespace timing

/** One alliance's score. */
struct AllianceScore {
  int fuelAuto = 0, fuelTeleop = 0;  // scored in an active HUB
  int fuelInactive = 0;              // through the sensors of an inactive HUB: 0 points
  int towerAuto = 0, towerTeleop = 0;
  int FuelActive() const { return fuelAuto + fuelTeleop; }
  int TowerPoints() const { return towerAuto + towerTeleop; }
  int Points() const { return FuelActive() * points::kFuel + TowerPoints(); }
  int AutoPoints() const { return fuelAuto * points::kFuel + towerAuto; }
};

struct RankingPoints {
  bool energized = false, supercharged = false, traversal = false;
  int match = 0;  // win 3, tie 1
  int Total() const { return match + energized + supercharged + traversal; }
};
inline RankingPoints Ranking(const AllianceScore& own, const AllianceScore& opponent,
                             points::Event event = points::Event::Regional) {
  const auto t = points::BonusThresholds(event);
  RankingPoints rp;
  rp.energized = own.FuelActive() >= t.energized;
  rp.supercharged = own.FuelActive() >= t.supercharged;
  rp.traversal = own.TowerPoints() >= t.traversal;
  rp.match = own.Points() > opponent.Points() ? 3 : own.Points() == opponent.Points() ? 1 : 0;
  return rp;
}

/** Both alliances, plus what happened (for tests and logs). */
struct Score {
  AllianceScore blue, red;
  AllianceScore& Of(bool isRed) { return isRed ? red : blue; }
  const AllianceScore& Of(bool isRed) const { return isRed ? red : blue; }
  int fuelReturned = 0;              // left the FIELD and put back (6.8)
  std::vector<std::string> events;   // "t=12.34 blue FUEL (active, 13)" ...
};

/** What the robot's DriverStation says (FMS mode). */
enum class Mode { Disabled, Auto, Teleop };

/** Match periods (Table 6-3). */
enum class Period { None, Auto, AutoGrace, Transition, Shift1, Shift2, Shift3, Shift4, EndGame, TeleopGrace, Over };

/** TOWER level a robot has reached (6.5.2), from where it is. */
struct ClimbState {
  bool offCarpetAndBase = false;       // touching neither the carpet nor the TOWER BASE
  bool onRungOrUpright = false;        // contacting a RUNG or UPRIGHT of its own TOWER
  double bumperBottom = 0;             // lowest point of its BUMPERS, m above the carpet
};
inline int TowerLevel(const ClimbState& c) {
  if (!c.offCarpetAndBase || !c.onRungOrUpright) return 0;
  if (c.bumperBottom > tower::kRungZ[1] + tower::kRungRadius) return 3;
  if (c.bumperBottom > tower::kRungZ[0] + tower::kRungRadius) return 2;
  return 1;
}

class Game {
 public:
  struct Options {
    bool field = true;          // false: an empty carpet (robot-logic tests); FUEL rules still apply
    int neutralFuel = 360;      // 360..408: 408 minus the FUEL preloaded in robots (6.3.4)
    bool stageFuel = true;      // place the staged FUEL (field only)
    std::uint64_t seed = 0;     // FMS tie-break
    double returnDelay = 2.0;   // FIELD STAFF putting a ball back (6.8) [EST]
  };

  /** Called when an alliance's points change: (red, text). */
  std::function<void(bool, const std::string&)> onPoints;
  /** TOWER levels of `red`'s robots at an assessment (6.5): AUTO end, and 3 s after TELEOP. */
  std::function<std::vector<int>(bool red)> towerLevels;

  Game(Options options, Score& score) : o_(options), score_(score), rng_(options.seed), fuel_(fuel::Params()) {
    if (o_.field) {
      BuildTerrain();
      BuildRobotObstacles();
      BuildFuelObstacles();
      BuildMeshes();
    }
  }
  Game(const Game&) = delete;
  Game& operator=(const Game&) = delete;

  sim::Terrain& FieldTerrain() { return terrain_; }
  sim::Obstacles& RobotObstacles() { return robotObstacles_; }
  sim::Obstacles& FuelObstacles() { return fuelObstacles_; }
  sim::GamePieces& Fuel() { return fuel_; }
  const sim::GamePieces& Fuel() const { return fuel_; }
  bool FieldEnabled() const { return o_.field; }

  /** Stage the FUEL: NEUTRAL ZONE grid, DEPOTS, CHUTES (6.3.4). */
  void PlaceFieldFuel() {
    if (!o_.field || !o_.stageFuel) return;
    for (const auto& p : NeutralFuel(o_.neutralFuel)) fuel_.Spawn(p[0], p[1]);
    for (bool red : {false, true}) {
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 6; ++c) {
          const Vec2 p = Side(red, 0.0762 + 0.1524 * r, 5.5839 + 0.1524 * c);
          fuel_.Spawn(p[0], p[1]);
        }
      for (const auto& q : outpost::StagedChute()) {
        const Vec3 p = outpost::ToField(red, q[0], q[1], q[2]);
        // Resting against each other and the door: let them settle.
        fuel_.Spawn(p[0], p[1], p[2]);
      }
    }
  }
  /** The NEUTRAL ZONE: the CAD's 12 x 30 grid at 6 in, plus up to 48 more in the box's outer columns. */
  static std::vector<Vec2> NeutralFuel(int count) {
    std::vector<Vec2> out;
    const double x0 = 7.4323, y0 = 1.7993, pitch = 0.1524;
    const double y1 = 6.2697;  // the other block's outer row
    for (int i = 0; i < 12; ++i)
      for (int j = 0; j < 30; ++j) {
        // Two blocks of 15 with the 2 in divider's gap between them (8 in centre to centre).
        const double y = j < 15 ? y0 + j * pitch : y1 - (29 - j) * pitch;
        out.push_back({x0 + i * pitch, y});
      }
    const int extra = std::clamp(count - 360, 0, 48);
    for (int k = 0; k < extra; ++k) {
      const int column = k / 24, row = (k % 24) / 2;  // alternate sides, two columns out on each
      const bool left = k % 2;
      const double y = left ? y1 + pitch * (column + 1) : y0 - pitch * (column + 1);
      out.push_back({x0 + row * pitch, y});
    }
    if (count < 360) out.resize(static_cast<std::size_t>(std::max(0, count)));
    return out;
  }

  // --- match ----------------------------------------------------------------------------------

  /** The FMS mode now; transitions start AUTO and TELEOP. Call every step (cheap). */
  void SetMode(Mode mode, double t) {
    if (mode == mode_) return;
    if (mode == Mode::Auto && !autoStart_) autoStart_ = t;
    if (mode == Mode::Teleop && !teleopStart_) {
      teleopStart_ = t;
      // Without an AUTO (practice), the FMS picks; after one, Assess decides once its 3 s are up.
      if (!autoStart_) DecideFirstInactive();
    }
    mode_ = mode;
  }
  /** Start of AUTO / TELEOP, if they happened. */
  std::optional<double> AutoStart() const { return autoStart_; }
  std::optional<double> TeleopStart() const { return teleopStart_; }

  Period PeriodAt(double t) const {
    if (teleopStart_ && t >= *teleopStart_) {
      const double e = t - *teleopStart_;
      if (e < timing::kTransition) return Period::Transition;
      if (e < timing::kTransition + 4 * timing::kShift)
        return static_cast<Period>(static_cast<int>(Period::Shift1) +
                                   static_cast<int>((e - timing::kTransition) / timing::kShift));
      if (e < timing::kTeleop) return Period::EndGame;
      if (e < timing::kTeleop + timing::kGrace) return Period::TeleopGrace;
      return Period::Over;
    }
    if (autoStart_ && t >= *autoStart_) {
      const double e = t - *autoStart_;
      if (e < timing::kAuto) return Period::Auto;
      if (e < timing::kAuto + timing::kGrace) return Period::AutoGrace;
      return Period::Over;
    }
    return Period::None;
  }
  /** Whether `red`'s HUB is active at t (Table 6-3). */
  bool HubActive(bool red, double t) const {
    switch (PeriodAt(t)) {
      case Period::Auto: case Period::Transition: case Period::EndGame: return true;
      case Period::Shift1: case Period::Shift3: return !firstInactiveRed_ || red != *firstInactiveRed_;
      case Period::Shift2: case Period::Shift4: return !firstInactiveRed_ || red == *firstInactiveRed_;
      default: return false;
    }
  }
  /**
   * Whether FUEL through `red`'s sensors at t scores: the HUB is active, or was 3 s ago (no active
   * stretch is shorter than 10 s, so that is "deactivated less than 3 s ago").
   */
  bool HubCounts(bool red, double t) const { return HubActive(red, t) || HubActive(red, t - timing::kGrace); }
  /** The alliance inactive in SHIFT 1 (FMS game data 'R' / 'B'), once decided. */
  std::optional<bool> FirstInactiveIsRed() const { return firstInactiveRed_; }
  void SetFirstInactive(bool red) { firstInactiveRed_ = red; }

  // --- OUTPOST and HUMAN PLAYERS --------------------------------------------------------------

  void SetChuteDoorOpen(bool red, bool open) {
    if (!o_.field || ChuteDoorOpen(red) == open) return;
    door_[red]->SetEnabled(!open);
    fuel_.WakeAll();
  }
  bool ChuteDoorOpen(bool red) const { return o_.field && !door_[red]->Enabled(); }
  int ChuteCount(bool red) const { return Count(red, [](const Vec3& l) { return InChute(l); }); }
  int CorralCount(bool red) const { return Count(red, [](const Vec3& l) { return InCorral(l); }); }
  /** The HUMAN PLAYER moves one CORRAL FUEL into the back of the CHUTE (if there is room). */
  bool HumanPlayerLoad(bool red) {
    if (ChuteCount(red) >= outpost::kChuteCapacity) return false;
    const int ball = CorralBall(red);
    if (ball < 0) return false;
    const double x = -outpost::kChuteLength + 0.09;
    const Vec3 p = outpost::ToField(red, x, 0, outpost::kChuteOpeningZ0 + outpost::kChuteSlope * -x + 0.0778);
    fuel_.Place(ball, p[0], p[1], p[2]);  // awake; it wakes the ones it lands on
    return true;
  }
  /** The HUMAN PLAYER throws a CORRAL FUEL over the ALLIANCE WALL (G425 C) with this velocity. */
  bool HumanPlayerThrow(bool red, Vec3 velocity, double y = 0) {
    const int ball = CorralBall(red);
    if (ball < 0) return false;
    const Vec3 p = outpost::ToField(red, -0.35, y, walls::kAllianceWallHeight + 0.25);
    fuel_.Launch(p, velocity, {0, 0, 0}, ball);
    return true;
  }

  // --- step -----------------------------------------------------------------------------------

  /** One physics step (after the robots'): the counter's wheels, FUEL, scoring, staff, TOWER. */
  void Step(double dt, double t) {
    fuel_.Step(dt, &terrain_, o_.field ? &fuelObstacles_ : nullptr);
    if (o_.field) {
      // Only balls that moved this step can score, ride the counter's wheels or leave the field.
      atCounter_.clear();
      for (std::uint32_t i : fuel_.AwakeBalls()) {
        const auto& b = fuel_.Balls()[i];
        if (b.state != sim::PieceState::Flying && b.state != sim::PieceState::OnGround) continue;
        CountThroughSensors(static_cast<int>(i), t);
        for (bool red : {false, true}) {
          if (!NearHub(red, b.position)) continue;
          const Vec3 l = hub::ToLocal(red, b.position);
          if (AtWheels(l)) atCounter_.push_back({static_cast<int>(i), red, l});
        }
        Stray(static_cast<int>(i), t);
      }
      DriveCounters(dt);  // reaches the balls in the next step
      ReturnStrays(t);
    }
    Assess(t);
  }

 private:
  Options o_;
  Score& score_;
  sim::Rng rng_;
  sim::GamePieces fuel_;
  sim::Terrain terrain_;
  sim::Obstacles robotObstacles_, fuelObstacles_;
  std::vector<std::unique_ptr<sim::TriangleMesh>> meshes_;
  std::array<sim::TriangleMesh*, 2> door_{nullptr, nullptr};
  Mode mode_ = Mode::Disabled;
  std::optional<double> autoStart_, teleopStart_;
  std::optional<bool> firstInactiveRed_;
  bool autoAssessed_ = false, teleopAssessed_ = false, decided_ = false;
  struct Stray { int ball; double at; Vec2 where; };
  std::vector<Stray> strays_;

  // --- building -------------------------------------------------------------------------------

  void BuildTerrain() {
    for (bool red : {false, true}) {
      const double yaw = red ? kPi : 0;
      for (double y : bump::kCenterY) {
        const Vec2 c = Side(red, hub::kCenterX, y);
        terrain_.AddProfile(c[0], c[1], yaw, bump::kWidth, bump::Profile());
      }
      // DEPOT barriers: driven and rolled over.
      auto box = [&](double x0, double x1, double y0, double y1, double h) {
        const Vec2 c = Side(red, (x0 + x1) / 2, (y0 + y1) / 2);
        terrain_.AddBox(c[0], c[1], yaw, x1 - x0, y1 - y0, h);
      };
      box(depot::kDepth - depot::kBarrier, depot::kDepth, depot::kY0, depot::kY1, depot::kHeight);
      box(0, depot::kDepth - depot::kBarrier, depot::kY0, depot::kY0 + depot::kBarrier, depot::kHeight);
      box(0, depot::kDepth - depot::kBarrier, depot::kY1 - depot::kBarrier, depot::kY1, depot::kHeight);
      // TOWER BASE plate.
      box(tower::kBaseX0, tower::kBaseX1, tower::kCenterY - tower::kBaseHalfY, tower::kCenterY + tower::kBaseHalfY,
          tower::kBaseHeight);
      // CORRAL floor behind the OUTPOST (the exchange ramp).
      const Vec2 corral = Side(red, -0.3795, outpost::kCenterY);
      auto floor = outpost::CorralFloor();
      for (auto& p : floor) p[0] += 0.3795;
      terrain_.AddProfile(corral[0], corral[1], yaw, 2 * outpost::kCorralHalfWidth, floor);
    }
  }

  /** A box in blue-half coordinates on `red`'s half. */
  static void Box(sim::Obstacles& o, const std::string& name, bool red, double x0, double x1, double y0, double y1,
                  double z0, double z1) {
    const Vec2 c = Side(red, (x0 + x1) / 2, (y0 + y1) / 2);
    o.AddBox(name, c[0], c[1], red ? kPi : 0, x1 - x0, y1 - y0, z0, z1);
  }

  /** Trench, TOWER and HUB parts robots and FUEL both meet (the HUB body only robots). */
  void AddStructures(sim::Obstacles& o, bool robots) {
    for (bool red : {false, true}) {
      const std::string a = red ? "_red" : "_blue";
      if (robots)
        Box(o, "hub" + a, red, hub::kCenterX - hub::kHalf, hub::kCenterX + hub::kHalf, hub::kCenterY - hub::kHalf,
            hub::kCenterY + hub::kHalf, 0, hub::kTop);
      // TRENCHES: right (guardrail at y = 0, the hinged arm) and left (y = W, fixed arm).
      for (int s : {-1, 1}) {
        const std::string n = a + (s < 0 ? "_right" : "_left");
        const double wall = s < 0 ? 0 : kFieldWidth;
        const double in = -s;  // toward the field centre
        const double open0 = std::min(wall, wall + in * trench::kOpening), open1 = std::max(wall, wall + in * trench::kOpening);
        const double body0 = std::min(wall + in * trench::kOpening, wall + in * (trench::kOpening + trench::kBodyWidth));
        const double body1 = std::max(wall + in * trench::kOpening, wall + in * (trench::kOpening + trench::kBodyWidth));
        Box(o, "trench_arm" + n, red, hub::kCenterX - trench::kArmHalfX, hub::kCenterX + trench::kArmHalfX, open0,
            open1, trench::kArmBottom, trench::kArmTop);
        Box(o, "trench" + n, red, hub::kCenterX - hub::kHalf, hub::kCenterX + hub::kHalf, body0, body1, 0,
            trench::kBodyHeight);
        Box(o, "trench_riser" + n, red, hub::kCenterX - trench::kRiserHalfX, hub::kCenterX + trench::kRiserHalfX,
            body0, body1, 0, trench::kRiserHeight);
        const double t0 = s < 0 ? trench::kTagMountY0 : kFieldWidth - trench::kTagMountY1;
        const double t1 = s < 0 ? trench::kTagMountY1 : kFieldWidth - trench::kTagMountY0;
        Box(o, "trench_tags" + n, red, hub::kCenterX - trench::kTagMountHalfX, hub::kCenterX + trench::kTagMountHalfX,
            t0, t1, trench::kArmTop, trench::kHeight);
      }
      // TOWER: UPRIGHTS, RUNGS (as square bars), the supports back to the wall.
      for (int s : {-1, 1}) {
        const double y = tower::kCenterY + s * (tower::kUprightOffsetY);
        Box(o, "tower_upright" + a, red, tower::kUprightX0, tower::kUprightX1, y - tower::kUprightHalfThickness,
            y + tower::kUprightHalfThickness, 0, tower::kUprightHeight);
        Box(o, "tower_support" + a, red, 0, tower::kSupportX1, y - 0.0222, y + 0.0222, tower::kSupportZ0,
            tower::kSupportZ1);
      }
      for (double z : tower::kRungZ)
        Box(o, "tower_rung" + a, red, tower::kRungX - tower::kRungRadius, tower::kRungX + tower::kRungRadius,
            tower::kCenterY - tower::kRungHalfLength, tower::kCenterY + tower::kRungHalfLength, z - tower::kRungRadius,
            z + tower::kRungRadius);
    }
  }

  void BuildRobotObstacles() {
    robotObstacles_.SetPerimeter(0, 0, kFieldLength, kFieldWidth, 0, walls::kGuardrailHeight, "perimeter");
    AddStructures(robotObstacles_, true);
  }

  /** FUEL meets real walls: openings in the OUTPOST, guardrails it can fly over, the CORRAL. */
  void BuildFuelObstacles() {
    auto& o = fuelObstacles_;
    const double t = walls::kThickness, H = walls::kAllianceWallHeight;
    Box(o, "guardrail_right", false, -t, kFieldLength + t, -t, 0, 0, walls::kGuardrailHeight);
    Box(o, "guardrail_left", false, -t, kFieldLength + t, kFieldWidth, kFieldWidth + t, 0, walls::kGuardrailHeight);
    for (bool red : {false, true}) {
      const std::string a = red ? "_red" : "_blue";
      const double y0 = outpost::kCenterY - outpost::kOpeningHalfWidth, y1 = outpost::kCenterY + outpost::kOpeningHalfWidth;
      Box(o, "alliance_wall" + a, red, -t, 0, 0, y0, 0, H);
      Box(o, "alliance_wall" + a, red, -t, 0, y1, kFieldWidth, 0, H);
      // Below the CORRAL opening is the exchange ramp's lip, part of the terrain (CorralFloor), so a
      // ball pushed against it rolls up over its edge.
      Box(o, "outpost" + a, red, -t, 0, y0, y1, outpost::kCorralOpeningZ1, outpost::kChuteOpeningZ0);
      Box(o, "outpost" + a, red, -t, 0, y0, y1, outpost::kChuteOpeningZ1, H);
      Box(o, "outpost_pipe" + a, red, -t, 0, outpost::kCenterY - outpost::kPipeHalfWidth,
          outpost::kCenterY + outpost::kPipeHalfWidth, outpost::kCorralOpeningZ0, outpost::kCorralOpeningZ1);
      // CORRAL panels.
      const double cy0 = outpost::kCenterY - outpost::kCorralHalfWidth, cy1 = outpost::kCenterY + outpost::kCorralHalfWidth;
      Box(o, "corral" + a, red, outpost::kCorralX0, outpost::kCorralX1, cy0 - 0.003, cy0, 0, outpost::kCorralWallHeight);
      Box(o, "corral" + a, red, outpost::kCorralX0, outpost::kCorralX1, cy1, cy1 + 0.003, 0, outpost::kCorralWallHeight);
      Box(o, "corral" + a, red, outpost::kCorralX0 - 0.003, outpost::kCorralX0, cy0, cy1, 0, outpost::kCorralWallHeight);
    }
    AddStructures(o, false);
  }

  void BuildMeshes() {
    const sim::MeshSurface polycarbonate{0.25, 0.4};
    for (bool red : {false, true}) {
      auto hubMesh = std::make_unique<sim::TriangleMesh>(red ? "hub_red" : "hub_blue", polycarbonate);
      const Vec2 c = hub::Center(red);
      hubMesh->AddIndexed(cad::kHubVertices, cad::kHubIndices, sizeof(cad::kHubIndices) / sizeof(cad::kHubIndices[0]),
                          red ? kPi : 0, c[0], c[1], 0);
      // The aesthetic net: a soft sheet that stops a ball (it gives, so very little bounce).
      auto net = std::make_unique<sim::TriangleMesh>(red ? "hub_net_red" : "hub_net_blue", sim::MeshSurface{0.05, 0.6});
      auto F = [&](double y, double z) {
        const Vec3 d = hub::DirectionToField(red, {cad::kNetX0 + cad::kNetSlope * (z - cad::kNetZ0), y, 0});
        return Vec3{c[0] + d[0], c[1] + d[1], z};
      };
      net->AddQuad(F(cad::kNetY0, cad::kNetZ0), F(cad::kNetY1, cad::kNetZ0), F(cad::kNetY1, cad::kNetZ1),
                   F(cad::kNetY0, cad::kNetZ1));
      // The CHUTE: a 28 in x 7 in tunnel rising 15 degrees from the OUTPOST opening.
      auto chute = std::make_unique<sim::TriangleMesh>(red ? "chute_red" : "chute_blue", sim::MeshSurface{0.2, 0.3});
      const double w = outpost::kChuteHalfWidth, L = outpost::kChuteLength, h = 7 * kInch;
      auto Q = [&](double x, double y, double above) {
        return outpost::ToField(red, x, y, outpost::kChuteOpeningZ0 + outpost::kChuteSlope * -x + above);
      };
      chute->AddQuad(Q(0, -w, 0), Q(0, w, 0), Q(-L, w, 0), Q(-L, -w, 0));          // floor
      chute->AddQuad(Q(0, -w, h), Q(0, w, h), Q(-L, w, h), Q(-L, -w, h));          // ceiling
      chute->AddQuad(Q(0, -w, 0), Q(-L, -w, 0), Q(-L, -w, h), Q(0, -w, h));        // sides
      chute->AddQuad(Q(0, w, 0), Q(-L, w, 0), Q(-L, w, h), Q(0, w, h));
      chute->AddQuad(Q(-L, -w, 0), Q(-L, w, 0), Q(-L, w, h + 0.3), Q(-L, -w, h + 0.3));  // back (HUMAN PLAYER side)
      // The CHUTE DOOR, closed across the opening on the FIELD side.
      auto door = std::make_unique<sim::TriangleMesh>(red ? "chute_door_red" : "chute_door_blue", sim::MeshSurface{0.2, 0.3});
      const double dy = outpost::kOpeningHalfWidth;
      auto D = [&](double y, double z) { return outpost::ToField(red, 0.013, y, z); };
      door->AddQuad(D(-dy, outpost::kChuteOpeningZ0), D(dy, outpost::kChuteOpeningZ0), D(dy, outpost::kChuteOpeningZ1 + 0.02),
                    D(-dy, outpost::kChuteOpeningZ1 + 0.02));
      door_[red] = door.get();
      for (auto* m : {hubMesh.get(), net.get(), chute.get(), door.get()}) {
        m->Build();
        fuel_.AddMesh(m);
      }
      meshes_.push_back(std::move(hubMesh));
      meshes_.push_back(std::move(net));
      meshes_.push_back(std::move(chute));
      meshes_.push_back(std::move(door));
    }
  }

  // --- the HUB --------------------------------------------------------------------------------

  /** In the counter between its side plates, at the wheels. */
  static bool AtWheels(const Vec3& l) {
    return std::abs(l[1]) < hub::kCounterHalfWidth && l[0] > cad::kCounterWheelX0 - 0.06 &&
           l[0] < cad::kCounterWheelX1 + 0.06 && l[2] > hub::kCounterZ0 && l[2] < hub::kCounterZ1;
  }
  static bool NearHub(bool red, const Vec3& p) {
    const Vec2 c = hub::Center(red);
    return std::abs(p[0] - c[0]) < 0.8 && std::abs(p[1] - c[1]) < 0.8 && p[2] < 3.2;
  }

  /** A ball at the counter's wheels this step. */
  struct AtCounter {
    int ball;
    bool red;
    Vec3 local;
  };
  std::vector<AtCounter> atCounter_;

  /**
   * The counter's driven wheels carry a ball down its lane, up to their surface speed. Each lane
   * takes one ball at a time: when two arrive side by side, the wheel has the one nearer the
   * lane's centre and pulls it through; the other is crowded onto the divider's nose and rolls
   * over it into the next lane, or, beside a side plate, waits its turn. (Rigid spheres alone
   * would wedge between the two noses for ever; the real foam and wheels do not.)
   */
  void DriveCounters(double dt) {
    const double len = std::sqrt(1 + hub::kLaneSlope * hub::kLaneSlope);
    const Vec3 down{1 / len, 0, -hub::kLaneSlope / len};
    auto push = [&](int i, const Vec3& d, double speed) {
      sim::Ball& b = fuel_.Get(i);
      const double along = b.velocity[0] * d[0] + b.velocity[1] * d[1] + b.velocity[2] * d[2];
      const double add = std::clamp(speed - along, 0.0, hub::kWheelGrip * dt);
      if (add <= 0) return;
      if (b.asleep) fuel_.Wake(i);
      for (int k = 0; k < 3; ++k) b.velocity[k] += add * d[k];
    };
    auto lane = [](double y) {
      std::size_t k = 0;
      for (std::size_t q = 1; q < 4; ++q)
        if (std::abs(y - hub::kLaneCenterY[q]) < std::abs(y - hub::kLaneCenterY[k])) k = q;
      return k;
    };
    const double touching = 2 * fuel::kRadius + 0.01;
    for (const AtCounter& a : atCounter_) {
      const std::size_t k = lane(a.local[1]);
      const double off = a.local[1] - hub::kLaneCenterY[k];
      bool yields = false;
      for (const AtCounter& o : atCounter_) {
        if (o.ball == a.ball || o.red != a.red || lane(o.local[1]) != k) continue;
        const double oOff = std::abs(o.local[1] - hub::kLaneCenterY[k]);
        const Vec3 d = sim::vec::Sub(o.local, a.local);
        if (sim::vec::Norm(d) < touching && (oOff < std::abs(off) || (oOff == std::abs(off) && o.ball < a.ball)))
          yields = true;
      }
      if (yields) {
        const double side = off > 0 ? 1.0 : -1.0;
        const double wall = hub::kLaneCenterY[k] + side * 0.1338;
        bool divider = false;
        for (double dy : hub::kDividerY) divider = divider || std::abs(dy - wall) < 0.02;
        if (divider) push(a.ball, hub::DirectionToField(a.red, {0, side, 0}), 0.8);
        else fuel_.Wake(a.ball);  // waiting at the wheels, not at rest
        continue;
      }
      push(a.ball, hub::DirectionToField(a.red, down), hub::kWheelSpeed);
      // On a divider's nose the wheels either side both have it: the one it leans toward is
      // squeezing it harder and pulls it into its lane. Dead centre, foam and assembly
      // asymmetry decide (alternating by ball).
      if (std::abs(a.local[0] - hub::kDividerNoseX) > 0.07) continue;
      for (double dy : hub::kDividerY) {
        const double nose = a.local[1] - dy;
        if (std::abs(nose) > 0.045) continue;
        const double side = std::abs(nose) > 0.004 ? (nose > 0 ? 1.0 : -1.0) : (a.ball % 2 ? 1.0 : -1.0);
        push(a.ball, hub::DirectionToField(a.red, {0, side, 0}), 0.8);
        break;
      }
    }
  }

  /** A ball that crossed the counter's sensors (going out) this step scores for that HUB. */
  void CountThroughSensors(int i, double t) {
    const auto& b = fuel_.Balls()[static_cast<std::size_t>(i)];
    for (bool red : {false, true}) {
      if (!NearHub(red, b.position)) continue;
      const Vec3 now = hub::ToLocal(red, b.position),
                 before = hub::ToLocal(red, fuel_.PreviousPositions()[static_cast<std::size_t>(i)]);
      if (before[0] < hub::kSensorX && now[0] >= hub::kSensorX && std::abs(now[1]) < hub::kCounterHalfWidth &&
          now[2] > hub::kCounterZ0 && now[2] < hub::kCounterZ1)
        Scored(red, t);
    }
  }

  void Scored(bool red, double t) {
    AllianceScore& s = score_.Of(red);
    const Period p = PeriodAt(t);
    const bool counts = HubCounts(red, t);
    const bool autoFuel = p == Period::Auto || p == Period::AutoGrace;
    if (!counts) s.fuelInactive++;
    else if (autoFuel) s.fuelAuto++;
    else s.fuelTeleop++;
    char text[96];
    std::snprintf(text, sizeof text, "t=%.2f %s FUEL (%s, %d)", t, red ? "red" : "blue",
                  counts ? (autoFuel ? "auto" : "active") : "inactive HUB, 0 pts", s.Points());
    score_.events.emplace_back(text);
    if (counts && onPoints) onPoints(red, text);
  }

  void DecideFirstInactive() {
    decided_ = true;
    if (firstInactiveRed_) return;
    const int red = score_.red.fuelAuto, blue = score_.blue.fuelAuto;
    firstInactiveRed_ = red > blue ? true : blue > red ? false : rng_.Uniform() < 0.5;
  }

  /** TOWER assessments and the SHIFT order, at the manual's moments. */
  void Assess(double t) {
    if (autoStart_ && !autoAssessed_ && t >= *autoStart_ + timing::kAuto) {
      autoAssessed_ = true;
      for (bool red : {false, true}) {
        if (!towerLevels) break;
        int n = 0;
        for (int level : towerLevels(red)) n += level >= 1;
        const int pts = std::min(n, points::kTowerAutoMaxRobots) * points::kTowerAutoL1;
        score_.Of(red).towerAuto = pts;
        if (pts && onPoints) onPoints(red, "AUTO TOWER " + std::to_string(pts));
      }
    }
    if (autoStart_ && !decided_ && t >= *autoStart_ + timing::kAuto + timing::kGrace) DecideFirstInactive();
    if (teleopStart_ && !teleopAssessed_ && t >= *teleopStart_ + timing::kTeleop + timing::kGrace) {
      teleopAssessed_ = true;
      for (bool red : {false, true}) {
        if (!towerLevels) break;
        int pts = 0;
        for (int level : towerLevels(red)) pts += points::kTowerTeleop[static_cast<std::size_t>(std::clamp(level, 0, 3))];
        score_.Of(red).towerTeleop = pts;
        if (pts && onPoints) onPoints(red, "TELEOP TOWER " + std::to_string(pts));
      }
    }
  }

  // --- OUTPOST, strays ------------------------------------------------------------------------

  /** Outpost-local position of a field point behind `red`'s wall. */
  static Vec3 OutpostLocal(bool red, const Vec3& p) {
    return red ? Vec3{kFieldLength - p[0], (kFieldWidth - p[1]) - outpost::kCenterY, p[2]}
               : Vec3{p[0], p[1] - outpost::kCenterY, p[2]};
  }
  static bool InChute(const Vec3& l) {
    return l[0] < 0 && l[0] > -outpost::kChuteLength - 0.05 && std::abs(l[1]) < outpost::kChuteHalfWidth + 0.01 &&
           l[2] > outpost::kChuteOpeningZ0 - 0.05;
  }
  static bool InCorral(const Vec3& l) {
    return l[0] < 0 && l[0] > outpost::kCorralX0 - 0.01 && std::abs(l[1]) < outpost::kCorralHalfWidth + 0.01 &&
           l[2] < outpost::kCorralWallHeight + 0.1;
  }
  static bool InOutpost(const Vec3& l) {
    return l[0] < 0 && l[0] > -1.1 && std::abs(l[1]) < outpost::kCorralHalfWidth + 0.05;
  }
  template <class F>
  int Count(bool red, F inside) const {
    int n = 0;
    for (const auto& b : fuel_.Balls())
      if ((b.state == sim::PieceState::Flying || b.state == sim::PieceState::OnGround) && inside(OutpostLocal(red, b.position)))
        ++n;
    return n;
  }
  int CorralBall(bool red) const {
    const auto& balls = fuel_.Balls();
    for (std::size_t i = 0; i < balls.size(); ++i) {
      const auto& b = balls[i];
      if ((b.state == sim::PieceState::Flying || b.state == sim::PieceState::OnGround) && InCorral(OutpostLocal(red, b.position)))
        return static_cast<int>(i);
    }
    return -1;
  }

  /** FUEL out of the FIELD (not into an OUTPOST) goes back in near where it left (6.8). */
  void Stray(int i, double t) {
    const Vec3& p = fuel_.Balls()[static_cast<std::size_t>(i)].position;
    const bool out = p[1] < -0.1 || p[1] > kFieldWidth + 0.1 || p[0] < -0.1 || p[0] > kFieldLength + 0.1;
    if (!out || InOutpost(OutpostLocal(false, p)) || InOutpost(OutpostLocal(true, p))) return;
    const Vec3& before = fuel_.PreviousPositions()[static_cast<std::size_t>(i)];
    const double m = 0.25;
    const Vec2 where{std::clamp(before[0], m, kFieldLength - m), std::clamp(before[1], m, kFieldWidth - m)};
    strays_.push_back({i, t + o_.returnDelay, where});
    fuel_.Remove(i);
  }
  void ReturnStrays(double t) {
    for (auto it = strays_.begin(); it != strays_.end();) {
      if (it->at > t) { ++it; continue; }
      fuel_.Place(it->ball, it->where[0], it->where[1]);
      score_.fuelReturned++;
      it = strays_.erase(it);
    }
  }
};

}  // namespace mayhem::games::rebuilt2026
