#pragma once
// mayhem::games::reefscape2025 — the 2025 REEFSCAPE game for mayhem::sim (C++17, no dependencies).
//
// Everything about the game that is the same whichever robot plays it: the welded field (walls,
// reefs, coral stations, barge, processors), every branch pipe of the reef, the coral (rigid
// cylinders, CylinderPieces) and the algae (spheres, GamePieces), the human player at the coral
// station, and the scoring as the manual and the field do it:
//
// - a coral counts on a branch once a free branch's tip has gone into its bore, lined up, and it
//   has slid down the pipe under gravity and PVC-on-PVC friction until it rests (a face's algae on
//   the branches of its level stops any coral going on there);
// - a coral let go into a trough counts when it settles there (L1);
// - an algae counts in the net when it is held up by the net (or by an algae already on it), and
//   in the processor when it reaches the wall inside the opening moving into it;
// - leave: bumpers fully off the starting line at the end of AUTO.
//
// The robot sim adds its robot to Algae() and Coral() (AddRobot, its own colliders), then calls
// PlaceFieldPieces() so the reef's colliders come after the robot's (deterministic solver order).
// Each 1 ms step the robot sets `match` and calls, in order, its coral handling (TryBranch /
// TrackShot / StationReady / DropFromChute / OnCoralPickedUp), StepLooseCoral, StepCoralOnBranches,
// StepCoralPhysics, its algae handling, then StepAlgaeAndNet.
//
// Field frame: blue-origin WPILib metres and radians; the red half is the blue half rotated 180
// degrees about the field centre. Numbers are from the 2025 welded field drawings (the same ones
// WPILib's 2025-reefscape-welded AprilTag layout uses).
#include "mayhem/sim/cylinder_pieces.hpp"
#include "mayhem/sim/field.hpp"
#include "mayhem/sim/game_pieces.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace mayhem::games::reefscape2025 {

using sim::Vec2;
using sim::Vec3;

inline constexpr double kPi = 3.141592653589793;
inline constexpr double kGravity = 9.80665;
inline constexpr double kInch = 0.0254;
inline constexpr double kLbToKg = 0.45359237;

inline constexpr double kFieldLength = 17.548;
inline constexpr double kFieldWidth = 8.052;
/** Blue starting line (robots start with bumpers touching it, on the barge side). */
inline constexpr double kStartingLineX = 7.6057;

/** Obstacle names (prefixes) a robot sim can match contacts against. */
inline constexpr const char* kPerimeterName = "perimeter";
inline constexpr const char* kReefPrefix = "reef";
inline constexpr const char* kStationPrefix = "station";
inline constexpr const char* kBargePrefix = "barge";

/** Red copy of a blue point: rotated 180 degrees about the field centre. */
inline Vec2 FlipRotational(Vec2 blue) { return {kFieldLength - blue[0], kFieldWidth - blue[1]}; }

namespace reef {
/** Blue reef centre (176.746 in, 158.501 in). */
inline constexpr double kCenterX = 4.4893;
inline constexpr double kCenterY = 4.0259;
/** Centre to each of the six flat faces (65.5 in across flats). */
inline constexpr double kFaceApothem = 32.75 * kInch;
/** Centre to the branch pipes' tips (L2-L4), along a face normal. */
inline constexpr double kBranchRadius = 30.738 * kInch;
/** Each face's two branches sit this far either side of the face centre. */
inline constexpr double kBranchHalfSpacing = 6.469 * kInch;
/** Branch tip heights above the carpet. L2/L3 pipes point 35 deg up toward the robot; L4 is a
 * vertical post. */
inline constexpr double kL2TipHeight = 31.875 * kInch;
inline constexpr double kL3TipHeight = 47.625 * kInch;
inline constexpr double kL4TipHeight = 72.0 * kInch;
inline constexpr double kBranchPitchDeg = 35.0;
/** L1 trough: front lip height and how far it stands out from the face. */
inline constexpr double kTroughHeight = 18.0 * kInch;
inline constexpr double kTroughTopHeight = 25.5 * kInch;
inline constexpr double kTroughDepth = 6.0 * kInch;
/** Algae rest between the branches of each face: low (L2-L3) and high (L3-L4) centres. */
inline constexpr double kAlgaeRadialPosition = 0.83;
inline constexpr double kLowAlgaeHeight = 0.95;
inline constexpr double kHighAlgaeHeight = 1.35;

/**
 * The six faces, by the outward normal's field angle (blue reef): AB faces the blue driver station
 * (180 deg), then counter-clockwise seen from above: KL (120), IJ (60), GH (0, facing the barge),
 * EF (-60), CD (-120). The first letter of each pair is the branch on the robot's left when it
 * faces the reef.
 */
inline constexpr int kFaces = 6;
inline constexpr std::array<double, kFaces> kFaceNormalDeg = {180, 240, 300, 0, 60, 120};
inline constexpr std::array<const char*, kFaces> kFaceNames = {"AB", "CD", "EF", "GH", "IJ", "KL"};
/** Which faces hold their algae high (L3-L4): AB, EF and IJ. */
inline constexpr std::array<bool, kFaces> kHighAlgae = {true, false, true, false, true, false};

/** The branch pipes as collision capsules (radius, m). */
inline constexpr double kPipeRadiusM = 0.021;
/** 1-1/4 in Sch 40 pipe's outside radius (1.66 in OD): what fits in a coral's bore. */
inline constexpr double kPipeOuterRadiusM = 1.66 / 2 * kInch;
/** The base under the trough: flats 0.82 m from the centre, up to 0.47 m. */
inline constexpr double kBaseApothemM = 0.82, kBaseTopM = 0.47;

/** One branch's pipes (r out from the reef centre along the face normal, z up). */
struct Pipe {
  double r0, z0, r1, z1;
};
/** The trunk, the L2 and L3 arms, the L4 arm and the L4 post. */
inline constexpr std::array<Pipe, 5> kBranchPipes = {{{0.537, 0.46, 0.537, 1.45},
                                                      {0.537, 0.625, 0.776, 0.795},
                                                      {0.537, 1.03, 0.776, 1.20},
                                                      {0.537, 1.38, 0.78, 1.58},
                                                      {0.78, 1.58, 0.78, 1.83}}};
inline constexpr std::size_t kL4Post = 4;

inline Vec2 Center(bool red) {
  const Vec2 blue{kCenterX, kCenterY};
  return red ? FlipRotational(blue) : blue;
}
/** Outward face normal angle (rad) for face {@code face} of this alliance's reef. */
inline double FaceNormal(int face, bool red) {
  const double a = kFaceNormalDeg[static_cast<std::size_t>(face)] * kPi / 180.0;
  return red ? a + kPi : a;
}
}  // namespace reef

namespace station {
/**
 * Blue coral stations: the right one (as the blue drivers see it) in the y = 0 corner, the left one
 * in the y = 8.052 corner. Each face runs between two points on the walls; robots load facing it.
 */
inline constexpr double kRightFaceAX = 0.0, kRightFaceAY = 1.312;
inline constexpr double kRightFaceBX = 1.703, kRightFaceBY = 0.0;
inline constexpr double kLeftFaceAX = 0.0, kLeftFaceAY = 6.740;
inline constexpr double kLeftFaceBX = 1.703, kLeftFaceBY = 8.052;
/** Coral leaves the chute at this height (bottom of the opening). */
inline constexpr double kChuteHeight = 37.5 * kInch;
}  // namespace station

namespace processor {
/** Blue processor opening on the y = 0 wall (robots face -y to score). */
inline constexpr double kBlueX = 5.988;
inline constexpr double kBlueY = 0.0;
inline constexpr double kOpeningBottom = 7.0 * kInch;
inline constexpr double kOpeningTop = 27.0 * kInch;
inline constexpr double kOpeningHalfWidth = 14.0 * kInch;
}  // namespace processor

namespace barge {
/** Centre line of the barge (the nets hang over it). */
inline constexpr double kNetX = kFieldLength / 2;
// Welded field CAD, GE-25216 (outer tubes) and GE-25228 (sagging net).
inline constexpr double kBlueNetMinY = kFieldWidth / 2 + 0.165;
inline constexpr double kBlueNetMaxY = kFieldWidth / 2 + 3.822;
inline constexpr double kRimHalfWidth = 0.508;
inline constexpr double kRimHeight = 2.224;
inline constexpr double kRimRadius = 0.015;
inline constexpr double kNetBottomHeight = 1.908;
}  // namespace barge

namespace staged {
/** Blue staged pieces ("lollipops": a coral standing up, an algae on top). */
inline constexpr double kX = 48.0 * kInch;
inline constexpr std::array<double, 3> kY = {5.855, 4.026, 2.197};
inline constexpr double kAlgaeHeight = 0.51;
}  // namespace staged

namespace coral {
/** Coral: 11.875 in long, 4.5 in OD PVC tube with a 4 in bore, 1.5 lb. */
inline constexpr double kLengthM = 11.875 * 0.0254;
inline constexpr double kRadiusM = 4.5 / 2 * 0.0254;
inline constexpr double kBoreRadiusM = 4.0 / 2 * 0.0254;
inline constexpr double kMassKg = 1.5 * kLbToKg;
/** PVC on PVC: a coral slides down a 35 deg branch. */
inline constexpr double kPipeFriction = 0.25;
/** The coral station chute: the human player's coral comes out at this speed. */
inline constexpr double kChuteSpeed = 1.2;
}  // namespace coral

namespace algae {
/** Algae: 16.25 in playground ball, 1.4 lb. */
inline constexpr double kRadiusM = 16.25 / 2 * 0.0254;
inline constexpr double kMassKg = 1.4 * kLbToKg;
inline constexpr double kRestitution = 0.55;
inline constexpr double kRollingFriction = 0.04;
inline constexpr double kDragCoefficient = 0.5;
inline constexpr double kMagnusCoefficient = 0.0;
inline sim::BallParams Params() {
  sim::BallParams b;
  b.radius = kRadiusM;
  b.mass = kMassKg;
  b.restitution = kRestitution;
  b.rollingFriction = kRollingFriction;
  b.dragCd = kDragCoefficient;
  b.magnus = kMagnusCoefficient;
  return b;
}
}  // namespace algae

/** Point values (Table 6-2 of the 2025 manual). */
namespace points {
inline constexpr int kLeave = 3;
inline constexpr int kProcessor = 6;
inline constexpr int kNet = 4;
/** Coral by level L1..L4: AUTO, TELEOP. */
inline constexpr std::array<int, 4> kCoralAuto = {3, 4, 6, 7};
inline constexpr std::array<int, 4> kCoralTeleop = {2, 3, 4, 5};
}  // namespace points

struct Point3 {
  double x, y, z;
};

/** Outward face normal (unit, field frame). */
inline Point3 FaceNormal(bool red, int face) {
  const double a = reef::FaceNormal(face, red);
  return {std::cos(a), std::sin(a), 0};
}
/** The face centre on the carpet. */
inline Point3 FaceCenter(bool red, int face) {
  const Vec2 c = reef::Center(red);
  const Point3 n = FaceNormal(red, face);
  return {c[0] + n.x * reef::kFaceApothem, c[1] + n.y * reef::kFaceApothem, 0};
}
/** Tip of branch {@code left} of {@code face} at level 2..4. */
inline Point3 BranchTip(bool red, int face, bool left, int level) {
  const Vec2 c = reef::Center(red);
  const Point3 n = FaceNormal(red, face);
  // Facing the reef, the robot's left is (n.y, -n.x).
  const double side = left ? 1.0 : -1.0;
  const double height = level == 2 ? reef::kL2TipHeight : level == 3 ? reef::kL3TipHeight : reef::kL4TipHeight;
  return {c[0] + n.x * reef::kBranchRadius + side * reef::kBranchHalfSpacing * n.y,
          c[1] + n.y * reef::kBranchRadius - side * reef::kBranchHalfSpacing * n.x, height};
}
/** A branch pipe end in the world: (r out along the face normal, z) on branch `side` (+1 left). */
inline Vec3 PipePoint(bool red, int face, double side, double r, double z) {
  const Vec2 c = reef::Center(red);
  const Point3 n = FaceNormal(red, face);
  return {c[0] + n.x * r + side * reef::kBranchHalfSpacing * n.y, c[1] + n.y * r - side * reef::kBranchHalfSpacing * n.x,
          z};
}
inline Point3 Flip(Point3 p, bool red) { return red ? Point3{kFieldLength - p.x, kFieldWidth - p.y, p.z} : p; }
/** Where a coral comes out of each coral station's chute: [left station, right station]. */
inline std::array<Point3, 2> ChuteExits(bool red) {
  const Point3 left{(station::kLeftFaceAX + station::kLeftFaceBX) / 2, (station::kLeftFaceAY + station::kLeftFaceBY) / 2,
                    station::kChuteHeight};
  const Point3 right{(station::kRightFaceAX + station::kRightFaceBX) / 2,
                     (station::kRightFaceAY + station::kRightFaceBY) / 2, station::kChuteHeight};
  return {Flip(left, red), Flip(right, red)};
}
/** Reef algae (per alliance: the six faces, then the three staged ones; blue then red). */
inline std::vector<Point3> StartingAlgae() {
  std::vector<Point3> out;
  for (bool red : {false, true}) {
    const Vec2 c = reef::Center(red);
    for (int face = 0; face < reef::kFaces; face++) {
      const Point3 n = FaceNormal(red, face);
      out.push_back({c[0] + n.x * reef::kAlgaeRadialPosition, c[1] + n.y * reef::kAlgaeRadialPosition,
                     reef::kHighAlgae[static_cast<std::size_t>(face)] ? reef::kHighAlgaeHeight : reef::kLowAlgaeHeight});
    }
    for (double y : staged::kY) out.push_back(Flip({staged::kX, y, staged::kAlgaeHeight}, red));
  }
  return out;
}
/** Staged coral standing under the staged algae. */
inline std::vector<Point3> StagedCoral() {
  std::vector<Point3> out;
  for (bool red : {false, true}) {
    for (double y : staged::kY) out.push_back(Flip({staged::kX, y, 0.0}, red));
  }
  return out;
}

/** Walls, reefs, coral stations and the barge structure (what robots and algae hit). */
inline void BuildField(sim::Terrain& terrain, sim::Obstacles& obstacles) {
  (void)terrain;  // REEFSCAPE has no ramps or bumps on the carpet
  obstacles.SetPerimeter(0, 0, kFieldLength, kFieldWidth, 0.0, 0.5, kPerimeterName);
  // GE-25200: overhead truss, center tower, net rims and end panels. Leave the lanes below open.
  const auto box = [&](const char* name, double x, double y, double dx, double dy, double bottom, double top) {
    obstacles.AddBox(std::string{kBargePrefix} + "/" + name, barge::kNetX + x, kFieldWidth / 2 + y, 0.0, dx, dy, bottom,
                     top);
  };
  box("truss", 0, 0, 0.305, kFieldWidth, 1.57, 1.881);
  box("center_support", 0, 0, 0.305, 0.305, 0.0, 1.57);
  for (double side : {-1.0, 1.0}) {
    box("rim", side * barge::kRimHalfWidth, 0, 2 * barge::kRimRadius, 7.797, barge::kRimHeight - barge::kRimRadius,
        barge::kRimHeight + barge::kRimRadius);
    box("divider", 0, side * 0.156, 1.118, 0.007, 1.881, 2.567);
    box("end_panel", 0, side * 3.881, 1.118, 0.010, 1.881, 2.262);
  }
  // Thin strips approximate the net's curved cross-section, leaving the top unobstructed.
  constexpr int kStrips = 24;
  constexpr double kNetHalfWidth = barge::kRimHalfWidth - barge::kRimRadius;
  constexpr double kStripWidth = 2 * kNetHalfWidth / kStrips;
  constexpr double kNetLength = barge::kBlueNetMaxY - barge::kBlueNetMinY;
  const double netY = (barge::kBlueNetMaxY + barge::kBlueNetMinY - kFieldWidth) / 2;
  for (int i = 0; i < kStrips; i++) {
    const double x = -kNetHalfWidth + (i + 0.5) * kStripWidth;
    const double z = barge::kNetBottomHeight + 1.18 * x * x;
    for (double side : {-1.0, 1.0}) box("net", x, side * netY, kStripWidth, kNetLength, z - 0.012, z + 0.012);
  }
  for (bool red : {false, true}) {
    // Reef base: a hexagon with its flats at the face apothem (vertices at apothem / cos 30).
    const double r = reef::kFaceApothem / std::cos(kPi / 6);
    std::vector<Vec2> hexagon;
    for (int i = 0; i < 6; i++) {
      const double a = reef::FaceNormal(i, red) + kPi / 6;
      const Vec2 c = reef::Center(red);
      hexagon.push_back({c[0] + r * std::cos(a), c[1] + r * std::sin(a)});
    }
    obstacles.AddPolygon(std::string{kReefPrefix} + (red ? "_red" : "_blue"), hexagon, 0.0, 2.0);
    // Coral stations fill the field corners on each alliance's wall.
    const std::vector<Vec2> right{{station::kRightFaceAX, 0.0},
                                  {station::kRightFaceBX, station::kRightFaceBY},
                                  {station::kRightFaceAX, station::kRightFaceAY}};
    const std::vector<Vec2> left{{station::kLeftFaceAX, kFieldWidth},
                                 {station::kLeftFaceAX, station::kLeftFaceAY},
                                 {station::kLeftFaceBX, station::kLeftFaceBY}};
    for (const auto* corner : {&right, &left}) {
      std::vector<Vec2> v = *corner;
      if (red) {
        for (auto& p : v) p = {kFieldLength - p[0], kFieldWidth - p[1]};
      }
      obstacles.AddPolygon(std::string{kStationPrefix} + (red ? "_red" : "_blue") + (corner == &right ? "_right" : "_left"),
                           v, 0.0, 1.5);
    }
  }
}

/** A coral's pose with its axis along {@code d}, centred at {@code c}. */
inline sim::CylinderPose CoralPoseAlong(const Vec3& c, const Vec3& d) {
  return {c, sim::vec::FromEuler(0, -std::asin(std::clamp(d[2], -1.0, 1.0)), std::atan2(d[1], d[0]))};
}

/** What the game recorded for our alliance (a robot sim's metrics extend it). */
struct Score {
  /** Pieces scored for our alliance (any kind). */
  int scoredOwnHub = 0;
  std::array<int, 4> coralScored{};  // L1..L4
  int algaeNet = 0, algaeProcessor = 0, coralMissed = 0;
  int points = 0, autoPoints = 0;
  /** Left the starting zone in AUTO. */
  bool left = false;
  /** Corals let go at a branch an algae still sat on (they don't go on). */
  int coralBlockedByAlgae = 0;
  /** Each hit or event worth reading: "<what> at t=<s> ...", in order. */
  std::vector<std::string> hits;
  /** Each score: "<piece> <where> at t=<s>". */
  std::vector<std::string> scores;
};

/** What the game needs to know about the match this step. */
struct Match {
  double time = 0;
  bool autonomous = false;
  /** Our alliance is red. */
  bool red = false;
};

/** A reef or staged algae (not a loose ball). */
struct FixedAlgae {
  double x, y, z;
  bool present = true;
  /** Something is pressing it further into the reef (counted once per press). */
  bool pressed = false;
  /** Staged (on a coral), not on a reef. */
  bool Staged() const { return z < 0.8; }
};

/** Reef and barge penetration of the points of something (an arm) the robot moves. */
struct SolidOverlap {
  double reef = 0;
  double barge = 0;
};

class Game {
 public:
  /** Owners of held coral. The robot's is 0; the reef holds the coral on its branches. */
  static constexpr int kRobotOwner = 0, kReefOwner = 1;

  /**
   * @param fieldEnabled the REEFSCAPE field (walls, reefs, stations, pieces), or an empty carpet.
   * @param coralParams the coral solver's parameters (the robot's body box and push limit).
   * @param score where the game records what happened (usually the robot sim's metrics).
   */
  Game(bool fieldEnabled, const sim::CylinderParams& coralParams, Score& score)
      : m_fieldEnabled{fieldEnabled},
        m_score{score},
        m_algae{std::make_unique<sim::GamePieces>(algae::Params())},
        m_coral{std::make_unique<sim::CylinderPieces>(coralParams)} {
    if (m_fieldEnabled) {
      BuildField(m_terrain, m_obstacles);
      for (const auto& a : StartingAlgae()) m_fixedAlgae.push_back({a.x, a.y, a.z, true});
    }
  }

  Match match;
  /** Called with the text of each points award (for a "last score" log). */
  std::function<void(const std::string&)> onPoints;

  bool FieldEnabled() const { return m_fieldEnabled; }
  sim::Terrain& FieldTerrain() { return m_terrain; }
  const sim::Terrain& FieldTerrain() const { return m_terrain; }
  /** The field as robots and algae see it. */
  sim::Obstacles& FieldObstacles() { return m_obstacles; }
  const sim::Obstacles& FieldObstacles() const { return m_obstacles; }
  /** The field as coral sees it (the reef's real base, trough and core; its pipes are colliders). */
  const sim::Obstacles& CoralObstacles() const { return m_coralObstacles; }
  sim::GamePieces& Algae() { return *m_algae; }
  const sim::GamePieces& Algae() const { return *m_algae; }
  sim::CylinderPieces& Coral() { return *m_coral; }
  const sim::CylinderPieces& Coral() const { return *m_coral; }
  std::vector<FixedAlgae>& ReefAndStagedAlgae() { return m_fixedAlgae; }
  const std::vector<FixedAlgae>& ReefAndStagedAlgae() const { return m_fixedAlgae; }

  /**
   * After the robot's coral colliders: the coral's field (reef base, trough, core, every pipe as a
   * collider, the stations below their chutes), the staged coral, and the processors.
   */
  void PlaceFieldPieces() {
    if (m_fieldEnabled) PlaceCoralField();
    // The processor is a goal volume. The barge scores when the net catches a loose ball.
    for (bool red : {false, true}) {
      // Processor: the ball reaches the wall inside the opening (7 in to 27 in off the carpet,
      // 28 in wide) moving into it. The perimeter wall stops everything else.
      sim::GoalVolume proc;
      proc.name = red ? "processor_red" : "processor_blue";
      proc.shape = sim::GoalVolume::Shape::Box;
      constexpr double kR = algae::kRadiusM;
      constexpr double kFit = 0.03;  // the ball squeezes through a little off-centre
      proc.cx = red ? kFieldLength - processor::kBlueX : processor::kBlueX;
      proc.cy = red ? kFieldWidth - (kR - 0.045) : kR - 0.045;
      proc.halfX = processor::kOpeningHalfWidth - kR + kFit;
      proc.halfY = 0.055;
      proc.zMin = processor::kOpeningBottom + kR - kFit;
      proc.zMax = processor::kOpeningTop - kR + kFit;
      proc.entryDirection = {0, red ? 1.0 : -1.0, 0};
      proc.removeOnScore = true;
      proc.onScore = [this, red](int, int) {
        if (red == match.red) {
          m_score.algaeProcessor++;
          m_score.scoredOwnHub++;
          AddPoints(points::kProcessor, "algae in the processor");
        }
      };
      m_algae->AddGoal(proc);
    }
  }

  /** Awards points to our alliance, in AUTO's column too if it is AUTO. */
  void AddPoints(int points, const std::string& what) {
    m_score.points += points;
    if (match.autonomous) m_score.autoPoints += points;
    char text[160];
    std::snprintf(text, sizeof(text), "%s (%d) at t=%.2f s%s", what.c_str(), points, match.time,
                  match.autonomous ? " (auto)" : "");
    m_score.scores.emplace_back(text);
    if (onPoints) onPoints(text);
  }

  /**
   * End of AUTO: leave points if the robot (centre {@code x} along the field, blue-origin) is fully
   * past its starting line with bumpers {@code bumperLength} long.
   */
  void AssessLeave(double x, double bumperLength, bool red) {
    const double own = red ? kFieldLength - x : x;
    if (m_fieldEnabled && own < kStartingLineX - bumperLength / 2 && !m_score.left) {
      m_score.left = true;
      m_score.points += points::kLeave;
      m_score.autoPoints += points::kLeave;
      m_score.scores.push_back("leave (3)");
    }
  }

  // ------------------------------------------------------------------------------- coral

  /** Takes the staged coral nearest (x, y) off the field with its algae (another robot took it). */
  void RemoveStagedCoral(double x, double y) {
    StagedPiece* nearest = nullptr;
    for (auto& s : m_staged) {
      if (s.piece >= 0 && (!nearest || std::hypot(s.x - x, s.y - y) < std::hypot(nearest->x - x, nearest->y - y))) {
        nearest = &s;
      }
    }
    if (!nearest) return;
    m_coral->Remove(nearest->piece);
    if (nearest->algae >= 0) m_fixedAlgae[static_cast<std::size_t>(nearest->algae)].present = false;
    nearest->piece = -1;
  }

  /** A robot took coral {@code piece}: taken standing off its spot, the algae on it falls off. */
  void OnCoralPickedUp(int piece) {
    for (auto& s : m_staged) {
      if (s.piece == piece) {
        if (!s.knocked && s.algae >= 0 && m_fixedAlgae[static_cast<std::size_t>(s.algae)].present) {
          auto& f = m_fixedAlgae[static_cast<std::size_t>(s.algae)];
          f.present = false;
          m_algae->Spawn(f.x, f.y, f.z, Vec3{0, 0, 0});
        }
        s.piece = -1;
      }
    }
  }

  /** A coral our robot let go of: watched until it scores in a trough or lands (missed). */
  void TrackShot(int piece) { m_shots.push_back({piece, match.time}); }

  /** The coral station within {@code within} of {@code p} (0 left, 1 right), or -1. */
  int NearChute(const Vec3& p, double within, bool red) const {
    const auto exits = ChuteExits(red);
    int at = -1;
    for (int k = 0; k < 2; k++) {
      const Vec3 d = sim::vec::Sub(p, Vec3{exits[k].x, exits[k].y, exits[k].z});
      if (sim::vec::Norm(d) <= within) at = k;
    }
    return at;
  }

  /**
   * The human player drops a coral down the chute once the robot has all but stopped there,
   * pulling in ({@code waiting}), after their reaction and the coral's slide ({@code delay}); one
   * coral per visit (until the robot leaves or has it). True when the coral is dropped now.
   */
  bool StationReady(double dt, bool atChutePulling, bool still, double delay) {
    const bool waiting = atChutePulling && (still || m_stationTimer < 0);
    m_stationTimer = waiting ? m_stationTimer + dt : 0;
    if (m_stationTimer < delay) return false;
    m_stationTimer = -1e9;
    return true;
  }

  /**
   * A coral out of chute {@code chute}, sliding down it: it rides out on the chute's floor, which
   * ends at the exit (the bottom of the opening), its axis a radius off the floor toward the field,
   * at the chute's speed along {@code travel} (down the chute); {@code field} faces the field.
   */
  void DropFromChute(int chute, bool red, const Vec3& travel, const Vec3& field) {
    const auto exits = ChuteExits(red);
    const Vec3 exit{exits[chute].x, exits[chute].y, exits[chute].z};
    const Vec3 offFloor = Normalized(sim::vec::Sub(field, sim::vec::Scale(travel, sim::vec::Dot(field, travel))));
    const Vec3 center = sim::vec::Add(sim::vec::Sub(exit, sim::vec::Scale(travel, coral::kLengthM / 2 + 0.01)),
                                      sim::vec::Scale(offFloor, coral::kRadiusM + 0.003));
    m_coral->Spawn(CoralPoseAlong(center, travel), sim::vec::Scale(travel, coral::kChuteSpeed));
  }

  /** The reef algae that starts on this face is still there. */
  bool ReefAlgaePresent(bool red, int face) const {
    // StartingAlgae(): per alliance, the six reef faces then the three staged ones.
    const std::size_t i = (red ? 9u : 0u) + static_cast<std::size_t>(face);
    return i < m_fixedAlgae.size() && m_fixedAlgae[i].present;
  }

  /** Branch occupancy: [face][left?0:1][level L2..L4]. */
  bool BranchScored(bool red, int face, bool left, int level) const {
    return m_branches[red ? 1 : 0][static_cast<std::size_t>(face)][left ? 0 : 1][static_cast<std::size_t>(level - 2)];
  }

  /**
   * A coral (centre c, axis d, moving at velocity) whose bore a free branch's tip is going into,
   * lined up with the pipe: onto the branch it goes, sliding down it. True if it did.
   */
  bool TryBranch(int piece, const Vec3& c, const Vec3& d, const Vec3& velocity) {
    namespace vec = sim::vec;
    if (!m_fieldEnabled) return false;
    for (bool red : {false, true}) {
      const int alliance = red ? 1 : 0;
      const Vec2 rcen = reef::Center(red);
      if (std::hypot(c[0] - rcen[0], c[1] - rcen[1]) > 1.3) continue;
      // A pipe goes into the coral when its tip is inside the coral's bore (just at its end or in),
      // with the coral lined up with the pipe.
      const double play = coral::kBoreRadiusM - reef::kPipeOuterRadiusM;
      for (int face = 0; face < 6; face++) {
        for (int side = 0; side < 2; side++) {
          for (int level = 2; level <= 4; level++) {
            if (m_branches[alliance][face][side][level - 2]) continue;
            const auto& pipe = LevelPipe(level);
            const bool algaeLevel = level == (reef::kHighAlgae[static_cast<std::size_t>(face)] ? 3 : 2);
            const double sgn = side == 0 ? 1.0 : -1.0;  // 0: the left branch
            const Vec3 base = PipePoint(red, face, sgn, pipe.r0, pipe.z0);
            const Vec3 tip = PipePoint(red, face, sgn, pipe.r1, pipe.z1);
            const Vec3 upPipe = Normalized(vec::Sub(tip, base));
            const double aligned = std::abs(vec::Dot(d, upPipe));
            if (aligned < std::cos((level == 4 ? 50.0 : 35.0) * kPi / 180)) continue;
            const Vec3 axis = vec::Dot(d, upPipe) < 0 ? d : vec::Scale(d, -1);  // down the pipe
            const Vec3 rel = vec::Sub(tip, c);
            const double t = vec::Dot(rel, axis);  // the tip ahead of the centre along the coral
            const Vec3 off = vec::Sub(rel, vec::Scale(axis, t));
            // (t: the tip ahead of the centre along the coral's travel down the pipe; at its
            // leading end, t = L/2, or already inside it.)
            if (t > coral::kLengthM / 2 + 0.015 || t < -coral::kLengthM / 2 || vec::Norm(off) > play) continue;
            // The face's algae rests on this level's two branches (the high one on L3, the low
            // one on L2): while it is there, a coral cannot go on past it.
            if (algaeLevel && ReefAlgaePresent(red, face)) {
              if (m_blockedPiece != piece) {
                m_blockedPiece = piece;
                m_score.coralBlockedByAlgae++;
                char text[160];
                std::snprintf(text, sizeof(text), "coral at %s L%d at t=%.2f s: the algae is still on those branches",
                              reef::kFaceNames[static_cast<std::size_t>(face)], level, match.time);
                m_score.hits.emplace_back(text);
              }
              continue;
            }
            // On it goes: the coral now follows the pipe (centre s down from the tip).
            m_branches[alliance][face][side][level - 2] = true;
            m_coral->Hold(piece, kReefOwner);
            OnBranch on;
            on.piece = piece;
            on.alliance = alliance;
            on.face = face;
            on.side = side;
            on.level = level;
            on.tip = tip;
            on.up = upPipe;
            on.s = vec::Dot(vec::Sub(tip, c), upPipe);
            on.v = -vec::Dot(velocity, upPipe);
            // It rests with its lower end on the trunk (L2, L3) or the post's bend (L4).
            const double pipeLength = vec::Norm(vec::Sub(tip, base));
            on.sMax = pipeLength - (level == 4 ? 0.02 : 0.03) - coral::kLengthM / 2;
            sim::MechanismCollider body;
            body.name = "scored coral";
            body.shape = sim::MechanismCollider::Shape::Capsule;
            body.robotFrame = false;
            body.radius = coral::kRadiusM;
            on.collider = m_coral->AddCollider(body);
            m_onBranch.push_back(on);
            m_shots.erase(std::remove_if(m_shots.begin(), m_shots.end(), [piece](const Shot& s) { return s.piece == piece; }),
                          m_shots.end());
            return true;
          }
        }
      }
    }
    return false;
  }

  /**
   * Loose coral: one a branch goes into (pushed or dropped onto it), staged coral knocked off its
   * spot or tipped (its algae falls), and coral our robot let go of landing in a trough (L1) or
   * somewhere else (missed).
   */
  void StepLooseCoral() {
    namespace vec = sim::vec;
    using sim::CylinderState;
    const auto& pieces = m_coral->Pieces();
    for (std::size_t i = 0; i < pieces.size(); i++) {
      const auto& p = pieces[i];
      if (p.state != CylinderState::Flying && p.state != CylinderState::Lying && p.state != CylinderState::Standing) {
        continue;
      }
      if (p.position[2] > 0.5 && !p.asleep) TryBranch(static_cast<int>(i), p.position, p.Axis(), p.velocity);
    }
    for (auto& s : m_staged) {
      if (s.piece < 0 || s.knocked) continue;
      const auto& p = pieces[static_cast<std::size_t>(s.piece)];
      const bool tipped = p.Axis()[2] < std::cos(10.0 * kPi / 180) && -p.Axis()[2] < std::cos(10.0 * kPi / 180);
      const bool moved = std::hypot(p.position[0] - s.x, p.position[1] - s.y) > 0.02;
      if (!tipped && !moved) continue;
      s.knocked = true;
      if (s.algae >= 0 && m_fixedAlgae[static_cast<std::size_t>(s.algae)].present) {
        auto& f = m_fixedAlgae[static_cast<std::size_t>(s.algae)];
        f.present = false;
        m_algae->Spawn(f.x, f.y, f.z, Vec3{p.velocity[0], p.velocity[1], 0});
      }
      char text[160];
      std::snprintf(text, sizeof(text), "staged coral knocked over at t=%.2f s", match.time);
      m_score.hits.emplace_back(text);
    }
    for (auto it = m_shots.begin(); it != m_shots.end();) {
      const auto& p = pieces[static_cast<std::size_t>(it->piece)];
      if (p.state == CylinderState::Held || p.state == CylinderState::Removed) {
        it = m_shots.erase(it);
        continue;
      }
      const bool settled = p.asleep || (match.time - it->time > 0.3 && vec::Norm(p.velocity) < 0.05);
      if (!settled && match.time - it->time < 4.0) {
        ++it;
        continue;
      }
      bool trough = false;
      if (m_fieldEnabled) {
        const bool red = match.red;
        for (int face = 0; face < 6 && !trough; face++) {
          const auto n = FaceNormal(red, face);
          const auto fcen = FaceCenter(red, face);
          const double out = (p.position[0] - fcen.x) * n.x + (p.position[1] - fcen.y) * n.y;
          const double along = -(p.position[0] - fcen.x) * n.y + (p.position[1] - fcen.y) * n.x;
          // (In the trough: between the lip and the trunks, on the base.)
          if (out > -0.24 && out < reef::kTroughDepth + 0.02 && std::abs(along) < 0.42 &&
              p.position[2] > reef::kTroughHeight - 0.02 && p.position[2] < reef::kTroughTopHeight + 0.05) {
            trough = true;
            m_trough[red ? 1 : 0]++;
            m_score.coralScored[0]++;
            m_score.scoredOwnHub++;
            AddPoints(match.autonomous ? points::kCoralAuto[0] : points::kCoralTeleop[0],
                      std::string{"coral L1 trough "} + reef::kFaceNames[static_cast<std::size_t>(face)]);
          }
        }
      }
      if (!trough) {
        m_score.coralMissed++;
        char text[160];
        std::snprintf(text, sizeof(text), "coral missed at t=%.2f s, landed near (%.2f, %.2f, %.2f)", match.time,
                      p.position[0], p.position[1], p.position[2]);
        m_score.scores.emplace_back(text);
      }
      it = m_shots.erase(it);
    }
  }

  /** Coral on branches slide down the pipe (gravity along it, Coulomb friction) and count at rest. */
  void StepCoralOnBranches(double dt) {
    namespace vec = sim::vec;
    for (auto& on : m_onBranch) {
      if (!on.resting) {
        const double along = kGravity * on.up[2];
        const double friction = coral::kPipeFriction * kGravity * std::sqrt(std::max(0.0, 1 - on.up[2] * on.up[2]));
        double accel = along;
        if (std::abs(on.v) > 1e-4) {
          accel -= std::copysign(friction, on.v);
        } else if (along <= friction) {
          accel = 0;
        } else {
          accel -= friction;
        }
        on.v += accel * dt;
        on.s += on.v * dt;
        if (on.s >= on.sMax) {
          on.s = on.sMax;
          on.v = 0;
          on.resting = true;
        }
      }
      const Vec3 c = vec::Sub(on.tip, vec::Scale(on.up, on.s));
      m_coral->SetHeldPose(on.piece, CoralPoseAlong(c, on.up));
      auto& body = m_coral->Collider(on.collider);
      body.a = vec::Add(c, vec::Scale(on.up, coral::kLengthM / 2 - coral::kRadiusM));
      body.b = vec::Sub(c, vec::Scale(on.up, coral::kLengthM / 2 - coral::kRadiusM));
      if (on.resting && !on.counted) {
        on.counted = true;
        const bool ours = on.alliance == (match.red ? 1 : 0);
        if (ours) {
          m_score.coralScored[static_cast<std::size_t>(on.level - 1)]++;
          m_score.scoredOwnHub++;
          const auto level = static_cast<std::size_t>(on.level - 1);
          AddPoints(match.autonomous ? points::kCoralAuto[level] : points::kCoralTeleop[level],
                    std::string{"coral "} + reef::kFaceNames[static_cast<std::size_t>(on.face)] +
                        (on.side == 0 ? " left" : " right") + " L" + std::to_string(on.level));
        }
      }
    }
  }

  /** The coral solver's step on the coral's field. */
  void StepCoralPhysics(double dt) { m_coral->Step(dt, &m_terrain, &m_coralObstacles); }

  /**
   * How far a coral (centre, axis: unit along its length) overlaps an L4 post: distance to its
   * annular wall, so a lined-up post can enter the bore but a sideways strike or an off-centre
   * insertion is stopped.
   */
  double CoralPostOverlap(const Vec3& center, const Vec3& axis) const {
    namespace vec = sim::vec;
    if (!m_fieldEnabled) return 0.0;
    const bool red = center[0] > kFieldLength / 2;
    const Vec2 reefCenter = reef::Center(red);
    if (std::hypot(center[0] - reefCenter[0], center[1] - reefCenter[1]) > 1.1) return 0.0;
    const auto& pipe = reef::kBranchPipes[reef::kL4Post];
    double overlap = 0.0;
    for (int face = 0; face < reef::kFaces; ++face) {
      for (double side : {-1.0, 1.0}) {
        const Vec3 lower = PipePoint(red, face, side, pipe.r0, pipe.z0);
        if (std::hypot(center[0] - lower[0], center[1] - lower[1]) >
            coral::kLengthM / 2 + coral::kRadiusM + reef::kPipeRadiusM) {
          continue;
        }
        constexpr int kPostSamples = 50;
        for (int i = 0; i <= kPostSamples; ++i) {
          const Vec3 delta{lower[0] - center[0], lower[1] - center[1],
                           Lerp(pipe.z0, pipe.z1, static_cast<double>(i) / kPostSamples) - center[2]};
          const double along = vec::Dot(delta, axis);
          const double radial = vec::Norm(vec::Sub(delta, vec::Scale(axis, along)));
          const double wall = std::max({0.0, coral::kBoreRadiusM - radial, radial - coral::kRadiusM});
          const double endGap = std::max(0.0, std::abs(along) - coral::kLengthM / 2);
          overlap = std::max(overlap, reef::kPipeRadiusM - std::hypot(wall, endGap));
        }
      }
    }
    return overlap;
  }

  /**
   * Adds how far world point (x, y, z) is inside the {@code red} reef's pipes and base (when
   * {@code nearReef}) and the barge (a 15 mm probe, when {@code nearBarge}). {@code skipL4Post}:
   * the point is where an L4 post may pass (the coral path's open channel).
   */
  void AddPointOverlap(double x, double y, double z, bool red, bool nearReef, bool nearBarge, bool skipL4Post,
                       SolidOverlap& overlap) const {
    if (nearBarge && std::abs(x - barge::kNetX) < 0.6) {
      for (std::size_t i = 0; i < m_obstacles.Prisms().size(); ++i) {
        if (m_obstacles.Prisms()[i].name.rfind(kBargePrefix, 0) != 0) continue;
        overlap.barge = std::max(overlap.barge, m_obstacles.SphereVsPrism(x, y, z, 0.015, i).depth);
      }
    }
    if (!nearReef) return;
    const Vec2 center = reef::Center(red);
    const double cx = center[0], cy = center[1];
    const auto& normals = Normals(red);
    double out = -1e9;
    for (const auto& [nx, ny] : normals) {
      const double r = (x - cx) * nx + (y - cy) * ny;
      out = std::max(out, r);
      const double lateral = -(x - cx) * ny + (y - cy) * nx;
      for (double side : {-1.0, 1.0}) {
        const double dl = lateral - side * reef::kBranchHalfSpacing;
        if (std::abs(dl) > reef::kPipeRadiusM || r < 0.3) continue;
        for (std::size_t i = 0; i < reef::kBranchPipes.size(); ++i) {
          if (skipL4Post && i == reef::kL4Post) continue;
          const auto& pipe = reef::kBranchPipes[i];
          const double dr = pipe.r1 - pipe.r0, dz = pipe.z1 - pipe.z0;
          const double t = std::clamp(((r - pipe.r0) * dr + (z - pipe.z0) * dz) / (dr * dr + dz * dz), 0.0, 1.0);
          const double d = std::hypot(r - pipe.r0 - t * dr, z - pipe.z0 - t * dz, dl);
          overlap.reef = std::max(overlap.reef, reef::kPipeRadiusM - d);
        }
      }
    }
    if (z < reef::kBaseTopM) overlap.reef = std::max(overlap.reef, reef::kBaseApothemM - out);
  }

  // ------------------------------------------------------------------------------- algae

  /** The algae solver's step, then the net: a ball held up by the net (or a ball on it) counts. */
  void StepAlgaeAndNet(double dt) {
    using sim::PieceState;
    constexpr double kRadius = algae::kRadiusM;
    m_algae->Step(dt, &m_terrain, &m_obstacles);
    if (!m_fieldEnabled) return;
    const auto& balls = m_algae->Balls();
    m_algaeScoredInNet.resize(balls.size());
    m_algaeTouchingNet.assign(balls.size(), false);
    const auto inNet = [](const auto& ball) {
      const double x = ball.position[0], y = ball.position[1], z = ball.position[2];
      const double blueY = std::max(y, kFieldWidth - y);
      return (ball.state == PieceState::Flying || ball.state == PieceState::OnGround) &&
             std::abs(x - barge::kNetX) < barge::kRimHalfWidth && blueY >= barge::kBlueNetMinY &&
             blueY <= barge::kBlueNetMaxY && z > barge::kNetBottomHeight;
    };
    for (std::size_t i = 0; i < balls.size(); ++i) {
      const auto& ball = balls[i];
      if (ball.state == PieceState::Removed) {
        m_algaeScoredInNet[i] = false;
        continue;
      }
      if (!inNet(ball)) continue;
      const double x = ball.position[0], y = ball.position[1], z = ball.position[2];
      for (std::size_t j = 0; j < m_obstacles.Prisms().size(); ++j) {
        if (m_obstacles.Prisms()[j].name != "barge/net") continue;
        // The ball was already separated by the contact solver. A small probe finds that surface.
        const auto c = m_obstacles.SphereVsPrism(x, y, z, kRadius + 0.001, j);
        if (c.depth > 0.0 && c.normal[2] > 0.5) {
          m_algaeTouchingNet[i] = true;
          break;
        }
      }
    }
    for (std::size_t i = 0; i < balls.size(); ++i) {
      if (m_algaeScoredInNet[i] || !inNet(balls[i])) continue;
      const double x = balls[i].position[0], y = balls[i].position[1], z = balls[i].position[2];
      bool supported = m_algaeTouchingNet[i];
      // A ball can land on one that's already sitting against the net (REEFSCAPE 6.5.1).
      for (std::size_t j = 0; j < balls.size() && !supported; ++j) {
        if (!m_algaeTouchingNet[j]) continue;
        const double sx = balls[j].position[0], sy = balls[j].position[1], sz = balls[j].position[2];
        supported = z > sz && std::hypot(x - sx, y - sy, z - sz) <= 2 * kRadius + 0.002;
      }
      if (!supported) continue;
      m_algaeScoredInNet[i] = true;
      const bool red = y < kFieldWidth / 2;
      if (red == match.red) {
        ++m_score.algaeNet;
        ++m_score.scoredOwnHub;
        AddPoints(points::kNet, "algae in the net");
      }
    }
  }

  /**
   * A reef algae knocked off, or a staged one taken: off its pipes (or coral) and into the air at
   * {@code velocity}.
   */
  void ReleaseFixedAlgae(std::size_t i, const Vec3& velocity) {
    auto& f = m_fixedAlgae[i];
    f.present = false;
    m_algae->Spawn(f.x, f.y, f.z, velocity);
  }

  static Vec3 Normalized(const Vec3& v) {
    const double n = sim::vec::Norm(v);
    return n > 1e-12 ? sim::vec::Scale(v, 1 / n) : Vec3{1, 0, 0};
  }

 private:
  struct StagedPiece {
    int piece, algae;
    double x, y;
    bool knocked = false;
  };
  struct Shot {
    int piece;
    double time;
  };
  /** A coral on a branch: s from the tip down the pipe (its centre), v down it. */
  struct OnBranch {
    int piece, alliance, face, side, level;
    Vec3 tip, up;  // the pipe's tip, and its direction (toward the tip)
    double s, v, sMax;
    int collider;
    bool resting = false, counted = false;
  };

  static double Lerp(double a, double b, double t) {
#if __cplusplus >= 202002L
    return std::lerp(a, b, t);
#else
    return a + t * (b - a);
#endif
  }

  /** The pipe a coral goes onto at a level: the L2 / L3 arm, or the L4 post. */
  static const reef::Pipe& LevelPipe(int level) {
    return reef::kBranchPipes[level == 2 ? 1 : level == 3 ? 2 : reef::kL4Post];
  }

  const std::array<std::array<double, 2>, reef::kFaces>& Normals(bool red) const {
    auto& n = m_normals[red ? 1 : 0];
    if (!m_normalsValid[red ? 1 : 0]) {
      for (int face = 0; face < reef::kFaces; ++face) {
        const double angle = reef::FaceNormal(face, red);
        n[static_cast<std::size_t>(face)] = {std::cos(angle), std::sin(angle)};
      }
      m_normalsValid[red ? 1 : 0] = true;
    }
    return n;
  }

  /**
   * The field for coral. The robots' reef block (a solid hexagon 2 m tall) becomes what a coral can
   * actually hit: the base under the trough, the trough's lip, the core inside the trunks and
   * (colliders) every pipe; the stations stop below their chutes. Then the staged coral, standing,
   * each with its algae balanced on top.
   */
  void PlaceCoralField() {
    using sim::MechanismCollider;
    sim::Terrain unused;
    BuildField(unused, m_coralObstacles);
    for (std::size_t i = 0; i < m_coralObstacles.Prisms().size(); i++) {
      const std::string& name = m_coralObstacles.Prisms()[i].name;
      if (name.rfind(kReefPrefix, 0) == 0 || name.rfind(kStationPrefix, 0) == 0) {
        m_coralObstacles.SetEnabled(static_cast<int>(i), false);
      }
    }
    for (bool red : {false, true}) {
      const Vec2 c = reef::Center(red);
      const auto hexagon = [&](double apothem) {
        std::vector<Vec2> v;
        const double r = apothem / std::cos(kPi / 6);
        for (int i = 0; i < 6; i++) {
          const double a = reef::FaceNormal(i, red) + kPi / 6;
          v.push_back({c[0] + r * std::cos(a), c[1] + r * std::sin(a)});
        }
        return v;
      };
      m_coralObstacles.AddPolygon("reef base", hexagon(reef::kBaseApothemM), 0.0, reef::kBaseTopM);
      m_coralObstacles.AddPolygon("reef core", hexagon(0.45), 0.0, 1.45);
      // Each face's trough: its floor out to the lip, and the lip (6 in out, 25.5 in tall).
      for (int face = 0; face < 6; face++) {
        const auto n = FaceNormal(red, face);
        const auto fcen = FaceCenter(red, face);
        const double half = 0.42;
        const auto box = [&](double r0, double r1) {
          const Vec2 t{-n.y, n.x};
          return std::vector<Vec2>{{fcen.x + n.x * r0 - t[0] * half, fcen.y + n.y * r0 - t[1] * half},
                                   {fcen.x + n.x * r1 - t[0] * half, fcen.y + n.y * r1 - t[1] * half},
                                   {fcen.x + n.x * r1 + t[0] * half, fcen.y + n.y * r1 + t[1] * half},
                                   {fcen.x + n.x * r0 + t[0] * half, fcen.y + n.y * r0 + t[1] * half}};
        };
        m_coralObstacles.AddPolygon("trough floor", box(-0.05, reef::kTroughDepth), 0.0, reef::kTroughHeight);
        m_coralObstacles.AddPolygon("trough lip", box(reef::kTroughDepth, reef::kTroughDepth + 0.02), 0.0,
                                    reef::kTroughTopHeight);
      }
      // Every branch pipe.
      for (int face = 0; face < 6; face++) {
        for (double side : {1.0, -1.0}) {
          for (const auto& p : reef::kBranchPipes) {
            MechanismCollider pipe;
            pipe.name = "reef pipe";
            pipe.shape = MechanismCollider::Shape::Capsule;
            pipe.robotFrame = false;
            pipe.a = PipePoint(red, face, side, p.r0, p.z0);
            pipe.b = PipePoint(red, face, side, p.r1, p.z1);
            pipe.radius = reef::kPipeRadiusM;
            pipe.friction = coral::kPipeFriction;
            m_coral->AddCollider(pipe);
          }
        }
      }
    }
    // The stations up to their chutes.
    {
      const std::vector<Vec2> right{{station::kRightFaceAX, 0.0},
                                    {station::kRightFaceBX, station::kRightFaceBY},
                                    {station::kRightFaceAX, station::kRightFaceAY}};
      const std::vector<Vec2> left{{station::kLeftFaceAX, kFieldWidth},
                                   {station::kLeftFaceAX, station::kLeftFaceAY},
                                   {station::kLeftFaceBX, station::kLeftFaceBY}};
      for (bool red : {false, true}) {
        for (const auto* corner : {&right, &left}) {
          std::vector<Vec2> v = *corner;
          if (red) {
            for (auto& p : v) p = {kFieldLength - p[0], kFieldWidth - p[1]};
          }
          // (The face below the opening is set 10 cm lower: the chute's lip overhangs it, so a
          // coral sliding out over the lip doesn't catch on a sharp edge.)
          m_coralObstacles.AddPolygon("station", v, 0.0, station::kChuteHeight - 0.10);
        }
      }
    }
    for (const auto& p : StagedCoral()) {
      StagedPiece staged{m_coral->SpawnStanding(p.x, p.y), -1, p.x, p.y};
      for (std::size_t i = 0; i < m_fixedAlgae.size(); i++) {
        if (m_fixedAlgae[i].z < 0.8 && std::hypot(m_fixedAlgae[i].x - p.x, m_fixedAlgae[i].y - p.y) < 0.05) {
          staged.algae = static_cast<int>(i);
        }
      }
      m_staged.push_back(staged);
    }
  }

  bool m_fieldEnabled;
  Score& m_score;
  sim::Terrain m_terrain;
  sim::Obstacles m_obstacles;
  sim::Obstacles m_coralObstacles;
  std::unique_ptr<sim::GamePieces> m_algae;
  std::unique_ptr<sim::CylinderPieces> m_coral;
  std::vector<FixedAlgae> m_fixedAlgae;
  std::vector<StagedPiece> m_staged;
  std::vector<Shot> m_shots;
  std::vector<OnBranch> m_onBranch;
  /** [alliance][face][side][L2..L4] */
  std::array<std::array<std::array<std::array<bool, 3>, 2>, 6>, 2> m_branches{};
  std::array<int, 2> m_trough{};
  std::vector<bool> m_algaeScoredInNet, m_algaeTouchingNet;
  int m_blockedPiece = -1;
  double m_stationTimer = 0;
  mutable std::array<std::array<std::array<double, 2>, reef::kFaces>, 2> m_normals{};
  mutable std::array<bool, 2> m_normalsValid{};
};

}  // namespace mayhem::games::reefscape2025
