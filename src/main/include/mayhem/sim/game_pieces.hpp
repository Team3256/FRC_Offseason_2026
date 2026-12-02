#pragma once
// mayhem::sim sphere game-piece engine. Header-only, C++17, no dependencies.
//
// N balls, each OnGround (rolling or sliding on the terrain), Flying, Held (owned by a robot
// or storage), Scored or Removed. Per Step (1 ms):
// - Flying: gravity, quadratic drag (Cd, frontal area), Magnus lift 0.5 rho A r Cm (spin x v),
//   spin decay; integrated exactly for gravity (x += v dt + a dt^2 / 2).
// - Terrain contact (Terrain::SphereContact): bounce with restitution above a rest speed,
//   tangential friction impulse limited by Coulomb and by the rolling condition (a sliding solid
//   sphere loses 2/7 of its slip), then rolling on the surface with slope gravity (5/7 g sin for
//   a solid sphere) and rolling resistance. A ball that leaves the surface flies again.
// - Ball-ball: spatial hash (counting sort over a fixed table, ~O(N)), impulse with restitution
//   and positional correction, deterministic order.
// - Ball vs robot: each robot's bumper box (up to its height); the ball is pushed out with
//   restitution relative to the robot's contact-point velocity and the reaction is applied to the
//   robot (SwerveSim::ApplyExternalForce, used in its next Step). Intake zones (robot-relative
//   boxes) are checked first and capture balls into Held when enabled and not full.
// - Ball vs Obstacles: the same prisms (with their z ranges) and perimeter walls as robots.
// - Ball vs TriangleMesh (AddMesh): panels, funnels, ramps and chutes of any shape, from either
//   side. An impact bounces with the mesh's restitution and friction; a ball resting on a mesh
//   rolls (a solid sphere's 5/7 of the slope's pull, Coulomb-limited) with rolling resistance.
// - Goals: box or vertical cylinder volumes; a ball that enters one while moving along its
//   entry direction (e.g. falling, {0, 0, -1}) is marked Scored and the goal's callback runs;
//   season code decides what happens next (respawn, count points, Remove).
// Call order per 1 ms: robots Step, then GamePieces::Step (its forces reach the robots' next Step).
//
// Sleeping (BallParams::sleep, off by default), for fields with hundreds of pieces: a ball at
// rest is skipped until something touches it (another ball, a robot, Wake). Each step then costs
// only the awake balls: they are listed once, sleeping balls wait in a spatial grid that awake
// balls and robots look up. A ball sleeps when its whole step changed nothing, or (sleepSpeed > 0)
// when it has stayed within sleepSpeed * sleepTime of one spot for sleepTime (resting in a pile,
// on a slope or against a door, where contacts leave a micro-jitter). Then a sleeping ball is
// only woken by a touch that would move it faster than sleepSpeed; a gentler one (a neighbour
// settling) leaves it where it is. With sleep off every ball is stepped every time, exactly as
// before. Anything that moves a ball from outside, or changes a mesh or obstacle it rests on,
// must Wake it (WakeAll).
#include "mayhem/sim/field.hpp"
#include "mayhem/sim/mesh.hpp"
#include "mayhem/sim/swerve.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace mayhem::sim {

struct BallParams {
  double radius = 0.075, mass = 0.215;
  double restitution = 0.5;        // ball-floor, normal
  double ballRestitution = 0.6;    // ball-ball
  double robotRestitution = 0.3, obstacleRestitution = 0.4;
  double rollingFriction = 0.03;   // rolling decel = rollingFriction * g
  double surfaceFriction = 0.5;    // Coulomb at bounces and against walls/robots
  double dragCd = 0.47;            // sphere
  double magnus = 0.5;             // lift slope Cm: F = 0.5 rho A r Cm (spin x v)
  double spinDamping = 0.5;        // 1/s, exponential spin decay in flight
  double airDensity = 1.225;
  double rollingInertiaFactor = 5.0 / 7.0;  // 1 / (1 + I/(m r^2)); 5/7 solid, 3/5 hollow
  double restSpeed = 0.3;          // m/s: slower impacts do not bounce
  bool sleep = false;              // skip balls at rest until touched (see above)
  double sleepSpeed = 0;           // m/s; > 0: also sleep after sleepTime moving no faster on average
  double sleepTime = 0.25;         // s
};

enum class PieceState { OnGround, Flying, Held, Scored, Removed };

struct Ball {
  Vec3 position{0, 0, 0}, velocity{0, 0, 0}, spin{0, 0, 0};
  PieceState state = PieceState::Removed;
  int owner = -1;            // Held: robot index (or any storage id)
  std::uint64_t heldOrder = 0;
  int goal = -1;             // Scored: goal index
  bool asleep = false;       // at rest and skipped (BallParams::sleep); use GamePieces::Wake
  double still = 0;          // s spent within BallParams::sleepSpeed * sleepTime of `anchor`
  Vec3 anchor{0, 0, 0};
};

/** Robot-relative capture box: x forward, y left, z above the robot's floor reference. */
struct IntakeZone {
  std::string name;
  int robot = 0;
  double xMin = 0, xMax = 0, yMin = 0, yMax = 0, zMin = 0, zMax = 0.3;
  bool enabled = false;
  std::function<bool()> canAccept;     // empty: always accept
  std::function<void(int ball)> onIntake;
};

struct GoalVolume {
  enum class Shape { Box, Cylinder };
  std::string name;
  Shape shape = Shape::Cylinder;
  double cx = 0, cy = 0, yaw = 0;     // centre (Box rotated by yaw)
  double halfX = 0.5, halfY = 0.5;    // Box
  double radius = 0.5;                // Cylinder
  double zMin = 0, zMax = 1;
  Vec3 entryDirection{0, 0, -1};      // required velocity direction on entry; {0,0,0}: any
  bool removeOnScore = false;         // else the ball stays Scored until season code moves it
  std::function<void(int ball, int goal)> onScore;

  bool Contains(Vec3 p) const {
    if (p[2] < zMin || p[2] > zMax) return false;
    const double dx = p[0] - cx, dy = p[1] - cy;
    if (shape == Shape::Cylinder) return dx * dx + dy * dy <= radius * radius;
    const double c = std::cos(yaw), s = std::sin(yaw);
    return std::abs(c * dx + s * dy) <= halfX && std::abs(-s * dx + c * dy) <= halfY;
  }
};

class GamePieces {
 public:
  explicit GamePieces(BallParams params = {}) : p_(params) {}
  const BallParams& Params() const { return p_; }

  /** New ball at rest (or moving) at (x, y, z); z below the surface is lifted onto it. */
  int Spawn(double x, double y, double z = -1, Vec3 velocity = {0, 0, 0}) {
    const int i = Slot();
    Unsleep(i);
    Ball& b = balls_[static_cast<std::size_t>(i)];
    b = Ball{};
    b.position = {x, y, z < 0 ? p_.radius : z};
    b.velocity = velocity;
    b.state = z < 0 && velocity[2] == 0 ? PieceState::OnGround : PieceState::Flying;
    prev_[static_cast<std::size_t>(i)] = b.position;
    return i;
  }
  /** Launch a ball (a Held one by index, or a new one if ball < 0) from position. */
  int Launch(Vec3 position, Vec3 velocity, Vec3 spin = {0, 0, 0}, int ball = -1) {
    const int i = ball >= 0 && ball < static_cast<int>(balls_.size()) ? ball : Slot();
    Unsleep(i);
    Ball& b = balls_[static_cast<std::size_t>(i)];
    b.position = position;
    b.velocity = velocity;
    b.spin = spin;
    b.state = PieceState::Flying;
    b.owner = -1;
    b.goal = -1;
    prev_[static_cast<std::size_t>(i)] = position;
    return i;
  }
  void SetHeld(int ball, int owner) {
    Unsleep(ball);
    Ball& b = balls_.at(static_cast<std::size_t>(ball));
    b.state = PieceState::Held;
    b.owner = owner;
    b.heldOrder = ++heldCounter_;
    b.velocity = b.spin = {0, 0, 0};
  }
  /** Oldest ball held by owner (FIFO), or -1. The ball stays Held until Launch/Remove/Spawn. */
  int PeekHeld(int owner) const {
    int best = -1;
    for (std::size_t i = 0; i < balls_.size(); ++i)
      if (balls_[i].state == PieceState::Held && balls_[i].owner == owner &&
          (best < 0 || balls_[i].heldOrder < balls_[static_cast<std::size_t>(best)].heldOrder))
        best = static_cast<int>(i);
    return best;
  }
  int HeldCount(int owner) const {
    int n = 0;
    for (const auto& b : balls_) n += b.state == PieceState::Held && b.owner == owner;
    return n;
  }
  /** Launch the owner's oldest held ball; returns its index or -1 if none is held. */
  int LaunchHeld(int owner, Vec3 position, Vec3 velocity, Vec3 spin = {0, 0, 0}) {
    const int i = PeekHeld(owner);
    return i < 0 ? -1 : Launch(position, velocity, spin, i);
  }
  void Remove(int ball) {
    Unsleep(ball);
    balls_.at(static_cast<std::size_t>(ball)).state = PieceState::Removed;
  }
  /** Put a ball back on the field at (x, y), at rest. */
  void Place(int ball, double x, double y, double z = -1) {
    Unsleep(ball);
    Ball& b = balls_.at(static_cast<std::size_t>(ball));
    b = Ball{};
    b.position = {x, y, z < 0 ? p_.radius : z};
    b.state = z < 0 ? PieceState::OnGround : PieceState::Flying;
    prev_[static_cast<std::size_t>(ball)] = b.position;
  }

  int AddRobot(SwerveSim* robot) { robots_.push_back(robot); return static_cast<int>(robots_.size()) - 1; }
  int AddIntake(IntakeZone zone) { intakes_.push_back(std::move(zone)); return static_cast<int>(intakes_.size()) - 1; }
  IntakeZone& Intake(int i) { return intakes_.at(static_cast<std::size_t>(i)); }
  int AddGoal(GoalVolume goal) { goals_.push_back(std::move(goal)); return static_cast<int>(goals_.size()) - 1; }
  GoalVolume& Goal(int i) { return goals_.at(static_cast<std::size_t>(i)); }
  /** A mesh balls collide with (kept by pointer: it must outlive this, and may be disabled). */
  void AddMesh(const TriangleMesh* mesh) { meshes_.push_back(mesh); }

  /** Wake a resting ball (after moving it or changing what it rests on). */
  void Wake(int ball) {
    Unsleep(ball);
    if (p_.sleep && inStep_ && Active(balls_[static_cast<std::size_t>(ball)])) List(static_cast<std::uint32_t>(ball));
  }
  /** Wake every resting ball (after a mesh or obstacle changed, e.g. a door opened). */
  void WakeAll() {
    for (std::size_t i = 0; i < balls_.size(); ++i)
      if (balls_[i].asleep) Wake(static_cast<int>(i));
  }
  std::size_t AsleepCount() const {
    std::size_t n = 0;
    for (const auto& b : balls_) n += b.asleep;
    return n;
  }
  /** With sleep: the balls stepped in the last Step (awake, on the field), in order. */
  const std::vector<std::uint32_t>& AwakeBalls() const { return awake_; }
  /** Positions at the start of the last Step (valid for the balls it stepped). */
  const std::vector<Vec3>& PreviousPositions() const { return prev_; }

  const std::vector<Ball>& Balls() const { return balls_; }
  Ball& Get(int i) { return balls_.at(static_cast<std::size_t>(i)); }
  std::size_t Count(PieceState s) const {
    std::size_t n = 0;
    for (const auto& b : balls_) n += b.state == s;
    return n;
  }
  std::vector<Vec3> GroundPositions() const { return Positions(PieceState::OnGround); }
  std::vector<Vec3> FlyingPositions() const { return Positions(PieceState::Flying); }

  void Step(double dt, const Terrain* terrain = nullptr, const Obstacles* obstacles = nullptr) {
    if (p_.sleep) {
      StepAwake(dt, terrain, obstacles);
      return;
    }
    for (std::size_t i = 0; i < balls_.size(); ++i) prev_[i] = balls_[i].position;
    const Flight f = FlightConstants(dt);
    for (auto& b : balls_)
      if (Active(b)) Integrate(b, dt, f, terrain);
    Collide();
    for (std::size_t r = 0; r < robots_.size(); ++r) {
      if (!robots_[r]) continue;
      const RobotFrame rf = Frame(r);
      for (std::size_t i = 0; i < balls_.size(); ++i)
        if (Active(balls_[i])) RobotContact(rf, i, dt);
    }
    if (obstacles)
      for (auto& b : balls_)
        if (Active(b)) Static(b, obstacles);
    if (!meshes_.empty())
      for (auto& b : balls_)
        if (Active(b)) Meshes(b, dt);
    for (std::size_t i = 0; i < balls_.size(); ++i)
      if (Active(balls_[i])) Goals(i);
    for (auto& b : balls_)
      if (Active(b) && OutOfBounds(b)) b.state = PieceState::Removed;
  }

 private:
  BallParams p_;
  std::vector<Ball> balls_;
  std::vector<Vec3> prev_;
  std::vector<SwerveSim*> robots_;
  std::vector<IntakeZone> intakes_;
  std::vector<GoalVolume> goals_;
  std::vector<const TriangleMesh*> meshes_;
  std::uint64_t heldCounter_ = 0;
  // Spatial hash scratch.
  std::vector<std::uint32_t> cellStart_, cellOf_, sorted_;
  // Sleep: the awake list, previous velocities, and the grid of sleeping balls.
  std::vector<std::uint32_t> awake_;
  std::vector<char> listed_;
  std::vector<Vec3> prevVelocity_;
  std::vector<PieceState> prevState_;
  static constexpr std::uint32_t kBuckets = 4096;
  std::vector<std::vector<std::uint32_t>> bucket_;
  std::vector<std::int32_t> bucketOf_;  // per ball: its bucket while asleep, else -1
  bool inStep_ = false;

  static bool Active(const Ball& b) { return b.state == PieceState::OnGround || b.state == PieceState::Flying; }
  static bool OutOfBounds(const Ball& b) {
    return b.position[2] < -1 || std::abs(b.position[0]) > 1e3 || std::abs(b.position[1]) > 1e3;
  }

  int Slot() {
    for (std::size_t i = 0; i < balls_.size(); ++i)
      if (balls_[i].state == PieceState::Removed) return static_cast<int>(i);
    balls_.emplace_back();
    prev_.push_back({0, 0, 0});
    return static_cast<int>(balls_.size()) - 1;
  }
  std::vector<Vec3> Positions(PieceState s) const {
    std::vector<Vec3> out;
    for (const auto& b : balls_) if (b.state == s) out.push_back(b.position);
    return out;
  }

  // --- one ball ------------------------------------------------------------------------------

  struct Flight { double drag, magnus, spinDecay; };
  Flight FlightConstants(double dt) const {
    const double area = kPi * p_.radius * p_.radius;
    return {0.5 * p_.airDensity * p_.dragCd * area / p_.mass,
            0.5 * p_.airDensity * area * p_.radius * p_.magnus / p_.mass, std::exp(-p_.spinDamping * dt)};
  }

  void Integrate(Ball& b, double dt, const Flight& f, const Terrain* terrain) const {
    const double kDrag = f.drag, kMagnus = f.magnus, spinDecay = f.spinDecay;
    Vec3& x = b.position;
    Vec3& v = b.velocity;
    const double speed = vec::Norm(v);
    Vec3 a = vec::Add({0, 0, -kGravity}, vec::Scale(v, -kDrag * speed));
    if (b.state == PieceState::Flying) {
      a = vec::Add(a, vec::Scale(vec::Cross(b.spin, v), kMagnus));
      b.spin = vec::Scale(b.spin, spinDecay);
      x = vec::Add(x, vec::Add(vec::Scale(v, dt), vec::Scale(a, 0.5 * dt * dt)));
      v = vec::Add(v, vec::Scale(a, dt));
    } else {
      // Rolling on the surface under the ball.
      SurfaceContact c = Surface(terrain, x);
      const Vec3 n = c.normal;
      const Vec3 g{0, 0, -kGravity};
      Vec3 aT = vec::Scale(vec::Sub(g, vec::Scale(n, vec::Dot(g, n))), p_.rollingInertiaFactor);
      Vec3 vT = vec::Sub(v, vec::Scale(n, vec::Dot(v, n)));
      const double vt = vec::Norm(vT);
      const double decel = p_.rollingFriction * kGravity * std::max(0.0, n[2]);
      vT = vec::Add(vT, vec::Scale(aT, dt));
      vT = vec::Add(vT, vec::Scale(vT, -kDrag * vt * dt));
      const double vtNew = vec::Norm(vT);
      if (vtNew <= decel * dt) vT = {0, 0, 0};
      else vT = vec::Scale(vT, (vtNew - decel * dt) / vtNew);
      v = vT;
      x = vec::Add(x, vec::Scale(v, dt));
      b.spin = {0, 0, 0};
    }
    // Surface contact.
    const SurfaceContact c = Surface(terrain, x);
    if (c.depth > 0) {
      x = vec::Add(x, vec::Scale(c.normal, c.depth));
      const double vn = vec::Dot(v, c.normal);
      if (vn < 0) {
        Vec3 vT = vec::Sub(v, vec::Scale(c.normal, vn));
        const double vt = vec::Norm(vT);
        const bool bounce = -vn > p_.restSpeed;
        const double jn = bounce ? -(1 + p_.restitution) * vn : -vn;
        // Friction: at most Coulomb, at most what reaches rolling.
        const double dvt = std::min(p_.surfaceFriction * jn, (1 - p_.rollingInertiaFactor) * vt);
        if (vt > 1e-12) vT = vec::Scale(vT, (vt - dvt) / vt);
        v = vec::Add(vT, vec::Scale(c.normal, bounce ? -p_.restitution * vn : 0));
        if (!bounce) b.state = PieceState::OnGround;
      }
    } else if (b.state == PieceState::OnGround && c.depth < -0.002) {
      b.state = PieceState::Flying;  // rolled off an edge
    }
    if (b.state == PieceState::OnGround && vec::Dot(v, c.normal) > p_.restSpeed) b.state = PieceState::Flying;
  }

  SurfaceContact Surface(const Terrain* terrain, Vec3 x) const {
    if (terrain) return terrain->SphereContact(x[0], x[1], x[2], p_.radius);
    SurfaceContact c;
    c.depth = p_.radius - x[2];
    c.normal = {0, 0, 1};
    c.point = {x[0], x[1], 0};
    return c;
  }

  void Pair(Ball& a, Ball& b, double minDist, double minDist2) {
    Vec3 d = vec::Sub(b.position, a.position);
    const bool bothGround = a.state == PieceState::OnGround && b.state == PieceState::OnGround;
    if (bothGround) d[2] = 0;
    const double dist2 = vec::Dot(d, d);
    if (dist2 >= minDist2) return;
    const double dist = std::sqrt(dist2);
    const Vec3 n = dist > 1e-9 ? vec::Scale(d, 1 / dist) : Vec3{1, 0, 0};
    const double vrel = vec::Dot(vec::Sub(b.velocity, a.velocity), n);
    if (vrel < 0) {
      const double j = -(1 + p_.ballRestitution) * vrel / 2;
      a.velocity = vec::Sub(a.velocity, vec::Scale(n, j));
      b.velocity = vec::Add(b.velocity, vec::Scale(n, j));
    }
    const double push = 0.5 * (minDist - dist);
    a.position = vec::Sub(a.position, vec::Scale(n, push));
    b.position = vec::Add(b.position, vec::Scale(n, push));
  }

  struct RobotFrame {
    std::size_t index;
    SwerveSim* robot;
    double x, y, z, c, s, hx, hy, top, vx, vy, omega;
  };
  RobotFrame Frame(std::size_t r) const {
    SwerveSim* robot = robots_[r];
    const auto pose = robot->Pose3();
    const auto vel = robot->FieldVelocity();
    const auto& rp = robot->Params();
    return {r, robot, pose.x, pose.y, pose.z, std::cos(pose.yaw), std::sin(pose.yaw), rp.bumperLengthX / 2,
            rp.bumperLengthY / 2, pose.z + robot->RobotHeight(), vel.vx, vel.vy, vel.omega};
  }
  /** Ball i against robot rf: its intakes first, then its bumper box. Returns true if it touched. */
  bool RobotContact(const RobotFrame& rf, std::size_t i, double dt) {
    Ball& b = balls_[i];
    const double c = rf.c, s = rf.s, hx = rf.hx, hy = rf.hy;
    const double dx = b.position[0] - rf.x, dy = b.position[1] - rf.y;
    const double u = c * dx + s * dy, v = -s * dx + c * dy, h = b.position[2] - rf.z;
    if (std::abs(u) > hx + 1.0 || std::abs(v) > hy + 1.0) return false;
    // Intakes first.
    for (auto& zone : intakes_) {
      if (zone.robot != static_cast<int>(rf.index) || !zone.enabled) continue;
      if (u < zone.xMin || u > zone.xMax || v < zone.yMin || v > zone.yMax || h < zone.zMin || h > zone.zMax) continue;
      if (zone.canAccept && !zone.canAccept()) continue;
      SetHeld(static_cast<int>(i), static_cast<int>(rf.index));
      if (zone.onIntake) zone.onIntake(static_cast<int>(i));
      return true;
    }
    if (b.position[2] - p_.radius > rf.top) return false;
    // Bumper box (2D, robot frame).
    const double cu = std::clamp(u, -hx, hx), cv = std::clamp(v, -hy, hy);
    double nu = u - cu, nv = v - cv;
    double dist = std::hypot(nu, nv), depth;
    if (dist > 1e-9) {
      if (dist >= p_.radius) return false;
      depth = p_.radius - dist;
      nu /= dist; nv /= dist;
    } else {  // centre inside the box: leave through the nearest side
      const double f[4] = {hx - u, hx + u, hy - v, hy + v};
      int k = 0;
      for (int q = 1; q < 4; ++q) if (f[q] < f[k]) k = q;
      depth = p_.radius + f[k];
      nu = k == 0 ? 1 : (k == 1 ? -1 : 0);
      nv = k == 2 ? 1 : (k == 3 ? -1 : 0);
    }
    const double nx = c * nu - s * nv, ny = s * nu + c * nv;
    const double px = rf.x + c * cu - s * cv, py = rf.y + s * cu + c * cv;
    // Robot surface velocity at the contact point.
    const double rvx = rf.vx - rf.omega * (py - rf.y), rvy = rf.vy + rf.omega * (px - rf.x);
    // A ball inside the robot (spawned under it, or a teleport) is pushed out at no more
    // than 3 m/s rather than jumping out in one step.
    const double move = depth > p_.radius ? std::min(depth, 3.0 * dt) : depth;
    b.position[0] += nx * move;
    b.position[1] += ny * move;
    const double vrel = (b.velocity[0] - rvx) * nx + (b.velocity[1] - rvy) * ny;
    if (vrel < 0) {
      const double dv = -(1 + p_.robotRestitution) * vrel;
      b.velocity[0] += dv * nx;
      b.velocity[1] += dv * ny;
      const double impulse = p_.mass * dv;
      rf.robot->ApplyExternalForce(-impulse * nx / dt, -impulse * ny / dt, px, py);
    }
    return true;
  }

  void Static(Ball& b, const Obstacles* obstacles) const {
    auto respond = [&](const SurfaceContact& c) {
      if (c.depth <= 0) return;
      b.position = vec::Add(b.position, vec::Scale(c.normal, c.depth));
      const double vn = vec::Dot(b.velocity, c.normal);
      if (vn >= 0) return;
      Vec3 vT = vec::Sub(b.velocity, vec::Scale(c.normal, vn));
      const double vt = vec::Norm(vT);
      const double jn = -(1 + p_.obstacleRestitution) * vn;
      const double dvt = std::min(p_.surfaceFriction * jn, (1 - p_.rollingInertiaFactor) * vt);
      if (vt > 1e-12) vT = vec::Scale(vT, (vt - dvt) / vt);
      b.velocity = vec::Add(vT, vec::Scale(c.normal, -p_.obstacleRestitution * vn));
      if (b.state == PieceState::OnGround && c.normal[2] > 0.7) return;  // landed on a top
      if (c.normal[2] > 0.7 && -vn < p_.restSpeed) b.state = PieceState::OnGround;
    };
    for (std::size_t w = 0; w < obstacles->Walls().size(); ++w)
      respond(obstacles->SphereVsWall(b.position[0], b.position[1], b.position[2], p_.radius, w));
    for (std::size_t i = 0; i < obstacles->Prisms().size(); ++i)
      respond(obstacles->SphereVsPrism(b.position[0], b.position[1], b.position[2], p_.radius, i));
  }

  /** Ball against the meshes: impacts bounce, resting contact rolls. */
  void Meshes(Ball& b, double dt) const {
    const double k = p_.rollingInertiaFactor;
    for (const TriangleMesh* mesh : meshes_) {
      if (!mesh->Near(b.position, p_.radius)) continue;
      const MeshSurface& surface = mesh->Surface();
      mesh->ForEachContact(b.position, p_.radius, [&](const SurfaceContact& c) {
        b.position = vec::Add(b.position, vec::Scale(c.normal, c.depth));
        const double vn = vec::Dot(b.velocity, c.normal);
        if (vn >= 0) return;
        Vec3 vT = vec::Sub(b.velocity, vec::Scale(c.normal, vn));
        const double vt = vec::Norm(vT);
        if (-vn > p_.restSpeed) {
          // Impact: restitution, and friction up to Coulomb or rolling (the slip a sphere loses).
          const double jn = -(1 + surface.restitution) * vn;
          const double dvt = std::min(surface.friction * jn, (1 - k) * vt);
          if (vt > 1e-12) vT = vec::Scale(vT, (vt - dvt) / vt);
          b.velocity = vec::Add(vT, vec::Scale(c.normal, -surface.restitution * vn));
          return;
        }
        // Resting on the surface: it rolls. This step gravity pulled it along the surface as a
        // free body; a rolling solid sphere only gets k of that, friction takes the rest (up to
        // Coulomb: steeper than atan(mu / (1 - k)) it slides). Then rolling resistance.
        const Vec3 g{0, 0, -kGravity};
        const Vec3 gT = vec::Sub(g, vec::Scale(c.normal, vec::Dot(g, c.normal)));
        const double gt = vec::Norm(gT);
        if (gt > 1e-12) {
          const double hold = std::min((1 - k) * gt * dt, surface.friction * -vn);
          vT = vec::Sub(vT, vec::Scale(gT, hold / gt));
        }
        const double speed = vec::Norm(vT);
        const double decel = p_.rollingFriction * kGravity * std::max(0.0, c.normal[2]) * dt;
        vT = speed <= decel ? Vec3{0, 0, 0} : vec::Scale(vT, (speed - decel) / speed);
        b.velocity = vT;
        b.spin = {0, 0, 0};
      });
    }
  }

  void Goals(std::size_t i) {
    Ball& b = balls_[i];
    for (std::size_t g = 0; g < goals_.size(); ++g) {
      GoalVolume& goal = goals_[g];
      if (!goal.Contains(b.position) || goal.Contains(prev_[i])) continue;
      if (vec::Dot(b.velocity, goal.entryDirection) < 0 ||
          (vec::Norm(goal.entryDirection) > 0 && vec::Dot(b.velocity, goal.entryDirection) == 0))
        continue;
      b.state = goal.removeOnScore ? PieceState::Removed : PieceState::Scored;
      b.goal = static_cast<int>(g);
      if (goal.onScore) goal.onScore(static_cast<int>(i), static_cast<int>(g));
      break;
    }
  }

  // --- every ball (sleep off) ----------------------------------------------------------------

  template <class Hash, class CellX>
  void BuildHash(const std::vector<std::uint32_t>* only, std::size_t table, Hash hash, CellX cellX) {
    const std::size_t n = balls_.size();
    cellStart_.assign(table + 1, 0);
    cellOf_.assign(n, static_cast<std::uint32_t>(table));
    sorted_.resize(n);
    auto add = [&](std::size_t i) {
      cellOf_[i] = hash(cellX(balls_[i].position[0]), cellX(balls_[i].position[1]));
      ++cellStart_[cellOf_[i]];
    };
    if (only) for (std::uint32_t i : *only) add(i);
    else for (std::size_t i = 0; i < n; ++i) if (Active(balls_[i])) add(i);
    std::uint32_t sum = 0;
    for (std::size_t c = 0; c <= table; ++c) { const std::uint32_t k = cellStart_[c]; cellStart_[c] = sum; sum += k; }
    std::vector<std::uint32_t> fill(cellStart_.begin(), cellStart_.end());
    for (std::size_t i = 0; i < n; ++i)
      if (cellOf_[i] < table) sorted_[fill[cellOf_[i]]++] = static_cast<std::uint32_t>(i);
  }

  void Collide() {
    const std::size_t n = balls_.size();
    if (n < 2) return;
    const double cell = 2 * p_.radius;
    std::size_t table = 1;
    while (table < 2 * n) table <<= 1;
    auto hash = [&](long long ix, long long iy) {
      const std::uint64_t h = static_cast<std::uint64_t>(ix) * 73856093ULL ^ static_cast<std::uint64_t>(iy) * 19349663ULL;
      return static_cast<std::uint32_t>(h & (table - 1));
    };
    auto cellX = [&](double v) { return static_cast<long long>(std::floor(v / cell)); };
    BuildHash(nullptr, table, hash, cellX);
    const double minDist = 2 * p_.radius, minDist2 = minDist * minDist;
    for (std::size_t i = 0; i < n; ++i) {
      if (!Active(balls_[i])) continue;
      const long long ix = cellX(balls_[i].position[0]), iy = cellX(balls_[i].position[1]);
      std::uint32_t seen[9];
      int nseen = 0;
      for (long long dx = -1; dx <= 1; ++dx)
        for (long long dy = -1; dy <= 1; ++dy) {
          const std::uint32_t c = hash(ix + dx, iy + dy);
          bool dup = false;
          for (int k = 0; k < nseen; ++k) dup = dup || seen[k] == c;
          if (dup) continue;
          seen[nseen++] = c;
          for (std::uint32_t s = cellStart_[c]; s < cellStart_[c + 1]; ++s) {
            const std::uint32_t j = sorted_[s];
            if (j <= i) continue;
            Pair(balls_[i], balls_[j], minDist, minDist2);
          }
        }
    }
  }

  // --- awake balls only (sleep on) -----------------------------------------------------------

  long long CellOf(double v) const { return static_cast<long long>(std::floor(v / (2 * p_.radius))); }
  static std::uint32_t Bucket(long long ix, long long iy) {
    const std::uint64_t h = static_cast<std::uint64_t>(ix) * 73856093ULL ^ static_cast<std::uint64_t>(iy) * 19349663ULL;
    return static_cast<std::uint32_t>(h & (kBuckets - 1));
  }
  /** Out of the sleeping grid and awake. */
  void Unsleep(int ball) {
    if (ball < 0 || static_cast<std::size_t>(ball) >= balls_.size()) return;
    Ball& b = balls_[static_cast<std::size_t>(ball)];
    b.asleep = false;
    b.still = 0;
    if (static_cast<std::size_t>(ball) < bucketOf_.size() && bucketOf_[static_cast<std::size_t>(ball)] >= 0) {
      auto& list = bucket_[static_cast<std::size_t>(bucketOf_[static_cast<std::size_t>(ball)])];
      const auto it = std::find(list.begin(), list.end(), static_cast<std::uint32_t>(ball));
      if (it != list.end()) { *it = list.back(); list.pop_back(); }
      bucketOf_[static_cast<std::size_t>(ball)] = -1;
    }
  }
  void Sleep(std::uint32_t i) {
    Ball& b = balls_[i];
    Unsleep(static_cast<int>(i));
    b.asleep = true;
    b.velocity = b.spin = {0, 0, 0};
    const std::uint32_t k = Bucket(CellOf(b.position[0]), CellOf(b.position[1]));
    bucket_[k].push_back(i);
    bucketOf_[i] = static_cast<std::int32_t>(k);
  }
  /** Add ball i to this step's awake list (once). */
  void List(std::uint32_t i) {
    if (listed_.size() < balls_.size()) listed_.resize(balls_.size(), 0);
    if (listed_[i]) return;
    listed_[i] = 1;
    awake_.push_back(i);
    prevVelocity_[i] = balls_[i].velocity;
    prevState_[i] = balls_[i].state;
  }
  /** Sleeping balls in the grid cells overlapping [x0, x1] x [y0, y1], each once. */
  template <class F>
  void ForSleeping(double x0, double y0, double x1, double y1, F f) {
    if (visit_.size() < balls_.size()) visit_.resize(balls_.size(), 0);
    if (++visitStamp_ == 0) {
      std::fill(visit_.begin(), visit_.end(), 0);
      visitStamp_ = 1;
    }
    const long long ix0 = CellOf(x0), ix1 = CellOf(x1), iy0 = CellOf(y0), iy1 = CellOf(y1);
    for (long long ix = ix0; ix <= ix1; ++ix)
      for (long long iy = iy0; iy <= iy1; ++iy) {
        const auto& list = bucket_[Bucket(ix, iy)];
        if (list.empty()) continue;
        // Copy: f may wake (and so unlink) balls in this bucket.
        scratch_.assign(list.begin(), list.end());
        for (std::uint32_t j : scratch_) {
          if (!balls_[j].asleep || visit_[j] == visitStamp_) continue;
          visit_[j] = visitStamp_;
          f(j);
        }
      }
  }
  std::vector<std::uint32_t> visit_;
  std::uint32_t visitStamp_ = 0;
  std::vector<std::uint32_t> scratch_;

  void StepAwake(double dt, const Terrain* terrain, const Obstacles* obstacles) {
    const std::size_t n = balls_.size();
    if (bucket_.empty()) bucket_.resize(kBuckets);
    bucketOf_.resize(n, -1);
    listed_.assign(n, 0);
    prevVelocity_.resize(n);
    prevState_.resize(n);
    awake_.clear();
    inStep_ = true;
    for (std::size_t i = 0; i < n; ++i)
      if (Active(balls_[i]) && !balls_[i].asleep) List(static_cast<std::uint32_t>(i));
    for (std::uint32_t i : awake_) prev_[i] = balls_[i].position;
    const Flight f = FlightConstants(dt);
    for (std::uint32_t i : awake_) Integrate(balls_[i], dt, f, terrain);

    // Ball-ball: awake pairs through a hash of the awake balls, then each awake ball against the
    // sleeping ones around it (which wake when touched).
    const double minDist = 2 * p_.radius, minDist2 = minDist * minDist;
    const std::size_t nAwake = awake_.size();
    if (nAwake > 1) {
      std::size_t table = 1;
      while (table < 2 * nAwake) table <<= 1;
      auto hash = [&](long long ix, long long iy) {
        const std::uint64_t h = static_cast<std::uint64_t>(ix) * 73856093ULL ^ static_cast<std::uint64_t>(iy) * 19349663ULL;
        return static_cast<std::uint32_t>(h & (table - 1));
      };
      auto cellX = [&](double v) { return CellOf(v); };
      const std::vector<std::uint32_t> listed(awake_.begin(), awake_.end());
      BuildHash(&listed, table, hash, cellX);
      for (std::uint32_t i : listed) {
        const long long ix = cellX(balls_[i].position[0]), iy = cellX(balls_[i].position[1]);
        std::uint32_t seen[9];
        int nseen = 0;
        for (long long dx = -1; dx <= 1; ++dx)
          for (long long dy = -1; dy <= 1; ++dy) {
            const std::uint32_t c = hash(ix + dx, iy + dy);
            bool dup = false;
            for (int k = 0; k < nseen; ++k) dup = dup || seen[k] == c;
            if (dup) continue;
            seen[nseen++] = c;
            for (std::uint32_t s = cellStart_[c]; s < cellStart_[c + 1]; ++s) {
              const std::uint32_t j = sorted_[s];
              if (j > i) Pair(balls_[i], balls_[j], minDist, minDist2);
            }
          }
      }
    }
    for (std::size_t q = 0; q < awake_.size(); ++q) {
      const std::uint32_t i = awake_[q];
      if (!Active(balls_[i])) continue;
      const Vec3 p = balls_[i].position;
      ForSleeping(p[0] - minDist, p[1] - minDist, p[0] + minDist, p[1] + minDist, [&](std::uint32_t j) {
        Ball& other = balls_[j];
        const Vec3 before = other.position;
        Pair(balls_[i], other, minDist, minDist2);
        if (other.position == before && other.velocity == Vec3{0, 0, 0}) return;
        const bool gentle = p_.sleepSpeed > 0 && vec::Norm(other.velocity) < p_.sleepSpeed &&
                            vec::Norm(vec::Sub(other.position, before)) < 0.1 * p_.radius;
        if (!gentle) {
          Wake(static_cast<int>(j));
          return;
        }
        // Too gentle to move it: it stays put, and the awake ball takes the whole correction.
        balls_[i].position = vec::Sub(balls_[i].position, vec::Sub(other.position, before));
        other.position = before;
        other.velocity = {0, 0, 0};
      });
    }

    for (std::size_t r = 0; r < robots_.size(); ++r) {
      if (!robots_[r]) continue;
      const RobotFrame rf = Frame(r);
      for (std::size_t q = 0; q < awake_.size(); ++q)
        if (Active(balls_[awake_[q]])) RobotContact(rf, awake_[q], dt);
      // Sleeping balls the bumpers or an enabled intake of this robot could reach.
      double reach = std::hypot(rf.hx, rf.hy);
      for (const auto& zone : intakes_)
        if (zone.robot == static_cast<int>(r) && zone.enabled)
          reach = std::max(reach, std::hypot(std::max(std::abs(zone.xMin), std::abs(zone.xMax)),
                                             std::max(std::abs(zone.yMin), std::abs(zone.yMax))));
      reach += p_.radius;
      ForSleeping(rf.x - reach, rf.y - reach, rf.x + reach, rf.y + reach, [&](std::uint32_t j) {
        const Ball before = balls_[j];
        RobotContact(rf, j, dt);
        const Ball& after = balls_[j];
        if (after.state != before.state || after.position != before.position || after.velocity != before.velocity)
          Wake(static_cast<int>(j));
      });
    }
    for (std::size_t q = 0; q < awake_.size(); ++q) {
      Ball& b = balls_[awake_[q]];
      if (!Active(b)) continue;
      if (obstacles) Static(b, obstacles);
      if (!meshes_.empty()) Meshes(b, dt);
    }
    for (std::size_t q = 0; q < awake_.size(); ++q)
      if (Active(balls_[awake_[q]])) Goals(awake_[q]);
    for (std::uint32_t i : awake_) {
      Ball& b = balls_[i];
      if (!Active(b)) continue;
      if (OutOfBounds(b)) { b.state = PieceState::Removed; continue; }
      // Asleep when nothing changed, or (sleepSpeed) slow and nearly still for sleepTime.
      if (b.state == prevState_[i] && b.position == prev_[i] && b.velocity == prevVelocity_[i]) {
        Sleep(i);
        continue;
      }
      if (p_.sleepSpeed > 0) {
        if (b.still == 0 || vec::Norm(vec::Sub(b.position, b.anchor)) > p_.sleepSpeed * p_.sleepTime) {
          b.anchor = b.position;
          b.still = dt;
        } else {
          b.still += dt;
        }
        if (b.still >= p_.sleepTime) Sleep(i);
      }
    }
    inStep_ = false;
  }
};

}  // namespace mayhem::sim
