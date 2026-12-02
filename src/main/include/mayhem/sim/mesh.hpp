#pragma once
// mayhem::sim triangle-mesh collider for game pieces. Header-only, C++17, no dependencies.
//
// A TriangleMesh is a static set of triangles (field frame, metres) that spheres collide with on
// either side: thin sheet-metal and polycarbonate panels, funnels, ramps, chutes, the inside of a
// goal. Contact is the exact closest point on each triangle (Ericson, Real-Time Collision
// Detection 5.1.5), pushed out along centre minus closest point, so a ball resting in a crease or
// on an edge gets the right normal. Triangles are binned once into a uniform x-y grid (Build);
// a query visits only the cells under the sphere, after one bounding-box test for the whole mesh,
// so a field full of balls costs nothing away from the mesh.
//
// Thin panels: a sphere is resolved on the side its centre is on, so a ball must not move more
// than its radius per step (a 7.5 cm ball at 1 ms steps: 75 m/s).
#include "mayhem/sim/field.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace mayhem::sim {

/** How a mesh's surface treats a ball that hits it. */
struct MeshSurface {
  double restitution = 0.25;  // normal, above the ball's rest speed
  double friction = 0.4;      // Coulomb, at impacts and while rolling
};

class TriangleMesh {
 public:
  explicit TriangleMesh(std::string name = "mesh", MeshSurface surface = {})
      : name_(std::move(name)), surface_(surface) {}

  const std::string& Name() const { return name_; }
  const MeshSurface& Surface() const { return surface_; }
  void SetSurface(MeshSurface s) { surface_ = s; }
  /** A disabled mesh (a door that is open) is skipped. Wake resting balls after changing it. */
  void SetEnabled(bool enabled) { enabled_ = enabled; }
  bool Enabled() const { return enabled_; }

  void AddTriangle(const Vec3& a, const Vec3& b, const Vec3& c) {
    Tri t;
    t.a = a;
    t.ab = Sub(b, a);
    t.ac = Sub(c, a);
    const Vec3 n = Cross(t.ab, t.ac);
    const double len = std::sqrt(Dot(n, n));
    if (len < 1e-14) return;  // degenerate
    t.n = {n[0] / len, n[1] / len, n[2] / len};
    for (int k = 0; k < 3; ++k) {
      t.lo[k] = std::min({a[k], b[k], c[k]});
      t.hi[k] = std::max({a[k], b[k], c[k]});
    }
    tris_.push_back(t);
    built_ = false;
  }
  /** Quad a-b-c-d (in order around its edge) as two triangles. */
  void AddQuad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    AddTriangle(a, b, c);
    AddTriangle(a, c, d);
  }
  /** Indexed triangles: vertices x,y,z,... and indices i,j,k,..., moved by (dx, dy, dz) after
   *  turning by yaw about z. */
  void AddIndexed(const float* vertices, const std::uint16_t* indices, std::size_t indexCount, double yaw = 0,
                  double dx = 0, double dy = 0, double dz = 0) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    auto vertex = [&](std::size_t i) {
      const double x = vertices[3 * i], y = vertices[3 * i + 1], z = vertices[3 * i + 2];
      return Vec3{dx + c * x - s * y, dy + s * x + c * y, dz + z};
    };
    for (std::size_t i = 0; i + 2 < indexCount; i += 3)
      AddTriangle(vertex(indices[i]), vertex(indices[i + 1]), vertex(indices[i + 2]));
  }
  std::size_t Size() const { return tris_.size(); }

  /** Bin the triangles into an x-y grid of `cell` metres. Called by the first query if needed. */
  void Build(double cell = 0.08) {
    cell_ = cell;
    lo_ = {1e300, 1e300, 1e300};
    hi_ = {-1e300, -1e300, -1e300};
    for (const auto& t : tris_)
      for (int k = 0; k < 3; ++k) {
        lo_[k] = std::min(lo_[k], t.lo[k]);
        hi_[k] = std::max(hi_[k], t.hi[k]);
      }
    if (tris_.empty()) lo_ = hi_ = {0, 0, 0};
    nx_ = std::max(1, static_cast<int>(std::ceil((hi_[0] - lo_[0]) / cell_)) + 1);
    ny_ = std::max(1, static_cast<int>(std::ceil((hi_[1] - lo_[1]) / cell_)) + 1);
    start_.assign(static_cast<std::size_t>(nx_ * ny_) + 1, 0);
    for (int pass = 0; pass < 2; ++pass) {
      std::vector<std::uint32_t> fill(start_);
      if (pass == 1) items_.assign(start_.back(), 0);
      for (std::size_t i = 0; i < tris_.size(); ++i) {
        const Tri& t = tris_[i];
        const int x0 = CellX(t.lo[0]), x1 = CellX(t.hi[0]), y0 = CellY(t.lo[1]), y1 = CellY(t.hi[1]);
        for (int x = x0; x <= x1; ++x)
          for (int y = y0; y <= y1; ++y) {
            const std::size_t c = static_cast<std::size_t>(x * ny_ + y);
            if (pass == 0) ++start_[c + 1];
            else items_[fill[c]++] = static_cast<std::uint32_t>(i);
          }
      }
      if (pass == 0)
        for (std::size_t c = 1; c < start_.size(); ++c) start_[c] += start_[c - 1];
    }
    stamp_.assign(tris_.size(), 0);
    query_ = 0;
    built_ = true;
  }

  /** Whether a sphere at p of radius r could touch the mesh (its bounding box). */
  bool Near(const Vec3& p, double r) const {
    if (!built_) const_cast<TriangleMesh*>(this)->Build(cell_);
    return enabled_ && !tris_.empty() && p[0] + r >= lo_[0] && p[0] - r <= hi_[0] && p[1] + r >= lo_[1] &&
           p[1] - r <= hi_[1] && p[2] + r >= lo_[2] && p[2] - r <= hi_[2];
  }

  /**
   * Calls f(SurfaceContact) for every triangle the sphere (centre p, radius r) overlaps, deepest
   * information per triangle: depth > 0, normal from the triangle toward the centre. p may be
   * changed by f between calls (contacts are resolved one at a time); later triangles see the
   * moved centre.
   */
  template <class F>
  void ForEachContact(Vec3& p, double r, F&& f) const {
    if (!Near(p, r)) return;
    if (++query_ == 0) {  // wrapped: clear the stamps
      std::fill(stamp_.begin(), stamp_.end(), 0);
      query_ = 1;
    }
    const int x0 = CellX(p[0] - r), x1 = CellX(p[0] + r), y0 = CellY(p[1] - r), y1 = CellY(p[1] + r);
    for (int x = x0; x <= x1; ++x)
      for (int y = y0; y <= y1; ++y) {
        const std::size_t c = static_cast<std::size_t>(x * ny_ + y);
        for (std::uint32_t s = start_[c]; s < start_[c + 1]; ++s) {
          const std::uint32_t i = items_[s];
          if (stamp_[i] == query_) continue;
          stamp_[i] = query_;
          const Tri& t = tris_[i];
          if (p[0] + r < t.lo[0] || p[0] - r > t.hi[0] || p[1] + r < t.lo[1] || p[1] - r > t.hi[1] ||
              p[2] + r < t.lo[2] || p[2] - r > t.hi[2])
            continue;
          const Vec3 q = Closest(t, p);
          const Vec3 d = Sub(p, q);
          const double dist2 = Dot(d, d);
          if (dist2 >= r * r) continue;
          SurfaceContact contact;
          const double dist = std::sqrt(dist2);
          if (dist > 1e-9) {
            contact.normal = {d[0] / dist, d[1] / dist, d[2] / dist};
          } else {
            contact.normal = t.n;  // centre on the surface: either side will do
          }
          contact.depth = r - dist;
          contact.point = q;
          f(contact);
        }
      }
  }

 private:
  struct Tri {
    Vec3 a, ab, ac, n;
    double lo[3], hi[3];
  };
  std::string name_;
  MeshSurface surface_;
  bool enabled_ = true;
  std::vector<Tri> tris_;
  // Grid.
  bool built_ = false;
  double cell_ = 0.08;
  Vec3 lo_{0, 0, 0}, hi_{0, 0, 0};
  int nx_ = 1, ny_ = 1;
  std::vector<std::uint32_t> start_, items_;
  mutable std::vector<std::uint32_t> stamp_;
  mutable std::uint32_t query_ = 0;

  int CellX(double x) const { return std::clamp(static_cast<int>(std::floor((x - lo_[0]) / cell_)), 0, nx_ - 1); }
  int CellY(double y) const { return std::clamp(static_cast<int>(std::floor((y - lo_[1]) / cell_)), 0, ny_ - 1); }

  static Vec3 Sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
  static double Dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  static Vec3 Cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
  }
  /** Closest point on triangle t to p (Ericson 5.1.5, by Voronoi region). */
  static Vec3 Closest(const Tri& t, const Vec3& p) {
    const Vec3 ap = Sub(p, t.a);
    const double d1 = Dot(t.ab, ap), d2 = Dot(t.ac, ap);
    auto at = [&](double u, double v) {
      return Vec3{t.a[0] + u * t.ab[0] + v * t.ac[0], t.a[1] + u * t.ab[1] + v * t.ac[1],
                  t.a[2] + u * t.ab[2] + v * t.ac[2]};
    };
    if (d1 <= 0 && d2 <= 0) return t.a;
    const Vec3 bp = Sub(ap, t.ab);
    const double d3 = Dot(t.ab, bp), d4 = Dot(t.ac, bp);
    if (d3 >= 0 && d4 <= d3) return at(1, 0);
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return at(d1 / (d1 - d3), 0);
    const Vec3 cp = Sub(ap, t.ac);
    const double d5 = Dot(t.ab, cp), d6 = Dot(t.ac, cp);
    if (d6 >= 0 && d5 <= d6) return at(0, 1);
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return at(0, d2 / (d2 - d6));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
      const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
      return at(1 - w, w);
    }
    const double denom = 1 / (va + vb + vc);
    return at(vb * denom, vc * denom);
  }
};

}  // namespace mayhem::sim
