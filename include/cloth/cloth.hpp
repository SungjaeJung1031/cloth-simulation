#pragma once
// A cloth of points and springs. SI units: meters, kilograms, seconds, newtons. y points up.
// Post: https://sungjaejung1031.github.io/blog/scientific-computing/mass-spring-cloth
#include <algorithm>
#include <cstddef>
#include <vector>

#include "cloth/vec3.hpp"

struct Spring {
  std::size_t a, b;  // the two points that it connects
  double rest;       // its length without any force
  double stiffness;  // force per meter of stretch, N/m
};

struct Cloth {
  std::size_t n = 0;  // points along each side
  double mass = 0;    // of one point
  std::vector<Vec3> x, v;       // place and velocity of each point
  std::vector<bool> fixed;      // pinned points don't move
  std::vector<Spring> springs;
  std::size_t at(std::size_t row, std::size_t column) const { return row * n + column; }
};

struct Material {
  double size = 1.0;         // side length, m
  double density = 0.2;      // mass per area, kg/m^2
  double stretch = 50;       // stiffness of the springs along the threads, N/m
  double shear = 50;         // of the diagonal ones
  double bend = 5;           // of those that skip one point
};

// A square cloth, flat and level, with its middle at `center`.
inline Cloth make_cloth(std::size_t n, const Material& m, Vec3 center) {
  Cloth c;
  c.n = n;
  c.mass = m.density * m.size * m.size / static_cast<double>(n * n);
  const double gap = m.size / static_cast<double>(n - 1);
  for (std::size_t r = 0; r < n; ++r)
    for (std::size_t k = 0; k < n; ++k)
      c.x.push_back(center + Vec3{static_cast<double>(k) * gap - m.size / 2, 0, static_cast<double>(r) * gap - m.size / 2});
  c.v.resize(n * n);
  c.fixed.resize(n * n);

  const auto connect = [&](std::size_t a, std::size_t b, double stiffness) { c.springs.push_back({a, b, length(c.x[b] - c.x[a]), stiffness}); };
  for (std::size_t r = 0; r < n; ++r)
    for (std::size_t k = 0; k < n; ++k) {
      if (k + 1 < n) connect(c.at(r, k), c.at(r, k + 1), m.stretch);
      if (r + 1 < n) connect(c.at(r, k), c.at(r + 1, k), m.stretch);
      if (r + 1 < n && k + 1 < n) {
        connect(c.at(r, k), c.at(r + 1, k + 1), m.shear);
        connect(c.at(r, k + 1), c.at(r + 1, k), m.shear);
      }
      if (k + 2 < n) connect(c.at(r, k), c.at(r, k + 2), m.bend);
      if (r + 2 < n) connect(c.at(r, k), c.at(r + 2, k), m.bend);
    }
  return c;
}

struct Ball {
  Vec3 center;
  double radius = 0;
};

struct World {
  Vec3 gravity{0, -9.81, 0};
  Vec3 wind{};
  double damping = 0.002;  // of the springs, N per m/s
  double air = 0.0;        // of the surface, N per m/s and m^2
  double friction = 0.4;
  Ball ball{};             // radius 0: none
  bool floor = false;      // at y = 0
  double gap = 0.005;      // the cloth stays this far away from the ball and the floor, m
};

inline std::vector<Vec3> forces(const Cloth& c, const World& w) {
  std::vector<Vec3> f(c.x.size(), c.mass * w.gravity);
  for (const Spring& s : c.springs) {
    const Vec3 d = c.x[s.b] - c.x[s.a];
    const double now = length(d);
    const Vec3 along = (1 / now) * d;  // from a to b, length 1
    const double faster = dot(c.v[s.b] - c.v[s.a], along);  // how fast the spring gets longer
    const Vec3 pull = (s.stiffness * (now - s.rest) + w.damping * faster) * along;
    f[s.a] += pull;
    f[s.b] -= pull;
  }
  if (w.air > 0) {  // air pushes only across the surface
    for (std::size_t r = 0; r < c.n; ++r)
      for (std::size_t k = 0; k < c.n; ++k) {
        const std::size_t left = c.at(r, k > 0 ? k - 1 : k), right = c.at(r, k + 1 < c.n ? k + 1 : k);
        const std::size_t up = c.at(r > 0 ? r - 1 : r, k), down = c.at(r + 1 < c.n ? r + 1 : r, k);
        const Vec3 across = cross(c.x[right] - c.x[left], c.x[down] - c.x[up]);
        const double size = length(across);
        if (size == 0) continue;
        const Vec3 normal = (1 / size) * across;
        const std::size_t i = c.at(r, k);
        const double area = size / 4;  // the part of the surface that belongs to this point
        f[i] += w.air * area * dot(w.wind - c.v[i], normal) * normal;
      }
  }
  return f;
}

// Moves a point out of an obstacle with the given normal, and takes away the speed towards it.
inline void push_out(Vec3& x, Vec3& v, const Vec3& normal, double depth, double friction) {
  x += depth * normal;
  const double towards = dot(v, normal);
  if (towards >= 0) return;
  Vec3 slide = v - towards * normal;
  const double speed = length(slide);
  if (speed > 0) slide = std::max(0.0, 1 + friction * towards / speed) * slide;  // Coulomb friction
  v = slide;
}

inline void collide(Cloth& c, const World& w) {
  for (std::size_t i = 0; i < c.x.size(); ++i) {
    if (c.fixed[i]) continue;
    const Vec3 out = c.x[i] - w.ball.center;
    const double distance = length(out), limit = w.ball.radius + w.gap;
    if (w.ball.radius > 0 && distance < limit) push_out(c.x[i], c.v[i], (1 / distance) * out, limit - distance, w.friction);
    if (w.floor && c.x[i].y < w.gap) push_out(c.x[i], c.v[i], {0, 1, 0}, w.gap - c.x[i].y, w.friction);
  }
}

enum class Method { explicit_euler, semi_implicit_euler };

inline void step(Cloth& c, const World& w, double dt, Method method = Method::semi_implicit_euler) {
  const std::vector<Vec3> f = forces(c, w);
  for (std::size_t i = 0; i < c.x.size(); ++i) {
    if (c.fixed[i]) continue;
    const Vec3 before = c.v[i];
    c.v[i] += (dt / c.mass) * f[i];
    c.x[i] += dt * (method == Method::explicit_euler ? before : c.v[i]);
  }
  collide(c, w);
}

inline double energy(const Cloth& c, const World& w) {  // motion, springs and height, in joules
  double e = 0;
  for (std::size_t i = 0; i < c.x.size(); ++i) e += c.mass * (dot(c.v[i], c.v[i]) / 2 - dot(w.gravity, c.x[i]));
  for (const Spring& s : c.springs) {
    const double stretch = length(c.x[s.b] - c.x[s.a]) - s.rest;
    e += s.stiffness * stretch * stretch / 2;
  }
  return e;
}

// The largest vibration frequency of the cloth in its present shape, in radians per second (power iteration).
inline double fastest_vibration(const Cloth& c) {
  std::vector<Vec3> u(c.x.size());
  for (std::size_t i = 0; i < u.size(); ++i) u[i] = {std::sin(1.0 + 7.0 * double(i)), 0, std::cos(3.0 * double(i))};
  double value = 0;
  for (int round = 0; round < 3000; ++round) {
    std::vector<Vec3> next(u.size());
    for (const Spring& s : c.springs) {
      const Vec3 d = c.x[s.b] - c.x[s.a], along = (1 / length(d)) * d;
      const Vec3 pull = s.stiffness * dot(u[s.b] - u[s.a], along) * along;
      next[s.a] -= pull;
      next[s.b] += pull;
    }
    double size = 0;
    for (const Vec3& p : next) size += dot(p, p);
    size = std::sqrt(size);
    for (std::size_t i = 0; i < u.size(); ++i) u[i] = (1 / size) * next[i];
    value = size;
  }
  return std::sqrt(value / c.mass);
}
