// How large may the time step be, how far does the cloth stretch, and what does it cost?
#include <chrono>
#include <cstdio>

#include "cloth/cloth.hpp"

// A cloth hanging from two corners, for a second. False if it explodes.
bool survives(std::size_t n, const Material& m, double damping, double dt, Method method, double seconds = 1.0) {
  Cloth c = make_cloth(n, m, {0, 1, 0});
  c.fixed[c.at(0, 0)] = c.fixed[c.at(0, n - 1)] = true;
  World w;
  w.damping = damping;
  const int steps = static_cast<int>(seconds / dt);
  for (int i = 0; i < steps; ++i) {
    step(c, w, dt, method);
    if (i % 20 == 0)
      for (const Vec3& v : c.v)
        if (!(length(v) < 100)) return false;
  }
  return true;
}

double largest_step(std::size_t n, const Material& m, double damping, Method method) {
  double good = 1e-6, bad = 0.02;
  while (bad / good > 1.02) {
    const double middle = std::sqrt(good * bad);
    (survives(n, m, damping, middle, method) ? good : bad) = middle;
  }
  return good;
}

int main() {
  std::puts("one spring (1 kg, 100 N/m, 10 steps per radian): energy after some swings, start = 1");
  for (const Method method : {Method::explicit_euler, Method::semi_implicit_euler}) {
    double x = 1, v = 0;
    const double dt = 0.01, per_swing = 2 * 3.14159265358979 / 10 / dt;
    std::printf("%s", method == Method::explicit_euler ? "explicit     " : "semi-implicit");
    double low = 1e300, high = 0;
    for (int i = 1; i <= int(20 * per_swing + 0.5); ++i) {
      const double before = v;
      v += dt * -100 * x;
      x += dt * (method == Method::explicit_euler ? before : v);
      const double e = x * x + v * v / 100;
      low = std::min(low, e), high = std::max(high, e);
      for (const int swing : {1, 5, 10, 20})
        if (i == int(swing * per_swing + 0.5)) std::printf("  %2d: %.4g", swing, e);
    }
    std::printf("  range %.3f .. %.4g\n", low, high);
  }

  std::puts("\nlargest stable step, ms (31 x 31 points, no damping): measured, 2 / fastest vibration");
  for (const double k : {12.5, 50.0, 200.0, 800.0}) {
    Material m;
    m.stretch = m.shear = k, m.bend = k / 10;
    const Cloth c = make_cloth(31, m, {});
    std::printf("  %5.1f N/m  semi-implicit %.3f  theory %.3f  explicit %.4f\n", k, 1e3 * largest_step(31, m, 0, Method::semi_implicit_euler), 2e3 / fastest_vibration(c),
                1e3 * largest_step(31, m, 0, Method::explicit_euler));
  }
  std::puts("with damping 0.002 and 50 N/m");
  std::printf("  semi-implicit %.3f  explicit %.4f\n", 1e3 * largest_step(31, {}, 0.002, Method::semi_implicit_euler), 1e3 * largest_step(31, {}, 0.002, Method::explicit_euler));
  std::puts("finer cloth, 50 N/m");
  for (const std::size_t n : {16u, 31u, 61u}) std::printf("  %2zu x %2zu  %.3f ms\n", n, n, 1e3 * largest_step(n, {}, 0, Method::semi_implicit_euler));

  std::puts("\nhanging still from the whole upper edge: length of 1 m cloth");
  for (const double k : {12.5, 50.0, 200.0, 800.0}) {
    Material m;
    m.stretch = m.shear = k, m.bend = k / 10;
    Cloth c = make_cloth(31, m, {0, 2, 0});
    for (std::size_t i = 0; i < c.x.size(); ++i) c.x[i] = {c.x[i].x, 2 - (c.x[i].z + 0.5), 0};  // upright
    for (std::size_t i = 0; i < 31; ++i) c.fixed[i] = true;
    World w;
    w.damping = 0.02;  // calms down sooner
    const double dt = 0.3 * 2 / fastest_vibration(c);
    for (int i = 0; i < int(10 / dt); ++i) step(c, w, dt);
    double top = 0;
    for (const Spring& s : c.springs)
      if (s.a == 15 && s.b == 46) top = length(c.x[46] - c.x[15]) / s.rest - 1;
    std::printf("  %5.1f N/m  %.3f m, uppermost springs +%.1f%%, moving at %.1e m/s\n", k, c.x[15].y - c.x[c.at(30, 15)].y, 100 * top, length(c.v[c.at(30, 15)]));
  }

  std::puts("\ntime for one step");
  for (const std::size_t n : {31u, 61u, 121u}) {
    Cloth c = make_cloth(n, {}, {0, 0.9, 0});
    World w;
    w.ball = {{0, 0.3, 0}, 0.3}, w.floor = true, w.air = 1;
    const int steps = 2000;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < steps; ++i) step(c, w, 1e-4);
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / steps;
    std::printf("  %3zu x %3zu  %zu springs  %.1f us\n", n, n, c.springs.size(), us);
  }
}
