#include <cstdio>

#include "check.hpp"
#include "cloth/cloth.hpp"

bool near(double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; }

void structure() {
  const Cloth c = make_cloth(5, {}, {0, 1, 0});
  CHECK(c.x.size() == 25);
  CHECK(c.springs.size() == 2 * 5 * 4 + 2 * 4 * 4 + 2 * 5 * 3);
  CHECK(near(c.mass * 25, 0.2, 1e-12));
  for (const Vec3& f : forces(c, {})) CHECK(near(f.y, -9.81 * c.mass, 1e-15) && near(f.x, 0, 1e-12));  // flat: only gravity
}

void free_fall() {
  Cloth c = make_cloth(6, {}, {0, 10, 0});
  for (int i = 0; i < 1000; ++i) step(c, {}, 0.0005);
  for (const Vec3& p : c.x) CHECK(near(p.y, 10 - 9.81 * 0.5 * 0.5 / 2, 0.002));
}

// Springs only push points against each other: the total momentum stays.
void momentum() {
  Cloth c = make_cloth(8, {}, {});
  c.v[10] = {0.3, 1, -0.5};
  World w;
  w.gravity = {};
  for (int i = 0; i < 500; ++i) step(c, w, 0.0005);
  Vec3 sum;
  for (const Vec3& v : c.v) sum += v;
  CHECK(near(sum.x, 0.3, 1e-9) && near(sum.y, 1, 1e-9) && near(sum.z, -0.5, 1e-9));
}

// Semi-implicit Euler and the Verlet method x(t+dt) = 2 x(t) - x(t-dt) + a dt^2 give the same places.
void same_as_verlet() {
  Cloth c = make_cloth(6, {}, {});
  c.fixed[0] = true;
  World w;
  w.damping = 0;
  const double dt = 0.0005;
  std::vector<Vec3> before = c.x;
  Cloth verlet = c;
  for (int i = 0; i < 1000; ++i) {
    const std::vector<Vec3> f = forces(verlet, w);
    for (std::size_t k = 0; k < f.size(); ++k) {
      if (verlet.fixed[k]) continue;
      const Vec3 now = verlet.x[k];
      verlet.x[k] = 2 * now - before[k] + (dt * dt / c.mass) * f[k];
      before[k] = now;
    }
    step(c, w, dt);
  }
  for (std::size_t k = 0; k < c.x.size(); ++k) CHECK(length(c.x[k] - verlet.x[k]) < 1e-7);
}

void on_the_ball() {
  Cloth c = make_cloth(21, {}, {0, 0.75, 0});
  World w;
  w.ball = {{0, 0.3, 0}, 0.3}, w.floor = true, w.air = 1;
  const double start = energy(c, w);
  for (int i = 0; i < 6000; ++i) step(c, w, 0.0005);
  CHECK(energy(c, w) < start);
  for (const Vec3& p : c.x) CHECK(length(p - w.ball.center) > 0.3 && p.y > 0);
  CHECK(near(c.x[c.at(10, 10)].y, 0.605, 0.01));  // the middle lies on top
}

void explosion() {
  for (const Method method : {Method::explicit_euler, Method::semi_implicit_euler}) {
    Cloth c = make_cloth(21, {}, {});
    c.fixed[0] = true;
    double fastest = 0;
    for (int i = 0; i < 300 && fastest < 1e3; ++i) {
      step(c, {}, 0.0005, method);
      for (const Vec3& v : c.v) fastest = std::max(fastest, length(v));
    }
    CHECK((fastest > 100) == (method == Method::explicit_euler));
  }
}

int main() {
  structure();
  free_fall();
  momentum();
  same_as_verlet();
  on_the_ball();
  explosion();
  std::puts("cloth: OK");
}
