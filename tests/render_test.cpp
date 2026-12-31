#include <cstdio>

#include "check.hpp"
#include "cloth/render.hpp"

bool near(double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; }

std::string error_of(std::string_view text) {
  try {
    read_obj(text);
  } catch (const std::exception& e) {
    return e.what();
  }
  return "";
}

void reading() {
  const Mesh m = read_obj("# a square\r\no square\nv 0 0 0\r\nv 1 0 0\nv  1\t1 0 \nv 0 1e0 0\nvn 0 0 1\n\nf 1//1 2//1 3//1 4//1\nf -4 -3 -2");
  CHECK(m.points.size() == 4 && m.triangles.size() == 3);
  CHECK((m.triangles[0] == std::array<std::size_t, 3>{0, 1, 2}));
  CHECK((m.triangles[1] == std::array<std::size_t, 3>{0, 2, 3}));
  CHECK((m.triangles[2] == std::array<std::size_t, 3>{0, 1, 2}));
  CHECK(m.points[3].y == 1);
  CHECK(read_obj("").points.empty());
  CHECK(error_of("v 0 0 0\nf 1 2 3") == "line 2: no such point: 2");
  CHECK(error_of("v 0 0,5 0") == "line 1: not a number: '0,5'");
  CHECK(error_of("v 0 0") == "line 1: not a number: ''");
  CHECK(error_of("v 0 0 0\nf 0 1 1") == "line 2: no such point: 0");
  CHECK(error_of("v 0 0 0\nf 1 1 -2") == "line 2: no such point: -2");
}

void round_trip() {
  const Mesh m = to_mesh(make_cloth(7, {}, {0.1, 0.7, 0.3}));
  const Mesh again = read_obj(write_obj(m));
  CHECK(again.triangles == m.triangles);
  for (std::size_t i = 0; i < m.points.size(); ++i) CHECK(length(again.points[i] - m.points[i]) == 0);  // to_chars loses nothing
}

void directions() {
  for (const Vec3& n : normals(to_mesh(make_cloth(5, {}, {})))) CHECK(near(n.y, 1, 1e-12));  // flat: all point up
  const Ball ball{{0.2, 0.4, -0.1}, 0.3};
  const Mesh m = ball_mesh(ball);
  const std::vector<Vec3> n = normals(m);
  for (std::size_t i = 0; i < n.size(); ++i)
    if (length(n[i]) > 0) CHECK(dot(n[i], unit(m.points[i] - ball.center)) > 0.99);  // out of the ball
}

void projecting() {
  const Camera c({0, 0, 5}, {0, 0, 0}, 100, 200, 100);
  const Spot middle = project(c, {0, 0, 0}), right = project(c, {1, 0, 0}), nearer = project(c, {1, 1, 3});
  CHECK(near(middle.x, 100, 1e-12) && near(middle.y, 50, 1e-12) && near(middle.closeness, 0.2, 1e-12));
  CHECK(near(right.x, 120, 1e-12) && near(nearer.x, 150, 1e-12) && near(nearer.y, 0, 1e-12));
}

// Two triangles that share an edge fill a square: each pixel once, none twice (no pixel middle lies on the edge).
void filling() {
  const Spot a{2, 2, 1}, b{12, 2, 1}, c{12, 9.3, 1}, d{2, 9.3, 1};
  std::vector<int> hits(20 * 20);
  const auto count = [&](int x, int y, double wa, double wb, double wc) {
    ++hits[static_cast<std::size_t>(y * 20 + x)];
    CHECK(near(wa + wb + wc, 1, 1e-12));
  };
  fill(a, b, c, 20, 20, count);
  fill(a, c, d, 20, 20, count);
  for (int y = 0; y < 20; ++y)
    for (int x = 0; x < 20; ++x) CHECK(hits[static_cast<std::size_t>(y * 20 + x)] == (x >= 2 && x < 12 && y >= 2 && y < 9));
}

// The nearer one wins, in whatever order they are drawn.
void depth() {
  const auto square = [](double z, double size, Vec3 color) { return make_object({{{-size, -size, z}, {size, -size, z}, {size, size, z}, {-size, size, z}}, {{0, 1, 2}, {0, 2, 3}}}, color); };
  const Object front = square(1, 0.3, {1, 0, 0}), back = square(-1, 1, {0, 0, 1});
  const Camera camera({0, 0, 5}, {0, 0, 0}, 150, 101, 101);
  const auto plain = [](const Object& o, std::size_t t, const Vec3&, const Vec3&) { return o.color[t]; };
  Picture p(101, 101), q(101, 101);
  draw(p, camera, front, plain), draw(p, camera, back, plain);
  draw(q, camera, back, plain), draw(q, camera, front, plain);
  CHECK(p.color[p.at(50, 50)].x == 1 && p.color[p.at(35, 50)].z == 1 && p.color[p.at(35, 50)].x == 0);
  for (std::size_t i = 0; i < p.color.size(); ++i) CHECK(length(p.color[i] - q.color[i]) == 0);
}

// Places inside a tilted triangle come back right, also with perspective.
void places() {
  Object o = make_object({{{-1, 0, 1}, {1, 0, 1}, {0, 0.5, -6}}, {{0, 1, 2}}}, {});
  const Camera camera({0, 1, 4}, {0, 0, 0}, 200, 160, 120);
  Picture p(160, 120);
  int pixels = 0;
  draw(p, camera, o, [&](const Object&, std::size_t, const Vec3& place, const Vec3&) {
    const Spot s = project(camera, place);
    CHECK(near(s.x - std::floor(s.x), 0.5, 1e-6) && near(s.y - std::floor(s.y), 0.5, 1e-6));  // the middle of a pixel
    ++pixels;
    return Vec3{};
  });
  CHECK(pixels > 100);
}

void shadow() {
  const Mesh floor{{{-1, 0, -1}, {1, 0, -1}, {1, 0, 1}, {-1, 0, 1}}, {{0, 3, 1}, {1, 3, 2}}};
  const std::vector<Object> scene{make_object(floor, {1, 1, 1}), make_object(ball_mesh({{0, 0.5, 0}, 0.2}), {1, 0, 0})};
  const Light light({0, 4, 0.001}, {0, 0, 0}, scene);
  const Vec3 up{0, 1, 0};
  CHECK(!light.reaches({0, 0, 0}, up) && !light.reaches({0.15, 0, 0.1}, up));
  CHECK(light.reaches({0.4, 0, 0}, up) && light.reaches({0, 0.7, 0}, up));
}

int main() {
  reading();
  round_trip();
  directions();
  projecting();
  filling();
  depth();
  places();
  shadow();
  std::puts("render: OK");
}
