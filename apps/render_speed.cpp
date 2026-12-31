// How long do reading and drawing take?
#include <chrono>
#include <cstdio>
#include <sstream>

#include "cloth/render.hpp"

template <class Work>
double best_ms(int rounds, const Work& work) {
  double best = 1e300;
  for (int i = 0; i < rounds; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    work();
    best = std::min(best, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
  }
  return best;
}

Mesh read_with_streams(const std::string& text) {  // the way most of us write it first; only for triangles without slashes
  Mesh mesh;
  std::istringstream file(text);
  std::string line, kind;
  while (std::getline(file, line)) {
    std::istringstream words(line);
    words >> kind;
    if (kind == "v") {
      Vec3 p;
      words >> p.x >> p.y >> p.z;
      mesh.points.push_back(p);
    } else if (kind == "f") {
      std::size_t a, b, c;
      words >> a >> b >> c;
      mesh.triangles.push_back({a - 1, b - 1, c - 1});
    }
  }
  return mesh;
}

Mesh hill(std::size_t n) {
  Cloth c = make_cloth(n, {}, {});
  for (Vec3& p : c.x) p.y = 0.12 * std::sin(9 * p.x) * std::cos(7 * p.z);
  return to_mesh(c);
}

int main() {
  const Mesh big = hill(501);
  const std::string text = write_obj(big);
  std::size_t same = 0;
  const double streams = best_ms(5, [&] { same += read_with_streams(text).triangles == big.triangles; });
  const double chars = best_ms(5, [&] { same += read_obj(text).triangles == big.triangles; });
  std::printf("OBJ, %zu points, %zu triangles, %.1f MB: streams %.0f ms, from_chars %.0f ms (%zu of 10 correct)\n", big.points.size(), big.triangles.size(), double(text.size()) / 1e6, streams, chars, same);

  std::puts("drawing, ms");
  for (const std::size_t n : {31u, 121u, 501u}) {
    const Object o = make_object(hill(n), {0.2, 0.5, 0.8});
    std::printf("  %6zu triangles", o.mesh.triangles.size());
    for (const int w : {320, 640, 1280}) {
      const Camera camera({0.9, 1.2, 1.6}, {0, 0, 0}, 1.5 * w, w, w * 5 / 8);
      std::size_t covered = 0;
      const double ms = best_ms(9, [&] {
        Picture p(camera.width, camera.height);
        draw(p, camera, o, [&](const Object& object, std::size_t t, const Vec3& place, const Vec3& normal) { return shine(object.color[t], normal, camera.eye - place, Vec3{-1, 3, 1} - place, true); });
        covered = static_cast<std::size_t>(std::count_if(p.closeness.begin(), p.closeness.end(), [](double c) { return c > 0; }));
      });
      std::printf("   %4d x %3d: %6.1f (%zu pixels)", w, w * 5 / 8, ms, covered);
    }
    std::puts("");
  }
}
