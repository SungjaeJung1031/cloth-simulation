// Drops the cloth on the ball, saves it as an OBJ file, loads the file again and draws it.
//   build/render cloth.obj cloth.ppm        simulate, save, load, draw
//   build/render --load any.obj any.ppm     draw another mesh
#include <cstdio>
#include <exception>
#include <fstream>

#include "cloth/render.hpp"

void save(const std::string& path, const std::string& text) {
  std::ofstream(path, std::ios::binary) << text;
  std::printf("%s: %zu bytes\n", path.c_str(), text.size());
}

int main(int argc, char** argv) try {
  if (argc == 4 && std::string(argv[1]) == "--load") {
    const Mesh mesh = load_obj(argv[2]);
    if (mesh.points.empty()) throw std::runtime_error("no points in the file");
    Vec3 low = mesh.points[0], high = low;
    for (const Vec3& p : mesh.points) {
      low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
      high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
    }
    const Vec3 middle = 0.5 * (low + high);
    const double size = std::max(1e-9, length(high - low));
    const Object o = make_object(mesh, {0.23, 0.5, 0.84});
    const Vec3 eye = middle + size * Vec3{0.9, 0.7, 1.6}, lamp = middle + size * Vec3{-1, 2.4, 1.2};
    Picture picture(960, 640);
    draw(picture, Camera(eye, middle, 1100, 960, 640), o,
         [&](const Object& object, std::size_t t, const Vec3& place, const Vec3& normal) { return shine(object.color[t], normal, eye - place, lamp - place, true); });
    std::printf("%zu points, %zu triangles\n", mesh.points.size(), mesh.triangles.size());
    save(argv[3], to_ppm(picture));
    return 0;
  }
  if (argc != 3) {
    std::puts("usage: render cloth.obj cloth.ppm | render --load any.obj any.ppm");
    return 1;
  }

  Cloth cloth = make_cloth(31, {}, {0.04, 0.95, 0.02});
  for (Vec3& p : cloth.x) p = {std::cos(0.35) * p.x - std::sin(0.35) * p.z, p.y, std::sin(0.35) * p.x + std::cos(0.35) * p.z};
  World world;
  world.ball = {{0, 0.3, 0}, 0.3}, world.floor = true, world.air = 1;
  for (int i = 0; i < 2200; ++i) step(cloth, world, 0.001);

  save(argv[1], write_obj(to_mesh(cloth)));
  Object fabric = make_object(load_obj(argv[1]), {});
  for (std::size_t t = 0; t < fabric.color.size(); ++t) {
    const std::size_t square = t / 2, row = square / 30, column = square % 30;
    fabric.color[t] = (row / 5 + column / 5) % 2 ? Vec3{0.23, 0.5, 0.84} : Vec3{0.9, 0.94, 0.98};
  }
  const Mesh floor{{{-1.2, 0, -1.2}, {1.2, 0, -1.2}, {1.2, 0, 1.2}, {-1.2, 0, 1.2}}, {{0, 3, 1}, {1, 3, 2}}};
  const std::vector<Object> scene{make_object(floor, {0.93, 0.94, 0.96}), make_object(ball_mesh(world.ball), {0.9, 0.5, 0.3}), fabric};
  const Vec3 target{0, 0.32, 0};
  const Camera camera({1.65, 1.5, 2.65}, target, 2300, 1280, 760);
  save(argv[2], to_ppm(render(camera, scene, {-1.6, 3.6, 1.6}, target)));
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s\n", e.what());
  return 1;
}
