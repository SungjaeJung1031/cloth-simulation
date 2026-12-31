#pragma once
// A small renderer: triangles in, pixels out. No graphics card and no library.
// Post: https://sungjaejung1031.github.io/blog/scientific-computing/mesh-to-pixels
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "cloth/mesh.hpp"

inline Vec3 unit(const Vec3& v) { return (1 / length(v)) * v; }

struct Camera {
  Vec3 eye, right, up, forward;
  double zoom;  // pixels per meter, at a distance of one meter
  int width, height;

  Camera(Vec3 from, Vec3 to, double zoom_, int w, int h) : eye(from), zoom(zoom_), width(w), height(h) {
    forward = unit(to - from);
    right = unit(cross(forward, {0, 1, 0}));
    up = cross(right, forward);
  }
};

struct Spot {  // where a point lands in the picture
  double x, y;     // in pixels, from the upper left corner
  double closeness;  // 1 / distance
};

inline Spot project(const Camera& c, const Vec3& p) {
  const Vec3 d = p - c.eye;
  const double closeness = 1 / dot(d, c.forward);
  return {c.width / 2.0 + c.zoom * dot(d, c.right) * closeness, c.height / 2.0 - c.zoom * dot(d, c.up) * closeness, closeness};
}

// Twice the area of the triangle a, b, p. Positive or negative: on which side of the line from a to b is p?
inline double side(const Spot& a, const Spot& b, double x, double y) { return (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x); }

// Calls pixel(x, y, wa, wb, wc) for each pixel whose middle is in the triangle. The weights add up to 1.
template <class Pixel>
void fill(const Spot& a, const Spot& b, const Spot& c, int width, int height, const Pixel& pixel) {
  const double area = side(a, b, c.x, c.y);
  if (area == 0) return;
  const int left = static_cast<int>(std::max(0.0, std::floor(std::min({a.x, b.x, c.x}))));
  const int right = static_cast<int>(std::min(width - 1.0, std::max({a.x, b.x, c.x})));
  const int top = static_cast<int>(std::max(0.0, std::floor(std::min({a.y, b.y, c.y}))));
  const int bottom = static_cast<int>(std::min(height - 1.0, std::max({a.y, b.y, c.y})));
  for (int y = top; y <= bottom; ++y)
    for (int x = left; x <= right; ++x) {
      const double wa = side(b, c, x + 0.5, y + 0.5) / area;
      const double wb = side(c, a, x + 0.5, y + 0.5) / area;
      const double wc = side(a, b, x + 0.5, y + 0.5) / area;
      if (wa >= 0 && wb >= 0 && wc >= 0) pixel(x, y, wa, wb, wc);
    }
}

struct Object {
  Mesh mesh;
  std::vector<Vec3> normal;  // of each point
  std::vector<Vec3> color;   // of each triangle; red, green, blue from 0 to 1
};

inline Object make_object(Mesh mesh, const Vec3& color) {
  Object o{std::move(mesh), {}, {}};
  o.normal = normals(o.mesh);
  o.color.assign(o.mesh.triangles.size(), color);
  return o;
}

struct Picture {
  int width, height;
  std::vector<Vec3> color;
  std::vector<double> closeness;  // the depth buffer: of what's in the pixel so far
  Picture(int w, int h, Vec3 background = {0.95, 0.97, 0.99})
      : width(w), height(h), color(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), background), closeness(color.size(), 0) {}
  std::size_t at(int x, int y) const { return static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x); }
};

// shade(object, triangle, place, normal) gives the color of a pixel.
template <class Shade>
void draw(Picture& picture, const Camera& camera, const Object& o, const Shade& shade) {
  std::vector<Spot> spots;
  for (const Vec3& p : o.mesh.points) spots.push_back(project(camera, p));

  for (std::size_t t = 0; t < o.mesh.triangles.size(); ++t) {
    const auto [a, b, c] = o.mesh.triangles[t];
    if (spots[a].closeness <= 0 || spots[b].closeness <= 0 || spots[c].closeness <= 0) continue;  // behind the camera
    fill(spots[a], spots[b], spots[c], picture.width, picture.height, [&](int x, int y, double wa, double wb, double wc) {
      wa *= spots[a].closeness, wb *= spots[b].closeness, wc *= spots[c].closeness;
      const double closeness = wa + wb + wc;
      double& before = picture.closeness[picture.at(x, y)];
      if (closeness <= before) return;  // something nearer is there already
      before = closeness;
      wa /= closeness, wb /= closeness, wc /= closeness;
      const Vec3 place = wa * o.mesh.points[a] + wb * o.mesh.points[b] + wc * o.mesh.points[c];
      const Vec3 normal = wa * o.normal[a] + wb * o.normal[b] + wc * o.normal[c];
      picture.color[picture.at(x, y)] = shade(o, t, place, normal);
    });
  }
}

struct Light {
  Camera view;     // what the light sees
  Picture nearest;  // and how close it is
  Light(Vec3 from, Vec3 to, const std::vector<Object>& scene, int pixels = 1024, double zoom = 2.2) : view(from, to, zoom * pixels, pixels, pixels), nearest(pixels, pixels) {
    for (const Object& o : scene) draw(nearest, view, o, [](const Object&, std::size_t, const Vec3&, const Vec3&) { return Vec3{}; });
  }
  bool reaches(const Vec3& place, Vec3 normal) const {
    if (dot(normal, view.eye - place) < 0) normal = -1 * normal;
    const Spot s = project(view, place + 0.01 * unit(normal));  // a little above the surface, or it shades itself
    if (s.x < 0 || s.y < 0 || s.x >= view.width || s.y >= view.height) return true;
    const double first = nearest.closeness[nearest.at(static_cast<int>(s.x), static_cast<int>(s.y))];
    return 1 / s.closeness < 1 / first + 0.005;  // 5 mm of tolerance
  }
};

inline Vec3 shine(const Vec3& color, Vec3 normal, const Vec3& to_eye, const Vec3& to_light, bool lit) {
  if (dot(normal, to_eye) < 0) normal = -1 * normal;  // a cloth has two sides
  const double direct = lit ? std::max(0.0, dot(unit(normal), unit(to_light))) : 0;
  return (0.4 + 0.6 * direct) * color;
}

inline Picture render(const Camera& camera, const std::vector<Object>& scene, const Vec3& lamp, const Vec3& target) {
  const Light light(lamp, target, scene);
  Picture picture(camera.width, camera.height);
  for (const Object& o : scene)
    draw(picture, camera, o, [&](const Object& object, std::size_t t, const Vec3& place, const Vec3& normal) {
      return shine(object.color[t], normal, camera.eye - place, lamp - place, light.reaches(place, normal));
    });
  return picture;
}

inline std::string to_ppm(const Picture& p) {  // the simplest image format
  std::string text = "P6\n" + std::to_string(p.width) + " " + std::to_string(p.height) + "\n255\n";
  const auto byte = [](double v) { return static_cast<char>(static_cast<unsigned char>(255 * std::clamp(v, 0.0, 1.0) + 0.5)); };
  for (const Vec3& c : p.color) text += {byte(c.x), byte(c.y), byte(c.z)};
  return text;
}
