#pragma once
// A surface made of triangles, and the OBJ file format.
// Post: https://sungjaejung1031.github.io/blog/scientific-computing/mesh-to-pixels
#include <array>
#include <charconv>
#include <cstddef>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "cloth/cloth.hpp"
#include "cloth/vec3.hpp"

struct Mesh {
  std::vector<Vec3> points;
  std::vector<std::array<std::size_t, 3>> triangles;  // three places in `points`
};

// Cuts the next word off the front of the line. Empty at the end.
inline std::string_view next_word(std::string_view& line) {
  constexpr std::string_view blank = " \t\r";
  line.remove_prefix(std::min(line.find_first_not_of(blank), line.size()));
  const std::string_view word = line.substr(0, line.find_first_of(blank));
  line.remove_prefix(word.size());
  return word;
}

template <class Number>
Number to_number(std::string_view word) {
  Number value{};
  const auto [end, error] = std::from_chars(word.data(), word.data() + word.size(), value);
  if (error != std::errc{} || end != word.data() + word.size()) throw std::runtime_error("not a number: '" + std::string(word) + "'");
  return value;
}

// One corner of a face: "7", "7/3", "7//2" or "7/3/2". Only the first number, the point, is used here.
inline std::size_t corner(std::string_view word, std::size_t points) {
  const long i = to_number<long>(word.substr(0, word.find('/')));
  const long n = static_cast<long>(points);
  if (i == 0 || i > n || i < -n) throw std::runtime_error("no such point: " + std::to_string(i));
  return static_cast<std::size_t>(i > 0 ? i - 1 : n + i);
}

inline Mesh read_obj(std::string_view text) {
  Mesh mesh;
  for (std::size_t number = 1; !text.empty(); ++number) {
    std::string_view line = text.substr(0, text.find('\n'));
    text.remove_prefix(std::min(line.size() + 1, text.size()));
    try {
      const std::string_view kind = next_word(line);
      if (kind == "v") {
        const double x = to_number<double>(next_word(line));
        const double y = to_number<double>(next_word(line));
        const double z = to_number<double>(next_word(line));
        mesh.points.push_back({x, y, z});
      } else if (kind == "f") {
        const std::size_t first = corner(next_word(line), mesh.points.size());
        std::size_t before = corner(next_word(line), mesh.points.size());
        std::size_t now = corner(next_word(line), mesh.points.size());
        mesh.triangles.push_back({first, before, now});
        for (std::string_view w = next_word(line); !w.empty(); w = next_word(line)) {
          before = now;
          now = corner(w, mesh.points.size());
          mesh.triangles.push_back({first, before, now});
        }
      }  // everything else is skipped: comments, names, materials, ...
    } catch (const std::runtime_error& e) {
      throw std::runtime_error("line " + std::to_string(number) + ": " + e.what());
    }
  }
  return mesh;
}

inline Mesh load_obj(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("can't open " + path);
  const std::string text{std::istreambuf_iterator<char>(file), {}};
  return read_obj(text);
}

inline std::string write_obj(const Mesh& mesh) {
  std::string text = "# " + std::to_string(mesh.points.size()) + " points, " + std::to_string(mesh.triangles.size()) + " triangles\n";
  char buffer[32];
  const auto add = [&](auto value) {
    text += ' ';
    text.append(buffer, std::to_chars(buffer, buffer + sizeof buffer, value).ptr);
  };
  for (const Vec3& p : mesh.points) {
    text += 'v';
    add(p.x), add(p.y), add(p.z);
    text += '\n';
  }
  for (const auto& t : mesh.triangles) {
    text += 'f';
    for (const std::size_t i : t) add(i + 1);
    text += '\n';
  }
  return text;
}

// The direction straight out of the surface at each point: the mean over the triangles around it.
inline std::vector<Vec3> normals(const Mesh& mesh) {
  std::vector<Vec3> n(mesh.points.size());
  for (const auto& [a, b, c] : mesh.triangles) {
    const Vec3 across = cross(mesh.points[b] - mesh.points[a], mesh.points[c] - mesh.points[a]);
    n[a] += across;
    n[b] += across;
    n[c] += across;
  }
  for (Vec3& v : n)
    if (const double size = length(v); size > 0) v = (1 / size) * v;
  return n;
}

inline Mesh to_mesh(const Cloth& c) {  // two triangles for each square of the net
  Mesh mesh{c.x, {}};
  for (std::size_t r = 0; r + 1 < c.n; ++r)
    for (std::size_t k = 0; k + 1 < c.n; ++k) {
      mesh.triangles.push_back({c.at(r, k), c.at(r + 1, k), c.at(r, k + 1)});
      mesh.triangles.push_back({c.at(r, k + 1), c.at(r + 1, k), c.at(r + 1, k + 1)});
    }
  return mesh;
}

inline Mesh ball_mesh(const Ball& ball, std::size_t rings = 24) {  // like the lines on a globe
  Mesh mesh;
  const double pi = 3.14159265358979323846;
  const std::size_t around = 2 * rings;
  for (std::size_t r = 0; r <= rings; ++r)
    for (std::size_t k = 0; k < around; ++k) {
      const double a = pi * double(r) / double(rings), b = 2 * pi * double(k) / double(around);
      mesh.points.push_back(ball.center + ball.radius * Vec3{std::sin(a) * std::cos(b), std::cos(a), std::sin(a) * std::sin(b)});
    }
  for (std::size_t r = 0; r < rings; ++r)
    for (std::size_t k = 0; k < around; ++k) {
      const std::size_t a = r * around + k, b = r * around + (k + 1) % around;
      if (r > 0) mesh.triangles.push_back({a, b, a + around});
      if (r + 1 < rings) mesh.triangles.push_back({b, b + around, a + around});
    }
  return mesh;
}
