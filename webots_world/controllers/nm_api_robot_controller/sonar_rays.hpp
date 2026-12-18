// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Multi-ray sonar geometry from a Lidar range image, opt-in. Webots-free.
//
// A Webots DistanceSensor of type "sonar" returns one value: the first echo
// inside its cone, which is what the HC-SR04 and the NAO's sonar boards report.
// A bat-like echolocation pathway (aarnn-pathways sonar) needs the echo train
// instead - every surface in the beam with its delay, angle and orientation -
// so a body that opts in carries a small Lidar (for example 16 x 6 rays over
// the transducer's cone) at the emitter, read once per ping.
// hits_from_range_image() turns its range image into ray hits: direction
// (sensor frame, +x forward, +y left, +z up), range, surface normal (from the
// neighbouring rays' points, facing the sensor) and reflectivity. The echo
// model itself (beam patterns, spherical spreading, 40 kHz air absorption,
// specular/diffuse reflection) runs network-side in aarnn-embodiment
// sonar_echo::echoes(), as does the cochlea-to-FM-FM delay tuning.
//
// Range-image layout (Webots Lidar): layer 0 is the top layer; within a layer,
// column 0 is the leftmost ray; azimuth spans fieldOfView and elevation
// verticalFieldOfView, both centred on +x. Pixels at or beyond max_range (no
// return) produce no hit.

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace nm_webots::sonar {

using Vec3 = std::array<double, 3>;

struct RayHit {
  Vec3 dir{};
  double range_m = 0.0;
  Vec3 normal{};
  double reflectivity = 0.9;
};

inline Vec3 lidar_direction(std::size_t col, std::size_t layer, std::size_t h_res,
                            std::size_t layers, double fov_rad, double vfov_rad) {
  const double az =
      h_res > 1 ? fov_rad * (0.5 - (static_cast<double>(col) + 0.5) / static_cast<double>(h_res))
                : 0.0;
  const double el =
      layers > 1 ? vfov_rad * (0.5 - static_cast<double>(layer) / static_cast<double>(layers - 1))
                 : 0.0;
  return {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
}

inline std::vector<Vec3> lidar_directions(std::size_t h_res, std::size_t layers, double fov_rad,
                                          double vfov_rad) {
  std::vector<Vec3> out;
  out.reserve(h_res * layers);
  for (std::size_t l = 0; l < layers; ++l)
    for (std::size_t c = 0; c < h_res; ++c)
      out.push_back(lidar_direction(c, l, h_res, layers, fov_rad, vfov_rad));
  return out;
}

inline Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// Ray hits of one range image (h_res x layers, row-major by layer). `dirs` from
// lidar_directions(). Normals come from the hit's neighbours (right/left and
// below/above); where a neighbour has no return, the normal faces the ray
// (-dir).
inline std::vector<RayHit> hits_from_range_image(const float* ranges, std::size_t h_res,
                                                 std::size_t layers, const std::vector<Vec3>& dirs,
                                                 double max_range_m, double reflectivity = 0.9) {
  std::vector<RayHit> out;
  if (!ranges || dirs.size() != h_res * layers)
    return out;
  auto valid = [&](std::size_t i) {
    const double r = ranges[i];
    return std::isfinite(r) && r > 0.0 && r < max_range_m;
  };
  auto point = [&](std::size_t i) {
    const double r = ranges[i];
    return Vec3{dirs[i][0] * r, dirs[i][1] * r, dirs[i][2] * r};
  };
  for (std::size_t l = 0; l < layers; ++l) {
    for (std::size_t c = 0; c < h_res; ++c) {
      const std::size_t i = l * h_res + c;
      if (!valid(i))
        continue;
      RayHit h;
      h.dir = dirs[i];
      h.range_m = ranges[i];
      h.reflectivity = reflectivity;
      h.normal = {-dirs[i][0], -dirs[i][1], -dirs[i][2]};
      // neighbours: right (else left) and below (else above), with a return
      std::size_t ch = i, cv = i;
      if (c + 1 < h_res && valid(i + 1))
        ch = i + 1;
      else if (c > 0 && valid(i - 1))
        ch = i - 1;
      if (l + 1 < layers && valid(i + h_res))
        cv = i + h_res;
      else if (l > 0 && valid(i - h_res))
        cv = i - h_res;
      if (ch != i && cv != i) {
        const Vec3 p = point(i);
        Vec3 n = cross(sub(point(ch), p), sub(point(cv), p));
        const double len = std::sqrt(dot(n, n));
        // reject neighbours on another surface (depth jump > 5 cm or 20 %)
        const double jump =
            std::max(std::fabs(ranges[ch] - ranges[i]), std::fabs(ranges[cv] - ranges[i]));
        if (len > 1e-12 && jump < std::max(0.05, 0.2 * ranges[i])) {
          n = {n[0] / len, n[1] / len, n[2] / len};
          if (dot(n, h.dir) > 0.0)
            n = {-n[0], -n[1], -n[2]};
          h.normal = n;
        }
      }
      out.push_back(h);
    }
  }
  return out;
}

}  // namespace nm_webots::sonar
