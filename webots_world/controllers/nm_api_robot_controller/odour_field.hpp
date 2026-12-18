// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Odour field in the air for any robot body (NAO+ nose, hexapod antennae),
// opt-in. Webots-free.
//
// Sources are the scene's Solids and Robots whose description holds the fly
// bodies' tag
//   nm_odours: <name>=<value> ...
// (fly_senses.hpp parses it), so one world source serves every body. <value> is
// the concentration at `reference_m` from the source (1 mm, the fly
// convention); names are those of kAirOdorants (a superset of the fly table:
// food esters and alcohols, CO2, cVA, mould geosmin, robot ozone and machine
// oil). The fly's own channels keep their 1/r model; this header does not
// change them.
//
// The model is aarnn-embodiment's olfaction::OdourField, term for term, so a
// world sampled here and the offline MuJoCo/probe worlds give the same air:
//   mean   c = q / r * exp(-(U r - U.d) / (2 K))   steady point source in a
//   uniform wind U with
//          eddy diffusivity K (Roberts 1923; Csanady 1973): 1/r in still air, a
//          plume of width sqrt(2 K x / U) downwind, fast decay upwind; r
//          floored at r_min.
//   sample filaments with the mean preserved: within each corr_s slot and 5 cm
//   cell a burst
//          (amplitude mean / gamma) occurs with probability gamma = 1 / (1 + (r
//          / r_int)^2), as turbulent plumes are intermittent away from the
//          source (Murlis et al. 1992). The burst draw is the same SplitMix64
//          hash as the Rust model (bit-identical).
// The controller only samples the air at its odour sensors (a few multiply-adds
// per source); receptor neurons run network-side (aarnn-pathways periphery).

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "fly_senses.hpp"

namespace nm_webots::air {

// Order matches aarnn-embodiment olfaction::ODORANTS.
inline constexpr std::array<const char*, 17> kAirOdorants{
    {"ethyl_acetate", "diacetyl", "methyl_acetate", "propyl_acetate", "co2", "cva", "acetic_acid",
     "ethanol", "isoamyl_acetate", "geosmin", "phenylacetaldehyde", "ethyl_butyrate", "hexanal",
     "2_heptanone", "2_phenylethanol", "ozone", "machine_oil"}};
inline constexpr std::size_t kAirOdorantCount = kAirOdorants.size();

using Mix = std::array<double, kAirOdorantCount>;

inline int air_odorant_index(const std::string& name) {
  for (std::size_t i = 0; i < kAirOdorantCount; ++i)
    if (name == kAirOdorants[i])
      return static_cast<int>(i);
  return -1;
}

struct Source {
  std::array<double, 3> position{};
  // emission q: concentration at 1 m (c = q / r)
  Mix q{};
};

// Emission table of a description's "nm_odours:" entry (value at reference_m
// from the source).
inline Mix parse_air_odours(const std::string& description, double reference_m = 1e-3,
                            std::vector<std::string>* unknown = nullptr) {
  Mix q{};
  for (const auto& [name, v] : nm_webots::fly::parse_tagged(description, "nm_odours", unknown)) {
    const int i = air_odorant_index(name);
    if (i >= 0)
      q[static_cast<std::size_t>(i)] = v * reference_m;
    else if (unknown)
      unknown->push_back(name);
  }
  return q;
}

class SplitMix {
 public:
  explicit SplitMix(std::uint64_t seed) : s_(seed ^ 0x9E3779B97F4A7C15ULL) {}
  std::uint64_t next() {
    s_ += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = s_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }
  double uniform() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }

 private:
  std::uint64_t s_;
};

inline std::uint64_t floor_u64(double x) {
  return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(x)));
}

inline double hash3(std::uint64_t a, std::uint64_t b, std::uint64_t c) {
  SplitMix r((a * 0x9E3779B9ULL + b * 0x85EBCA6BULL) ^ c);
  return r.uniform();
}

struct Field {
  std::vector<Source> sources;
  std::array<double, 3> wind{};  // m/s
  double r_min = 0.01;           // m
  double diffusivity = 0.02;     // m^2/s, indoor eddy diffusivity 0.01-0.05
  double r_intermittent = 0.5;   // m
  double corr_s = 0.1;           // s
  std::uint64_t seed = 1;

  // Mean concentration of source `s` at p, per unit emission.
  double kernel(const Source& s, const std::array<double, 3>& p) const {
    const double d[3]{p[0] - s.position[0], p[1] - s.position[1], p[2] - s.position[2]};
    const double r = std::max(std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]), r_min);
    const double ux = wind[0] * d[0] + wind[1] * d[1] + wind[2] * d[2];
    const double u = std::sqrt(wind[0] * wind[0] + wind[1] * wind[1] + wind[2] * wind[2]);
    return std::exp(-(u * r - ux) / (2.0 * std::max(diffusivity, 1e-6))) / r;
  }

  Mix mean_at(const std::array<double, 3>& p) const {
    Mix out{};
    for (const auto& s : sources) {
      const double g = kernel(s, p);
      for (std::size_t o = 0; o < kAirOdorantCount; ++o)
        out[o] += s.q[o] * g;
    }
    return out;
  }

  // Instantaneous concentration at p, world time t (s).
  Mix sample(const std::array<double, 3>& p, double t) const {
    Mix out{};
    const std::uint64_t slot = floor_u64(t / corr_s);
    const std::uint64_t cell = (floor_u64(p[0] / 0.05) * 73856093ULL) ^
                               (floor_u64(p[1] / 0.05) * 19349663ULL) ^
                               (floor_u64(p[2] / 0.05) * 83492791ULL);
    for (std::size_t si = 0; si < sources.size(); ++si) {
      const auto& s = sources[si];
      const double d[3]{p[0] - s.position[0], p[1] - s.position[1], p[2] - s.position[2]};
      const double r = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
      const double gamma = 1.0 / (1.0 + (r / r_intermittent) * (r / r_intermittent));
      if (hash3(seed ^ static_cast<std::uint64_t>(si), slot, cell) >= gamma)
        continue;
      const double g = kernel(s, p) / gamma;
      for (std::size_t o = 0; o < kAirOdorantCount; ++o)
        out[o] += s.q[o] * g;
    }
    return out;
  }
};

// Odour sensor point in world coordinates from a body pose (row-major 3x3
// rotation r, position p) and a mount in the body frame (m).
inline std::array<double, 3> mount_point(const double* r, const double* p,
                                         const std::array<double, 3>& mount) {
  std::array<double, 3> w{};
  for (int i = 0; i < 3; ++i)
    w[static_cast<std::size_t>(i)] =
        p[i] + r[i * 3 + 0] * mount[0] + r[i * 3 + 1] * mount[1] + r[i * 3 + 2] * mount[2];
  return w;
}

}  // namespace nm_webots::air
