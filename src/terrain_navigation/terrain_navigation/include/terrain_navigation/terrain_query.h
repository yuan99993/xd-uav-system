#ifndef TERRAIN_NAVIGATION_TERRAIN_QUERY_H
#define TERRAIN_NAVIGATION_TERRAIN_QUERY_H

#include <grid_map_core/GridMap.hpp>
#include <cmath>
#include <limits>
#include <string>

// Heights use the same vertical datum as the loaded DEM, not world/odom z.
// Missing cells inside the DEM remain invalid even when outside flight is enabled.
struct TerrainQueryPolicy {
  bool allow_outside_dem{false};
  double outside_dem_elevation{std::numeric_limits<double>::quiet_NaN()};
  double minimum_terrain_clearance{50.0};
  double altitude_ceiling{std::numeric_limits<double>::quiet_NaN()};
};

inline bool queryTerrainAltitude(const grid_map::GridMap& map, const TerrainQueryPolicy& policy,
                                 const std::string& layer, const Eigen::Vector2d& position, double* altitude) {
  if (altitude == nullptr || !position.allFinite()) return false;
  double value = std::numeric_limits<double>::quiet_NaN();
  if (map.isInside(position)) {
    if (!map.exists(layer)) return false;
    value = map.atPosition(layer, position);
  } else {
    if (!policy.allow_outside_dem) return false;
    if (layer == "elevation") {
      value = policy.outside_dem_elevation;
    } else if (layer == "distance_surface" || layer == "minimum_safe_altitude") {
      if (!std::isfinite(policy.minimum_terrain_clearance) || policy.minimum_terrain_clearance < 0.0) return false;
      value = policy.outside_dem_elevation + policy.minimum_terrain_clearance;
    } else if (layer == "global_altitude_ceiling") {
      value = policy.altitude_ceiling;
    }
  }
  if (!std::isfinite(value)) return false;
  *altitude = value;
  return true;
}

#endif
