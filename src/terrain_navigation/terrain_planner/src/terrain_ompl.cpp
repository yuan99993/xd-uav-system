

#include "terrain_planner/terrain_ompl.h"
#include <ompl/base/SpaceInformation.h>

namespace ompl {

bool TerrainValidityChecker::isValid(const base::State* state) const {
  const Eigen::Vector3d position(state->as<fw_planning::spaces::DubinsAirplaneStateSpace::StateType>()->getX(),
                                 state->as<fw_planning::spaces::DubinsAirplaneStateSpace::StateType>()->getY(),
                                 state->as<fw_planning::spaces::DubinsAirplaneStateSpace::StateType>()->getZ());
  if (!position.allFinite() || !si_->satisfiesBounds(state)) return false;
  return !checkCollision(position);
}

bool TerrainValidityChecker::checkCollision(const Eigen::Vector3d state) const {
  if (!state.allFinite()) return true;
  bool in_collision = isInCollision("distance_surface", state, true);
  bool in_collision_max{false};
  if (check_collision_max_altitude_) {
    in_collision_max = isInCollision("global_altitude_ceiling", state, false);
  }
  return in_collision | in_collision_max;
}

bool TerrainValidityChecker::isInCollision(const std::string& layer, const Eigen::Vector3d& position,
                                           bool is_above) const {
  double elevation;
  if (!position.allFinite() ||
      !queryTerrainAltitude(map_, query_policy_, layer, position.head<2>(), &elevation)) return true;
  return is_above ? elevation > position.z() : elevation < position.z();
}

}  // namespace ompl
