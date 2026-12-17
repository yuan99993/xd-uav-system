#ifndef TERRAIN_PLANNER_OMPL_H
#define TERRAIN_PLANNER_OMPL_H

#include <ompl/base/StateValidityChecker.h>
#include <ompl/base/spaces/SE3StateSpace.h>
#include <cmath>
#include <limits>

#include "terrain_planner/DubinsAirplane.hpp"
#include "terrain_navigation/terrain_query.h"

#include <grid_map_core/GridMap.hpp>

namespace ompl {

class TerrainValidityChecker : public base::StateValidityChecker {
 public:
  TerrainValidityChecker(const base::SpaceInformationPtr& space_info, const grid_map::GridMap& map,
                         bool check_max_altitude, const TerrainQueryPolicy& policy = TerrainQueryPolicy())
      : base::StateValidityChecker(space_info), map_(map), check_collision_max_altitude_(check_max_altitude),
        query_policy_(policy) {}

  /**
   * @brief State validity check
   *
   * @param state
   * @return true
   * @return false
   */
  virtual bool isValid(const base::State* state) const override;

  /**
   * @brief Check collisions on gridmap
   *
   * @param state
   * @return true
   * @return false
   */
  bool checkCollision(const Eigen::Vector3d state) const;

  /**
   * @brief Check if the state is in collision with a layer
   *
   * @param layer name of the layer in the elevation map
   * @param position position of the state to evaluate
   * @param is_above
   * @return true
   * @return false
   */
  bool isInCollision(const std::string& layer, const Eigen::Vector3d& position, bool is_above) const;

 protected:
  const grid_map::GridMap& map_;
  bool check_collision_max_altitude_{true};
  TerrainQueryPolicy query_policy_;
};

class TerrainStateSampler : public base::StateSampler {
 public:
  TerrainStateSampler(const ompl::base::StateSpace* si, const grid_map::GridMap& map,
                      const TerrainQueryPolicy& policy = TerrainQueryPolicy())
      : StateSampler(si), map_(map), query_policy_(policy) {
    // name_ = "my sampler";
  }

  void sampleUniform(ompl::base::State* state) override {
    /// TODO: We don't need to querry this everytime we sample

    const auto& bounds = space_->as<fw_planning::spaces::DubinsAirplaneStateSpace>()->getBounds();
    double x = rng_.uniformReal(bounds.low[0], bounds.high[0]);
    double y = rng_.uniformReal(bounds.low[1], bounds.high[1]);
    double yaw = rng_.uniformReal(-M_PI, M_PI);

    double lower_altitude = std::numeric_limits<double>::quiet_NaN();
    double upper_altitude = std::numeric_limits<double>::quiet_NaN();
    queryTerrainAltitude(map_, query_policy_, "distance_surface", Eigen::Vector2d(x, y), &lower_altitude);
    queryTerrainAltitude(map_, query_policy_, "global_altitude_ceiling", Eigen::Vector2d(x, y), &upper_altitude);
    lower_altitude = std::max(lower_altitude, bounds.low[2]);
    upper_altitude = std::min(upper_altitude, bounds.high[2]);
    const double z = (std::isfinite(lower_altitude) && std::isfinite(upper_altitude) && lower_altitude < upper_altitude)
                         ? rng_.uniformReal(lower_altitude, upper_altitude)
                         : 0.0;

    state->as<fw_planning::spaces::DubinsAirplaneStateSpace::StateType>()->setX(x);
    state->as<fw_planning::spaces::DubinsAirplaneStateSpace::StateType>()->setY(y);
    state->as<fw_planning::spaces::DubinsAirplaneStateSpace::StateType>()->setZ(z);
    state->as<fw_planning::spaces::DubinsAirplaneStateSpace::StateType>()->setYaw(yaw);
    // assert(si_->isValid(state));
    return;
  }
  void sampleUniformNear(ompl::base::State* /*state*/, const ompl::base::State* /*near*/,
                         const double /*distance*/) override {
    // std::cout << "Sample Near" << std::endl;
    return;
  }
  void sampleGaussian(ompl::base::State* state, const ompl::base::State* mean, double stdDev) override {
    // std::cout << "Sample Gaussian" << std::endl;
    return;
  }

 protected:
  ompl::RNG rng_;
  const grid_map::GridMap& map_;
  TerrainQueryPolicy query_policy_;
};
}  // namespace ompl

#endif
