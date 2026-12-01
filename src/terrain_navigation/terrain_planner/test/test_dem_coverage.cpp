#include <gtest/gtest.h>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <stdexcept>
#include "terrain_planner/terrain_ompl_rrt.h"

namespace {
using AirplaneSpace = fw_planning::spaces::DubinsAirplaneStateSpace;

std::shared_ptr<TerrainMap> makeTerrain(bool allow_outside = true) {
  auto terrain = std::make_shared<TerrainMap>("terrain", false);
  auto& map = terrain->getGridMap();
  map.setGeometry(grid_map::Length(200.0, 200.0), 10.0);
  map.add("elevation", 100.0);
  map.add("distance_surface", 150.0);
  map.add("minimum_safe_altitude", 150.0);
  map.add("global_altitude_ceiling", 400.0);
  TerrainQueryPolicy policy;
  policy.allow_outside_dem = allow_outside;
  policy.outside_dem_elevation = 80.0;
  policy.minimum_terrain_clearance = 50.0;
  policy.altitude_ceiling = 400.0;
  terrain->setQueryPolicy(policy);
  return terrain;
}

ompl::base::ScopedState<AirplaneSpace> stateAt(const ompl::base::StateSpacePtr& space,
                                             double x, double y, double z) {
  ompl::base::ScopedState<AirplaneSpace> state(space);
  state->setXYZ(x, y, z);
  state->setYaw(0.0);
  return state;
}

TEST(DemCoverage, QueriesUseRealTerrainInsideAndAssumptionOnlyOutside) {
  auto terrain = makeTerrain();
  double altitude = 0.0;
  ASSERT_TRUE(terrain->getLayerAltitude("elevation", {0.0, 0.0}, &altitude));
  EXPECT_DOUBLE_EQ(100.0, altitude);
  ASSERT_TRUE(terrain->getLayerAltitude("distance_surface", {0.0, 0.0}, &altitude));
  EXPECT_DOUBLE_EQ(150.0, altitude);
  ASSERT_TRUE(terrain->getLayerAltitude("elevation", {-300.0, 0.0}, &altitude));
  EXPECT_DOUBLE_EQ(80.0, altitude);
  ASSERT_TRUE(terrain->getLayerAltitude("distance_surface", {-300.0, 0.0}, &altitude));
  EXPECT_DOUBLE_EQ(130.0, altitude);
  ASSERT_TRUE(terrain->getLayerAltitude("minimum_safe_altitude", {-300.0, 0.0}, &altitude));
  EXPECT_DOUBLE_EQ(130.0, altitude);
  ASSERT_TRUE(terrain->getLayerAltitude("global_altitude_ceiling", {-300.0, 0.0}, &altitude));
  EXPECT_DOUBLE_EQ(400.0, altitude);
  EXPECT_FALSE(terrain->getLayerAltitude("unknown_layer", {-300.0, 0.0}, &altitude));
}

TEST(DemCoverage, InvalidInsideCellsAreNotReplacedByOutsideAssumption) {
  auto terrain = makeTerrain();
  terrain->getGridMap().atPosition("distance_surface", {0.0, 0.0}) = NAN;
  double altitude;
  EXPECT_FALSE(terrain->getLayerAltitude("distance_surface", {0.0, 0.0}, &altitude));
  EXPECT_TRUE(terrain->isInCollision("distance_surface", {0.0, 0.0, 200.0}));
  EXPECT_FALSE(terrain->getLayerAltitude("elevation", {NAN, 0.0}, &altitude));
  EXPECT_FALSE(terrain->getLayerAltitude("elevation", {0.0, 0.0}, nullptr));
}

TEST(DemCoverage, DisabledPolicyRetainsOriginalBoundaryRejection) {
  auto terrain = makeTerrain(false);
  double altitude;
  EXPECT_FALSE(terrain->getLayerAltitude("elevation", {-300.0, 0.0}, &altitude));
  EXPECT_TRUE(terrain->isInCollision("distance_surface", {-300.0, 0.0, 200.0}));
  EXPECT_TRUE(std::isinf(terrain->getCollisionDepth("distance_surface", {-300.0, 0.0, 200.0})));
}

TEST(DemCoverage, OutsideClearanceAndCeilingAreStillEnforced) {
  auto terrain = makeTerrain();
  EXPECT_FALSE(terrain->isInCollision("distance_surface", {-300.0, 0.0, 200.0}));
  EXPECT_TRUE(terrain->isInCollision("distance_surface", {-300.0, 0.0, 120.0}));
  EXPECT_DOUBLE_EQ(10.0, terrain->getCollisionDepth("distance_surface", {-300.0, 0.0, 120.0}));
  EXPECT_TRUE(terrain->isInCollision("global_altitude_ceiling", {-300.0, 0.0, 410.0}, false));
  EXPECT_DOUBLE_EQ(10.0, terrain->getCollisionDepth("global_altitude_ceiling", {-300.0, 0.0, 410.0}, false));
}

TEST(DemCoverage, MissionBoundsIncludeOutsideAircraftAndResetForNextRequest) {
  auto terrain = makeTerrain();
  auto space = std::make_shared<AirplaneSpace>(30.0);
  TerrainOmplRrt planner(space);
  planner.setMap(terrain);
  planner.setBoundsForMission({{-1000.0, 0.0, 200.0}, {0.0, 300.0, 200.0}}, 100.0);
  planner.configureProblem();
  EXPECT_DOUBLE_EQ(-1100.0, space->getBounds().low[0]);
  EXPECT_DOUBLE_EQ(400.0, space->getBounds().high[1]);
  EXPECT_DOUBLE_EQ(130.0, space->getBounds().low[2]);
  EXPECT_DOUBLE_EQ(400.0, space->getBounds().high[2]);

  planner.setBoundsForMission({{0.0, 0.0, 200.0}}, 100.0);
  planner.configureProblem();
  EXPECT_DOUBLE_EQ(-200.0, space->getBounds().low[0]);
  EXPECT_DOUBLE_EQ(200.0, space->getBounds().high[1]);
  EXPECT_THROW(planner.setBoundsForMission({}, NAN), std::invalid_argument);
}

TEST(DemCoverage, DisabledPolicyKeepsSearchWithinDem) {
  auto terrain = makeTerrain(false);
  auto space = std::make_shared<AirplaneSpace>(30.0);
  TerrainOmplRrt planner(space);
  planner.setMap(terrain);
  planner.setBoundsForMission({{-1000.0, 0.0, 200.0}}, 100.0);
  planner.configureProblem();
  EXPECT_DOUBLE_EQ(-100.0, space->getBounds().low[0]);
  EXPECT_DOUBLE_EQ(100.0, space->getBounds().high[0]);
  auto outside = stateAt(space, -300.0, 0.0, 200.0);
  EXPECT_FALSE(planner.getProblemSetup()->getSpaceInformation()->isValid(outside.get()));
}

TEST(DemCoverage, OmplUsesSameInsideOutsideAndMissingCellPolicy) {
  auto terrain = makeTerrain();
  auto space = std::make_shared<AirplaneSpace>(30.0);
  TerrainOmplRrt planner(space);
  planner.setMap(terrain);
  planner.setBoundsForMission({{-1000.0, 0.0, 200.0}}, 100.0);
  planner.configureProblem();
  auto si = planner.getProblemSetup()->getSpaceInformation();
  auto outside = stateAt(space, -300.0, 0.0, 200.0);
  auto below_floor = stateAt(space, -300.0, 0.0, 129.0);
  auto above_ceiling = stateAt(space, -300.0, 0.0, 401.0);
  auto inside = stateAt(space, 0.0, 0.0, 200.0);
  EXPECT_TRUE(si->isValid(outside.get()));
  EXPECT_FALSE(si->isValid(below_floor.get()));
  EXPECT_FALSE(si->isValid(above_ceiling.get()));
  EXPECT_TRUE(si->isValid(inside.get()));
  terrain->getGridMap().atPosition("distance_surface", {0.0, 0.0}) = NAN;
  EXPECT_FALSE(si->isValid(inside.get()));
}

TEST(DemCoverage, LongApproachStillDetectsTerrainNearDemEntry) {
  auto terrain = makeTerrain();
  auto& map = terrain->getGridMap();
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    Eigen::Vector2d position;
    map.getPosition(*it, position);
    if (position.x() > -80.0 && position.x() < -60.0) map.at("distance_surface", *it) = 300.0;
  }
  auto space = std::make_shared<AirplaneSpace>(30.0);
  TerrainOmplRrt planner(space);
  planner.setMap(terrain);
  planner.setBoundsForMission({{-10000.0, 0.0, 200.0}}, 100.0);
  planner.setupProblem({-10000.0, 0.0, 200.0}, {20.0, 0.0, 0.0}, {0.0, 0.0, 200.0}, 30.0);
  auto si = planner.getProblemSetup()->getSpaceInformation();
  auto start = stateAt(space, -10000.0, 0.0, 200.0);
  auto goal = stateAt(space, 0.0, 0.0, 200.0);
  ASSERT_TRUE(si->isValid(start.get()));
  ASSERT_TRUE(si->isValid(goal.get()));
  EXPECT_LE(space->getLongestValidSegmentLength(), 5.0 + 1e-9);
  EXPECT_FALSE(si->checkMotion(start.get(), goal.get()));
}

TEST(DemCoverage, TerrainSamplerCanSampleOutsideDemWithinMissionBounds) {
  auto terrain = makeTerrain();
  auto space = std::make_shared<AirplaneSpace>(30.0);
  TerrainOmplRrt planner(space);
  planner.setMap(terrain);
  planner.setBoundsForMission({{-1000.0, 0.0, 200.0}}, 100.0);
  planner.configureProblem();
  auto sampler = planner.allocTerrainStateSampler(space.get());
  auto sample = stateAt(space, 0.0, 0.0, 200.0);
  bool sampled_outside = false;
  for (int i = 0; i < 100; ++i) {
    sampler->sampleUniform(sample.get());
    ASSERT_TRUE(space->satisfiesBounds(sample.get()));
    ASSERT_TRUE(planner.getProblemSetup()->getSpaceInformation()->isValid(sample.get()));
    sampled_outside |= !terrain->getGridMap().isInside({sample->getX(), sample->getY()});
  }
  EXPECT_TRUE(sampled_outside);
}

TEST(DemCoverage, ProducesFixedWingRouteFromOutsideToInside) {
  // Exercise both directions, including atan2(0, -20) == +pi at the SO2 boundary.
  for (double direction : {1.0, -1.0}) {
    auto terrain = makeTerrain();
    auto space = std::make_shared<AirplaneSpace>(30.0);
    TerrainOmplRrt planner(space);
    planner.setMap(terrain);
    planner.setBoundsForMission({{-400.0 * direction, 0.0, 200.0}, {30.0, 30.0, 200.0}}, 150.0);
    planner.setupProblem({-400.0 * direction, 0.0, 200.0}, {20.0 * direction, 0.0, 0.0},
                         {0.0, 0.0, 200.0}, 30.0, 1);
    ASSERT_TRUE(planner.getProblemSetup()->getSpaceInformation()->isValid(
        planner.getProblemSetup()->getProblemDefinition()->getStartState(0)));
    planner.getProblemSetup()->getPlanner()->as<ompl::geometric::RRTstar>()->setGoalBias(1.0);
    Path path;
    ASSERT_TRUE(planner.Solve(0.5, path));
    ASSERT_FALSE(path.segments.empty());
    EXPECT_NEAR(-400.0 * direction, path.firstSegment().states.front().position.x(), 1e-6);
    const auto end = path.lastSegment().states.back().position;
    EXPECT_NEAR(30.0, end.head<2>().norm(), 1e-5);
    ASSERT_TRUE(planner.getProblemSetup()->getSolutionPath().check());
  }
}
}  // namespace
