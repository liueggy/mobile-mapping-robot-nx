#include <gtest/gtest.h>

#include "map_builder/ieskf.h"

namespace
{

constexpr double kExpectedGravityMagnitudeMps2 = 9.7913;

TEST(GravityCalibration, UsesMeasuredMagnitudeForDefaultState)
{
  const State state;

  EXPECT_DOUBLE_EQ(State::gravity, kExpectedGravityMagnitudeMps2);
  EXPECT_DOUBLE_EQ(state.g.norm(), kExpectedGravityMagnitudeMps2);
}

TEST(GravityCalibration, UsesMeasuredMagnitudeWhenInitializingDirection)
{
  State state;
  state.initGravityDir(V3D(1.0, 2.0, -3.0));

  EXPECT_NEAR(state.g.norm(), kExpectedGravityMagnitudeMps2, 1e-12);
}

}  // namespace
