#include "wbr_hal/backend.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numeric>

namespace wbr_hal
{

TEST(MujocoBackend, ProjectModelStepsAndExportsJointAndImuState)
{
  auto backend = make_mujoco_backend(WBR_TEST_MODEL);
  const auto initial = backend->state();
  backend->set_effort(4, 0.1);
  for (int cycle = 0; cycle < 3330; ++cycle) {
    backend->step();
  }
  const auto final = backend->state();
  for (std::size_t index = 0; index < kJoints.size(); ++index) {
    EXPECT_TRUE(std::isfinite(final.position[index]));
    EXPECT_TRUE(std::isfinite(final.velocity[index]));
    EXPECT_TRUE(std::isfinite(final.effort[index]));
  }
  for (double rate : final.angular_rate) {
    EXPECT_TRUE(std::isfinite(rate));
  }
  const auto & q = final.orientation;
  EXPECT_NEAR(std::inner_product(q.begin(), q.end(), q.begin(), 0.0), 1.0, 1e-8);
  EXPECT_NE(final.position[4], initial.position[4]);
  EXPECT_NEAR(final.effort[4], 0.1, 1e-8);
  backend->reset();
  EXPECT_EQ(backend->state().position, initial.position);
}

}
