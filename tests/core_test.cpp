#include "slam_system/core.hpp"
#include <gtest/gtest.h>
TEST(Core, ReportsFoundationStatus) {
  EXPECT_EQ(slam_system::status(), "SLAM system foundation ready");
}
