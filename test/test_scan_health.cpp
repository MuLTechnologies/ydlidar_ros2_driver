#include <gtest/gtest.h>

#include <vector>

#include "ydlidar_ros2_driver/scan_health.hpp"

using ydlidar_ros2_driver::countLostPoints;
using ydlidar_ros2_driver::ScanHealth;
using ydlidar_ros2_driver::ScanHealthConfig;

namespace
{
struct Point
{
  float angle;
  float range;
};

std::vector<Point> makeScan(std::size_t size, float range)
{
  std::vector<Point> points;
  for (std::size_t i = 0; i < size; ++i) {
    points.push_back({0.003f * static_cast<float>(i), range});
  }
  return points;
}

// Feeds 10 scans per second and returns the time of the first restart request, or -1.
double run(ScanHealth& health, double from, double to, std::size_t lost, bool is_moving)
{
  for (double t = from; t < to; t += 0.1) {
    health.addMotion(t, is_moving);
    health.addScan(t, lost, 2000);
    if (health.update(t) == ScanHealth::Action::RESTART) {
      return t;
    }
  }
  return -1.0;
}
}  // namespace

TEST(CountLostPoints, ignoresPointsWithoutReturn)
{
  EXPECT_EQ(countLostPoints(makeScan(2000, 0.0f), 2000), 0u);
  EXPECT_EQ(countLostPoints(makeScan(2000, 3.0f), 2000), 0u);
}

TEST(CountLostPoints, countsCorruptedPackets)
{
  auto points = makeScan(2000, 3.0f);
  for (std::size_t i = 400; i < 440; ++i) {points[i] = {-0.06f, 0.0f};}
  for (std::size_t i = 1200; i < 1240; ++i) {points[i] = {-0.06f, 0.0f};}
  EXPECT_EQ(countLostPoints(points, 2000), 80u);
}

TEST(CountLostPoints, ignoresPadding)
{
  auto points = makeScan(1990, 0.0f);
  points.resize(2030, points.back());
  EXPECT_EQ(countLostPoints(points, 1990), 0u);
}

TEST(ScanHealth, singleBadPacketDoesNotRestart)
{
  ScanHealth health{ScanHealthConfig()};
  health.addMotion(0.0, false);
  health.addScan(0.0, 40, 2000);
  EXPECT_LT(run(health, 0.1, 300.0, 0, false), 0.0);
}

TEST(ScanHealth, moderateLossRestartsOnlyWhenParked)
{
  ScanHealth health{ScanHealthConfig()};
  EXPECT_LT(run(health, 0.0, 100.0, 200, true), 0.0);
  EXPECT_TRUE(health.needsRestart());
  EXPECT_FALSE(health.isFaulty());
  EXPECT_NEAR(run(health, 100.0, 200.0, 200, false), 110.0, 0.5);
}

TEST(ScanHealth, busyRobotIsNotParked)
{
  ScanHealth health{ScanHealthConfig()};
  health.setBusy(true);
  EXPECT_LT(run(health, 0.0, 300.0, 40, false), 0.0);
  health.setBusy(false);
  EXPECT_NEAR(run(health, 300.0, 400.0, 40, false), 300.0, 0.5);
}

TEST(ScanHealth, lossWithoutMotionDataDoesNotRestart)
{
  ScanHealth health{ScanHealthConfig()};
  for (double t = 0.0; t < 100.0; t += 0.1) {
    health.addScan(t, 1000, 2000);
    EXPECT_EQ(health.update(t), ScanHealth::Action::NONE);
  }
  EXPECT_TRUE(health.isFaulty());
}

TEST(ScanHealth, shortWindowStillDecides)
{
  ScanHealthConfig config;
  config.window_s = 8.0;
  config.parked_time_s = 1.0;
  ScanHealth health{config};
  EXPECT_NEAR(run(health, 0.0, 30.0, 40, false), 4.0, 1.1);
}

TEST(ScanHealth, unusableScanIsFaultyAndRestartsAfterTheStop)
{
  ScanHealth health{ScanHealthConfig()};
  health.setBusy(true);
  EXPECT_LT(run(health, 0.0, 100.0, 0, true), 0.0);
  // Half of the points are lost while moving: a fault within seconds, but no restart
  EXPECT_LT(run(health, 100.0, 101.5, 1000, true), 0.0);
  EXPECT_FALSE(health.isFaulty());
  EXPECT_LT(run(health, 101.5, 104.0, 1000, true), 0.0);
  EXPECT_TRUE(health.isFaulty());
  // Standing still is not enough while the robot is busy
  EXPECT_LT(run(health, 104.0, 110.0, 1000, false), 0.0);
  health.setBusy(false);
  EXPECT_NEAR(run(health, 110.0, 120.0, 1000, false), 110.0, 0.5);
  EXPECT_TRUE(health.isFaulty());
  health.onRestart(110.0);
  EXPECT_FALSE(health.isFaulty());
}

TEST(ScanHealth, unusableScanOfParkedRobotRestartsWithoutFault)
{
  ScanHealth health{ScanHealthConfig()};
  EXPECT_LT(run(health, 0.0, 60.0, 0, false), 0.0);
  EXPECT_GE(run(health, 60.0, 70.0, 1000, false), 0.0);
  EXPECT_FALSE(health.isFaulty());
}

TEST(ScanHealth, staysFaultyWhenRestartsDoNotHelp)
{
  ScanHealth health{ScanHealthConfig()};
  EXPECT_LT(run(health, 0.0, 30.0, 0, false), 0.0);
  double t = 30.0;
  for (int i = 0; i < 3; ++i) {
    t = run(health, t, t + 100.0, 1000, false);
    ASSERT_GE(t, 0.0);
    health.onRestart(t);
  }
  EXPECT_LT(run(health, t, t + 100.0, 1000, false), 0.0);
  EXPECT_TRUE(health.isFaulty());
  // Clears once the data is good again
  EXPECT_LT(run(health, t + 100.0, t + 200.0, 0, false), 0.0);
  EXPECT_FALSE(health.isFaulty());
  // Restarts are allowed again after the period
  EXPECT_GE(run(health, t + 3700.0, t + 3900.0, 200, false), 0.0);
}
