#ifndef YDLIDAR_ROS2_DRIVER__SCAN_HEALTH_HPP_
#define YDLIDAR_ROS2_DRIVER__SCAN_HEALTH_HPP_

#include <algorithm>
#include <cstddef>
#include <deque>

namespace ydlidar_ros2_driver
{

/**
 * @brief Number of points in a scan that were lost to corrupted packets.
 *
 * The SDK does not report a packet with a bad checksum to its caller. It replaces every point of that
 * packet with range 0 at one and the same angle. Valid points without a return also have range 0, but
 * their angles differ, so a run of equal angles identifies a corrupted packet.
 *
 * @param points Points in the order the SDK delivered them.
 * @param measured Number of points that were really measured. The SDK can pad the scan after them.
 */
template<typename Points>
std::size_t countLostPoints(const Points& points, std::size_t measured)
{
  constexpr std::size_t MIN_RUN = 5;
  const std::size_t end = std::min(points.size(), measured);
  std::size_t lost = 0;
  std::size_t i = 0;
  while (i < end) {
    std::size_t run = 1;
    if (points[i].range <= 0.0f) {
      while (i + run < end && points[i + run].range <= 0.0f &&
        points[i + run].angle == points[i].angle)
      {
        ++run;
      }
      if (run >= MIN_RUN) {
        lost += run;
      }
    }
    i += run;
  }
  return lost;
}

struct ScanHealthConfig
{
  double restart_loss = 0.002;       // Lost share of points that asks for a restart of the scan
  double window_s = 60.0;            // The share for restart_loss is averaged over this time
  double min_window_s = 20.0;        // No decision on restart_loss before this much data was collected
  double stop_loss = 0.2;            // Lost share of points that makes the scan unusable
  double stop_window_s = 5.0;        // The share for stop_loss is averaged over this time
  double parked_time_s = 10.0;       // Standing still for this long counts as parked
  int max_restarts = 3;              // Restarts allowed within restart_period_s
  double restart_period_s = 3600.0;
};

/**
 * @brief Decides when corrupted data calls for a restart of the scan, and when the scan is unusable.
 *
 * A restart leaves the robot without data for some seconds, so it is only requested while the robot
 * stands still and is not busy. All times are seconds of a monotonic clock.
 */
class ScanHealth
{
public:
  enum class Action { NONE, RESTART };

  explicit ScanHealth(const ScanHealthConfig& config) : config_(config)
  {
    // The oldest data is always a little younger than the window, so the minimum has to stay below it
    config_.min_window_s = std::min(config_.min_window_s, config_.window_s / 2.0);
  }

  void addScan(double now, std::size_t lost, std::size_t total)
  {
    if (buckets_.empty() || now - buckets_.back().start >= 1.0) {
      buckets_.push_back({now, 0, 0});
    }
    buckets_.back().lost += lost;
    buckets_.back().total += total;
    while (now - buckets_.front().start > std::max(config_.window_s, config_.stop_window_s + 1.0)) {
      buckets_.pop_front();
    }
  }

  void addMotion(double now, bool is_moving)
  {
    if (is_moving || !motion_known_ || now - last_motion_msg_ > MOTION_TIMEOUT_S) {
      standing_since_ = now;
    }
    motion_known_ = true;
    is_moving_ = is_moving;
    last_motion_msg_ = now;
  }

  /// A busy robot can start to move at any time, even if it stands still now.
  void setBusy(bool is_busy) { is_busy_ = is_busy; }

  /// Without recent motion data the robot never counts as idle.
  bool isIdle(double now, double standing_time_s = 0.0) const
  {
    return !is_busy_ && motion_known_ && !is_moving_ && now - last_motion_msg_ <= MOTION_TIMEOUT_S &&
           now - standing_since_ >= standing_time_s;
  }

  /// Lost share of points over the last window_s seconds
  double lostShare(double now, double window_s) const
  {
    std::size_t lost = 0;
    std::size_t total = 0;
    for (const auto& bucket : buckets_) {
      if (now - bucket.start <= window_s) {
        lost += bucket.lost;
        total += bucket.total;
      }
    }
    return total > 0 ? static_cast<double>(lost) / static_cast<double>(total) : 0.0;
  }

  Action update(double now)
  {
    while (!restarts_.empty() && now - restarts_.front() > config_.restart_period_s) {
      restarts_.pop_front();
    }
    const bool can_restart = restartCount() < config_.max_restarts;
    const double collected_s = buckets_.empty() ? 0.0 : now - buckets_.front().start;
    const bool is_unusable = collected_s >= config_.stop_window_s &&
                             lostShare(now, config_.stop_window_s) >= config_.stop_loss;
    needs_restart_ = is_unusable || (collected_s >= config_.min_window_s &&
                                     lostShare(now, config_.window_s) >= config_.restart_loss);

    // Nobody needs the scan of a parked robot, so this restart is not reported as a fault
    if (!is_faulty_ && needs_restart_ && can_restart && isIdle(now, config_.parked_time_s)) {
      return Action::RESTART;
    }

    if (is_unusable) {
      is_faulty_ = true;
    } else if (is_faulty_ && collected_s >= config_.min_window_s &&
      lostShare(now, config_.window_s) < config_.stop_loss / 2.0)
    {
      is_faulty_ = false;
    }
    if (is_faulty_ && can_restart && isIdle(now, STOPPED_TIME_S)) {
      return Action::RESTART;
    }
    return Action::NONE;
  }

  void onRestart(double now)
  {
    restarts_.push_back(now);
    buckets_.clear();
    is_faulty_ = false;
    needs_restart_ = false;
  }

  /// So much data is lost that the scan must not be used. Stays set until the data is good again.
  bool isFaulty() const { return is_faulty_; }

  /// Enough data is lost to restart the scan as soon as that is allowed.
  bool needsRestart() const { return needs_restart_; }

  int restartCount() const { return static_cast<int>(restarts_.size()); }

private:
  struct Bucket
  {
    double start;
    std::size_t lost;
    std::size_t total;
  };

  static constexpr double MOTION_TIMEOUT_S = 1.0;
  static constexpr double STOPPED_TIME_S = 2.0;  // Standing still for this long after a fault

  ScanHealthConfig config_;
  std::deque<Bucket> buckets_;
  std::deque<double> restarts_;
  bool motion_known_ = false;
  bool is_moving_ = false;
  bool is_busy_ = false;
  double last_motion_msg_ = 0.0;
  double standing_since_ = 0.0;
  bool needs_restart_ = false;
  bool is_faulty_ = false;
};

}  // namespace ydlidar_ros2_driver

#endif  // YDLIDAR_ROS2_DRIVER__SCAN_HEALTH_HPP_
