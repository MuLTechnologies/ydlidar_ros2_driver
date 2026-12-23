/*
 *  YDLIDAR SYSTEM
 *  YDLIDAR ROS 2 Node
 *
 *  Copyright 2017 - 2020 EAI TEAM
 *  http://www.eaibot.com
 *
 */

#ifdef _MSC_VER
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#endif

#include "src/CYdLidar.h"
#include <math.h>
#include <chrono>
#include <future>
#include <iostream>
#include <memory>

#include "rclcpp/clock.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time_source.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/empty.hpp"
#include <vector>
#include <iostream>
#include <string>
#include <signal.h>

#include "ydlidar_ros2_driver/scan_health.hpp"

#define ROS2Verision "1.0.1"


int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("ydlidar_ros2_driver_node");

  RCLCPP_INFO(node->get_logger(), "[YDLIDAR INFO] Current ROS Driver Version: %s\n", ((std::string)ROS2Verision).c_str());

  // Declares a parameter only once, because a restart reads the parameters again
  auto declare = [&node](const std::string& name, rclcpp::ParameterType type) {
    if (!node->has_parameter(name)) {
      node->declare_parameter(name, type);
    }
  };

  auto configure = [&node, &declare](CYdLidar& laser) {
    std::string str_optvalue = "/dev/ydlidar";
    declare("port", rclcpp::PARAMETER_STRING);
    node->get_parameter("port", str_optvalue);
    ///lidar port
    laser.setlidaropt(LidarPropSerialPort, str_optvalue.c_str(), str_optvalue.size());

    ///ignore array
    str_optvalue = "";
    declare("ignore_array", rclcpp::PARAMETER_STRING);
    node->get_parameter("ignore_array", str_optvalue);
    laser.setlidaropt(LidarPropIgnoreArray, str_optvalue.c_str(), str_optvalue.size());

    //////////////////////int property/////////////////
    /// lidar baudrate
    int optval = 230400;
    declare("baudrate", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("baudrate", optval);
    laser.setlidaropt(LidarPropSerialBaudrate, &optval, sizeof(int));
    /// tof lidar
    optval = TYPE_TRIANGLE;
    declare("lidar_type", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("lidar_type", optval);
    laser.setlidaropt(LidarPropLidarType, &optval, sizeof(int));
    /// device type
    optval = YDLIDAR_TYPE_SERIAL;
    declare("device_type", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("device_type", optval);
    laser.setlidaropt(LidarPropDeviceType, &optval, sizeof(int));
    /// sample rate
    optval = 9;
    declare("sample_rate", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("sample_rate", optval);
    laser.setlidaropt(LidarPropSampleRate, &optval, sizeof(int));
    /// abnormal count
    optval = 4;
    declare("abnormal_check_count", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("abnormal_check_count", optval);
    laser.setlidaropt(LidarPropAbnormalCheckCount, &optval, sizeof(int));

    /// Intenstiy bit count
    optval = 8;
    declare("intensity_bit", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("intensity_bit", optval);
    laser.setlidaropt(LidarPropIntenstiyBit, &optval, sizeof(int));
     
    //////////////////////bool property/////////////////
    /// fixed angle resolution
    bool b_optvalue = false;
    declare("fixed_resolution", rclcpp::PARAMETER_BOOL);
    node->get_parameter("fixed_resolution", b_optvalue);
    laser.setlidaropt(LidarPropFixedResolution, &b_optvalue, sizeof(bool));
    /// rotate 180
    b_optvalue = true;
    declare("reversion", rclcpp::PARAMETER_BOOL);
    node->get_parameter("reversion", b_optvalue);
    laser.setlidaropt(LidarPropReversion, &b_optvalue, sizeof(bool));
    /// Counterclockwise
    b_optvalue = true;
    declare("inverted", rclcpp::PARAMETER_BOOL);
    node->get_parameter("inverted", b_optvalue);
    laser.setlidaropt(LidarPropInverted, &b_optvalue, sizeof(bool));
    b_optvalue = true;
    declare("auto_reconnect", rclcpp::PARAMETER_BOOL);
    node->get_parameter("auto_reconnect", b_optvalue);
    laser.setlidaropt(LidarPropAutoReconnect, &b_optvalue, sizeof(bool));
    /// one-way communication
    b_optvalue = false;
    declare("isSingleChannel", rclcpp::PARAMETER_BOOL);
    node->get_parameter("isSingleChannel", b_optvalue);
    laser.setlidaropt(LidarPropSingleChannel, &b_optvalue, sizeof(bool));
    /// intensity
    b_optvalue = false;
    declare("intensity", rclcpp::PARAMETER_BOOL);
    node->get_parameter("intensity", b_optvalue);
    laser.setlidaropt(LidarPropIntenstiy, &b_optvalue, sizeof(bool));
    /// Motor DTR
    b_optvalue = false;
    declare("support_motor_dtr", rclcpp::PARAMETER_BOOL);
    node->get_parameter("support_motor_dtr", b_optvalue);
    laser.setlidaropt(LidarPropSupportMotorDtrCtrl, &b_optvalue, sizeof(bool));

    //////////////////////float property/////////////////
    /// unit: °
    float f_optvalue = 180.0f;
    declare("angle_max", rclcpp::PARAMETER_DOUBLE);
    node->get_parameter("angle_max", f_optvalue);
    laser.setlidaropt(LidarPropMaxAngle, &f_optvalue, sizeof(float));
    f_optvalue = -180.0f;
    declare("angle_min", rclcpp::PARAMETER_DOUBLE);
    node->get_parameter("angle_min", f_optvalue);
    laser.setlidaropt(LidarPropMinAngle, &f_optvalue, sizeof(float));
    /// unit: m
    f_optvalue = 64.f;
    declare("range_max", rclcpp::PARAMETER_DOUBLE);
    node->get_parameter("range_max", f_optvalue);
    laser.setlidaropt(LidarPropMaxRange, &f_optvalue, sizeof(float));
    f_optvalue = 0.1f;
    declare("range_min", rclcpp::PARAMETER_DOUBLE);
    node->get_parameter("range_min", f_optvalue);
    laser.setlidaropt(LidarPropMinRange, &f_optvalue, sizeof(float));
    /// unit: Hz
    f_optvalue = 10.f;
    declare("frequency", rclcpp::PARAMETER_DOUBLE);
    node->get_parameter("frequency", f_optvalue);
    laser.setlidaropt(LidarPropScanFrequency, &f_optvalue, sizeof(float));
  };

  std::string frame_id = "laser_frame";
  node->declare_parameter("frame_id", rclcpp::PARAMETER_STRING);
  node->get_parameter("frame_id", frame_id);

  bool invalid_range_is_inf = false;
  node->declare_parameter("invalid_range_is_inf", rclcpp::PARAMETER_BOOL);
  node->get_parameter("invalid_range_is_inf", invalid_range_is_inf);

  /// unit: m, added to every valid range to correct a per-unit range bias
  double range_offset = 0.0;
  node->declare_parameter("range_offset", range_offset);
  node->get_parameter("range_offset", range_offset);

  /// Restart of the scan when corrupted packets take too large a share of the points
  ydlidar_ros2_driver::ScanHealthConfig health_config;
  health_config.restart_loss = node->declare_parameter("restart_loss", health_config.restart_loss);
  health_config.window_s = node->declare_parameter("loss_window", health_config.window_s);
  health_config.stop_loss = node->declare_parameter("stop_loss", health_config.stop_loss);
  health_config.stop_window_s = node->declare_parameter("stop_window", health_config.stop_window_s);
  health_config.parked_time_s = node->declare_parameter("parked_time", health_config.parked_time_s);
  health_config.max_restarts =
    static_cast<int>(node->declare_parameter("max_restarts", health_config.max_restarts));
  health_config.restart_period_s =
    node->declare_parameter("restart_period", health_config.restart_period_s);
  ydlidar_ros2_driver::ScanHealth health(health_config);

  /// Odometry used to tell whether the robot stands still. Empty: the scan is never restarted
  const std::string odom_topic = node->declare_parameter("odom_topic", "");
  /// Latched Bool that is true while the robot can start to move on its own. Empty: only odometry counts
  const std::string busy_topic = node->declare_parameter("busy_topic", "");

  const auto now_s = []() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  };

  //初始化
  auto start = [&node, &declare, &configure](CYdLidar& laser) -> bool {
    configure(laser);
    if (!laser.initialize()) {
      RCLCPP_ERROR(node->get_logger(), "%s\n", laser.DescribeError());
      return false;
    }
    //设置GS工作模式（非GS雷达请无视该代码）
    int i_v = 0;
    declare("m1_mode", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("m1_mode", i_v);
    laser.setWorkMode(i_v, 0x01);
    i_v = 0;
    declare("m2_mode", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("m2_mode", i_v);
    laser.setWorkMode(i_v, 0x02);
    i_v = 1;
    declare("m3_mode", rclcpp::PARAMETER_INTEGER);
    node->get_parameter("m3_mode", i_v);
    laser.setWorkMode(i_v, 0x04);
    //启动扫描
    return laser.turnOn();
  };

  auto laser = std::make_unique<CYdLidar>();
  bool ret = start(*laser);

  // Runs in the background during a restart of the scan. The laser must not be touched until it is done
  std::future<bool> restart;

  auto laser_pub = node->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
  auto is_timeout_pub = node->create_publisher<std_msgs::msg::Bool>("~/is_timeout", 10);

  auto stop_scan_service =
    [&laser, &restart, &node](const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Empty::Request> req,
  std::shared_ptr<std_srvs::srv::Empty::Response> response) -> bool
  {
    if (restart.valid()) {
      RCLCPP_WARN(node->get_logger(), "Ignoring stop_scan, the scan is being restarted.");
      return false;
    }
    return laser->turnOff();
  };

  auto stop_service = node->create_service<std_srvs::srv::Empty>("stop_scan",stop_scan_service);

  auto start_scan_service =
    [&laser, &restart, &node](const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Empty::Request> req,
  std::shared_ptr<std_srvs::srv::Empty::Response> response) -> bool
  {
    if (restart.valid()) {
      RCLCPP_WARN(node->get_logger(), "Ignoring start_scan, the scan is being restarted.");
      return false;
    }
    return laser->turnOn();
  };

  auto start_service = node->create_service<std_srvs::srv::Empty>("start_scan",start_scan_service);

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
  if (!odom_topic.empty()) {
    odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS().keep_last(1),
      [&health, &now_s](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        constexpr double STANDSTILL = 0.01;  // [m/s] and [rad/s]
        const auto& twist = msg->twist.twist;
        health.addMotion(
          now_s(), std::abs(twist.linear.x) > STANDSTILL || std::abs(twist.linear.y) > STANDSTILL ||
          std::abs(twist.angular.z) > STANDSTILL);
      });
  }

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr busy_sub;
  if (!busy_topic.empty()) {
    health.setBusy(true);  // Until the first message arrives
    busy_sub = node->create_subscription<std_msgs::msg::Bool>(
      busy_topic, rclcpp::QoS(1).transient_local(),
      [&health](const std_msgs::msg::Bool::ConstSharedPtr msg) { health.setBusy(msg->data); });
  }

  rclcpp::WallRate loop_rate(20);

  bool is_timeout = true;

  // Sent regularly, so that a monitor notices when this process has crashed
  constexpr double STATUS_PERIOD_S = 0.5;
  double last_status = 0.0;
  auto publish_status = [&]() {
    std_msgs::msg::Bool bool_msg;
    bool_msg.data = is_timeout || health.isFaulty();
    is_timeout_pub->publish(bool_msg);
    last_status = now_s();
  };

  constexpr double MAX_QUIET_RESTART_S = 10.0;
  double restart_begin = 0.0;

  //std::ofstream file("pointcloud_data.txt"); // 打开文件流
  while (ret && rclcpp::ok()) 
  {
    if (restart.valid()) {
      const double now = now_s();
      if (restart.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        ret = restart.get();
        RCLCPP_INFO(
          node->get_logger(), "Scan restart %s after %.1f s.", ret ? "finished" : "failed",
          now - restart_begin);
        continue;
      }
      // There is no data now, which only matters if the robot starts to move or the restart hangs
      if (!is_timeout && (!health.isIdle(now) || now - restart_begin > MAX_QUIET_RESTART_S)) {
        RCLCPP_WARN(node->get_logger(), "No data during the scan restart. Publishing is_timeout true.");
        is_timeout = true;
        publish_status();
      }
      if (now - last_status >= STATUS_PERIOD_S) {
        publish_status();
      }
      rclcpp::spin_some(node);
      loop_rate.sleep();
      continue;
    }

    LaserScan scan;
    if (laser->doProcessSimple(scan)) 
    {
      auto scan_msg = std::make_shared<sensor_msgs::msg::LaserScan>();

      scan_msg->header.stamp.sec = RCL_NS_TO_S(scan.stamp);
      scan_msg->header.stamp.nanosec =  scan.stamp - RCL_S_TO_NS(scan_msg->header.stamp.sec);
      scan_msg->header.frame_id = frame_id;
      scan_msg->angle_min = scan.config.min_angle;
      scan_msg->angle_max = scan.config.max_angle;
      scan_msg->angle_increment = scan.config.angle_increment;
      scan_msg->scan_time = scan.config.scan_time;
      scan_msg->time_increment = scan.config.time_increment;
      scan_msg->range_min = scan.config.min_range;
      scan_msg->range_max = scan.config.max_range;
      
      int size = (scan.config.max_angle - scan.config.min_angle)/ scan.config.angle_increment + 1;
      scan_msg->ranges.resize(size);
      scan_msg->intensities.resize(size);
      for (size_t i=0; i < scan.points.size(); i++) 
      {
        const auto& p = scan.points.at(i);
        int index = std::ceil((scan.points[i].angle - scan.config.min_angle)/scan.config.angle_increment);
        if(index >=0 && index < size) {
          float range = scan.points[i].range;
          scan_msg->ranges[index] = range > 0.0f ? range + range_offset : range;
          scan_msg->intensities[index] = scan.points[i].intensity;
        }
        //file << "i:" << i << ",a:" << p.angle << ",d:" << p.range << ",p:" << p.intensity << std::endl;
      }
      laser_pub->publish(*scan_msg);
      if (is_timeout) {
        is_timeout = false;
        publish_status();
      }

      const double now = now_s();
      const bool was_faulty = health.isFaulty();
      health.addScan(now, ydlidar_ros2_driver::countLostPoints(scan.points, scan.size), scan.points.size());
      const auto action = health.update(now);
      const double lost_percent = 100.0 * health.lostShare(now, health_config.window_s);
      const double lost_percent_now = 100.0 * health.lostShare(now, health_config.stop_window_s);
      if (health.isFaulty() && !was_faulty) {
        RCLCPP_ERROR(
          node->get_logger(),
          "Corrupted data: %.2f%% of points lost over the last %.0f s. Publishing is_timeout true.",
          lost_percent_now, health_config.stop_window_s);
        publish_status();
      } else if (was_faulty && !health.isFaulty()) {
        RCLCPP_INFO(node->get_logger(), "Corrupted data has cleared.");
        publish_status();
      }
      if (action == ydlidar_ros2_driver::ScanHealth::Action::RESTART) {
        is_timeout = health.isFaulty();  // A planned restart of a parked robot is not a fault
        health.onRestart(now);
        RCLCPP_WARN(
          node->get_logger(),
          "Corrupted data: %.2f%% of points lost over the last %.0f s. Restarting the scan %s (%d of %d).",
          lost_percent, health_config.window_s, is_timeout ? "after a fault" : "while parked",
          health.restartCount(), health_config.max_restarts);
        publish_status();
        restart_begin = now;
        restart = std::async(std::launch::async, [&laser, &start]() {
          laser->turnOff();
          laser->disconnecting();
          laser = std::make_unique<CYdLidar>();
          return start(*laser);
        });
        continue;
      }
      if (health.needsRestart()) {
        RCLCPP_WARN_THROTTLE(
          node->get_logger(), *node->get_clock(), 600000,
          "Corrupted data: %.2f%% of points lost over the last %.0f s. %s", lost_percent,
          health_config.window_s,
          health.restartCount() < health_config.max_restarts ?
          "The scan restarts once the robot is parked." : "No restart left.");
      }
    } 
    else 
    {
      RCLCPP_ERROR(node->get_logger(), "Failed to get scan");
      is_timeout = true;
      publish_status();
      if(is_timeout) {
        RCLCPP_ERROR(node->get_logger(), "Timeout detected on serial data. Publishing is_timeout true.");
      }

    }
    if(!rclcpp::ok()) 
    {
      break;
    }
    if (now_s() - last_status >= STATUS_PERIOD_S) {
      publish_status();
    }
    rclcpp::spin_some(node);
    loop_rate.sleep();
  }

  RCLCPP_INFO(node->get_logger(), "[YDLIDAR INFO] Now YDLIDAR is stopping .......");
  if (restart.valid()) {
    restart.wait();
  }

  publish_status();
  if(is_timeout) {
    RCLCPP_ERROR(node->get_logger(), "Timeout detected on serial data. Publishing is_timeout true.");
  }


  laser->turnOff();
  laser->disconnecting();
  rclcpp::shutdown();

  return 0;
}
