// Replays a recording's /odom and /imu/data_raw through our EKF, every
// reading in stamp order as robot_ekf_node releases them, and prints the pose
// at each wheel reading as CSV: stamp_s,x_m,y_m,yaw_rad. For trying EKF
// changes on recorded drives, scored by tools/end_pose_errors.py or
// tools/standing_drift.py.
// Usage: ros2 run robot_ekf ekf_replay <bag dir> > <csv>

#include <algorithm>
#include <cstdio>
#include <string>
#include <variant>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/time.hpp"
#include "robot_ekf/ekf.hpp"
#include "robot_ekf/readings_from_messages.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_storage/storage_filter.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace {

using robot_ekf::Ekf;
using robot_ekf::GyroReading;
using robot_ekf::WheelReading;

struct Reading {
  double stamp_s;
  std::variant<WheelReading, GyroReading> value;
};

template <typename Message>
Message deserialized(const rosbag2_storage::SerializedBagMessage& recorded) {
  const rclcpp::SerializedMessage serialized(*recorded.serialized_data);
  Message message;
  rclcpp::Serialization<Message>().deserialize_message(&serialized, &message);
  return message;
}

std::vector<Reading> readings_in_stamp_order(const std::string& bag_path) {
  rosbag2_cpp::Reader reader;
  reader.open(bag_path);
  rosbag2_storage::StorageFilter filter;
  filter.topics = {"/odom", "/imu/data_raw"};
  reader.set_filter(filter);
  std::vector<Reading> readings;
  while (reader.has_next()) {
    const auto recorded = reader.read_next();
    if (recorded->topic_name == "/odom") {
      const auto odom = deserialized<nav_msgs::msg::Odometry>(*recorded);
      readings.push_back({rclcpp::Time(odom.header.stamp).seconds(),
                          robot_ekf::wheel_reading(odom)});
    } else {
      const auto imu = deserialized<sensor_msgs::msg::Imu>(*recorded);
      readings.push_back({rclcpp::Time(imu.header.stamp).seconds(),
                          robot_ekf::gyro_reading(imu)});
    }
  }
  std::ranges::stable_sort(readings, {}, &Reading::stamp_s);
  return readings;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "Usage: ekf_replay <bag dir> > <csv>\n");
    return 1;
  }
  Ekf ekf(robot_ekf::kProcessNoise, robot_ekf::kInitialGyroBiasSpreadRadps);
  std::printf("stamp_s,x_m,y_m,yaw_rad\n");
  for (const Reading& reading : readings_in_stamp_order(argv[1])) {
    ekf.predict_to(reading.stamp_s);
    if (const auto* gyro = std::get_if<GyroReading>(&reading.value)) {
      ekf.update_gyro(*gyro);
      continue;
    }
    ekf.update_wheels(std::get<WheelReading>(reading.value));
    const Ekf::Vector& s = ekf.state();
    std::printf("%.6f,%.6f,%.6f,%.6f\n", reading.stamp_s, s(Ekf::kX),
                s(Ekf::kY), s(Ekf::kYaw));
  }
  return 0;
}
