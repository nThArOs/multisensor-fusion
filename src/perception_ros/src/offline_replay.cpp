/// @file offline_replay.cpp
/// @brief Rejoue un bag à travers la détection lidar et la fusion, dans un seul fil.
///
/// Les messages sont traités dans l'ordre du bag et l'horloge est celle de /clock : deux rejeux du
/// même bag donnent le même fichier, ce que `ros2 bag play` avec des processus séparés ne garantit
/// pas. Sortie : une ligne JSON par instant (pistes, vérité terrain, odométrie, visibilité).
///
/// Usage : offline_replay bag sortie.jsonl [--tf repère x y z lacet]... [--ros-args ...]
///
/// Défauts embarqués injectables, à graine fixe donc reproductibles : `--drop p` perd une part des
/// messages capteurs, `--latency s` et `--jitter s` les retardent, `--skew` déforme le nuage
/// comme un lidar tournant en mouvement (le nuage Gazebo est instantané).

#include <array>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <vector>

#include "perception_core/lidar/sweep_motion.hpp"
#include "perception_core/sync/ego_motion.hpp"
#include "perception_ros/conversions.hpp"
#include "perception_ros/fusion_tracker_node.hpp"
#include "perception_ros/lidar_detector_node.hpp"

namespace {

using perception_ros::FusionTrackerNode;

template <typename T>
std::shared_ptr<T> decode(const rclcpp::SerializedMessage& serialized) {
  auto msg = std::make_shared<T>();
  rclcpp::Serialization<T>().deserialize_message(&serialized, msg.get());
  return msg;
}

/// Visibilité d'un objet : points lidar au-dessus du sol à moins de 2 m de sa position réelle.
int pointsOn(const std::vector<perception::PointXYZI>& cloud, const perception::Pose& base_T_lidar,
             const perception::Vec3& object_in_base) {
  int count = 0;
  for (const auto& p : cloud) {
    const perception::Vec3 q = base_T_lidar * perception::Vec3(p.x, p.y, p.z);
    if (q.z() > 0.35 && (q - object_in_base).head<2>().squaredNorm() < 4.0) ++count;
  }
  return count;
}

constexpr double kScanPeriod = 0.1;  // s, lidar à 10 Hz

/// Déforme le nuage instantané de Gazebo comme un lidar tournant sur un porteur en mouvement.
void skew(sensor_msgs::msg::PointCloud2& msg, const perception::sync::EgoMotion& ego,
          const perception::Pose& base_T_lidar) {
  const perception::lidar::SweepMotion motion([&ego](perception::Time t) { return ego.poseAt(t); },
                                              perception_ros::toSeconds(msg.header.stamp),
                                              kScanPeriod, base_T_lidar);
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    if (!std::isfinite(*x) || !std::isfinite(*y)) continue;
    const perception::Vec3 p = motion.distort({*x, *y, *z});
    *x = static_cast<float>(p.x());
    *y = static_cast<float>(p.y());
    *z = static_cast<float>(p.z());
  }
}

void writeTracks(std::ofstream& out, double published,
                 const perception_msgs::msg::TrackArray& msg) {
  // Deux instants : celui où les pistes sont disponibles, et celui des données qu'elles décrivent.
  out << "{\"tracks\":[" << published << "," << perception_ros::toSeconds(msg.header.stamp) << ",[";
  const char* separator = "";
  for (const auto& t : msg.tracks) {
    out << separator << "[" << t.id << "," << t.position.x << "," << t.position.y << ","
        << t.velocity.x << "," << t.velocity.y << "," << t.vehicle_probability;
    // Covariance en 2D seulement : [px py] puis le croisé position-vitesse, puis [vx vy].
    for (const int i : {0, 1, 6, 7, 3, 4, 9, 10, 18, 19, 24, 25, 21, 22, 27, 28}) {
      out << "," << t.covariance[i];
    }
    out << "]";
    separator = ",";
  }
  out << "]]}\n";
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() < 3) {
    RCLCPP_ERROR(rclcpp::get_logger("offline_replay"),
                 "usage : offline_replay bag sortie.jsonl [--tf repère x y z lacet]...");
    return 1;
  }

  const rclcpp::NodeOptions options;
  auto lidar = std::make_shared<perception_ros::LidarDetectorNode>(options);
  auto fusion = std::make_shared<FusionTrackerNode>(options);

  std::map<std::string, perception::Pose> extrinsics;
  double drop = 0.0, latency = 0.0, jitter = 0.0;
  bool distort = false;
  for (std::size_t i = 3; i < args.size(); ++i) {
    if (args[i] == "--skew") {
      distort = true;
      continue;
    }
    if (args[i] == "--drop" || args[i] == "--latency" || args[i] == "--jitter") {
      if (i + 1 >= args.size()) return 1;
      (args[i] == "--drop"      ? drop
       : args[i] == "--latency" ? latency
                                : jitter) = std::stod(args[i + 1]);
      ++i;
      continue;
    }
    if (args[i] != "--tf" || i + 5 >= args.size()) return 1;
    perception::Pose pose = perception::Pose::Identity();
    pose.translation() =
        perception::Vec3(std::stod(args[i + 2]), std::stod(args[i + 3]), std::stod(args[i + 4]));
    pose.linear() =
        Eigen::AngleAxisd(std::stod(args[i + 5]), perception::Vec3::UnitZ()).toRotationMatrix();
    extrinsics.emplace(args[i + 1], pose);
    lidar->extrinsics().set(args[i + 1], pose);
    fusion->extrinsics().set(args[i + 1], pose);
    i += 5;
  }

  std::ofstream out(args[2]);
  out.precision(10);
  rosbag2_cpp::Reader reader;
  reader.open(args[1]);

  std::map<std::string, perception::Vec3> truth;
  std::optional<perception::Pose> world_T_base;
  std::vector<perception::PointXYZI> cloud;
  double now = 0.0, next_step = 0.0;
  const auto step = [&](double t) {
    if (const auto tracks = fusion->step(t)) writeTracks(out, t, *tracks);
  };

  // Transmission simulée : perte, puis retard avant que le message n'atteigne son nœud.
  perception::sync::EgoMotion ego;
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  std::multimap<double, std::function<void()>> in_flight;
  std::map<std::string, double> last_delivery;  // un sujet ne se double pas lui-même
  const auto transmit = [&](const std::string& topic, std::function<void()> deliver) {
    if (drop > 0 && uniform(rng) < drop) return;
    if (latency <= 0 && jitter <= 0) return deliver();
    double& last = last_delivery[topic];
    last = std::max(last, now + latency + jitter * uniform(rng));
    in_flight.emplace(last, std::move(deliver));
  };
  const auto deliverDue = [&](double t) {
    while (!in_flight.empty() && in_flight.begin()->first <= t) {
      in_flight.begin()->second();
      in_flight.erase(in_flight.begin());
    }
  };

  while (reader.has_next()) {
    const auto bag_message = reader.read_next();
    const std::string& topic = bag_message->topic_name;
    const rclcpp::SerializedMessage serialized(*bag_message->serialized_data);

    if (topic == "/clock") {
      const auto msg = decode<rosgraph_msgs::msg::Clock>(serialized);
      now = perception_ros::toSeconds(msg->clock);
      deliverDue(now);
      if (now >= next_step) {
        step(now);
        next_step = now + 1.0 / 30.0;
      }
    } else if (topic == "/ego/odom") {
      const auto msg = decode<nav_msgs::msg::Odometry>(serialized);
      lidar->addOdometry(*msg);
      fusion->addOdometry(*msg);
      const auto odom = perception_ros::toOdometrySample(*msg);
      world_T_base = odom.world_T_base;
      ego.addOdometry(odom.stamp, odom.world_T_base, odom.velocity_world);
      out << "{\"odom\":[" << odom.stamp << "," << world_T_base->translation().x() << ","
          << world_T_base->translation().y() << "]}\n";
    } else if (topic == "/imu") {
      fusion->addImu(*decode<sensor_msgs::msg::Imu>(serialized));
    } else if (topic == "/lidar/points") {
      const auto msg = decode<sensor_msgs::msg::PointCloud2>(serialized);
      const auto mount = extrinsics.find(msg->header.frame_id);
      if (distort && mount != extrinsics.end()) skew(*msg, ego, mount->second);
      transmit(topic, [&lidar, &fusion, msg] {
        if (auto detections = lidar->process(*msg)) {
          fusion->addLidar(std::make_shared<FusionTrackerNode::LidarMsg>(std::move(*detections)));
        }
      });
      if (world_T_base && mount != extrinsics.end()) {
        perception_ros::toPointCloud(*msg, cloud);
        for (const auto& [name, position] : truth) {
          out << "{\"seen\":[\"" << name << "\"," << perception_ros::toSeconds(msg->header.stamp)
              << "," << pointsOn(cloud, mount->second, world_T_base->inverse() * position)
              << "]}\n";
        }
      }
    } else if (topic == "/radar/scan") {
      transmit(topic, [&fusion, m = decode<FusionTrackerNode::RadarMsg>(serialized)] {
        fusion->addRadar(m);
      });
    } else if (topic == "/thermal/detections") {
      transmit(topic, [&fusion, m = decode<FusionTrackerNode::ThermalMsg>(serialized)] {
        fusion->addThermal(m);
      });
    } else if (topic == "/turret/detections") {
      transmit(topic, [&fusion, m = decode<FusionTrackerNode::ThermalMsg>(serialized)] {
        fusion->addCamera(m);
      });
    } else if (topic == "/gt/poses") {
      // Le message doit survivre à la boucle : itérer sur un membre d'un temporaire le détruirait.
      const auto msg = decode<tf2_msgs::msg::TFMessage>(serialized);
      for (const auto& t : msg->transforms) {
        const auto& name = t.child_frame_id;
        if (name.rfind("target", 0) != 0 && name.rfind("reflector", 0) != 0) continue;
        const auto& p = t.transform.translation;
        truth[name] = perception::Vec3(p.x, p.y, p.z);
        out << "{\"truth\":[\"" << name << "\"," << perception_ros::toSeconds(t.header.stamp) << ","
            << p.x << "," << p.y << "]}\n";
      }
    }
  }
  deliverDue(now + 10.0);
  // Libère les scans encore en attente, sans avancer davantage : la fusion périme les pistes sur
  // son horloge, un saut de 10 s viderait le dernier instant.
  step(now + fusion->get_parameter("latency_window").as_double());
  rclcpp::shutdown();
  return 0;
}
