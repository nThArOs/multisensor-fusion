/// @file attention_node.cpp
/// @brief Le lidar signale, la caméra orientable se tourne, un réseau de neurones confirme.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "perception_core/navigation/attention.hpp"
#include "perception_core/sync/timed_buffer.hpp"
#include "perception_msgs/msg/bearing_array.hpp"
#include "perception_msgs/msg/detection3_d_array.hpp"
#include "perception_msgs/msg/track_array.hpp"
#include "perception_ros/conversions.hpp"
#include "perception_ros/yolox_model.hpp"

namespace perception_ros {
namespace {

constexpr int kInput = 416;      // côté d'entrée de YOLOX-nano
constexpr double kHfov = 0.6;    // rad, doit suivre le capteur « ptz » du monde
constexpr double kAimed = 0.06;  // rad, erreur de tourelle acceptée
constexpr double kMatch = 0.12;  // rad, écart objet lidar / boîte caméra
constexpr int kLooks = 3;        // images examinées avant le verdict
constexpr double kGiveUp = 4.0;  // s

struct Box {
  cv::Rect rect;
  int cls;
  float score;
};

/// Sortie YOLOX brute : (dx, dy, log w, log h, objet, `classes` scores) par cellule.
std::vector<Box> detect(cv::dnn::Net& net, const cv::Mat& bgr, float min_score, int classes) {
  const float r = std::min(kInput / float(bgr.rows), kInput / float(bgr.cols));
  cv::Mat small, input(kInput, kInput, CV_8UC3, cv::Scalar(114, 114, 114));
  cv::resize(bgr, small, cv::Size(), r, r);
  small.copyTo(input(cv::Rect(0, 0, small.cols, small.rows)));
  net.setInput(cv::dnn::blobFromImage(input));
  const cv::Mat out = net.forward();

  std::vector<cv::Rect> rects;
  std::vector<float> scores;
  std::vector<int> labels;
  const float* row = out.ptr<float>();
  for (const int stride : {8, 16, 32}) {
    for (int gy = 0; gy < kInput / stride; ++gy) {
      for (int gx = 0; gx < kInput / stride; ++gx, row += 5 + classes) {
        const float* best = std::max_element(row + 5, row + 5 + classes);
        const float score = row[4] * *best;
        if (score < min_score) continue;
        const float cx = (row[0] + gx) * stride / r, cy = (row[1] + gy) * stride / r;
        const float w = std::exp(row[2]) * stride / r, h = std::exp(row[3]) * stride / r;
        rects.emplace_back(int(cx - w / 2), int(cy - h / 2), int(w), int(h));
        scores.push_back(score);
        labels.push_back(int(best - row) - 5);
      }
    }
  }
  std::vector<int> keep;
  cv::dnn::NMSBoxes(rects, scores, min_score, 0.45f, keep);
  std::vector<Box> boxes;
  for (const int i : keep) boxes.push_back({rects[i], labels[i], scores[i]});
  return boxes;
}

}  // namespace

class AttentionNode : public rclcpp::Node {
 public:
  explicit AttentionNode(const rclcpp::NodeOptions& options) : Node("attention", options) {
    const auto model = declare_parameter("model_path", std::string("/opt/msf_ai/yolox_nano.onnx"));
    // Une passe à blanc donne la forme de sortie : un modèle inadapté est refusé ici, au lieu
    // d'être décodé de travers à chaque image.
    try {
      auto net = cv::dnn::readNetFromONNX(model);
      const int size[] = {1, 3, kInput, kInput};
      net.setInput(cv::Mat(4, size, CV_32F, cv::Scalar(0)));
      const cv::Mat out = net.forward();
      const std::vector<int> shape(out.size.p, out.size.p + out.dims);
      vehicle_ = vehicleClasses(yoloxClasses(shape, kInput), readClassNames(model));
      net_ = net;
    } catch (const cv::Exception&) {
      RCLCPP_ERROR(get_logger(), "Modèle introuvable ou illisible : %s", model.c_str());
    } catch (const std::runtime_error& e) {
      RCLCPP_ERROR(get_logger(), "Modèle refusé (%s), caméra inactive : %s", model.c_str(),
                   e.what());
    }
    min_score_ = static_cast<float>(declare_parameter("min_score", 0.25));

    sightings_ = create_publisher<perception_msgs::msg::BearingArray>("turret/detections", 10);
    pan_ = create_publisher<std_msgs::msg::Float64>("turret/cmd_pan", 10);
    annotated_ = create_publisher<sensor_msgs::msg::Image>("turret/annotated", 5);
    markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("nav/markers", 5);
    const auto qos = rclcpp::SensorDataQoS();
    odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "ego/odom", 50, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          world_T_base_ = toOdometrySample(*m).world_T_base;
          has_odom_ = true;
        });
    joint_ = create_subscription<sensor_msgs::msg::JointState>(
        "turret/joint_state", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
          if (m->position.empty()) return;
          angle_ = m->position.front();
          angles_.push(toSeconds(m->header.stamp), angle_);
        });
    lidar_ = create_subscription<perception_msgs::msg::Detection3DArray>(
        "lidar/detections", qos,
        [this](perception_msgs::msg::Detection3DArray::ConstSharedPtr m) { onLidar(*m); });
    tracks_ = create_subscription<perception_msgs::msg::TrackArray>(
        "fusion/tracks", 10,
        [this](perception_msgs::msg::TrackArray::ConstSharedPtr m) { last_tracks_ = m; });
    image_ = create_subscription<sensor_msgs::msg::Image>(
        "turret/image", qos, [this](sensor_msgs::msg::Image::ConstSharedPtr m) { onImage(*m); });
  }

 private:
  double heading() const {
    return std::atan2(world_T_base_.linear()(1, 0), world_T_base_.linear()(0, 0));
  }

  /// Angle de la cible dans le repère du porteur, depuis l'axe de la tourelle.
  double bearingTo(const perception::Vec3& world) const {
    const perception::Vec3 p = world_T_base_.inverse() * world;
    return std::atan2(p.y(), p.x());
  }

  void onLidar(const perception_msgs::msg::Detection3DArray& msg) {
    if (!has_odom_) return;
    std::vector<perception::nav::Candidate> candidates;
    for (const auto& d : msg.detections) {
      perception::nav::Candidate c;
      c.position = world_T_base_ * perception::Vec3(d.centroid.x, d.centroid.y, d.centroid.z);
      c.extent = std::max(d.size.x, d.size.y);
      if (last_tracks_) {
        for (const auto& t : last_tracks_->tracks) {
          const double dist =
              std::hypot(t.position.x - c.position.x(), t.position.y - c.position.y());
          c.moving = c.moving || dist < 4.0;
        }
      }
      candidates.push_back(c);
    }
    const double now = toSeconds(msg.header.stamp);
    const auto previous = target_;
    target_ = selector_.select(candidates, world_T_base_.translation(), heading(), now);
    if (target_ && (!previous || (previous->position - target_->position).norm() > 3.0)) {
      since_ = now;
      looks_ = 0;
      best_ = 0.0;
    }
    if (target_) {
      std_msgs::msg::Float64 cmd;
      cmd.data = bearingTo(target_->position);
      pan_->publish(cmd);
    }
    publishMarkers(msg.header.stamp);
  }

  void onImage(const sensor_msgs::msg::Image& msg) {
    if (msg.encoding != "rgb8" || net_.empty()) return;
    const cv::Mat rgb(msg.height, msg.width, CV_8UC3, const_cast<uint8_t*>(msg.data.data()),
                      msg.step);
    cv::Mat bgr;
    cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
    const auto boxes = detect(net_, bgr, min_score_, static_cast<int>(vehicle_.size()));
    // La tourelle bouge : on prend son angle à l'instant de la prise de vue, pas le dernier reçu.
    const double stamp = toSeconds(msg.header.stamp);
    double angle = angle_;
    if (const auto at = angles_.interpolate(stamp, [](double a, double b, double alpha) {
          return a + alpha * std::remainder(b - a, 2.0 * M_PI);
        })) {
      angle = *at;
    }
    perception_msgs::msg::BearingArray sightings;
    sightings.header.stamp = msg.header.stamp;
    sightings.header.frame_id = "turret_base";
    sightings.sigma_azimuth = 0.03;
    sightings.sigma_elevation = 0.06;
    sightings.boresight_azimuth = angle;

    const double focal = 0.5 * msg.width / std::tan(0.5 * kHfov);
    const double now = toSeconds(msg.header.stamp);
    const double bearing = target_ ? bearingTo(target_->position) : 0.0;
    const bool aimed = target_ && std::abs(std::remainder(bearing - angle, 2 * M_PI)) < kAimed;
    for (const auto& b : boxes) {
      const bool vehicle = vehicle_[b.cls];
      cv::rectangle(bgr, b.rect, vehicle ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 200, 255), 2);
      char text[32];
      std::snprintf(text, sizeof(text), "%s %.0f%%", vehicle ? "voiture" : "autre",
                    100.0 * b.score);
      cv::putText(bgr, text, b.rect.tl() + cv::Point(0, -4), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                  cv::Scalar(255, 255, 255), 2);
      // Angle positif vers la gauche, comme le lacet ROS.
      const double u = b.rect.x + 0.5 * b.rect.width;
      const double box_bearing = angle + std::atan2(0.5 * msg.width - u, focal);
      if (vehicle) {
        perception_msgs::msg::BearingDetection d;
        d.azimuth = box_bearing;
        d.elevation = std::atan2(0.5 * msg.height - (b.rect.y + 0.5 * b.rect.height), focal);
        d.vehicle_score = b.score;
        sightings.detections.push_back(d);
      }
      if (aimed && vehicle && std::abs(std::remainder(box_bearing - bearing, 2 * M_PI)) < kMatch) {
        best_ = std::max(best_, double(b.score));
      }
    }
    if (target_) {
      looks_ += aimed ? 1 : 0;
      if (looks_ >= kLooks || now - since_ > kGiveUp) {
        const char* label = best_ > 0.0 ? "voiture" : target_->extent > 6.0 ? "mur" : "obstacle";
        selector_.report(label, best_, now);
        RCLCPP_INFO(get_logger(), "%s a %.0f m (camera %.0f%%, confiance %.0f%%)", label,
                    (target_->position - world_T_base_.translation()).head<2>().norm(),
                    100.0 * best_, 100.0 * selector_.verdicts().back().belief);
        target_.reset();
      }
    }

    sightings_->publish(sightings);

    cv::Mat out_rgb;
    cv::cvtColor(bgr, out_rgb, cv::COLOR_BGR2RGB);
    sensor_msgs::msg::Image out = msg;
    out.step = out_rgb.cols * 3;
    out.data.assign(out_rgb.data, out_rgb.data + out_rgb.total() * 3);
    annotated_->publish(out);
  }

  void publishMarkers(const builtin_interfaces::msg::Time& stamp) {
    using visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray array;
    Marker clear;
    clear.action = Marker::DELETEALL;
    array.markers.push_back(clear);
    int id = 0;
    for (const auto& v : selector_.verdicts()) {
      Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = "odom";
      m.ns = "verdicts";
      m.id = id++;
      m.type = Marker::TEXT_VIEW_FACING;
      m.pose.position.x = v.position.x();
      m.pose.position.y = v.position.y();
      m.pose.position.z = v.position.z() + 3.0;
      m.scale.z = 1.2;
      const bool car = v.label == "voiture";
      m.color.r = car ? 0.2f : 1.0f;
      m.color.g = car ? 1.0f : 0.6f;
      m.color.b = 0.2f;
      m.color.a = 1.0f;
      char text[40];
      std::snprintf(text, sizeof(text), "%s %.0f%%", v.label.c_str(), 100.0 * v.belief);
      m.text = text;
      array.markers.push_back(m);
    }
    markers_->publish(array);
  }

  cv::dnn::Net net_;
  std::vector<bool> vehicle_;  ///< par classe du modèle
  perception::sync::TimedBuffer<double> angles_{5.0};
  rclcpp::Publisher<perception_msgs::msg::BearingArray>::SharedPtr sightings_;
  float min_score_{0.25f};
  perception::nav::AttentionSelector selector_;
  std::optional<perception::nav::Candidate> target_;
  perception::Pose world_T_base_{perception::Pose::Identity()};
  bool has_odom_{false};
  double angle_{0.0}, since_{0.0}, best_{0.0};
  int looks_{0};
  perception_msgs::msg::TrackArray::ConstSharedPtr last_tracks_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pan_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_;
  rclcpp::Subscription<perception_msgs::msg::Detection3DArray>::SharedPtr lidar_;
  rclcpp::Subscription<perception_msgs::msg::TrackArray>::SharedPtr tracks_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_;
};

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::AttentionNode)
