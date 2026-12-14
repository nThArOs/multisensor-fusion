/// @file thermal_detector_node.cpp
#include "perception_ros/thermal_detector_node.hpp"

#include <cstring>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include "perception_ros/diagnostics.hpp"

namespace perception_ros {

namespace enc = sensor_msgs::image_encodings;

ThermalDetectorNode::ThermalDetectorNode(const rclcpp::NodeOptions& options)
    : Node("thermal_detector", options) {
  params_.backend = perception::computeBackendFromString(declare_parameter("backend", "auto"));
  params_.sigma_k = static_cast<float>(declare_parameter("sigma_k", 4.0));
  params_.min_abs = static_cast<float>(declare_parameter("min_temperature_k", 300.0));
  params_.min_area_px = static_cast<int>(declare_parameter("min_area_px", 4));
  resolution_ = declare_parameter("thermal_resolution", 0.01);
  pixel_sigma_ = declare_parameter("pixel_sigma", 0.7);

  backend_timer_ =
      reportBackend(*this, [this] { return detector_ ? detector_->backend() : std::string(); });
  publisher_ = create_publisher<perception_msgs::msg::BearingArray>("thermal/detections", 10);
  info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "thermal/camera_info", 10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { onCameraInfo(*msg); });
  image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      "thermal/image", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(*msg); });
}

void ThermalDetectorNode::onCameraInfo(const sensor_msgs::msg::CameraInfo& info) {
  if (detector_) return;  // intrinsèques fixes : une seule initialisation
  perception::calib::PinholeCamera camera;
  camera.fx = info.k[0];
  camera.fy = info.k[4];
  camera.cx = info.k[2];
  camera.cy = info.k[5];
  camera.width = static_cast<int>(info.width);
  camera.height = static_cast<int>(info.height);
  detector_ = std::make_unique<perception::thermal::HotspotDetector>(params_, camera);
  RCLCPP_INFO(get_logger(), "Caméra IR %dx%d, fx = %.1f px, seuillage sur %s", camera.width,
              camera.height, camera.fx, detector_->backend().c_str());
}

bool ThermalDetectorNode::decode(const sensor_msgs::msg::Image& image) {
  const std::size_t w = image.width, h = image.height;
  temperature_.resize(w * h);
  const auto row = [&](std::size_t v) { return image.data.data() + v * image.step; };

  if (image.encoding == enc::MONO16 || image.encoding == enc::TYPE_16UC1) {
    for (std::size_t v = 0; v < h; ++v) {
      for (std::size_t u = 0; u < w; ++u) {
        uint16_t raw;
        std::memcpy(&raw, row(v) + 2 * u, sizeof(raw));
        if (image.is_bigendian) raw = static_cast<uint16_t>((raw >> 8) | (raw << 8));
        temperature_[v * w + u] = static_cast<float>(raw * resolution_);
      }
    }
  } else if (image.encoding == enc::TYPE_32FC1) {
    for (std::size_t v = 0; v < h; ++v)
      std::memcpy(&temperature_[v * w], row(v), w * sizeof(float));
  } else if (image.encoding == enc::MONO8 || image.encoding == enc::TYPE_8UC1) {
    for (std::size_t v = 0; v < h; ++v)
      for (std::size_t u = 0; u < w; ++u) temperature_[v * w + u] = row(v)[u];
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Encodage non géré : %s",
                         image.encoding.c_str());
    return false;
  }
  return true;
}

void ThermalDetectorNode::onImage(const sensor_msgs::msg::Image& image) {
  if (!detector_ || !decode(image)) return;
  const auto detections = detector_->detect(temperature_.data(), static_cast<int>(image.width),
                                            static_cast<int>(image.height));

  perception_msgs::msg::BearingArray out;
  out.header = image.header;  // repère corps de la caméra (gz_frame_id)
  // Incertitude angulaire ≈ erreur du centroïde (px) / focale (px).
  out.sigma_azimuth = pixel_sigma_ / detector_->camera().fx;
  out.sigma_elevation = pixel_sigma_ / detector_->camera().fy;
  for (const auto& d : detections) {
    perception_msgs::msg::BearingDetection b;
    b.azimuth = d.azimuth;
    b.elevation = d.elevation;
    b.pixel_u = d.pixel.x();
    b.pixel_v = d.pixel.y();
    b.peak_value = d.peak_value;
    b.area_px = d.area_px;
    out.detections.push_back(b);
  }
  publisher_->publish(out);
}

}  // namespace perception_ros

RCLCPP_COMPONENTS_REGISTER_NODE(perception_ros::ThermalDetectorNode)
