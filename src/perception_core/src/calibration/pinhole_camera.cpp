/// @file pinhole_camera.cpp
#include "perception_core/calibration/pinhole_camera.hpp"

#include <cmath>
#include <limits>

namespace perception::calib {

Mat3 bodyToOpticalRotation() {
  Mat3 r;
  // x_opt = -y_corps, y_opt = -z_corps, z_opt = x_corps
  r << 0, -1, 0,  //
      0, 0, -1,   //
      1, 0, 0;
  return r;
}

PinholeCamera PinholeCamera::fromHorizontalFov(int width, int height, double hfov_rad) {
  PinholeCamera c;
  c.width = width;
  c.height = height;
  c.fx = c.fy = 0.5 * width / std::tan(0.5 * hfov_rad);
  c.cx = 0.5 * width;
  c.cy = 0.5 * height;
  return c;
}

std::optional<Vec2> PinholeCamera::project(const Vec3& point_body) const {
  const Vec3 p = bodyToOpticalRotation() * point_body;
  if (p.z() <= 1e-6) return std::nullopt;
  const Vec2 px(fx * p.x() / p.z() + cx, fy * p.y() / p.z() + cy);
  const bool inside = px.x() >= 0 && px.y() >= 0 && px.x() < width && px.y() < height;
  return inside ? std::optional<Vec2>(px) : std::nullopt;
}

Vec3 PinholeCamera::bearing(const Vec2& pixel) const {
  const Vec3 ray_optical((pixel.x() - cx) / fx, (pixel.y() - cy) / fy, 1.0);
  return (bodyToOpticalRotation().transpose() * ray_optical).normalized();
}

double meanReprojectionError(const PinholeCamera& camera, const Pose& cam_T_points,
                             const std::vector<Vec3>& points, const std::vector<Vec2>& pixels) {
  double sum = 0;
  std::size_t n = 0;
  for (std::size_t i = 0; i < points.size() && i < pixels.size(); ++i) {
    if (const auto px = camera.project(cam_T_points * points[i])) {
      sum += (*px - pixels[i]).norm();
      ++n;
    }
  }
  return n ? sum / static_cast<double>(n) : std::numeric_limits<double>::infinity();
}

}  // namespace perception::calib
