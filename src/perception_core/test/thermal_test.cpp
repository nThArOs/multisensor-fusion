/// @file thermal_test.cpp
/// @brief Tests de la détection infrarouge.
#include <gtest/gtest.h>

#include <algorithm>
#include <random>

#include "perception_core/thermal/hotspot_detector.hpp"

using namespace perception;
using namespace perception::thermal;

TEST(HotspotDetector, FindsHotSpotsAndBearings) {
  const int w = 320, h = 240;
  std::vector<float> image(w * h);
  std::mt19937 rng(6);
  std::normal_distribution<float> background(290.f, 0.5f);  // fond à 290 K
  for (auto& v : image) v = background(rng);
  const auto add_blob = [&](int cu, int cv) {
    for (int v = cv - 2; v <= cv + 2; ++v)
      for (int u = cu - 2; u <= cu + 2; ++u) image[v * w + u] = 330.f;
  };
  add_blob(100, 120);
  add_blob(250, 60);

  HotspotParams params;
  params.min_abs = 300.f;
  HotspotDetector detector(params, calib::PinholeCamera::fromHorizontalFov(w, h, 1.0));
  auto detections = detector.detect(image.data(), w, h);
  ASSERT_EQ(detections.size(), 2u);
  std::sort(detections.begin(), detections.end(),
            [](const auto& a, const auto& b) { return a.pixel.x() < b.pixel.x(); });

  EXPECT_NEAR(detections[0].pixel.x(), 100.5, 0.5);
  EXPECT_NEAR(detections[0].pixel.y(), 120.5, 0.5);
  EXPECT_EQ(detections[0].area_px, 25);
  EXPECT_GT(detections[0].azimuth, 0.0);    // à gauche du centre optique
  EXPECT_LT(detections[1].azimuth, 0.0);    // à droite
  EXPECT_GT(detections[1].elevation, 0.0);  // au-dessus
  EXPECT_GE(detector.lastThreshold(), 300.f);
}

TEST(HotspotDetector, IgnoresIsolatedPixels) {
  const int w = 64, h = 64;
  std::vector<float> image(w * h, 290.f);
  image[10 * w + 10] = 350.f;  // pixel chaud isolé (bruit)
  HotspotParams params;
  params.min_abs = 300.f;
  HotspotDetector detector(params, calib::PinholeCamera::fromHorizontalFov(w, h, 1.0));
  EXPECT_TRUE(detector.detect(image.data(), w, h).empty());
}

TEST(ThresholdBackend, CpuThresholdIsMeanPlusKSigma) {
  const std::vector<float> image{0, 0, 0, 0, 10, 10, 10, 10};  // moyenne 5, écart-type 5
  std::vector<std::uint8_t> mask(image.size());
  CpuThresholdBackend backend;
  EXPECT_NEAR(backend.apply(image.data(), 8, 1.0f, 0.0f, mask.data()), 10.0f, 1e-5);
  EXPECT_NEAR(backend.apply(image.data(), 8, 0.5f, 0.0f, mask.data()), 7.5f, 1e-5);
  EXPECT_EQ(mask[4], 1);
  EXPECT_EQ(mask[0], 0);
}
