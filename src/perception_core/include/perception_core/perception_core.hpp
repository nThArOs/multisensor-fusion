/// @file perception_core.hpp
/// @brief En-tête parapluie : inclut toute l'API publique de perception_core.
#pragma once

#include "perception_core/calibration/extrinsic_calibrator.hpp"
#include "perception_core/calibration/pinhole_camera.hpp"
#include "perception_core/calibration/rigid_registration.hpp"
#include "perception_core/calibration/time_offset.hpp"
#include "perception_core/common/compute_backend.hpp"
#include "perception_core/common/geometry.hpp"
#include "perception_core/common/sensor_data.hpp"
#include "perception_core/common/types.hpp"
#include "perception_core/gpu/device.hpp"
#include "perception_core/lidar/lidar_detector.hpp"
#include "perception_core/radar/radar_model.hpp"
#include "perception_core/radar/radar_simulator.hpp"
#include "perception_core/sync/ego_motion.hpp"
#include "perception_core/sync/reorder_buffer.hpp"
#include "perception_core/thermal/hotspot_detector.hpp"
#include "perception_core/tracking/multi_target_tracker.hpp"
