#ifndef CHESS_ROBOT_CAM_CONFIG_STORE_H
#define CHESS_ROBOT_CAM_CONFIG_STORE_H

#include "src/vision/vision_config.h"

namespace chess_robot {
namespace cam {

// ESP32 NVS (Preferences) persistence for calibrated camera corners,
// orientation, and HSV/chroma thresholds.
// Uses a magic number, version, and FNV-1a checksum to reject corrupt blobs.
class CamConfigStore {
 public:
  bool load(vision::VisionConfig& out_cfg);
  bool save(const vision::VisionConfig& cfg);
  bool reset();
};

}  // namespace cam
}  // namespace chess_robot

#endif  // CHESS_ROBOT_CAM_CONFIG_STORE_H
