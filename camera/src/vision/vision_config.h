#ifndef CHESS_ROBOT_VISION_CONFIG_H
#define CHESS_ROBOT_VISION_CONFIG_H

#include <stddef.h>
#include <stdint.h>

namespace chess_robot {
namespace vision {

// Pure C++17 overhead vision configuration.
// ZERO <Arduino.h> or <esp_camera.h> dependencies.

constexpr uint16_t kDefaultFrameWidth  = 320;
constexpr uint16_t kDefaultFrameHeight = 240;
constexpr size_t   kBoardCells         = 64;   // Order: a1=0..h1=7, a2=8..h8=63
constexpr uint8_t  kMaxConsensusFrames = 5;

struct Point2f {
  float x = 0.0f;
  float y = 0.0f;
};

// Four outer corners of the 8x8 playing grid in pixel coordinates.
// Canonical order (before rotation/mirror):
//   c[0] = (0, 0) [a1 corner]
//   c[1] = (8, 0) [h1 corner]
//   c[2] = (8, 8) [h8 corner]
//   c[3] = (0, 8) [a8 corner]
struct BoardCorners {
  Point2f c[4] = {
      {60.0f,  20.0f},
      {260.0f, 20.0f},
      {260.0f, 220.0f},
      {60.0f,  220.0f}
  };
};

// HSV threshold band:
//   hue: 0..359 degrees (wrap-around supported when hue_min > hue_max)
//   sat: 0..255
//   val: 0..255
struct HueRange {
  uint16_t hue_min = 0;
  uint16_t hue_max = 359;
  uint8_t  sat_min = 0;
  uint8_t  val_min = 0;
  uint8_t  val_max = 255;

  bool contains(uint16_t h, uint8_t s, uint8_t v) const {
    if (s < sat_min || v < val_min || v > val_max) {
      return false;
    }
    if (hue_min <= hue_max) {
      return h >= hue_min && h <= hue_max;
    }
    // Wrap-around across 0/360 (e.g. 340..20)
    return h >= hue_min || h <= hue_max;
  }
};

struct ColorThresholds {
  // Piece token color bands (defaults tuned for strong Magenta & Orange tokens;
  // refine under actual 12 V board illumination using CAL_STATS).
  HueRange magenta{275, 345, 60, 40, 245};
  HueRange orange{8, 48, 75, 50, 245};

  // Specular glare highlight rejection (bright, washed-out pixels).
  uint8_t glare_val_min = 242;
  uint8_t glare_sat_max = 35;

  // High-saturation pixels that match neither Magenta nor Orange (e.g. hand/object occlusion).
  uint8_t foreign_sat_min = 85;
  uint8_t foreign_val_min = 35;

  // Inner-patch sampling inside each square [margin, 1 - margin].
  float   patch_margin = 0.20f;
  uint8_t patch_grid_n = 7;  // 7x7 = 49 samples per square

  // Classification decision ratios.
  float min_valid_frac       = 0.50f;  // Below this (heavy glare/OOB) -> '?'
  float piece_min_color_frac = 0.28f;  // Minimum M or O fraction to declare a piece
  float empty_max_color_frac = 0.12f;  // Maximum M+O fraction to declare empty '.'
  float max_foreign_sat_frac = 0.35f;  // High foreign saturation -> '?'
  float dominance_ratio      = 2.5f;   // Winning color must beat rival by this ratio
};

struct VisionConfig {
  BoardCorners    corners;
  uint16_t        rotation_deg        = 0;      // 0, 90, 180, 270
  bool            mirror_x            = false;
  bool            mirror_y            = false;
  ColorThresholds thresholds;
  uint8_t         consensus_frames    = 3;      // 1..kMaxConsensusFrames
  uint8_t         min_consensus_agree = 3;      // 1..consensus_frames
  bool            calibrated          = false;
};

}  // namespace vision
}  // namespace chess_robot

#endif  // CHESS_ROBOT_VISION_CONFIG_H
