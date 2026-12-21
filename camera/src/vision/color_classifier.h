#ifndef CHESS_ROBOT_VISION_COLOR_CLASSIFIER_H
#define CHESS_ROBOT_VISION_COLOR_CLASSIFIER_H

#include <stdint.h>

#include "homography.h"
#include "vision_config.h"

namespace chess_robot {
namespace vision {

// Pure C++17 big-endian RGB565 color classifier and grid overlay renderer.
// Matches OV2640 PIXFORMAT_RGB565 native big-endian byte order.
// ZERO <Arduino.h>, <esp_camera.h>, or dynamic heap allocation.

struct Hsv {
  uint16_t h = 0;  // 0..359 degrees
  uint8_t  s = 0;  // 0..255
  uint8_t  v = 0;  // 0..255
};

void unpackRgb565BE(uint8_t hi, uint8_t lo, uint8_t& r, uint8_t& g, uint8_t& b);
void packRgb565BE(uint8_t r, uint8_t g, uint8_t b, uint8_t& out_hi, uint8_t& out_lo);
Hsv rgbToHsv(uint8_t r, uint8_t g, uint8_t b);

struct SquareStats {
  char     label = '?';
  uint8_t  confidence = 0;
  uint8_t  mean_r = 0;
  uint8_t  mean_g = 0;
  uint8_t  mean_b = 0;
  uint16_t mean_h = 0;
  uint8_t  mean_s = 0;
  uint8_t  mean_v = 0;
  uint16_t total_samples = 0;
  uint16_t valid_samples = 0;
  uint16_t glare_samples = 0;
  uint16_t magenta_samples = 0;
  uint16_t orange_samples = 0;
  uint16_t foreign_sat_samples = 0;
};

struct BoardClassification {
  char        cells[kBoardCells + 1] = {};
  uint8_t     min_confidence = 0;
  uint8_t     unknown_count = 0;
  bool        ok = false;
  SquareStats squares[kBoardCells] = {};
};

// Classifies one big-endian RGB565 frame into 64 cell labels ('.', 'M', 'O', '?')
// and computes per-square stats plus overall minimum confidence (0..100).
bool classifyFrameRgb565BE(const uint8_t* rgb565_be,
                           uint16_t width,
                           uint16_t height,
                           const Homography& homography,
                           const ColorThresholds& thresh,
                           BoardClassification& out);

// Combines 1..kMaxConsensusFrames frame classifications by per-square voting.
// A square accepts '.', 'M', or 'O' only if its vote count >= min_agree;
// otherwise it is marked '?' with confidence 0.
bool combineMultiFrameConsensus(const BoardClassification* frames,
                                uint8_t frame_count,
                                uint8_t min_agree,
                                BoardClassification& out);

// Draws the calibrated 9x9 grid, yellow outer border, patch-center dots, and
// color-coded 4-corner crosshairs (a1=Green, h1=Red, h8=Blue, a8=White)
// directly onto a big-endian RGB565 frame buffer (for CAL_SNAP inspection).
void drawGridOverlayRgb565BE(uint8_t* rgb565_be,
                             uint16_t width,
                             uint16_t height,
                             const Homography& homography,
                             float patch_margin = 0.20f);

}  // namespace vision
}  // namespace chess_robot

#endif  // CHESS_ROBOT_VISION_COLOR_CLASSIFIER_H
