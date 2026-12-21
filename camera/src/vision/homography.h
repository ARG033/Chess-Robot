#ifndef CHESS_ROBOT_VISION_HOMOGRAPHY_H
#define CHESS_ROBOT_VISION_HOMOGRAPHY_H

#include <stdint.h>

#include "vision_config.h"

namespace chess_robot {
namespace vision {

// Exact 3x3 2D projective homography mapping between canonical 8x8 board
// coordinates (u, v) in [0, 8] x [0, 8] and image pixel coordinates (px, py).
// Pure C++17 — zero <Arduino.h> or <esp_camera.h> dependencies.
class Homography {
 public:
  // Computes H and H^-1 from 4 outer board corners plus rotation & mirroring.
  // Rejects degenerate, collinear, non-convex/bowtie quads, or invalid rotations.
  bool compute(const BoardCorners& corners,
               uint16_t rotation_deg = 0,
               bool mirror_x = false,
               bool mirror_y = false);

  bool compute(const VisionConfig& cfg);

  bool isValid() const { return valid_; }

  // Maps canonical board coordinates (u, v) in [0, 8] to pixel coordinates.
  bool boardToPixel(float u, float v, float& out_px, float& out_py) const;

  // Maps a square (file: 0..7 for a..h, rank: 0..7 for 1..8) and local offset
  // (local_u, local_v) in [0, 1] to pixel coordinates.
  bool squareToPixel(uint8_t file,
                     uint8_t rank,
                     float local_u,
                     float local_v,
                     float& out_px,
                     float& out_py) const;

  // Maps cell index (a1=0..h1=7, a2=8..h8=63) and local offset to pixel coords.
  bool cellIndexToPixel(uint8_t cell_idx,
                        float local_u,
                        float local_v,
                        float& out_px,
                        float& out_py) const;

  // Inverse maps image pixel coordinates back to canonical board coordinates.
  bool pixelToBoard(float px, float py, float& out_u, float& out_v) const;

  uint16_t rotationDeg() const { return rotation_deg_; }
  bool mirrorX() const { return mirror_x_; }
  bool mirrorY() const { return mirror_y_; }

 private:
  void boardToQuad(float u, float v, double& out_su, double& out_sv) const;
  void quadToBoard(double su, double sv, float& out_u, float& out_v) const;

  bool valid_ = false;
  uint16_t rotation_deg_ = 0;
  bool mirror_x_ = false;
  bool mirror_y_ = false;
  double h_[9] = {};      // Unit quad -> pixel
  double h_inv_[9] = {};  // Pixel -> unit quad
};

}  // namespace vision
}  // namespace chess_robot

#endif  // CHESS_ROBOT_VISION_HOMOGRAPHY_H
