#include "homography.h"

#include <cmath>

namespace chess_robot {
namespace vision {
namespace {

bool isValidRotation(uint16_t deg) {
  return deg == 0 || deg == 90 || deg == 180 || deg == 270;
}

double edgeCross(const Point2f& a, const Point2f& b, const Point2f& c) {
  const double abx = static_cast<double>(b.x) - static_cast<double>(a.x);
  const double aby = static_cast<double>(b.y) - static_cast<double>(a.y);
  const double bcx = static_cast<double>(c.x) - static_cast<double>(b.x);
  const double bcy = static_cast<double>(c.y) - static_cast<double>(b.y);
  return abx * bcy - aby * bcx;
}

bool isStrictlyConvexQuad(const BoardCorners& corners) {
  constexpr double kMinCross = 1.0;  // Avoid near-collinear / tiny degenerate quads
  int sign = 0;
  for (int i = 0; i < 4; ++i) {
    const double cr = edgeCross(corners.c[i],
                                corners.c[(i + 1) % 4],
                                corners.c[(i + 2) % 4]);
    if (!std::isfinite(cr) || std::fabs(cr) < kMinCross) {
      return false;
    }
    const int cur_sign = (cr > 0.0) ? 1 : -1;
    if (sign == 0) {
      sign = cur_sign;
    } else if (cur_sign != sign) {
      return false;
    }
  }
  return true;
}

bool invert3x3(const double m[9], double inv[9]) {
  const double c00 = m[4] * m[8] - m[5] * m[7];
  const double c01 = m[5] * m[6] - m[3] * m[8];
  const double c02 = m[3] * m[7] - m[4] * m[6];

  const double det = m[0] * c00 + m[1] * c01 + m[2] * c02;
  if (!std::isfinite(det) || std::fabs(det) < 1e-9) {
    return false;
  }
  const double inv_det = 1.0 / det;

  inv[0] = c00 * inv_det;
  inv[1] = (m[2] * m[7] - m[1] * m[8]) * inv_det;
  inv[2] = (m[1] * m[5] - m[2] * m[4]) * inv_det;

  inv[3] = c01 * inv_det;
  inv[4] = (m[0] * m[8] - m[2] * m[6]) * inv_det;
  inv[5] = (m[2] * m[3] - m[0] * m[5]) * inv_det;

  inv[6] = c02 * inv_det;
  inv[7] = (m[1] * m[6] - m[0] * m[7]) * inv_det;
  inv[8] = (m[0] * m[4] - m[1] * m[3]) * inv_det;
  return true;
}

}  // namespace

bool Homography::compute(const BoardCorners& corners,
                         uint16_t rotation_deg,
                         bool mirror_x,
                         bool mirror_y) {
  valid_ = false;

  if (!isValidRotation(rotation_deg)) {
    return false;
  }
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(corners.c[i].x) || !std::isfinite(corners.c[i].y)) {
      return false;
    }
  }
  if (!isStrictlyConvexQuad(corners)) {
    return false;
  }

  const double x0 = static_cast<double>(corners.c[0].x);
  const double y0 = static_cast<double>(corners.c[0].y);
  const double x1 = static_cast<double>(corners.c[1].x);
  const double y1 = static_cast<double>(corners.c[1].y);
  const double x2 = static_cast<double>(corners.c[2].x);
  const double y2 = static_cast<double>(corners.c[2].y);
  const double x3 = static_cast<double>(corners.c[3].x);
  const double y3 = static_cast<double>(corners.c[3].y);

  const double dx1 = x1 - x2;
  const double dx2 = x3 - x2;
  const double dx3 = x0 - x1 + x2 - x3;
  const double dy1 = y1 - y2;
  const double dy2 = y3 - y2;
  const double dy3 = y0 - y1 + y2 - y3;

  const double det = dx1 * dy2 - dx2 * dy1;
  if (!std::isfinite(det) || std::fabs(det) < 1e-6) {
    return false;
  }

  const double g = (dx3 * dy2 - dx2 * dy3) / det;
  const double h = (dx1 * dy3 - dx3 * dy1) / det;

  // Denominator w(su, sv) = g*su + h*sv + 1 must remain strictly positive
  // at all four corners of the unit quad.
  if (!std::isfinite(g) || !std::isfinite(h) ||
      (1.0 + g) <= 1e-4 || (1.0 + h) <= 1e-4 || (1.0 + g + h) <= 1e-4) {
    return false;
  }

  h_[0] = x1 - x0 + g * x1;
  h_[1] = x3 - x0 + h * x3;
  h_[2] = x0;
  h_[3] = y1 - y0 + g * y1;
  h_[4] = y3 - y0 + h * y3;
  h_[5] = y0;
  h_[6] = g;
  h_[7] = h;
  h_[8] = 1.0;

  if (!invert3x3(h_, h_inv_)) {
    return false;
  }

  rotation_deg_ = rotation_deg;
  mirror_x_ = mirror_x;
  mirror_y_ = mirror_y;
  valid_ = true;
  return true;
}

bool Homography::compute(const VisionConfig& cfg) {
  return compute(cfg.corners, cfg.rotation_deg, cfg.mirror_x, cfg.mirror_y);
}

void Homography::boardToQuad(float u, float v, double& out_su, double& out_sv) const {
  double nu = static_cast<double>(u) / 8.0;
  double nv = static_cast<double>(v) / 8.0;

  if (mirror_x_) {
    nu = 1.0 - nu;
  }
  if (mirror_y_) {
    nv = 1.0 - nv;
  }

  switch (rotation_deg_) {
    case 90:
      out_su = 1.0 - nv;
      out_sv = nu;
      return;
    case 180:
      out_su = 1.0 - nu;
      out_sv = 1.0 - nv;
      return;
    case 270:
      out_su = nv;
      out_sv = 1.0 - nu;
      return;
    case 0:
    default:
      out_su = nu;
      out_sv = nv;
      return;
  }
}

void Homography::quadToBoard(double su, double sv, float& out_u, float& out_v) const {
  double nu = su;
  double nv = sv;

  switch (rotation_deg_) {
    case 90:
      nu = sv;
      nv = 1.0 - su;
      break;
    case 180:
      nu = 1.0 - su;
      nv = 1.0 - sv;
      break;
    case 270:
      nu = 1.0 - sv;
      nv = su;
      break;
    case 0:
    default:
      break;
  }

  if (mirror_y_) {
    nv = 1.0 - nv;
  }
  if (mirror_x_) {
    nu = 1.0 - nu;
  }

  out_u = static_cast<float>(nu * 8.0);
  out_v = static_cast<float>(nv * 8.0);
}

bool Homography::boardToPixel(float u, float v, float& out_px, float& out_py) const {
  if (!valid_) {
    return false;
  }
  double su = 0.0;
  double sv = 0.0;
  boardToQuad(u, v, su, sv);

  const double w = h_[6] * su + h_[7] * sv + h_[8];
  if (!std::isfinite(w) || std::fabs(w) < 1e-9) {
    return false;
  }
  out_px = static_cast<float>((h_[0] * su + h_[1] * sv + h_[2]) / w);
  out_py = static_cast<float>((h_[3] * su + h_[4] * sv + h_[5]) / w);
  return std::isfinite(out_px) && std::isfinite(out_py);
}

bool Homography::squareToPixel(uint8_t file,
                               uint8_t rank,
                               float local_u,
                               float local_v,
                               float& out_px,
                               float& out_py) const {
  if (file >= 8 || rank >= 8) {
    return false;
  }
  return boardToPixel(static_cast<float>(file) + local_u,
                      static_cast<float>(rank) + local_v,
                      out_px,
                      out_py);
}

bool Homography::cellIndexToPixel(uint8_t cell_idx,
                                  float local_u,
                                  float local_v,
                                  float& out_px,
                                  float& out_py) const {
  if (cell_idx >= kBoardCells) {
    return false;
  }
  return squareToPixel(static_cast<uint8_t>(cell_idx % 8),
                       static_cast<uint8_t>(cell_idx / 8),
                       local_u,
                       local_v,
                       out_px,
                       out_py);
}

bool Homography::pixelToBoard(float px, float py, float& out_u, float& out_v) const {
  if (!valid_) {
    return false;
  }
  const double x = static_cast<double>(px);
  const double y = static_cast<double>(py);
  const double w = h_inv_[6] * x + h_inv_[7] * y + h_inv_[8];
  if (!std::isfinite(w) || std::fabs(w) < 1e-9) {
    return false;
  }
  const double su = (h_inv_[0] * x + h_inv_[1] * y + h_inv_[2]) / w;
  const double sv = (h_inv_[3] * x + h_inv_[4] * y + h_inv_[5]) / w;
  if (!std::isfinite(su) || !std::isfinite(sv)) {
    return false;
  }
  quadToBoard(su, sv, out_u, out_v);
  return true;
}

}  // namespace vision
}  // namespace chess_robot
