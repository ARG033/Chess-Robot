#include "color_classifier.h"

#include <cmath>
#include <string.h>

namespace chess_robot {
namespace vision {
namespace {

uint8_t clampU8(int v) {
  if (v < 0) {
    return 0;
  }
  if (v > 255) {
    return 255;
  }
  return static_cast<uint8_t>(v);
}

uint8_t clampConfidence(float v) {
  if (v < 0.0f) {
    return 0;
  }
  if (v > 100.0f) {
    return 100;
  }
  return static_cast<uint8_t>(v + 0.5f);
}

void putPixelBE(uint8_t* buf,
                uint16_t width,
                uint16_t height,
                int x,
                int y,
                uint8_t hi,
                uint8_t lo) {
  if (x < 0 || y < 0 || x >= static_cast<int>(width) || y >= static_cast<int>(height)) {
    return;
  }
  const size_t idx = (static_cast<size_t>(y) * static_cast<size_t>(width) +
                      static_cast<size_t>(x)) * 2U;
  buf[idx] = hi;
  buf[idx + 1] = lo;
}

void drawLineBE(uint8_t* buf,
                uint16_t width,
                uint16_t height,
                int x0,
                int y0,
                int x1,
                int y1,
                uint8_t hi,
                uint8_t lo) {
  int dx = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
  int sx = (x0 < x1) ? 1 : -1;
  int dy = (y1 >= y0) ? (y0 - y1) : (y1 - y0);  // negative
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;

  for (;;) {
    putPixelBE(buf, width, height, x0, y0, hi, lo);
    if (x0 == x1 && y0 == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

void drawCrosshairBE(uint8_t* buf,
                     uint16_t width,
                     uint16_t height,
                     int cx,
                     int cy,
                     int radius,
                     uint8_t hi,
                     uint8_t lo) {
  drawLineBE(buf, width, height, cx - radius, cy, cx + radius, cy, hi, lo);
  drawLineBE(buf, width, height, cx, cy - radius, cx, cy + radius, hi, lo);
  // Subtle ring thickness for visibility over JPEG compression.
  putPixelBE(buf, width, height, cx - 1, cy - 1, hi, lo);
  putPixelBE(buf, width, height, cx + 1, cy - 1, hi, lo);
  putPixelBE(buf, width, height, cx - 1, cy + 1, hi, lo);
  putPixelBE(buf, width, height, cx + 1, cy + 1, hi, lo);
}

int labelToBucket(char label) {
  switch (label) {
    case '.': return 0;
    case 'M': return 1;
    case 'O': return 2;
    default:  return 3;
  }
}

char bucketToLabel(int bucket) {
  switch (bucket) {
    case 0:  return '.';
    case 1:  return 'M';
    case 2:  return 'O';
    default: return '?';
  }
}

}  // namespace

void unpackRgb565BE(uint8_t hi, uint8_t lo, uint8_t& r, uint8_t& g, uint8_t& b) {
  const uint8_t r5 = static_cast<uint8_t>((hi >> 3) & 0x1F);
  const uint8_t g6 = static_cast<uint8_t>(((hi & 0x07) << 3) | ((lo >> 5) & 0x07));
  const uint8_t b5 = static_cast<uint8_t>(lo & 0x1F);

  r = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
  g = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
  b = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
}

void packRgb565BE(uint8_t r, uint8_t g, uint8_t b, uint8_t& out_hi, uint8_t& out_lo) {
  out_hi = static_cast<uint8_t>((r & 0xF8) | (g >> 5));
  out_lo = static_cast<uint8_t>(((g & 0x1C) << 3) | (b >> 3));
}

Hsv rgbToHsv(uint8_t r, uint8_t g, uint8_t b) {
  Hsv out;
  const uint8_t max_c = (r >= g && r >= b) ? r : (g >= b ? g : b);
  const uint8_t min_c = (r <= g && r <= b) ? r : (g <= b ? g : b);
  const uint8_t delta = static_cast<uint8_t>(max_c - min_c);

  out.v = max_c;
  if (max_c == 0 || delta == 0) {
    out.s = 0;
    out.h = 0;
    return out;
  }

  out.s = static_cast<uint8_t>((static_cast<uint32_t>(delta) * 255U) / max_c);

  float hue_deg = 0.0f;
  if (max_c == r) {
    hue_deg = 60.0f * (static_cast<float>(g) - static_cast<float>(b)) /
              static_cast<float>(delta);
  } else if (max_c == g) {
    hue_deg = 60.0f * (2.0f + (static_cast<float>(b) - static_cast<float>(r)) /
                                  static_cast<float>(delta));
  } else {
    hue_deg = 60.0f * (4.0f + (static_cast<float>(r) - static_cast<float>(g)) /
                                  static_cast<float>(delta));
  }
  if (hue_deg < 0.0f) {
    hue_deg += 360.0f;
  }
  if (hue_deg >= 360.0f) {
    hue_deg -= 360.0f;
  }
  out.h = static_cast<uint16_t>(hue_deg + 0.5f) % 360U;
  return out;
}

bool classifyFrameRgb565BE(const uint8_t* rgb565_be,
                           uint16_t width,
                           uint16_t height,
                           const Homography& homography,
                           const ColorThresholds& thresh,
                           BoardClassification& out) {
  out = BoardClassification{};
  if (rgb565_be == nullptr || width == 0 || height == 0 || !homography.isValid()) {
    return false;
  }

  float margin = thresh.patch_margin;
  if (margin < 0.05f) {
    margin = 0.05f;
  } else if (margin > 0.40f) {
    margin = 0.40f;
  }

  uint8_t grid_n = thresh.patch_grid_n;
  if (grid_n < 3) {
    grid_n = 3;
  } else if (grid_n > 11) {
    grid_n = 11;
  }

  const float span = 1.0f - 2.0f * margin;
  const float step = span / static_cast<float>(grid_n - 1);

  uint8_t min_conf = 100;
  uint8_t unknown_cnt = 0;

  for (uint8_t cell = 0; cell < kBoardCells; ++cell) {
    SquareStats& st = out.squares[cell];
    st.total_samples = static_cast<uint16_t>(grid_n * grid_n);

    uint32_t sum_r = 0;
    uint32_t sum_g = 0;
    uint32_t sum_b = 0;

    for (uint8_t gy = 0; gy < grid_n; ++gy) {
      const float lv = margin + static_cast<float>(gy) * step;
      for (uint8_t gx = 0; gx < grid_n; ++gx) {
        const float lu = margin + static_cast<float>(gx) * step;

        float fx = 0.0f;
        float fy = 0.0f;
        if (!homography.cellIndexToPixel(cell, lu, lv, fx, fy)) {
          continue;
        }
        const int px = static_cast<int>(fx + 0.5f);
        const int py = static_cast<int>(fy + 0.5f);
        if (px < 0 || py < 0 ||
            px >= static_cast<int>(width) || py >= static_cast<int>(height)) {
          continue;
        }

        const size_t idx = (static_cast<size_t>(py) * static_cast<size_t>(width) +
                            static_cast<size_t>(px)) * 2U;
        uint8_t r = 0;
        uint8_t g = 0;
        uint8_t b = 0;
        unpackRgb565BE(rgb565_be[idx], rgb565_be[idx + 1], r, g, b);
        const Hsv hsv = rgbToHsv(r, g, b);

        // Specular glare highlight rejection (bright washed-out pixels).
        if (hsv.v >= thresh.glare_val_min && hsv.s <= thresh.glare_sat_max) {
          ++st.glare_samples;
          continue;
        }

        ++st.valid_samples;
        sum_r += r;
        sum_g += g;
        sum_b += b;

        const bool is_mag = thresh.magenta.contains(hsv.h, hsv.s, hsv.v);
        const bool is_org = thresh.orange.contains(hsv.h, hsv.s, hsv.v);

        if (is_mag && !is_org) {
          ++st.magenta_samples;
        } else if (is_org && !is_mag) {
          ++st.orange_samples;
        } else if (is_mag && is_org) {
          // Overlapping threshold bands are treated as foreign/ambiguous.
          ++st.foreign_sat_samples;
        } else if (hsv.s >= thresh.foreign_sat_min && hsv.v >= thresh.foreign_val_min) {
          ++st.foreign_sat_samples;
        }
      }
    }

    if (st.valid_samples > 0) {
      st.mean_r = clampU8(static_cast<int>(sum_r / st.valid_samples));
      st.mean_g = clampU8(static_cast<int>(sum_g / st.valid_samples));
      st.mean_b = clampU8(static_cast<int>(sum_b / st.valid_samples));
      const Hsv mean_hsv = rgbToHsv(st.mean_r, st.mean_g, st.mean_b);
      st.mean_h = mean_hsv.h;
      st.mean_s = mean_hsv.s;
      st.mean_v = mean_hsv.v;
    }

    const float valid_frac =
        static_cast<float>(st.valid_samples) / static_cast<float>(st.total_samples);

    if (st.valid_samples == 0 || valid_frac < thresh.min_valid_frac) {
      st.label = '?';
      st.confidence = 0;
    } else {
      const float inv_valid = 1.0f / static_cast<float>(st.valid_samples);
      const float m_frac = static_cast<float>(st.magenta_samples) * inv_valid;
      const float o_frac = static_cast<float>(st.orange_samples) * inv_valid;
      const float f_frac = static_cast<float>(st.foreign_sat_samples) * inv_valid;
      const float piece_frac = m_frac + o_frac;

      if (f_frac > thresh.max_foreign_sat_frac) {
        st.label = '?';
        st.confidence = 0;
      } else if (piece_frac <= thresh.empty_max_color_frac) {
        st.label = '.';
        const float denom =
            (thresh.empty_max_color_frac > 1e-4f) ? thresh.empty_max_color_frac : 1.0f;
        const float purity = 1.0f - (piece_frac + 0.5f * f_frac) / (denom * 1.5f);
        const float raw_conf = 100.0f * valid_frac * (0.65f + 0.35f * (purity < 0.0f ? 0.0f : purity));
        st.confidence = clampConfidence(raw_conf);
      } else if (m_frac >= thresh.piece_min_color_frac &&
                 m_frac >= o_frac * thresh.dominance_ratio) {
        st.label = 'M';
        const float rivalry = (o_frac > 0.0f) ? (o_frac / m_frac) : 0.0f;
        const float strength = (m_frac / 0.70f > 1.0f) ? 1.0f : (m_frac / 0.70f);
        const float raw_conf = 100.0f * (0.55f + 0.45f * strength) *
                               (1.0f - 0.5f * rivalry) *
                               (0.70f + 0.30f * valid_frac);
        st.confidence = clampConfidence(raw_conf);
      } else if (o_frac >= thresh.piece_min_color_frac &&
                 o_frac >= m_frac * thresh.dominance_ratio) {
        st.label = 'O';
        const float rivalry = (m_frac > 0.0f) ? (m_frac / o_frac) : 0.0f;
        const float strength = (o_frac / 0.70f > 1.0f) ? 1.0f : (o_frac / 0.70f);
        const float raw_conf = 100.0f * (0.55f + 0.45f * strength) *
                               (1.0f - 0.5f * rivalry) *
                               (0.70f + 0.30f * valid_frac);
        st.confidence = clampConfidence(raw_conf);
      } else {
        // Ambiguous band (between empty_max_color_frac and piece_min_color_frac,
        // or close M vs O tie).
        st.label = '?';
        st.confidence = 0;
      }
    }

    out.cells[cell] = st.label;
    if (st.label == '?') {
      ++unknown_cnt;
    }
    if (st.confidence < min_conf) {
      min_conf = st.confidence;
    }
  }

  out.cells[kBoardCells] = '\0';
  out.min_confidence = min_conf;
  out.unknown_count = unknown_cnt;
  out.ok = true;
  return true;
}

bool combineMultiFrameConsensus(const BoardClassification* frames,
                                uint8_t frame_count,
                                uint8_t min_agree,
                                BoardClassification& out) {
  out = BoardClassification{};
  if (frames == nullptr || frame_count == 0 || frame_count > kMaxConsensusFrames) {
    return false;
  }
  if (min_agree == 0 || min_agree > frame_count) {
    return false;
  }

  uint8_t valid_frames = 0;
  for (uint8_t f = 0; f < frame_count; ++f) {
    if (frames[f].ok) {
      ++valid_frames;
    }
  }
  if (valid_frames < min_agree) {
    return false;
  }

  uint8_t min_conf = 100;
  uint8_t unknown_cnt = 0;

  for (uint8_t cell = 0; cell < kBoardCells; ++cell) {
    uint8_t votes[4] = {};
    uint32_t conf_sum[4] = {};
    uint32_t r_sum = 0;
    uint32_t g_sum = 0;
    uint32_t b_sum = 0;

    for (uint8_t f = 0; f < frame_count; ++f) {
      if (!frames[f].ok) {
        continue;
      }
      const SquareStats& fs = frames[f].squares[cell];
      const int bucket = labelToBucket(fs.label);
      ++votes[bucket];
      conf_sum[bucket] += fs.confidence;
      r_sum += fs.mean_r;
      g_sum += fs.mean_g;
      b_sum += fs.mean_b;
    }

    int best_bucket = 3;  // '?'
    uint8_t best_votes = 0;
    bool tie = false;
    for (int b = 0; b < 3; ++b) {
      if (votes[b] > best_votes) {
        best_votes = votes[b];
        best_bucket = b;
        tie = false;
      } else if (votes[b] == best_votes && votes[b] > 0) {
        tie = true;
      }
    }

    SquareStats& dst = out.squares[cell];
    dst = frames[0].squares[cell];
    if (valid_frames > 0) {
      dst.mean_r = clampU8(static_cast<int>(r_sum / valid_frames));
      dst.mean_g = clampU8(static_cast<int>(g_sum / valid_frames));
      dst.mean_b = clampU8(static_cast<int>(b_sum / valid_frames));
      const Hsv mean_hsv = rgbToHsv(dst.mean_r, dst.mean_g, dst.mean_b);
      dst.mean_h = mean_hsv.h;
      dst.mean_s = mean_hsv.s;
      dst.mean_v = mean_hsv.v;
    }

    if (!tie && best_bucket < 3 && best_votes >= min_agree) {
      dst.label = bucketToLabel(best_bucket);
      const float avg_conf = static_cast<float>(conf_sum[best_bucket]) /
                             static_cast<float>(best_votes);
      const float agree_ratio = static_cast<float>(best_votes) /
                                static_cast<float>(valid_frames);
      dst.confidence = clampConfidence(avg_conf * agree_ratio);
    } else {
      dst.label = '?';
      dst.confidence = 0;
    }

    out.cells[cell] = dst.label;
    if (dst.label == '?') {
      ++unknown_cnt;
    }
    if (dst.confidence < min_conf) {
      min_conf = dst.confidence;
    }
  }

  out.cells[kBoardCells] = '\0';
  out.min_confidence = min_conf;
  out.unknown_count = unknown_cnt;
  out.ok = true;
  return true;
}

void drawGridOverlayRgb565BE(uint8_t* rgb565_be,
                             uint16_t width,
                             uint16_t height,
                             const Homography& homography,
                             float patch_margin) {
  (void)patch_margin;
  if (rgb565_be == nullptr || width == 0 || height == 0 || !homography.isValid()) {
    return;
  }

  uint8_t cyan_hi = 0, cyan_lo = 0;
  uint8_t yel_hi = 0, yel_lo = 0;
  uint8_t grn_hi = 0, grn_lo = 0;
  uint8_t red_hi = 0, red_lo = 0;
  uint8_t blu_hi = 0, blu_lo = 0;
  uint8_t wht_hi = 0, wht_lo = 0;

  packRgb565BE(0, 255, 255, cyan_hi, cyan_lo);
  packRgb565BE(255, 255, 0, yel_hi, yel_lo);
  packRgb565BE(0, 255, 0, grn_hi, grn_lo);
  packRgb565BE(255, 0, 0, red_hi, red_lo);
  packRgb565BE(0, 120, 255, blu_hi, blu_lo);
  packRgb565BE(255, 255, 255, wht_hi, wht_lo);

  // Draw 9x9 grid lines (interior lines cyan, outer border yellow).
  for (int i = 0; i <= 8; ++i) {
    const bool border = (i == 0 || i == 8);
    const uint8_t hi = border ? yel_hi : cyan_hi;
    const uint8_t lo = border ? yel_lo : cyan_lo;

    float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
    if (homography.boardToPixel(static_cast<float>(i), 0.0f, x0, y0) &&
        homography.boardToPixel(static_cast<float>(i), 8.0f, x1, y1)) {
      drawLineBE(rgb565_be, width, height,
                 static_cast<int>(x0 + 0.5f), static_cast<int>(y0 + 0.5f),
                 static_cast<int>(x1 + 0.5f), static_cast<int>(y1 + 0.5f),
                 hi, lo);
    }
    if (homography.boardToPixel(0.0f, static_cast<float>(i), x0, y0) &&
        homography.boardToPixel(8.0f, static_cast<float>(i), x1, y1)) {
      drawLineBE(rgb565_be, width, height,
                 static_cast<int>(x0 + 0.5f), static_cast<int>(y0 + 0.5f),
                 static_cast<int>(x1 + 0.5f), static_cast<int>(y1 + 0.5f),
                 hi, lo);
    }
  }

  // Draw a small center dot in each of the 64 squares.
  for (uint8_t cell = 0; cell < kBoardCells; ++cell) {
    float cx = 0.0f, cy = 0.0f;
    if (homography.cellIndexToPixel(cell, 0.5f, 0.5f, cx, cy)) {
      const int ix = static_cast<int>(cx + 0.5f);
      const int iy = static_cast<int>(cy + 0.5f);
      putPixelBE(rgb565_be, width, height, ix, iy, yel_hi, yel_lo);
      putPixelBE(rgb565_be, width, height, ix + 1, iy, yel_hi, yel_lo);
      putPixelBE(rgb565_be, width, height, ix, iy + 1, yel_hi, yel_lo);
      putPixelBE(rgb565_be, width, height, ix + 1, iy + 1, yel_hi, yel_lo);
    }
  }

  // Draw color-coded corner crosshairs: a1=Green, h1=Red, h8=Blue, a8=White.
  struct CornerMark {
    float u;
    float v;
    uint8_t hi;
    uint8_t lo;
  };
  const CornerMark marks[4] = {
      {0.0f, 0.0f, grn_hi, grn_lo},  // a1
      {8.0f, 0.0f, red_hi, red_lo},  // h1
      {8.0f, 8.0f, blu_hi, blu_lo},  // h8
      {0.0f, 8.0f, wht_hi, wht_lo}   // a8
  };
  for (int m = 0; m < 4; ++m) {
    float mx = 0.0f, my = 0.0f;
    if (homography.boardToPixel(marks[m].u, marks[m].v, mx, my)) {
      drawCrosshairBE(rgb565_be, width, height,
                      static_cast<int>(mx + 0.5f),
                      static_cast<int>(my + 0.5f),
                      6,
                      marks[m].hi,
                      marks[m].lo);
    }
  }
}

}  // namespace vision
}  // namespace chess_robot
