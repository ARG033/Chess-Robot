// Cartesian Chess Robot (Rev D) — Overhead Camera Node (AI Thinker ESP32-CAM)
//
// Target Board Profile : AI Thinker ESP32-CAM (OV2640)
// Target Arduino Core  : ESP32 Arduino Core 3.x (Tools -> PSRAM: Enabled)
// Active Phase         : Phase 2 — Step 3 (Overhead Vision & Bench Calibration)
//
// Notes:
// - No Wi-Fi / Bluetooth.
// - No motion control or direct motor commands from camera.
// - Wired UART0 (TX GPIO1 / RX GPIO3) at 115200 baud 8N1, newline-terminated ASCII.
//   Isolate programmer during runtime play with controller U1.
// - Debug logging is suppressed on UART0 so driver output never corrupts BOARD frames.
// - Protocol v1 header is mirrored byte-for-byte from controller/src/shared/protocol.h.

#include <Arduino.h>
#include <esp_log.h>
#include <img_converters.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cam_capture.h"
#include "cam_config_store.h"
#include "src/shared/protocol.h"
#include "src/vision/color_classifier.h"
#include "src/vision/homography.h"
#include "src/vision/vision_config.h"

namespace {

constexpr uint8_t kFlashLedGpio = 4;  // Onboard white flash LED — keep LOW

// Keep large buffers static/global (never on loop()'s stack).
chess_robot::vision::VisionConfig        g_cfg;
chess_robot::vision::Homography          g_homography;
chess_robot::cam::CamCapture             g_cam;
chess_robot::cam::CamConfigStore         g_store;
chess_robot::protocol::LineAssembler     g_assembler;
chess_robot::vision::BoardClassification g_frame_results[chess_robot::vision::kMaxConsensusFrames];
chess_robot::vision::BoardClassification g_consensus;

bool g_nvs_loaded = false;

void sendProtocolLine(const char* line) {
  Serial.print(line);
}

void sendReady() {
  char buf[32];
  if (chess_robot::protocol::formatReady(buf, sizeof(buf))) {
    sendProtocolLine(buf);
  }
}

void sendErr(uint32_t id, const char* reason) {
  char buf[64];
  if (chess_robot::protocol::formatErr(id, reason, buf, sizeof(buf))) {
    sendProtocolLine(buf);
  }
}

void sendBoard(uint32_t id, const char* cells64, uint8_t confidence) {
  char buf[chess_robot::protocol::kMaxLineLen + 2];
  if (chess_robot::protocol::formatBoard(id, cells64, confidence, buf, sizeof(buf))) {
    sendProtocolLine(buf);
  } else {
    sendErr(id, "FORMAT_FAIL");
  }
}

uint8_t clampConsensusFrames(uint8_t n) {
  if (n < 1) {
    return 1;
  }
  if (n > chess_robot::vision::kMaxConsensusFrames) {
    return chess_robot::vision::kMaxConsensusFrames;
  }
  return n;
}

bool captureAndClassifyBoard(chess_robot::vision::BoardClassification& out,
                             const char*& out_err_reason) {
  if (!g_cam.isInitialized()) {
    out_err_reason = "NO_CAM";
    return false;
  }
  if (!g_homography.isValid()) {
    out_err_reason = "BAD_CAL";
    return false;
  }

  const uint8_t n_frames = clampConsensusFrames(g_cfg.consensus_frames);
  uint8_t agree = g_cfg.min_consensus_agree;
  if (agree < 1) {
    agree = 1;
  } else if (agree > n_frames) {
    agree = n_frames;
  }

  // Always discard stale DMA frames before starting a new SCAN burst.
  g_cam.flushStaleFrames(2);

  uint8_t captured_ok = 0;
  for (uint8_t i = 0; i < n_frames; ++i) {
    chess_robot::cam::FrameBufferGuard fb = g_cam.captureFreshFrame(false);
    if (!fb || fb->format != PIXFORMAT_RGB565 || fb->buf == nullptr) {
      g_frame_results[i] = chess_robot::vision::BoardClassification{};
      continue;
    }
    const size_t expected_len =
        static_cast<size_t>(fb->width) * static_cast<size_t>(fb->height) * 2U;
    if (fb->len < expected_len) {
      g_frame_results[i] = chess_robot::vision::BoardClassification{};
      continue;
    }
    if (chess_robot::vision::classifyFrameRgb565BE(fb->buf,
                                                   static_cast<uint16_t>(fb->width),
                                                   static_cast<uint16_t>(fb->height),
                                                   g_homography,
                                                   g_cfg.thresholds,
                                                   g_frame_results[i])) {
      ++captured_ok;
    }
    // FrameBufferGuard releases fb immediately here before next capture.
  }

  if (captured_ok < agree) {
    out_err_reason = "CAPTURE_FAIL";
    return false;
  }

  if (!chess_robot::vision::combineMultiFrameConsensus(g_frame_results,
                                                       n_frames,
                                                       agree,
                                                       out)) {
    out_err_reason = "CONSENSUS_FAIL";
    return false;
  }

  return true;
}

void handleScan(uint32_t id) {
  const char* err_reason = "CAPTURE_FAIL";
  if (!captureAndClassifyBoard(g_consensus, err_reason)) {
    sendErr(id, err_reason);
    return;
  }
  sendBoard(id, g_consensus.cells, g_consensus.min_confidence);
}

// --- Base64 streaming helper (zero extra heap allocation) ---
void streamBase64(const uint8_t* data, size_t len) {
  static constexpr char kB64[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  char line[80];
  size_t line_pos = 0;
  size_t lines_emitted = 0;

  for (size_t i = 0; i < len; i += 3) {
    const uint32_t a = data[i];
    const bool has_b = (i + 1 < len);
    const bool has_c = (i + 2 < len);
    const uint32_t b = has_b ? data[i + 1] : 0;
    const uint32_t c = has_c ? data[i + 2] : 0;
    const uint32_t triple = (a << 16) | (b << 8) | c;

    line[line_pos++] = kB64[(triple >> 18) & 0x3F];
    line[line_pos++] = kB64[(triple >> 12) & 0x3F];
    line[line_pos++] = has_b ? kB64[(triple >> 6) & 0x3F] : '=';
    line[line_pos++] = has_c ? kB64[triple & 0x3F] : '=';

    if (line_pos >= 76) {
      line[line_pos] = '\0';
      Serial.println(line);
      line_pos = 0;
      if ((++lines_emitted % 8U) == 0U) {
        yield();
      }
    }
  }
  if (line_pos > 0) {
    line[line_pos] = '\0';
    Serial.println(line);
  }
}

// --- Opt-in CAL_* bench calibration CLI ---
int splitCsvInPlace(char* s, char* out[], int max_parts) {
  int count = 0;
  char* p = s;
  while (count < max_parts) {
    out[count++] = p;
    while (*p != '\0' && *p != ',') {
      ++p;
    }
    if (*p == '\0') {
      break;
    }
    *p++ = '\0';
  }
  return count;
}

bool parseFloatStrict(const char* s, float& out) {
  if (s == nullptr || s[0] == '\0') {
    return false;
  }
  char* end = nullptr;
  const float val = strtof(s, &end);
  if (end == s || *end != '\0') {
    return false;
  }
  out = val;
  return true;
}

bool parseUint32Field(const char* s, uint32_t& out) {
  if (s == nullptr || s[0] == '\0') {
    return false;
  }
  return chess_robot::protocol::parseUint32Strict(s, strlen(s), out);
}

int parseSquareName(const char* sq) {
  if (sq == nullptr || strlen(sq) != 2) {
    return -1;
  }
  char f = sq[0];
  if (f >= 'A' && f <= 'H') {
    f = static_cast<char>(f - 'A' + 'a');
  }
  const char r = sq[1];
  if (f < 'a' || f > 'h' || r < '1' || r > '8') {
    return -1;
  }
  return (r - '1') * 8 + (f - 'a');
}

void cmdCalHelp() {
  Serial.println("--- ESP32-CAM Calibration CLI (opt-in, 115200 Newline) ---");
  Serial.println("  CAL_HELP");
  Serial.println("  CAL_STATUS");
  Serial.println("  CAL_CORNERS,x0,y0,x1,y1,x2,y2,x3,y3   (a1,h1,h8,a8 pixel corners)");
  Serial.println("  CAL_ORIENT,rot,mx,my                  (rot=0|90|180|270, mx/my=0|1)");
  Serial.println("  CAL_THRESH,M|O,hmin,hmax,smin,vmin,vmax");
  Serial.println("  CAL_PATCH,margin_pct,grid_n,frames,agree");
  Serial.println("  CAL_AWB,0|1                           (0=unlock, 1=lock AWB/AEC/AGC)");
  Serial.println("  CAL_STATS[,sq]                        (e.g. CAL_STATS,e2 or all 64)");
  Serial.println("  CAL_SNAP                              (Base64 JPEG w/ 4-corner/8x8 overlay)");
  Serial.println("  CAL_SAVE | CAL_LOAD | CAL_RESET       (NVS persistence)");
}

void cmdCalStatus() {
  Serial.printf("[CAL] cam_init=%s (%s) psram=%s nvs_loaded=%s calibrated=%s awb_locked=%s\n",
                g_cam.isInitialized() ? "true" : "false",
                g_cam.lastInitError(),
                g_cam.hasPsram() ? "true" : "false",
                g_nvs_loaded ? "true" : "false",
                g_cfg.calibrated ? "true" : "false",
                g_cam.isAwbAecLocked() ? "true" : "false");
  Serial.printf("[CAL] corners a1=(%.1f,%.1f) h1=(%.1f,%.1f) h8=(%.1f,%.1f) a8=(%.1f,%.1f) valid=%s\n",
                static_cast<double>(g_cfg.corners.c[0].x),
                static_cast<double>(g_cfg.corners.c[0].y),
                static_cast<double>(g_cfg.corners.c[1].x),
                static_cast<double>(g_cfg.corners.c[1].y),
                static_cast<double>(g_cfg.corners.c[2].x),
                static_cast<double>(g_cfg.corners.c[2].y),
                static_cast<double>(g_cfg.corners.c[3].x),
                static_cast<double>(g_cfg.corners.c[3].y),
                g_homography.isValid() ? "true" : "false");
  Serial.printf("[CAL] orient rot=%u mx=%d my=%d patch=%.0f%% grid=%u frames=%u agree=%u\n",
                static_cast<unsigned>(g_cfg.rotation_deg),
                g_cfg.mirror_x ? 1 : 0,
                g_cfg.mirror_y ? 1 : 0,
                static_cast<double>(g_cfg.thresholds.patch_margin * 100.0f),
                static_cast<unsigned>(g_cfg.thresholds.patch_grid_n),
                static_cast<unsigned>(g_cfg.consensus_frames),
                static_cast<unsigned>(g_cfg.min_consensus_agree));
  Serial.printf("[CAL] M: H=%u..%u S>=%u V=%u..%u | O: H=%u..%u S>=%u V=%u..%u\n",
                static_cast<unsigned>(g_cfg.thresholds.magenta.hue_min),
                static_cast<unsigned>(g_cfg.thresholds.magenta.hue_max),
                static_cast<unsigned>(g_cfg.thresholds.magenta.sat_min),
                static_cast<unsigned>(g_cfg.thresholds.magenta.val_min),
                static_cast<unsigned>(g_cfg.thresholds.magenta.val_max),
                static_cast<unsigned>(g_cfg.thresholds.orange.hue_min),
                static_cast<unsigned>(g_cfg.thresholds.orange.hue_max),
                static_cast<unsigned>(g_cfg.thresholds.orange.sat_min),
                static_cast<unsigned>(g_cfg.thresholds.orange.val_min),
                static_cast<unsigned>(g_cfg.thresholds.orange.val_max));
  Serial.printf("[CAL] heap free=%lu B max_alloc=%lu B\n",
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(ESP.getMaxAllocHeap()));
}

void cmdCalCorners(char* parts[], int n) {
  if (n != 9) {
    Serial.println("[CAL] ERR: Usage CAL_CORNERS,x0,y0,x1,y1,x2,y2,x3,y3");
    return;
  }
  chess_robot::vision::BoardCorners candidate;
  for (int i = 0; i < 4; ++i) {
    if (!parseFloatStrict(parts[1 + i * 2], candidate.c[i].x) ||
        !parseFloatStrict(parts[2 + i * 2], candidate.c[i].y)) {
      Serial.println("[CAL] ERR: Invalid corner coordinate");
      return;
    }
  }
  chess_robot::vision::Homography test_h;
  if (!test_h.compute(candidate, g_cfg.rotation_deg, g_cfg.mirror_x, g_cfg.mirror_y)) {
    Serial.println("[CAL] ERR: Degenerate or non-convex quad rejected");
    return;
  }
  g_cfg.corners = candidate;
  g_cfg.calibrated = true;
  g_homography = test_h;
  Serial.println("[CAL] OK: corners updated (run CAL_SAVE to persist)");
}

void cmdCalOrient(char* parts[], int n) {
  if (n != 4) {
    Serial.println("[CAL] ERR: Usage CAL_ORIENT,rot,mx,my");
    return;
  }
  uint32_t rot = 0, mx = 0, my = 0;
  if (!parseUint32Field(parts[1], rot) ||
      !parseUint32Field(parts[2], mx) ||
      !parseUint32Field(parts[3], my) ||
      (mx > 1 || my > 1)) {
    Serial.println("[CAL] ERR: Invalid orientation args");
    return;
  }
  chess_robot::vision::Homography test_h;
  if (!test_h.compute(g_cfg.corners, static_cast<uint16_t>(rot), mx != 0, my != 0)) {
    Serial.println("[CAL] ERR: rot must be 0, 90, 180, or 270");
    return;
  }
  g_cfg.rotation_deg = static_cast<uint16_t>(rot);
  g_cfg.mirror_x = (mx != 0);
  g_cfg.mirror_y = (my != 0);
  g_homography = test_h;
  Serial.println("[CAL] OK: orientation updated (run CAL_SAVE to persist)");
}

void cmdCalThresh(char* parts[], int n) {
  if (n != 7) {
    Serial.println("[CAL] ERR: Usage CAL_THRESH,M|O,hmin,hmax,smin,vmin,vmax");
    return;
  }
  const bool is_m = (strcmp(parts[1], "M") == 0);
  const bool is_o = (strcmp(parts[1], "O") == 0);
  if (!is_m && !is_o) {
    Serial.println("[CAL] ERR: Color must be M or O");
    return;
  }
  uint32_t hmin = 0, hmax = 0, smin = 0, vmin = 0, vmax = 0;
  if (!parseUint32Field(parts[2], hmin) || !parseUint32Field(parts[3], hmax) ||
      !parseUint32Field(parts[4], smin) || !parseUint32Field(parts[5], vmin) ||
      !parseUint32Field(parts[6], vmax) ||
      hmin > 359 || hmax > 359 || smin > 255 || vmin > 255 || vmax > 255 || vmin > vmax) {
    Serial.println("[CAL] ERR: Threshold out of range");
    return;
  }
  chess_robot::vision::HueRange& target =
      is_m ? g_cfg.thresholds.magenta : g_cfg.thresholds.orange;
  target.hue_min = static_cast<uint16_t>(hmin);
  target.hue_max = static_cast<uint16_t>(hmax);
  target.sat_min = static_cast<uint8_t>(smin);
  target.val_min = static_cast<uint8_t>(vmin);
  target.val_max = static_cast<uint8_t>(vmax);
  Serial.printf("[CAL] OK: %s thresholds updated (run CAL_SAVE to persist)\n",
                is_m ? "M" : "O");
}

void cmdCalPatch(char* parts[], int n) {
  if (n != 5) {
    Serial.println("[CAL] ERR: Usage CAL_PATCH,margin_pct,grid_n,frames,agree");
    return;
  }
  uint32_t margin_pct = 0, grid_n = 0, frames = 0, agree = 0;
  if (!parseUint32Field(parts[1], margin_pct) ||
      !parseUint32Field(parts[2], grid_n) ||
      !parseUint32Field(parts[3], frames) ||
      !parseUint32Field(parts[4], agree) ||
      margin_pct < 5 || margin_pct > 40 ||
      grid_n < 3 || grid_n > 11 ||
      frames < 1 || frames > chess_robot::vision::kMaxConsensusFrames ||
      agree < 1 || agree > frames) {
    Serial.println("[CAL] ERR: Patch/consensus value out of range");
    return;
  }
  g_cfg.thresholds.patch_margin = static_cast<float>(margin_pct) / 100.0f;
  g_cfg.thresholds.patch_grid_n = static_cast<uint8_t>(grid_n);
  g_cfg.consensus_frames = static_cast<uint8_t>(frames);
  g_cfg.min_consensus_agree = static_cast<uint8_t>(agree);
  Serial.println("[CAL] OK: patch & consensus settings updated");
}

void cmdCalAwb(char* parts[], int n) {
  if (n != 2) {
    Serial.println("[CAL] ERR: Usage CAL_AWB,0|1");
    return;
  }
  uint32_t lock = 0;
  if (!parseUint32Field(parts[1], lock) || lock > 1) {
    Serial.println("[CAL] ERR: Arg must be 0 or 1");
    return;
  }
  if (g_cam.setAwbAecLock(lock != 0)) {
    Serial.printf("[CAL] OK: AWB/AEC/AGC %s\n", lock ? "LOCKED" : "AUTO");
  } else {
    Serial.println("[CAL] ERR: Camera not initialized");
  }
}

void printSquareStat(int idx, const chess_robot::vision::SquareStats& st) {
  const char file_ch = static_cast<char>('a' + (idx % 8));
  const char rank_ch = static_cast<char>('1' + (idx / 8));
  Serial.printf("  %c%c(%02d): %c conf=%3u RGB=(%3u,%3u,%3u) HSV=(%3u,%3u,%3u) "
                "ok=%u/%u gl=%u M=%u O=%u F=%u\n",
                file_ch, rank_ch, idx,
                st.label,
                static_cast<unsigned>(st.confidence),
                static_cast<unsigned>(st.mean_r),
                static_cast<unsigned>(st.mean_g),
                static_cast<unsigned>(st.mean_b),
                static_cast<unsigned>(st.mean_h),
                static_cast<unsigned>(st.mean_s),
                static_cast<unsigned>(st.mean_v),
                static_cast<unsigned>(st.valid_samples),
                static_cast<unsigned>(st.total_samples),
                static_cast<unsigned>(st.glare_samples),
                static_cast<unsigned>(st.magenta_samples),
                static_cast<unsigned>(st.orange_samples),
                static_cast<unsigned>(st.foreign_sat_samples));
}

void cmdCalStats(char* parts[], int n) {
  const char* err_reason = "CAPTURE_FAIL";
  if (!captureAndClassifyBoard(g_consensus, err_reason)) {
    Serial.printf("[CAL] ERR: %s\n", err_reason);
    return;
  }
  if (n == 2) {
    const int sq = parseSquareName(parts[1]);
    if (sq < 0) {
      Serial.println("[CAL] ERR: Invalid square (use a1..h8)");
      return;
    }
    printSquareStat(sq, g_consensus.squares[sq]);
    return;
  }

  Serial.printf("[CAL] BOARD min_conf=%u unknown=%u\n",
                static_cast<unsigned>(g_consensus.min_confidence),
                static_cast<unsigned>(g_consensus.unknown_count));
  for (int r = 7; r >= 0; --r) {
    Serial.printf("  %d: ", r + 1);
    for (int f = 0; f < 8; ++f) {
      Serial.print(g_consensus.cells[r * 8 + f]);
      Serial.print(' ');
    }
    Serial.println();
  }
  Serial.println("     a b c d e f g h");
  for (int idx = 0; idx < 64; ++idx) {
    printSquareStat(idx, g_consensus.squares[idx]);
  }
}

void cmdCalSnap() {
  if (!g_cam.isInitialized()) {
    Serial.println("[CAL] ERR: NO_CAM");
    return;
  }

  uint8_t* jpg_buf = nullptr;
  size_t jpg_len = 0;

  {
    chess_robot::cam::FrameBufferGuard fb = g_cam.captureFreshFrame(true);
    if (!fb || fb->format != PIXFORMAT_RGB565 || fb->buf == nullptr) {
      Serial.println("[CAL] ERR: CAPTURE_FAIL");
      return;
    }
    const size_t expected_len =
        static_cast<size_t>(fb->width) * static_cast<size_t>(fb->height) * 2U;
    if (fb->len < expected_len) {
      Serial.println("[CAL] ERR: SHORT_FRAME");
      return;
    }

    // Copy frame into PSRAM (or heap fallback) so overlay drawing never mutates DMA buffer.
    uint8_t* copy_buf = static_cast<uint8_t*>(ps_malloc(expected_len));
    if (copy_buf == nullptr) {
      copy_buf = static_cast<uint8_t*>(malloc(expected_len));
    }
    if (copy_buf == nullptr) {
      Serial.println("[CAL] ERR: OOM_COPY");
      return;
    }

    memcpy(copy_buf, fb->buf, expected_len);
    const uint16_t w = static_cast<uint16_t>(fb->width);
    const uint16_t h = static_cast<uint16_t>(fb->height);
    // Release DMA frame buffer immediately once copied.
    fb.release();

    if (g_homography.isValid()) {
      chess_robot::vision::drawGridOverlayRgb565BE(copy_buf, w, h,
                                                   g_homography,
                                                   g_cfg.thresholds.patch_margin);
    }

    camera_fb_t overlay_fb = {};
    overlay_fb.buf    = copy_buf;
    overlay_fb.len    = expected_len;
    overlay_fb.width  = w;
    overlay_fb.height = h;
    overlay_fb.format = PIXFORMAT_RGB565;

    const bool ok = frame2jpg(&overlay_fb, 75, &jpg_buf, &jpg_len);
    free(copy_buf);
    copy_buf = nullptr;

    if (!ok || jpg_buf == nullptr || jpg_len == 0) {
      if (jpg_buf != nullptr) {
        free(jpg_buf);
      }
      Serial.println("[CAL] ERR: JPG_ENCODE_FAIL");
      return;
    }
  }

  Serial.println("---BEGIN_JPG---");
  streamBase64(jpg_buf, jpg_len);
  Serial.println("---END_JPG---");
  free(jpg_buf);
}

void handleCalCommand(char* line) {
  char* parts[10] = {};
  const int n = splitCsvInPlace(line, parts, 10);
  if (n <= 0) {
    return;
  }
  if (strcmp(parts[0], "CAL_HELP") == 0) {
    cmdCalHelp();
  } else if (strcmp(parts[0], "CAL_STATUS") == 0) {
    cmdCalStatus();
  } else if (strcmp(parts[0], "CAL_CORNERS") == 0) {
    cmdCalCorners(parts, n);
  } else if (strcmp(parts[0], "CAL_ORIENT") == 0) {
    cmdCalOrient(parts, n);
  } else if (strcmp(parts[0], "CAL_THRESH") == 0) {
    cmdCalThresh(parts, n);
  } else if (strcmp(parts[0], "CAL_PATCH") == 0) {
    cmdCalPatch(parts, n);
  } else if (strcmp(parts[0], "CAL_AWB") == 0) {
    cmdCalAwb(parts, n);
  } else if (strcmp(parts[0], "CAL_STATS") == 0) {
    cmdCalStats(parts, n);
  } else if (strcmp(parts[0], "CAL_SNAP") == 0) {
    cmdCalSnap();
  } else if (strcmp(parts[0], "CAL_SAVE") == 0) {
    Serial.println(g_store.save(g_cfg) ? "[CAL] OK: saved to NVS" : "[CAL] ERR: NVS save failed");
  } else if (strcmp(parts[0], "CAL_LOAD") == 0) {
    if (g_store.load(g_cfg)) {
      g_nvs_loaded = true;
      g_homography.compute(g_cfg);
      Serial.println("[CAL] OK: loaded from NVS");
    } else {
      Serial.println("[CAL] ERR: no valid NVS config found");
    }
  } else if (strcmp(parts[0], "CAL_RESET") == 0) {
    g_store.reset();
    g_cfg = chess_robot::vision::VisionConfig{};
    g_homography.compute(g_cfg);
    g_nvs_loaded = false;
    Serial.println("[CAL] OK: reset to defaults & cleared NVS");
  } else {
    Serial.printf("[CAL] ERR: Unknown command '%s'\n", parts[0]);
  }
}

void processLine(char* line, size_t len, bool oversized) {
  if (oversized) {
    sendErr(0, "OVERSIZED");
    return;
  }
  // Strip a single trailing '\r' (CRLF support).
  if (len > 0 && line[len - 1] == '\r') {
    line[--len] = '\0';
  }
  if (len == 0) {
    return;
  }

  // Opt-in bench calibration commands (never emitted by controller U1).
  if (strncmp(line, "CAL_", 4) == 0) {
    handleCalCommand(line);
    return;
  }

  chess_robot::protocol::Message msg;
  const chess_robot::protocol::ParseStatus st =
      chess_robot::protocol::parseLine(line, len, msg, false, 0, true);
  if (st != chess_robot::protocol::ParseStatus::OK) {
    // Stay quiet on malformed/stray noise except explicit invalid commands.
    return;
  }

  if (msg.type == chess_robot::protocol::MsgType::HELLO) {
    sendReady();
  } else if (msg.type == chess_robot::protocol::MsgType::SCAN) {
    handleScan(msg.id);
  }
}

}  // namespace

void setup() {
  // Keep onboard flash LED off at all times.
  digitalWrite(kFlashLedGpio, LOW);
  pinMode(kFlashLedGpio, OUTPUT);

  // Suppress ESP-IDF and Arduino debug logs on UART0 so they never corrupt BOARD frames.
  Serial.setDebugOutput(false);
  esp_log_level_set("*", ESP_LOG_NONE);

  Serial.begin(115200);
  g_assembler.reset();

  g_nvs_loaded = g_store.load(g_cfg);
  g_homography.compute(g_cfg);
  g_cam.begin();

  // Emit clean protocol v1 READY banner on boot.
  sendReady();
}

void loop() {
  while (Serial.available() > 0) {
    const int raw = Serial.read();
    if (raw < 0) {
      break;
    }
    const char* line = nullptr;
    size_t len = 0;
    bool oversized = false;
    if (g_assembler.feed(static_cast<char>(raw), line, len, oversized)) {
      if (oversized) {
        processLine(nullptr, 0, true);
      } else {
        // Copy to mutable fixed buffer for CAL_* tokenization without modifying assembler state.
        char mutable_line[chess_robot::protocol::kMaxLineLen + 1];
        const size_t copy_len =
            (len < sizeof(mutable_line) - 1) ? len : (sizeof(mutable_line) - 1);
        if (copy_len > 0) {
          memcpy(mutable_line, line, copy_len);
        }
        mutable_line[copy_len] = '\0';
        processLine(mutable_line, copy_len, false);
      }
    }
  }
}
