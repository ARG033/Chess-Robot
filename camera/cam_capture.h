#ifndef CHESS_ROBOT_CAM_CAPTURE_H
#define CHESS_ROBOT_CAM_CAPTURE_H

#include <stdint.h>

#include <esp_camera.h>

namespace chess_robot {
namespace cam {

// RAII wrapper guaranteeing esp_camera_fb_return() on every exit path.
// Non-copyable, movable.
class FrameBufferGuard {
 public:
  FrameBufferGuard() = default;
  explicit FrameBufferGuard(camera_fb_t* fb) : fb_(fb) {}

  ~FrameBufferGuard() { release(); }

  FrameBufferGuard(const FrameBufferGuard&) = delete;
  FrameBufferGuard& operator=(const FrameBufferGuard&) = delete;

  FrameBufferGuard(FrameBufferGuard&& other) noexcept : fb_(other.fb_) {
    other.fb_ = nullptr;
  }

  FrameBufferGuard& operator=(FrameBufferGuard&& other) noexcept {
    if (this != &other) {
      release();
      fb_ = other.fb_;
      other.fb_ = nullptr;
    }
    return *this;
  }

  void release() {
    if (fb_ != nullptr) {
      esp_camera_fb_return(fb_);
      fb_ = nullptr;
    }
  }

  camera_fb_t* get() const { return fb_; }
  camera_fb_t* operator->() const { return fb_; }
  explicit operator bool() const { return fb_ != nullptr; }

 private:
  camera_fb_t* fb_ = nullptr;
};

// AI Thinker ESP32-CAM (OV2640) capture adapter (ESP32 Arduino Core 3.x).
// Configured for QVGA (320x240) big-endian RGB565 in PSRAM with
// CAMERA_GRAB_LATEST and explicit stale DMA frame flushing on SCAN.
class CamCapture {
 public:
  static constexpr uint16_t kWidth  = 320;
  static constexpr uint16_t kHeight = 240;

  bool begin();

  // Acquires and immediately returns `count` frames to flush stale DMA data.
  void flushStaleFrames(uint8_t count = 2);

  // Optionally flushes stale DMA frames and returns a fresh FrameBufferGuard.
  FrameBufferGuard captureFreshFrame(bool flush_first = true);

  // Locks or unlocks OV2640 auto white balance, exposure, and gain.
  // Recommended to lock under steady 12 V LED board illumination.
  bool setAwbAecLock(bool locked);

  bool isInitialized() const { return initialized_; }
  bool hasPsram() const { return has_psram_; }
  bool isAwbAecLocked() const { return awb_aec_locked_; }
  const char* lastInitError() const { return last_init_error_; }

 private:
  bool initialized_ = false;
  bool has_psram_ = false;
  bool awb_aec_locked_ = false;
  const char* last_init_error_ = "NOT_INIT";
};

}  // namespace cam
}  // namespace chess_robot

#endif  // CHESS_ROBOT_CAM_CAPTURE_H
