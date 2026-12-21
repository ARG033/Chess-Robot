#include "cam_capture.h"

#include <Arduino.h>

namespace chess_robot {
namespace cam {
namespace {

// Official AI Thinker ESP32-CAM (OV2640) GPIO pin map.
constexpr int kPwdnGpio  = 32;
constexpr int kResetGpio = -1;
constexpr int kXclkGpio  = 0;
constexpr int kSiodGpio  = 26;
constexpr int kSiocGpio  = 27;

constexpr int kY9Gpio    = 35;
constexpr int kY8Gpio    = 34;
constexpr int kY7Gpio    = 39;
constexpr int kY6Gpio    = 36;
constexpr int kY5Gpio    = 21;
constexpr int kY4Gpio    = 19;
constexpr int kY3Gpio    = 18;
constexpr int kY2Gpio    = 5;
constexpr int kVsyncGpio = 25;
constexpr int kHrefGpio  = 23;
constexpr int kPclkGpio  = 22;

}  // namespace

bool CamCapture::begin() {
  initialized_ = false;
  has_psram_ = psramFound();
  if (!has_psram_) {
    last_init_error_ = "NO_PSRAM";
    return false;
  }

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = kY2Gpio;
  config.pin_d1       = kY3Gpio;
  config.pin_d2       = kY4Gpio;
  config.pin_d3       = kY5Gpio;
  config.pin_d4       = kY6Gpio;
  config.pin_d5       = kY7Gpio;
  config.pin_d6       = kY8Gpio;
  config.pin_d7       = kY9Gpio;
  config.pin_xclk     = kXclkGpio;
  config.pin_pclk     = kPclkGpio;
  config.pin_vsync    = kVsyncGpio;
  config.pin_href     = kHrefGpio;
  config.pin_sccb_sda = kSiodGpio;
  config.pin_sccb_scl = kSiocGpio;
  config.pin_pwdn     = kPwdnGpio;
  config.pin_reset    = kResetGpio;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;  // Big-endian RGB565 (153,600 B @ QVGA)
  config.frame_size   = FRAMESIZE_QVGA;    // 320x240
  config.jpeg_quality = 12;
  config.fb_count     = 1;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  const esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    last_init_error_ = "CAM_INIT_FAIL";
    return false;
  }

  sensor_t* s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_hmirror(s, 0);
    s->set_vflip(s, 0);
  }

  initialized_ = true;
  awb_aec_locked_ = false;
  last_init_error_ = "OK";

  // Flush initial sensor warm-up frames so first SCAN is fresh.
  flushStaleFrames(3);
  return true;
}

void CamCapture::flushStaleFrames(uint8_t count) {
  if (!initialized_) {
    return;
  }
  for (uint8_t i = 0; i < count; ++i) {
    FrameBufferGuard discard(esp_camera_fb_get());
    // Destructor returns frame buffer immediately.
  }
}

FrameBufferGuard CamCapture::captureFreshFrame(bool flush_first) {
  if (!initialized_) {
    return FrameBufferGuard{};
  }
  if (flush_first) {
    flushStaleFrames(2);
  }
  return FrameBufferGuard(esp_camera_fb_get());
}

bool CamCapture::setAwbAecLock(bool locked) {
  if (!initialized_) {
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  if (s == nullptr) {
    return false;
  }
  const int enable = locked ? 0 : 1;
  s->set_whitebal(s, enable);
  s->set_awb_gain(s, enable);
  s->set_exposure_ctrl(s, enable);
  s->set_gain_ctrl(s, enable);
  awb_aec_locked_ = locked;
  return true;
}

}  // namespace cam
}  // namespace chess_robot
