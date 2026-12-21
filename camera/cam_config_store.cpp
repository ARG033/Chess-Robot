#include "cam_config_store.h"

#include <Preferences.h>
#include <stddef.h>
#include <stdint.h>

namespace chess_robot {
namespace cam {
namespace {

constexpr const char* kNamespace = "chess_cam";
constexpr const char* kKeyBlob   = "vcfg";
constexpr uint32_t kBlobMagic    = 0x43414D31u;  // "CAM1"
constexpr uint32_t kBlobVersion  = 1u;

struct PersistedVisionBlob {
  uint32_t magic;
  uint32_t version;
  vision::VisionConfig cfg;
  uint32_t checksum;
};

uint32_t fnv1a(const uint8_t* data, size_t len) {
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < len; ++i) {
    hash ^= static_cast<uint32_t>(data[i]);
    hash *= 16777619u;
  }
  return hash;
}

uint32_t computeBlobChecksum(const PersistedVisionBlob& blob) {
  return fnv1a(reinterpret_cast<const uint8_t*>(&blob),
               offsetof(PersistedVisionBlob, checksum));
}

}  // namespace

bool CamConfigStore::load(vision::VisionConfig& out_cfg) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) {
    return false;
  }
  const size_t len = prefs.getBytesLength(kKeyBlob);
  if (len != sizeof(PersistedVisionBlob)) {
    prefs.end();
    return false;
  }
  PersistedVisionBlob blob = {};
  const size_t read = prefs.getBytes(kKeyBlob, &blob, sizeof(blob));
  prefs.end();

  if (read != sizeof(blob)) {
    return false;
  }
  if (blob.magic != kBlobMagic || blob.version != kBlobVersion) {
    return false;
  }
  if (blob.checksum != computeBlobChecksum(blob)) {
    return false;
  }

  out_cfg = blob.cfg;
  return true;
}

bool CamConfigStore::save(const vision::VisionConfig& cfg) {
  PersistedVisionBlob blob = {};
  blob.magic = kBlobMagic;
  blob.version = kBlobVersion;
  blob.cfg = cfg;
  blob.checksum = computeBlobChecksum(blob);

  Preferences prefs;
  if (!prefs.begin(kNamespace, false)) {
    return false;
  }
  const size_t written = prefs.putBytes(kKeyBlob, &blob, sizeof(blob));
  prefs.end();
  return written == sizeof(blob);
}

bool CamConfigStore::reset() {
  Preferences prefs;
  if (!prefs.begin(kNamespace, false)) {
    return false;
  }
  const bool ok = prefs.remove(kKeyBlob);
  prefs.end();
  return ok;
}

}  // namespace cam
}  // namespace chess_robot
