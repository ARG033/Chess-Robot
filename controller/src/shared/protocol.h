#ifndef CHESS_ROBOT_PROTOCOL_H
#define CHESS_ROBOT_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace chess_robot {
namespace protocol {

// Wired UART2 ASCII protocol v1 (115200 baud, 8N1, newline-terminated).
// Fixed-size buffers only — zero String concatenation, zero heap allocation.

constexpr uint32_t kProtocolVersion = 1;
constexpr size_t kMaxLineLen        = 128;  // Max bytes per line before '\n'
constexpr size_t kBoardCells        = 64;   // Order: a1..h1, a2..h8
constexpr size_t kMaxReasonLen      = 32;

enum class MsgType : uint8_t {
  NONE = 0,
  HELLO,
  READY,
  SCAN,
  BOARD,
  ERR
};

enum class ParseStatus : uint8_t {
  OK = 0,
  ERR_EMPTY,
  ERR_TRUNCATED,
  ERR_OVERSIZED,
  ERR_MALFORMED,
  ERR_UNKNOWN_CMD,
  ERR_BAD_VERSION,
  ERR_BAD_ID,
  ERR_STALE_ID,
  ERR_BAD_CELLS,
  ERR_UNKNOWN_CELL,
  ERR_BAD_CONFIDENCE
};

inline const char* statusToString(ParseStatus status) {
  switch (status) {
    case ParseStatus::OK:                 return "OK";
    case ParseStatus::ERR_EMPTY:          return "ERR_EMPTY";
    case ParseStatus::ERR_TRUNCATED:      return "ERR_TRUNCATED";
    case ParseStatus::ERR_OVERSIZED:      return "ERR_OVERSIZED";
    case ParseStatus::ERR_MALFORMED:      return "ERR_MALFORMED";
    case ParseStatus::ERR_UNKNOWN_CMD:    return "ERR_UNKNOWN_CMD";
    case ParseStatus::ERR_BAD_VERSION:    return "ERR_BAD_VERSION";
    case ParseStatus::ERR_BAD_ID:         return "ERR_BAD_ID";
    case ParseStatus::ERR_STALE_ID:       return "ERR_STALE_ID";
    case ParseStatus::ERR_BAD_CELLS:      return "ERR_BAD_CELLS";
    case ParseStatus::ERR_UNKNOWN_CELL:   return "ERR_UNKNOWN_CELL";
    case ParseStatus::ERR_BAD_CONFIDENCE: return "ERR_BAD_CONFIDENCE";
  }
  return "ERR_UNKNOWN";
}

struct Message {
  MsgType type = MsgType::NONE;
  uint32_t version = 0;
  uint32_t id = 0;
  char cells[kBoardCells + 1] = {};
  uint8_t confidence = 0;
  bool has_unknown_cell = false;
  char reason[kMaxReasonLen + 1] = {};

  void reset() {
    type = MsgType::NONE;
    version = 0;
    id = 0;
    cells[0] = '\0';
    confidence = 0;
    has_unknown_cell = false;
    reason[0] = '\0';
  }
};

struct FieldView {
  const char* data = nullptr;
  size_t len = 0;
};

inline bool parseUint32Strict(const char* data, size_t len, uint32_t& out) {
  if (data == nullptr || len == 0) {
    return false;
  }
  uint32_t val = 0;
  for (size_t i = 0; i < len; ++i) {
    const char c = data[i];
    if (c < '0' || c > '9') {
      return false;
    }
    const uint32_t digit = static_cast<uint32_t>(c - '0');
    if (val > (UINT32_MAX - digit) / 10U) {
      return false;
    }
    val = val * 10U + digit;
  }
  out = val;
  return true;
}

inline bool fieldEquals(const FieldView& f, const char* literal) {
  const size_t lit_len = strlen(literal);
  return f.len == lit_len && memcmp(f.data, literal, lit_len) == 0;
}

inline bool isPrintableAsciiNoComma(const char* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    const unsigned char c = static_cast<unsigned char>(data[i]);
    if (c < 0x20 || c > 0x7E || c == ',') {
      return false;
    }
  }
  return true;
}

// Splits `line[0..len)` by ',' into up to `max_fields`.
// Returns total number of fields found (capped at max_fields + 1 if extra exist).
inline size_t splitCsv(const char* line, size_t len, FieldView* out, size_t max_fields) {
  size_t count = 0;
  size_t start = 0;
  for (size_t i = 0; i <= len; ++i) {
    if (i == len || line[i] == ',') {
      if (count < max_fields) {
        out[count].data = line + start;
        out[count].len = i - start;
      }
      ++count;
      if (count > max_fields) {
        return count;
      }
      start = i + 1;
    }
  }
  return count;
}

inline ParseStatus parseLine(const char* line,
                             size_t len,
                             Message& out,
                             bool check_expected_id = false,
                             uint32_t expected_id = 0,
                             bool reject_unknown_cells = true) {
  out.reset();

  if (line == nullptr || len == 0) {
    return ParseStatus::ERR_EMPTY;
  }
  if (len > kMaxLineLen) {
    return ParseStatus::ERR_OVERSIZED;
  }

  // Strip a single trailing '\r' if present (CRLF support).
  if (line[len - 1] == '\r') {
    --len;
    if (len == 0) {
      return ParseStatus::ERR_EMPTY;
    }
  }

  // Reject embedded control characters or NUL bytes inside the declared length.
  for (size_t i = 0; i < len; ++i) {
    const unsigned char c = static_cast<unsigned char>(line[i]);
    if (c < 0x20 || c > 0x7E) {
      return ParseStatus::ERR_MALFORMED;
    }
  }

  constexpr size_t kMaxFields = 4;
  FieldView fields[kMaxFields];
  const size_t nfields = splitCsv(line, len, fields, kMaxFields);

  if (nfields == 0 || fields[0].len == 0) {
    return ParseStatus::ERR_EMPTY;
  }

  // HELLO,<version>
  if (fieldEquals(fields[0], "HELLO") || fieldEquals(fields[0], "READY")) {
    const bool is_hello = fieldEquals(fields[0], "HELLO");
    if (nfields < 2) {
      return ParseStatus::ERR_TRUNCATED;
    }
    if (nfields > 2) {
      return ParseStatus::ERR_MALFORMED;
    }
    uint32_t ver = 0;
    if (!parseUint32Strict(fields[1].data, fields[1].len, ver)) {
      return ParseStatus::ERR_BAD_VERSION;
    }
    if (ver != kProtocolVersion) {
      return ParseStatus::ERR_BAD_VERSION;
    }
    out.type = is_hello ? MsgType::HELLO : MsgType::READY;
    out.version = ver;
    return ParseStatus::OK;
  }

  // SCAN,<id>
  if (fieldEquals(fields[0], "SCAN")) {
    if (nfields < 2) {
      return ParseStatus::ERR_TRUNCATED;
    }
    if (nfields > 2) {
      return ParseStatus::ERR_MALFORMED;
    }
    if (fields[1].len == 0) {
      return ParseStatus::ERR_TRUNCATED;
    }
    uint32_t id = 0;
    if (!parseUint32Strict(fields[1].data, fields[1].len, id)) {
      return ParseStatus::ERR_BAD_ID;
    }
    if (check_expected_id && id != expected_id) {
      return ParseStatus::ERR_STALE_ID;
    }
    out.type = MsgType::SCAN;
    out.id = id;
    return ParseStatus::OK;
  }

  // BOARD,<id>,<64_cells>,<confidence 0..100>
  if (fieldEquals(fields[0], "BOARD")) {
    if (nfields < 4) {
      return ParseStatus::ERR_TRUNCATED;
    }
    if (nfields > 4) {
      return ParseStatus::ERR_MALFORMED;
    }
    uint32_t id = 0;
    if (!parseUint32Strict(fields[1].data, fields[1].len, id)) {
      return ParseStatus::ERR_BAD_ID;
    }
    if (check_expected_id && id != expected_id) {
      return ParseStatus::ERR_STALE_ID;
    }

    if (fields[2].len < kBoardCells) {
      return ParseStatus::ERR_TRUNCATED;
    }
    if (fields[2].len > kBoardCells) {
      return ParseStatus::ERR_BAD_CELLS;
    }

    bool saw_unknown = false;
    for (size_t i = 0; i < kBoardCells; ++i) {
      const char c = fields[2].data[i];
      if (c == '.' || c == 'M' || c == 'O') {
        out.cells[i] = c;
      } else if (c == '?') {
        out.cells[i] = c;
        saw_unknown = true;
      } else {
        out.reset();
        return ParseStatus::ERR_BAD_CELLS;
      }
    }
    out.cells[kBoardCells] = '\0';
    out.has_unknown_cell = saw_unknown;

    if (fields[3].len == 0) {
      out.reset();
      return ParseStatus::ERR_TRUNCATED;
    }
    uint32_t conf = 0;
    if (!parseUint32Strict(fields[3].data, fields[3].len, conf) || conf > 100U) {
      out.reset();
      return ParseStatus::ERR_BAD_CONFIDENCE;
    }

    out.type = MsgType::BOARD;
    out.id = id;
    out.confidence = static_cast<uint8_t>(conf);

    if (saw_unknown && reject_unknown_cells) {
      return ParseStatus::ERR_UNKNOWN_CELL;
    }
    return ParseStatus::OK;
  }

  // ERR,<id>,<reason>
  if (fieldEquals(fields[0], "ERR")) {
    if (nfields < 3) {
      return ParseStatus::ERR_TRUNCATED;
    }
    if (nfields > 3) {
      return ParseStatus::ERR_MALFORMED;
    }
    uint32_t id = 0;
    if (!parseUint32Strict(fields[1].data, fields[1].len, id)) {
      return ParseStatus::ERR_BAD_ID;
    }
    if (check_expected_id && id != expected_id) {
      return ParseStatus::ERR_STALE_ID;
    }
    if (fields[2].len == 0) {
      return ParseStatus::ERR_TRUNCATED;
    }
    if (fields[2].len > kMaxReasonLen || !isPrintableAsciiNoComma(fields[2].data, fields[2].len)) {
      return ParseStatus::ERR_MALFORMED;
    }
    out.type = MsgType::ERR;
    out.id = id;
    memcpy(out.reason, fields[2].data, fields[2].len);
    out.reason[fields[2].len] = '\0';
    return ParseStatus::OK;
  }

  return ParseStatus::ERR_UNKNOWN_CMD;
}

// Non-blocking, heap-free line assembler for UART byte streams.
class LineAssembler {
 public:
  void reset() {
    len_ = 0;
    overflow_ = false;
  }

  // Feeds one byte. Returns true when a complete line terminated by '\n' ends.
  // If the line exceeded kMaxLineLen, `out_oversized` is set true and the
  // internal buffer is cleared cleanly for the next line.
  bool feed(char c, const char*& out_line, size_t& out_len, bool& out_oversized) {
    out_line = nullptr;
    out_len = 0;
    out_oversized = false;

    if (c == '\n') {
      if (overflow_) {
        overflow_ = false;
        len_ = 0;
        out_oversized = true;
        return true;
      }
      buf_[len_] = '\0';
      out_line = buf_;
      out_len = len_;
      len_ = 0;
      return true;
    }

    if (overflow_) {
      return false;
    }

    if (len_ >= kMaxLineLen) {
      overflow_ = true;
      len_ = 0;
      return false;
    }

    buf_[len_++] = c;
    return false;
  }

  bool isOverflowed() const { return overflow_; }

 private:
  char buf_[kMaxLineLen + 1] = {};
  size_t len_ = 0;
  bool overflow_ = false;
};

// Bounded formatters (always include '\n' termination when buffer permits).
inline bool formatHello(char* dst, size_t cap) {
  const int n = snprintf(dst, cap, "HELLO,%lu\n", static_cast<unsigned long>(kProtocolVersion));
  return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool formatReady(char* dst, size_t cap) {
  const int n = snprintf(dst, cap, "READY,%lu\n", static_cast<unsigned long>(kProtocolVersion));
  return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool formatScan(uint32_t id, char* dst, size_t cap) {
  const int n = snprintf(dst, cap, "SCAN,%lu\n", static_cast<unsigned long>(id));
  return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool formatBoard(uint32_t id, const char* cells64, uint8_t confidence, char* dst, size_t cap) {
  if (cells64 == nullptr || strlen(cells64) != kBoardCells || confidence > 100U) {
    return false;
  }
  const int n = snprintf(dst,
                         cap,
                         "BOARD,%lu,%s,%u\n",
                         static_cast<unsigned long>(id),
                         cells64,
                         static_cast<unsigned>(confidence));
  return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool formatErr(uint32_t id, const char* reason, char* dst, size_t cap) {
  if (reason == nullptr || reason[0] == '\0') {
    return false;
  }
  const int n = snprintf(dst,
                         cap,
                         "ERR,%lu,%s\n",
                         static_cast<unsigned long>(id),
                         reason);
  return n > 0 && static_cast<size_t>(n) < cap;
}

}  // namespace protocol
}  // namespace chess_robot

#endif  // CHESS_ROBOT_PROTOCOL_H
