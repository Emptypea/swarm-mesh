#include "serial_link.h"

namespace swarm {

uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    c ^= static_cast<uint16_t>(d[i] << 8);
    for (int b = 0; b < 8; ++b) c = static_cast<uint16_t>((c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1);
  }
  return c;
}

std::vector<uint8_t> encodeSerial(SerialType type, uint8_t node, const uint8_t* body, size_t len) {
  std::vector<uint8_t> raw;
  raw.reserve(len + 4);
  raw.push_back(static_cast<uint8_t>(type));
  raw.push_back(node);
  raw.insert(raw.end(), body, body + len);
  const uint16_t c = crc16(raw.data(), raw.size());
  raw.push_back(c & 0xFF);
  raw.push_back(c >> 8);

  std::vector<uint8_t> out;
  out.reserve(raw.size() + raw.size() / 254 + 4);
  out.push_back(0);
  size_t code_at = 1;
  uint8_t code = 1;
  out.push_back(0);
  for (uint8_t b : raw) {
    if (b) { out.push_back(b); ++code; }
    if (!b || code == 0xFF) {
      out[code_at] = code;
      code = 1;
      code_at = out.size();
      out.push_back(0);
    }
  }
  out[code_at] = code;
  out.push_back(0);
  return out;
}

void SerialDecoder::feed(uint8_t byte) {
  if (byte) {
    if (buf_.size() < max_) buf_.push_back(byte);
    else overflow_ = true;
    return;
  }
  const bool ok = !overflow_ && !buf_.empty();
  overflow_ = false;
  if (ok) {
    // Decode in place: output never overtakes input.
    size_t w = 0, r = 0;
    bool good = true;
    while (r < buf_.size()) {
      const uint8_t code = buf_[r++];
      if (r + code - 1 > buf_.size()) { good = false; break; }
      for (int i = 1; i < code; ++i) buf_[w++] = buf_[r++];
      if (code != 0xFF && r < buf_.size()) buf_[w++] = 0;
    }
    if (good && w >= 4) {
      const uint16_t c = static_cast<uint16_t>(buf_[w - 2] | (buf_[w - 1] << 8));
      if (crc16(buf_.data(), w - 2) == c)
        handler_(static_cast<SerialType>(buf_[0]), buf_[1], buf_.data() + 2, w - 4);
    }
  }
  buf_.clear();
}

}  // namespace swarm
