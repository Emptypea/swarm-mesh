#pragma once
// Framing for the UART between a node and its host (PC or flight controller):
//   0x00 COBS( type | node | body... | crc16-ccitt LE ) 0x00
// The leading zero ends any stray text (boot log) so it cannot damage the frame.
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace swarm {

enum class SerialType : uint8_t {
  // node -> host
  Video = 'V',      // node=origin, body=JPEG
  Telemetry = 'T',  // node=origin, body=opaque
  Result = 'R',     // node=dest,   body=host tag(u32), result(u8)
  Routes = 'N',     // node=self,   body={dest, next hop, hops, metric u16}*
  Command = 'C',    // node=origin, body=opaque (drone -> flight controller)
  Link = 'L',       // node=ground, body=up(u8) (drone -> flight controller)
  // host -> node
  Send = 'S',       // node=dest,   body=host tag(u32), timeout ms(u16), command
  Publish = 'P',    // node=ignored, body=telemetry to forward to ground
};

uint16_t crc16(const uint8_t* data, size_t len);
std::vector<uint8_t> encodeSerial(SerialType type, uint8_t node, const uint8_t* body, size_t len);

class SerialDecoder {
 public:
  using Handler = std::function<void(SerialType, uint8_t node, const uint8_t* body, size_t len)>;
  explicit SerialDecoder(size_t max_frame, Handler h) : max_(max_frame), handler_(std::move(h)) {}
  void feed(uint8_t byte);

 private:
  size_t max_;
  Handler handler_;
  std::vector<uint8_t> buf_;
  bool overflow_ = false;
};

}  // namespace swarm
