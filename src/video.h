#pragma once
// Video fragmentation with XOR parity, and reassembly at the ground station.
//
// Fragment payload: [0..1] frame id  [2] index  [3..4] total length  [5..] data
// Indices 0..count-1 are data; count..count+groups-1 are parity. Data fragment i
// belongs to group i % groups, so a burst of consecutive losses is spread over
// different groups. Each group can repair exactly one missing fragment.
#include <memory>

#include "wire.h"

namespace swarm {

constexpr size_t kVideoHeader = 5;
constexpr size_t kChunk = kMaxPayload - kVideoHeader;  // 228
constexpr int kFecGroup = 8;                           // data fragments per parity
constexpr size_t kMaxVideoFrame = 16 * 1024;
constexpr int kMaxData = (kMaxVideoFrame + kChunk - 1) / kChunk;       // 72
constexpr int kMaxParity = (kMaxData + kFecGroup - 1) / kFecGroup;     // 9

inline int dataCount(size_t total) { return static_cast<int>((total + kChunk - 1) / kChunk); }
inline int parityCount(size_t total) { return (dataCount(total) + kFecGroup - 1) / kFecGroup; }

// Builds fragment `index` into out (>= kMaxPayload bytes); returns its length.
size_t buildFragment(const uint8_t* frame, size_t total, uint16_t frame_id, int index, uint8_t* out);

class Reassembler {
 public:
  static constexpr int kSlots = 4;
  // On success returned data stays valid until the next add().
  struct Frame {
    NodeId origin = 0;
    uint16_t id = 0;
    const uint8_t* data = nullptr;
    size_t len = 0;
    int repaired = 0;  // fragments rebuilt from parity
  };

  Reassembler() : slots_(new Slot[kSlots]) {}
  bool add(NodeId origin, const uint8_t* payload, size_t len, uint64_t now, Frame& out);
  uint32_t incomplete() const { return incomplete_; }

 private:
  struct Slot {
    bool used = false;
    NodeId origin = 0;
    uint16_t id = 0;
    uint16_t total = 0;
    uint8_t have = 0, repaired = 0;
    uint64_t started = 0;
    bool got[kMaxData + kMaxParity];
    uint8_t buf[(kMaxData + kMaxParity) * kChunk];
  };
  Slot* slotFor(NodeId origin, uint16_t id, uint16_t total, uint64_t now);
  void repair(Slot& s, int group);

  std::unique_ptr<Slot[]> slots_;
  uint16_t last_id_[kMaxNodes + 1] = {};
  uint64_t last_at_[kMaxNodes + 1] = {};  // 0 = nothing delivered yet
  uint32_t incomplete_ = 0;
};

}  // namespace swarm
