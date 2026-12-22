#pragma once
// On-air format. Every frame fits one ESP-NOW v1 payload (250 bytes):
//
//   [0] magic  [1] net  [2] type  [3] hop-src  [4] origin  [5] dest  [6] ttl
//   [7..8] seq (LE, per origin and traffic class)   [9..] payload   [-8..] tag
//
// The tag is SipHash-2-4 over everything before it, recomputed at every hop
// because hop-src and ttl change. It authenticates; it does NOT encrypt.
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace swarm {

using NodeId = uint8_t;
constexpr NodeId kNoNode = 0;
constexpr NodeId kBroadcast = 0xFF;
constexpr int kMaxNodes = 16;  // ids 1..16; ESP-NOW caps the peer table at 20

constexpr size_t kMaxFrame = 250;
constexpr size_t kHeader = 9;
constexpr size_t kTag = 8;
constexpr size_t kMaxPayload = kMaxFrame - kHeader - kTag;  // 233
constexpr uint8_t kMagic = 0xD1;

enum class Type : uint8_t { Hello = 1, SeqReq = 2, Command = 3, Ack = 4, Telemetry = 5, Video = 6 };

// Queues are served strictly in this order.
enum Class : uint8_t { kCtrl = 0, kCmd = 1, kTelem = 2, kVideo = 3, kClasses = 4 };

inline Class classOf(Type t) {
  switch (t) {
    case Type::Hello:
    case Type::SeqReq: return kCtrl;
    case Type::Command:
    case Type::Ack: return kCmd;
    case Type::Telemetry: return kTelem;
    default: return kVideo;
  }
}

inline bool validNode(NodeId n) { return n >= 1 && n <= kMaxNodes; }

// Serial-number comparison: true if a is newer than b, across wraparound.
inline bool newer(uint16_t a, uint16_t b) { return static_cast<int16_t>(a - b) > 0; }

inline void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
inline uint16_t get16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline void put32(uint8_t* p, uint32_t v) { put16(p, v & 0xFFFF); put16(p + 2, v >> 16); }
inline uint32_t get32(const uint8_t* p) { return get16(p) | (static_cast<uint32_t>(get16(p + 2)) << 16); }

struct Header {
  uint8_t net = 0;
  Type type = Type::Hello;
  NodeId src = 0, origin = 0, dest = 0;
  uint8_t ttl = 0;
  uint16_t seq = 0;
};

uint64_t siphash24(const uint8_t key[16], const uint8_t* data, size_t len);

// Writes header + tag around a payload already placed at frame + kHeader.
// Returns the total frame length.
size_t sealFrame(uint8_t* frame, const Header& h, size_t payload_len, const uint8_t key[16]);

// Verifies length, magic, network, ids and tag. False means drop.
bool openFrame(const uint8_t* frame, size_t len, uint8_t net, const uint8_t key[16], Header& out);

}  // namespace swarm
