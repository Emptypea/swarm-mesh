#include "wire.h"

namespace swarm {

static inline uint64_t rotl(uint64_t x, int b) { return (x << b) | (x >> (64 - b)); }
static inline uint64_t load64(const uint8_t* p) {
  return get32(p) | (static_cast<uint64_t>(get32(p + 4)) << 32);
}

uint64_t siphash24(const uint8_t key[16], const uint8_t* data, size_t len) {
  const uint64_t k0 = load64(key), k1 = load64(key + 8);
  uint64_t v0 = k0 ^ 0x736f6d6570736575ULL, v1 = k1 ^ 0x646f72616e646f6dULL;
  uint64_t v2 = k0 ^ 0x6c7967656e657261ULL, v3 = k1 ^ 0x7465646279746573ULL;
  auto round = [&] {
    v0 += v1; v1 = rotl(v1, 13); v1 ^= v0; v0 = rotl(v0, 32);
    v2 += v3; v3 = rotl(v3, 16); v3 ^= v2;
    v0 += v3; v3 = rotl(v3, 21); v3 ^= v0;
    v2 += v1; v1 = rotl(v1, 17); v1 ^= v2; v2 = rotl(v2, 32);
  };
  const size_t whole = len & ~size_t{7};
  for (size_t i = 0; i < whole; i += 8) {
    const uint64_t m = load64(data + i);
    v3 ^= m; round(); round(); v0 ^= m;
  }
  uint64_t last = static_cast<uint64_t>(len & 0xFF) << 56;
  for (size_t i = whole; i < len; ++i) last |= static_cast<uint64_t>(data[i]) << (8 * (i - whole));
  v3 ^= last; round(); round(); v0 ^= last;
  v2 ^= 0xFF;
  for (int i = 0; i < 4; ++i) round();
  return v0 ^ v1 ^ v2 ^ v3;
}

size_t sealFrame(uint8_t* f, const Header& h, size_t payload_len, const uint8_t key[16]) {
  f[0] = kMagic;
  f[1] = h.net;
  f[2] = static_cast<uint8_t>(h.type);
  f[3] = h.src;
  f[4] = h.origin;
  f[5] = h.dest;
  f[6] = h.ttl;
  put16(f + 7, h.seq);
  const size_t n = kHeader + payload_len;
  const uint64_t tag = siphash24(key, f, n);
  put32(f + n, static_cast<uint32_t>(tag));
  put32(f + n + 4, static_cast<uint32_t>(tag >> 32));
  return n + kTag;
}

bool openFrame(const uint8_t* f, size_t len, uint8_t net, const uint8_t key[16], Header& h) {
  if (len < kHeader + kTag || len > kMaxFrame || f[0] != kMagic || f[1] != net) return false;
  if (f[2] < 1 || f[2] > static_cast<uint8_t>(Type::Video)) return false;
  if (!validNode(f[3]) || !validNode(f[4])) return false;
  if (!validNode(f[5]) && f[5] != kBroadcast) return false;
  const size_t n = len - kTag;
  if (siphash24(key, f, n) != load64(f + n)) return false;
  h.net = f[1];
  h.type = static_cast<Type>(f[2]);
  h.src = f[3];
  h.origin = f[4];
  h.dest = f[5];
  h.ttl = f[6];
  h.seq = get16(f + 7);
  return true;
}

}  // namespace swarm
