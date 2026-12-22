#include "video.h"

namespace swarm {

constexpr uint64_t kFrameIdMemoryUs = 2000000;  // after this, accept any id (sender rebooted)

size_t buildFragment(const uint8_t* frame, size_t total, uint16_t id, int index, uint8_t* out) {
  const int count = dataCount(total), groups = parityCount(total);
  put16(out, id);
  out[2] = static_cast<uint8_t>(index);
  put16(out + 3, static_cast<uint16_t>(total));
  uint8_t* body = out + kVideoHeader;
  auto chunkLen = [&](int i) { return i == count - 1 ? total - i * kChunk : kChunk; };
  if (index < count) {
    std::memcpy(body, frame + index * kChunk, chunkLen(index));
    return kVideoHeader + chunkLen(index);
  }
  std::memset(body, 0, kChunk);
  for (int i = index - count; i < count; i += groups) {
    const uint8_t* src = frame + i * kChunk;
    for (size_t b = 0, n = chunkLen(i); b < n; ++b) body[b] ^= src[b];
  }
  return kVideoHeader + kChunk;
}

Reassembler::Slot* Reassembler::slotFor(NodeId origin, uint16_t id, uint16_t total, uint64_t now) {
  Slot* victim = nullptr;
  for (int i = 0; i < kSlots; ++i) {
    Slot& s = slots_[i];
    if (s.used && s.origin == origin && s.id == id) return s.total == total ? &s : nullptr;
    // Prefer a free slot, otherwise evict the oldest partial frame.
    if (!victim || (!s.used && victim->used) ||
        (s.used == victim->used && s.started < victim->started))
      victim = &s;
  }
  if (victim->used) ++incomplete_;
  victim->used = true;
  victim->origin = origin;
  victim->id = id;
  victim->total = total;
  victim->have = victim->repaired = 0;
  victim->started = now;
  std::memset(victim->got, 0, sizeof victim->got);
  std::memset(victim->buf, 0, sizeof victim->buf);  // short last chunk must XOR as zeros
  return victim;
}

void Reassembler::repair(Slot& s, int group) {
  const int count = dataCount(s.total), groups = parityCount(s.total);
  if (!s.got[count + group]) return;
  int missing = -1;
  for (int i = group; i < count; i += groups) {
    if (s.got[i]) continue;
    if (missing >= 0) return;  // two holes: one parity cannot fix it (yet)
    missing = i;
  }
  if (missing < 0) return;
  uint8_t* dst = s.buf + missing * kChunk;
  std::memcpy(dst, s.buf + (count + group) * kChunk, kChunk);
  for (int i = group; i < count; i += groups) {
    if (i == missing) continue;
    const uint8_t* src = s.buf + i * kChunk;
    for (size_t b = 0; b < kChunk; ++b) dst[b] ^= src[b];
  }
  s.got[missing] = true;
  ++s.have;
  ++s.repaired;
}

bool Reassembler::add(NodeId origin, const uint8_t* p, size_t len, uint64_t now, Frame& out) {
  if (!validNode(origin) || len <= kVideoHeader || len > kMaxPayload) return false;
  const uint16_t id = get16(p), total = get16(p + 3);
  const int index = p[2];
  if (total == 0 || total > kMaxVideoFrame) return false;
  const int count = dataCount(total), groups = parityCount(total);
  if (index >= count + groups) return false;
  const size_t body = len - kVideoHeader;
  const size_t expect = index == count - 1 ? total - index * kChunk : kChunk;
  if (body != expect) return false;

  // Frames are shown in order: anything at or before the last one is useless.
  if (last_at_[origin] && now - last_at_[origin] < kFrameIdMemoryUs && !newer(id, last_id_[origin]))
    return false;

  Slot* s = slotFor(origin, id, total, now);
  if (!s || s->got[index]) return false;
  s->got[index] = true;
  std::memcpy(s->buf + index * kChunk, p + kVideoHeader, body);
  if (index < count) ++s->have;
  repair(*s, index < count ? index % groups : index - count);
  if (s->have < count) return false;

  s->used = false;
  last_id_[origin] = id;
  last_at_[origin] = now ? now : 1;
  for (int i = 0; i < kSlots; ++i) {  // older partials can no longer be shown
    Slot& o = slots_[i];
    if (o.used && o.origin == origin && !newer(o.id, id)) { o.used = false; ++incomplete_; }
  }
  out.origin = origin;
  out.id = id;
  out.data = s->buf;
  out.len = total;
  out.repaired = s->repaired;
  return true;
}

}  // namespace swarm
