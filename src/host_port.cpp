#include "host_port.h"

namespace swarm {

constexpr uint64_t kReportUs = 500000;
constexpr uint64_t kLinkLostUs = 2000000;  // no route to ground this long = link down

HostPort::HostPort(Writer w)
    : write_(std::move(w)), decoder_(300, [this](SerialType t, uint8_t node, const uint8_t* b, size_t n) {
        handle(t, node, b, n);
      }) {}

void HostPort::feed(uint8_t byte, uint64_t now) {
  now_ = now;
  decoder_.feed(byte);
}

void HostPort::handle(SerialType type, uint8_t dest, const uint8_t* b, size_t n) {
  if (!node_) return;
  if (type == SerialType::Send && n >= 6) {
    const uint32_t tag = get32(b);
    if (!node_->sendCommand(dest, tag, b + 6, n - 6, get16(b + 4), now_))
      onCommandResult(dest, tag, CommandResult::NotSent);
  } else if (type == SerialType::Publish) {
    node_->sendTelemetry(ground_, b, n, now_);
  }
}

void HostPort::tick(uint64_t now) {
  now_ = now;
  if (!node_) return;
  const bool is_ground = node_->id() == ground_;
  if (!is_ground && node_->route(ground_).next) last_route_ = now;
  if (now < next_report_) return;
  next_report_ = now + kReportUs;
  if (is_ground) {
    uint8_t p[kMaxNodes * 5];
    size_t n = 0;
    for (int d = 1; d <= kMaxNodes; ++d) {
      const auto r = node_->route(d);
      if (!r.next) continue;
      p[n++] = d;
      p[n++] = r.next;
      p[n++] = r.hops;
      put16(p + n, r.metric);
      n += 2;
    }
    write_(encodeSerial(SerialType::Routes, node_->id(), p, n), false);
  } else {
    // Sent continuously, so the flight controller can also treat silence as link loss.
    const uint8_t up = last_route_ && now - last_route_ < kLinkLostUs;
    write_(encodeSerial(SerialType::Link, ground_, &up, 1), false);
  }
}

void HostPort::onCommand(NodeId from, const uint8_t* d, size_t n) {
  write_(encodeSerial(SerialType::Command, from, d, n), false);
}
void HostPort::onCommandResult(NodeId dest, uint32_t tag, CommandResult r) {
  uint8_t p[5];
  put32(p, tag);
  p[4] = static_cast<uint8_t>(r);
  write_(encodeSerial(SerialType::Result, dest, p, sizeof p), false);
}
void HostPort::onTelemetry(NodeId from, const uint8_t* d, size_t n) {
  write_(encodeSerial(SerialType::Telemetry, from, d, n), false);
}
void HostPort::onVideoFrame(const Reassembler::Frame& f) {
  write_(encodeSerial(SerialType::Video, f.origin, f.data, f.len), true);
}

}  // namespace swarm
