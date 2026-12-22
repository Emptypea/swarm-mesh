#pragma once
// Discrete-event simulator for a shared 2.4 GHz channel. It models: log-distance path
// loss, per-packet fading, carrier sense, collisions and hidden terminals, unicast MAC
// ack/retry with exponential backoff, and node death/reboot. It does not model antenna
// patterns, multipath, Wi-Fi interference or real driver latency: treat its numbers as
// comparisons between designs, not as flight-test predictions.
#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <queue>
#include <random>
#include <string>
#include <vector>

#include "mesh_node.h"

namespace sim {
using namespace swarm;

struct Phy {
  const char* name;
  double mbps;
  double preamble_us;
  double sensitivity;  // dBm, ESP32 datasheet order of magnitude
};
constexpr Phy k1M{"1M DSSS", 1, 192, -97};
constexpr Phy k6M{"6M OFDM", 6, 20, -91};
constexpr Phy k24M{"24M OFDM", 24, 20, -83};

class World;

class SimNode : public Radio, public App {
 public:
  SimNode(World& w, Config c, double x, double y) : world(w), cfg(c), x(x), y(y) {}
  bool send(NodeId to, const uint8_t* d, size_t n) override;
  void onCommand(NodeId, const uint8_t* d, size_t n) override { 
    commands.emplace_back(d, d + n);
    if (on_command) on_command(commands.back());
  }
  void onCommandResult(NodeId dest, uint32_t tag, CommandResult r) override {
    results[tag] = r;
    if (on_result) on_result(dest, tag, r);
  }
  void onTelemetry(NodeId from, const uint8_t* d, size_t n) override {
    ++telemetry[from];
    if (on_telemetry) on_telemetry(from, d, n);
  }
  void onVideoFrame(const Reassembler::Frame& f) override { if (on_video) on_video(f); }

  World& world;
  Config cfg;
  double x, y, vx = 0, vy = 0, z = 0;
  bool alive = false;
  uint32_t boot = 0;
  std::unique_ptr<MeshNode> node;
  App* app = nullptr;  // replaces the recording callbacks below; set, then boot() again
  std::vector<std::vector<uint8_t>> commands;
  std::map<uint32_t, CommandResult> results;
  std::map<NodeId, int> telemetry;
  std::function<void(NodeId, uint32_t, CommandResult)> on_result;
  std::function<void(NodeId, const uint8_t*, size_t)> on_telemetry;
  std::function<void(const Reassembler::Frame&)> on_video;
  std::function<void(const std::vector<uint8_t>&)> on_command;
};

class World {
 public:
  explicit World(uint32_t seed, Phy p = k6M) : phy(p), rng(seed) {}

  SimNode& add(double x, double y, bool ground = false) {
    Config c;
    c.id = static_cast<NodeId>(nodes.size() + 1);
    c.ground = 1;
    for (int i = 0; i < 16; ++i) c.key[i] = i;
    c.video_tx = !ground;
    c.video_rx = ground;
    c.rssi_floor = static_cast<int>(phy.sensitivity);
    nodes.push_back(std::make_unique<SimNode>(*this, c, x, y));
    boot(*nodes.back());
    return *nodes.back();
  }
  void boot(SimNode& n) {
    kill(n);
    n.cfg.seed = rng();
    n.cfg.session = rng();
    n.node = std::make_unique<MeshNode>(n.cfg, n, n.app ? *n.app : n);
    n.alive = true;
    n.node->begin(now);
    tickLoop(n, n.boot);
  }
  void kill(SimNode& n) { n.alive = false; ++n.boot; }
  SimNode& at(NodeId id) { return *nodes[id - 1]; }

  void after(uint64_t us, std::function<void()> f) { events.push({now + us, ++counter, std::move(f)}); }
  void run(double seconds) {
    const uint64_t end = now + static_cast<uint64_t>(seconds * 1e6);
    while (!events.empty() && events.top().at <= end) {
      Event e = events.top();
      events.pop();
      now = e.at;
      e.fn();
    }
    now = end;
  }

  double rssi(const SimNode& a, const SimNode& b) const {
    const double d = std::max(1.0, std::hypot(a.x - b.x, a.y - b.y, a.z - b.z));
    const auto s = shadow.find(std::minmax(a.cfg.id, b.cfg.id));
    return 20.0 - 40.0 - 10 * path_exp * std::log10(d) - (s == shadow.end() ? 0 : s->second) -
           (obstruction ? obstruction(a, b) : 0);
  }
  // Obstruct a pair (terrain, building) so that a relay is really needed. Doubling the
  // distance alone costs only ~7 dB, which leaves the "far" node half reachable.
  void obstruct(NodeId a, NodeId b, double db = 15) { shadow[std::minmax(a, b)] = db; }
  // n nodes in a row, ground first, each hearing only its neighbours.
  void addChain(int n, double gap) {
    for (int i = 0; i < n; ++i) {
      add(i * gap, 0, i == 0);
      for (int j = 1; j < i; ++j) obstruct(j, i + 1);
    }
  }
  double uniform() { return std::uniform_real_distribution<>(0, 1)(rng); }

  // Follows live next hops for every (source, dest). True if any cycle exists.
  bool hasLoop() const {
    for (auto& s : nodes)
      for (auto& d : nodes) {
        if (s == d || !s->alive) continue;
        const SimNode* cur = s.get();
        size_t steps = 0;
        while (cur != d.get() && cur->alive) {
          const NodeId next = cur->node->route(d->cfg.id).next;
          if (!next) break;
          if (++steps > nodes.size()) return true;
          cur = nodes[next - 1].get();
        }
      }
    return false;
  }

  void transmit(SimNode& n, NodeId to, std::vector<uint8_t> data) {
    // 802.11 always backs off between frames, otherwise one sender would hog the channel.
    auto d = std::make_shared<std::vector<uint8_t>>(std::move(data));
    after(34 + backoff(0), [this, &n, boot = n.boot, to, d] { attempt(n, boot, to, d, 0); });
  }

  Phy phy;
  double path_exp = 2.4, fading_db = 3.0, extra_loss = 0.0;
  std::map<std::pair<NodeId, NodeId>, double> shadow;
  std::function<double(const SimNode&, const SimNode&)> obstruction;  // extra dB, e.g. buildings
  std::vector<std::unique_ptr<SimNode>> nodes;
  std::mt19937 rng;
  uint64_t now = 1000;
  std::function<void(NodeId from, NodeId to, const std::vector<uint8_t>&)> sniffer;

 private:
  struct Event {
    uint64_t at, order;
    std::function<void()> fn;
    bool operator<(const Event& o) const { return at != o.at ? at > o.at : order > o.order; }
  };
  struct Tx { const SimNode* src; uint64_t start, end; };

  void tickLoop(SimNode& n, uint32_t boot) {
    if (!n.alive || n.boot != boot) return;
    n.node->tick(now);
    n.x += n.vx * 1e-3;
    n.y += n.vy * 1e-3;
    after(1000, [this, &n, boot] { tickLoop(n, boot); });
  }

  void attempt(SimNode& n, uint32_t boot, NodeId to, std::shared_ptr<std::vector<uint8_t>> d, int tries) {
    if (!n.alive || n.boot != boot) return;
    while (!air.empty() && air.front().end + 50000 < now) air.pop_front();
    // Carrier sense; a transmission younger than one slot is not yet audible.
    uint64_t busy_until = 0;
    for (auto& t : air)
      if (t.src != &n && t.end > now && t.start + 9 <= now && rssi(*t.src, n) > -95)
        busy_until = std::max(busy_until, t.end);
    if (busy_until) {
      after(busy_until - now + 34 + backoff(tries), [=, this, &n] { attempt(n, boot, to, d, tries); });
      return;
    }
    const bool bcast = to == kBroadcast;
    const uint64_t air_us = phy.preamble_us + (d->size() + 43) * 8 / phy.mbps + (bcast ? 0 : 16 + phy.preamble_us + 24);
    const uint64_t start = now;
    air.push_back({&n, start, now + air_us});
    after(air_us, [=, this, &n] {
      if (n.boot != boot) return;
      if (sniffer) sniffer(n.cfg.id, to, *d);
      if (bcast) {
        for (auto& r : nodes)
          if (r.get() != &n) { double s; if (received(n, *r, start, s)) r->node->onReceive(d->data(), d->size(), s, now); }
        n.node->onTxDone(true, now);
        return;
      }
      SimNode& r = at(to);
      double s, ignored;
      if (received(n, r, start, s)) {
        const bool ack = received(r, n, now, ignored);
        r.node->onReceive(d->data(), d->size(), s, now);
        if (ack) { n.node->onTxDone(true, now); return; }
      }
      if (tries >= 7) { n.node->onTxDone(false, now); return; }
      after(34 + backoff(tries + 1), [=, this, &n] { attempt(n, boot, to, d, tries + 1); });
    });
  }
  uint64_t backoff(int tries) { return 9 * (rng() % (std::min(1023, (16 << tries) - 1) + 1)); }

  bool received(const SimNode& a, const SimNode& b, uint64_t start, double& strength) {
    if (!a.alive || !b.alive) return false;
    strength = rssi(a, b) + std::normal_distribution<>(0, fading_db)(rng);
    if (uniform() > 1 / (1 + std::exp(phy.sensitivity - strength))) return false;
    if (uniform() < extra_loss) return false;
    for (auto& t : air) {
      if (t.src == &a || t.end <= start || t.start >= now) continue;
      if (t.src == &b) return false;                       // half duplex
      if (rssi(*t.src, b) > strength - 10) return false;   // collision
    }
    return true;
  }

  std::priority_queue<Event> events;
  uint64_t counter = 0;
  std::deque<Tx> air;
};

inline bool SimNode::send(NodeId to, const uint8_t* d, size_t n) {
  world.transmit(*this, to, std::vector<uint8_t>(d, d + n));
  return true;
}

// Keeps offering camera frames; the mesh refuses while busy, like the real camera loop.
inline void cameraLoop(World& w, SimNode& n, size_t frame_bytes, double fps) {
  std::vector<uint8_t> f(frame_bytes);
  for (auto& b : f) b = w.rng();
  if (n.alive) {
    put32(f.data(), static_cast<uint32_t>(w.now));  // capture time, to measure latency
    n.node->offerVideo(1, f.data(), f.size(), w.now);
  }
  w.after(static_cast<uint64_t>(1e6 / fps), [&w, &n, frame_bytes, fps] { cameraLoop(w, n, frame_bytes, fps); });
}

}  // namespace sim
