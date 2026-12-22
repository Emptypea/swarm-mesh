#pragma once
// One mesh node. Pure logic: no Arduino, no heap in the steady state, no threads.
// The owner feeds it time, received frames and transmit results from ONE task.
#include <memory>

#include "video.h"
#include "wire.h"

namespace swarm {

// Timings in microseconds. See docs/DESIGN.md for why these values.
constexpr uint64_t kHelloUs = 200000;           // routing beacon interval (+-25% jitter)
constexpr uint64_t kNeighborTimeoutUs = 1200000;  // silent neighbour is gone
constexpr uint64_t kQuietStartUs = 1400000;     // no routing after boot, see DESIGN "Reboots"
constexpr uint64_t kTriggerGapUs = 20000;       // min spacing of triggered hellos
constexpr int kSeqBumpEvery = 5;                // hellos per own route-seq increment
constexpr int kFailsToKill = 3;                 // consecutive unacked unicasts = link down
constexpr int kMaxAttempts = 5;                 // link-layer sends per packet per hop
constexpr uint8_t kTtl = 8;
constexpr size_t kMaxCommand = 200;
constexpr size_t kMaxTelemetry = kMaxPayload;

enum class CommandResult : uint8_t {
  Delivered = 0,    // destination handed it to its application, exactly once per boot
  NotSent = 1,      // never left this node: definitely not executed
  Unconfirmed = 2,  // sent, no ack before the deadline: MAY have been executed
};

class Radio {
 public:
  virtual ~Radio() = default;
  // Start one transmission. If true, onTxDone() must follow. to == kBroadcast allowed.
  virtual bool send(NodeId to, const uint8_t* data, size_t len) = 0;
};

class App {
 public:
  virtual ~App() = default;
  virtual void onCommand(NodeId from, const uint8_t* data, size_t len) {}
  virtual void onCommandResult(NodeId dest, uint32_t tag, CommandResult r) {}
  virtual void onTelemetry(NodeId from, const uint8_t* data, size_t len) {}
  virtual void onVideoFrame(const Reassembler::Frame& f) {}
  virtual void onRoute(NodeId dest, NodeId next_hop /* kNoNode = lost */) {}
};

struct Config {
  NodeId id = 1;
  NodeId ground = 1;  // commands are accepted from this node only
  uint8_t net = 1;
  uint8_t key[16] = {};
  uint32_t seed = 1;     // any per-boot random value
  uint32_t session = 1;  // per-boot, unpredictable: defeats replay of old commands
  bool video_tx = false;  // allocates a 16 KB frame buffer
  bool video_rx = false;  // allocates ~75 KB of reassembly slots
  int rssi_floor = -91;   // receiver sensitivity at the configured PHY rate, dBm
};

struct Stats {
  uint32_t tx_ok = 0, tx_fail = 0, rx = 0, rx_rejected = 0, duplicates = 0, forwarded = 0;
  uint32_t dropped_queue = 0, dropped_expired = 0, dropped_attempts = 0, dropped_ttl = 0;
  uint32_t link_kills = 0;  // links declared dead from missing MAC acks
  uint32_t rescued = 0;     // packets delivered via a second next hop after the first failed
  uint32_t video_repaired = 0;
};

class MeshNode {
 public:
  MeshNode(const Config& cfg, Radio& radio, App& app);

  void begin(uint64_t now);
  void tick(uint64_t now);  // call at least every few ms
  void onReceive(const uint8_t* frame, size_t len, int rssi, uint64_t now);
  void onTxDone(bool acked, uint64_t now);

  // Queues a command; the outcome arrives in onCommandResult(). False = rejected now.
  bool sendCommand(NodeId dest, uint32_t tag, const uint8_t* data, size_t len,
                   uint32_t timeout_ms, uint64_t now);
  bool sendTelemetry(NodeId dest, const uint8_t* data, size_t len, uint64_t now);
  // Copies one frame. False while the previous one is still going out: drop the frame
  // and offer the next, so the frame rate adapts to the path instead of building delay.
  bool offerVideo(NodeId dest, const uint8_t* data, size_t len, uint64_t now);
  bool videoIdle() const { return !vtx_.active; }

  struct RouteInfo { NodeId next = kNoNode; uint16_t metric = 0; uint8_t hops = 0; };
  RouteInfo route(NodeId dest) const;
  const Stats& stats() const { return stats_; }
  NodeId id() const { return cfg_.id; }

 private:
  static constexpr int N = kMaxNodes + 1;  // index by id

  // What a neighbour last told us about one destination.
  struct Advert {
    bool valid = false;
    uint16_t seq = 0;
    uint16_t metric = 0;    // latest cost
    uint16_t feasible = 0;  // lowest cost it advertised at this seq
    uint8_t hops = 0;
  };
  struct Neighbor {
    bool known = false;
    uint64_t heard = 0;     // any frame
    uint64_t hello_at = 0;  // last hello
    uint16_t hello_seq = 0;
    uint8_t history = 0;   // last 8 hellos, bit set = received
    uint8_t hears_us = 0;  // how many of our last 8 hellos it received
    uint8_t fails = 0;
    bool up = false;
    int16_t rssi_x8 = 0;
    Advert adv[N];
  };
  struct Route {
    NodeId next = kNoNode;
    uint16_t seq = 0, metric = 0;
    uint8_t hops = 0;
    // Feasibility distance: best (seq, metric) we ever advertised. Never loosened.
    bool fd_valid = false;
    uint16_t fd_seq = 0, fd_metric = 0;
    uint64_t wanted_until = 0;  // someone needs a fresher seq
    uint64_t next_request = 0;
  };
  struct Window {  // duplicate filter
    bool valid = false;
    uint16_t top = 0;
    uint64_t bits = 0, at = 0;
    bool accept(uint16_t seq, uint64_t now);
  };
  struct Packet {
    bool used = false;
    Header h;
    uint8_t attempts = 0;
    NodeId tried = kNoNode;
    uint32_t order = 0;
    uint64_t queued = 0;
    uint8_t len = 0;
    uint8_t frame[kMaxFrame];
  };
  struct PendingCommand {
    bool used = false, active = false, sent = false;
    NodeId dest = 0;
    uint32_t tag = 0, order = 0, counter = 0, rto = 0;
    uint64_t deadline = 0, next_at = 0;
    uint8_t len = 0;
    uint8_t data[kMaxCommand];
  };
  struct VideoTx {
    bool active = false;
    NodeId dest = 0;
    uint16_t id = 0, len = 0;
    int next = 0;
    uint64_t started = 0, next_at = 0;
  };

  // routing
  bool updateLink(Neighbor& n, uint64_t now);
  static int helloCount(const Neighbor& n, uint64_t now);
  uint32_t linkCost(const Neighbor& n, uint64_t now) const;
  void handleHello(const Header& h, const uint8_t* p, size_t len, uint64_t now);
  void handleSeqReq(const Header& h, const uint8_t* p, size_t len, uint64_t now);
  void killLink(NodeId id, uint64_t now);
  void selectRoutes(uint64_t now);
  void requestSeq(NodeId dest, uint16_t wanted, uint64_t now);
  bool sendHello(uint64_t now);
  bool repeatHello(uint64_t now);
  // data plane
  bool enqueue(Header h, const uint8_t* payload, size_t len, uint64_t now);
  Packet* allocate(Class c, uint64_t now);
  void pump(uint64_t now);
  void deliver(const Header& h, const uint8_t* p, size_t len, uint64_t now);
  void handleCommand(const Header& h, const uint8_t* p, size_t len, uint64_t now);
  void handleAck(const Header& h, const uint8_t* p, size_t len, uint64_t now);
  void pumpCommands(uint64_t now);
  void pumpVideo(uint64_t now);
  uint32_t random();

  Config cfg_;
  Radio& radio_;
  App& app_;
  Stats stats_;
  uint32_t rng_;

  uint64_t quiet_until_ = 0, next_hello_ = 0, last_hello_ = 0, next_select_ = 0;
  bool trigger_ = false;
  int boot_hellos_ = 3;
  uint8_t hello_[kMaxFrame];  // last hello, repeated as unicast to neighbours that miss them
  size_t hello_len_ = 0;
  uint32_t repeat_hello_ = 0;  // bit per neighbour id
  uint16_t hello_seq_ = 0;
  // Starts at 0, never random: wraparound comparison is not transitive across large jumps,
  // so nodes could disagree on which seq is newer and loop. The swarm tells us the old value.
  uint16_t route_seq_ = 0;
  int hellos_since_bump_ = 0;
  Neighbor nb_[N];
  Route rt_[N];

  static constexpr int kDepth[kClasses] = {6, 8, 8, 24};
  static constexpr int kSlots = 6 + 8 + 8 + 24;
  Packet slots_[kSlots];
  uint32_t order_ = 0;
  uint16_t seq_[kClasses];
  Window seen_[N][kClasses];

  bool busy_ = false;         // a transmission is in flight
  Packet* inflight_ = nullptr;  // null while busy_ = a hello, broadcast or repeated
  NodeId inflight_to_ = kNoNode;
  uint64_t inflight_at_ = 0, retry_radio_at_ = 0;
  uint32_t service_us_ = 1000;  // smoothed time per unicast, including contention

  PendingCommand cmds_[8];
  uint32_t peer_session_[N] = {}, peer_counter_[N] = {};
  uint32_t last_counter_ = 0;  // last command executed from ground
  VideoTx vtx_;
  std::unique_ptr<uint8_t[]> vbuf_;
  std::unique_ptr<Reassembler> vrx_;
};

}  // namespace swarm
