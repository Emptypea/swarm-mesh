#include "mesh_node.h"

namespace swarm {

namespace {
constexpr uint64_t kMaxAgeUs[kClasses] = {200000, 300000, 500000, 200000};
constexpr uint64_t kDedupMemoryUs = 2000000;
constexpr uint64_t kTxTimeoutUs = 200000;  // lost driver callback
constexpr uint64_t kSeqRequestGapUs = 250000;
constexpr uint64_t kVideoFrameBudgetUs = 600000;
constexpr size_t kCmdHeader = 8, kAckLen = 13, kRouteEntry = 6;
// Of the last 8 hellos, in both directions: this many to start using a link, but any at all
// to keep it. Broadcasts have no MAC retry, so congestion eats them long before it stops
// unicast; ETX already makes such a link expensive, and missing acks still kill a dead one.
constexpr int kHellosToJoin = 3;
constexpr int kHellosWeak = 5;  // at or below this, also send the neighbour a unicast copy
enum AckStatus : uint8_t { kOk = 0, kBadSession = 1, kStale = 2 };

int slotBase(Class c, const int* depth) {
  int b = 0;
  for (int i = 0; i < c; ++i) b += depth[i];
  return b;
}
int bits8(uint8_t v) { return __builtin_popcount(v); }
}  // namespace

constexpr int MeshNode::kDepth[];

MeshNode::MeshNode(const Config& cfg, Radio& radio, App& app)
    : cfg_(cfg), radio_(radio), app_(app), rng_(cfg.seed ? cfg.seed : 1) {
  hello_seq_ = random();
  for (auto& s : seq_) s = random();
  for (auto& c : peer_counter_) c = random() >> 1;
  vtx_.id = random();
  if (cfg_.video_tx) vbuf_.reset(new uint8_t[kMaxVideoFrame]);
  if (cfg_.video_rx) vrx_.reset(new Reassembler());
}

uint32_t MeshNode::random() {
  rng_ ^= rng_ << 13;
  rng_ ^= rng_ >> 17;
  rng_ ^= rng_ << 5;
  return rng_;
}

void MeshNode::begin(uint64_t now) {
  quiet_until_ = now + kQuietStartUs;
  next_hello_ = quiet_until_ + random() % kHelloUs;
}

void MeshNode::tick(uint64_t now) {
  if (busy_ && now - inflight_at_ > kTxTimeoutUs) onTxDone(false, now);
  if (now < quiet_until_) {
    // Empty hellos: "I rebooted, stop routing through me". Our radio still acks frames in
    // hardware, so without this neighbours would feed a black hole until their timeout.
    if (boot_hellos_ && !busy_ && now - last_hello_ >= 30000 && sendHello(now)) {
      --boot_hellos_;
      last_hello_ = inflight_at_ = now;
      busy_ = true;
    }
    return;
  }
  if (now >= next_select_) selectRoutes(now);  // neighbour timeouts, pending requests
  pumpCommands(now);
  pumpVideo(now);
  pump(now);
}

MeshNode::RouteInfo MeshNode::route(NodeId dest) const {
  RouteInfo r;
  if (!validNode(dest) || dest == cfg_.id) return r;
  r.next = rt_[dest].next;
  r.metric = rt_[dest].metric;
  r.hops = rt_[dest].hops;
  return r;
}

// ---------------------------------------------------------------- receive

bool MeshNode::Window::accept(uint16_t seq, uint64_t now) {
  if (!valid || now - at > kDedupMemoryUs) {
    valid = true; top = seq; bits = 1; at = now;
    return true;
  }
  const int d = static_cast<int16_t>(seq - top);
  if (d > 0) {
    bits = d >= 64 ? 0 : bits << d;
    bits |= 1;
    top = seq;
  } else {
    if (-d >= 64 || (bits >> -d) & 1) return false;
    bits |= uint64_t{1} << -d;
  }
  at = now;
  return true;
}

void MeshNode::onReceive(const uint8_t* f, size_t len, int rssi, uint64_t now) {
  Header h;
  if (!openFrame(f, len, cfg_.net, cfg_.key, h)) { ++stats_.rx_rejected; return; }
  if (h.src == cfg_.id || h.origin == cfg_.id) return;
  ++stats_.rx;
  const uint8_t* p = f + kHeader;
  const size_t n = len - kHeader - kTag;

  Neighbor& nb = nb_[h.src];
  nb.rssi_x8 = nb.known ? nb.rssi_x8 + (rssi * 8 - nb.rssi_x8) / 4 : rssi * 8;
  if (h.type == Type::Hello) { handleHello(h, p, n, now); return; }
  if (now < quiet_until_) return;
  // Any traffic keeps a live neighbour alive, but must not resurrect a timed-out one: it may
  // have rebooted, and its old adverts are then no longer backed by its feasibility state.
  if (nb.known && now - nb.heard < kNeighborTimeoutUs) nb.heard = now;

  if (!seen_[h.origin][classOf(h.type)].accept(h.seq, now)) { ++stats_.duplicates; return; }
  if (h.type == Type::SeqReq) { handleSeqReq(h, p, n, now); return; }
  if (h.dest == kBroadcast) return;
  if (h.dest == cfg_.id) { deliver(h, p, n, now); return; }
  if (h.ttl <= 1) { ++stats_.dropped_ttl; return; }
  --h.ttl;
  if (enqueue(h, p, n, now)) ++stats_.forwarded;
  pump(now);
}

void MeshNode::deliver(const Header& h, const uint8_t* p, size_t n, uint64_t now) {
  switch (h.type) {
    case Type::Command: handleCommand(h, p, n, now); break;
    case Type::Ack: handleAck(h, p, n, now); break;
    case Type::Telemetry: app_.onTelemetry(h.origin, p, n); break;
    case Type::Video: {
      Reassembler::Frame out;
      if (vrx_ && vrx_->add(h.origin, p, n, now, out)) {
        stats_.video_repaired += out.repaired;
        app_.onVideoFrame(out);
      }
      break;
    }
    default: break;
  }
}

// ---------------------------------------------------------------- routing
//
// Distance-vector with Babel's feasibility condition (RFC 8966, section 2.4): use a
// neighbour only if its advertised (seq, metric) is strictly better than the best we
// ever advertised ourselves. That ordering makes next-hop cycles impossible.

// Hellos received out of the last 8, counting ones that are overdue as lost. Without that a
// neighbour that suddenly hears nothing would keep reporting a perfect link until timeout.
int MeshNode::helloCount(const Neighbor& n, uint64_t now) {
  const uint64_t overdue = (now - n.hello_at) / (kHelloUs * 5 / 4);
  return overdue >= 8 ? 0 : bits8(static_cast<uint8_t>(n.history << overdue));
}

bool MeshNode::updateLink(Neighbor& n, uint64_t now) {
  const int need = n.up ? 1 : kHellosToJoin;
  n.up = n.known && now - n.heard < kNeighborTimeoutUs && (n.up ? n.history != 0 : helloCount(n, now) >= need) && n.hears_us >= need;
  return n.up;
}

uint32_t MeshNode::linkCost(const Neighbor& n, uint64_t now) const {
  // ETX: expected transmissions = 1 / (p_forward * p_reverse), 16 = one transmission.
  const int heard = helloCount(n, now);
  uint32_t cost = 16u * 64u / ((heard ? heard : 1) * n.hears_us);
  // Drones move: start leaving a link while it still works, 10 dB above the floor.
  const int margin = n.rssi_x8 / 8 - cfg_.rssi_floor;
  if (margin < 10) cost += 3 * (10 - (margin < 0 ? 0 : margin));
  return cost;
}

void MeshNode::handleHello(const Header& h, const uint8_t* p, size_t n, uint64_t now) {
  if (h.src != h.origin || n < 2) return;
  const size_t routes = p[0], links = p[1];
  if (routes > kMaxNodes || links > kMaxNodes || n != 2 + routes * kRouteEntry + links * 2) return;

  Neighbor& nb = nb_[h.src];
  if (routes == 0) {  // boot announcement; its hello_seq restarted too
    nb = Neighbor{};
    if (now >= quiet_until_) selectRoutes(now);
    return;
  }
  if (!nb.known || now - nb.heard >= kNeighborTimeoutUs) {
    const int16_t rssi = nb.rssi_x8;
    nb = Neighbor{};
    nb.known = true;
    nb.rssi_x8 = rssi;
    nb.history = 1;
  } else {
    if (!newer(h.seq, nb.hello_seq)) return;
    const int gap = static_cast<uint16_t>(h.seq - nb.hello_seq);
    nb.history = gap >= 8 ? 1 : static_cast<uint8_t>((nb.history << gap) | 1);
  }
  nb.hello_seq = h.seq;
  nb.heard = nb.hello_at = now;

  nb.hears_us = 0;
  const uint8_t* l = p + 2 + routes * kRouteEntry;
  for (size_t i = 0; i < links; ++i, l += 2)
    if (l[0] == cfg_.id) nb.hears_us = l[1] > 8 ? 8 : l[1];

  bool present[N] = {};
  const uint8_t* r = p + 2;
  for (size_t i = 0; i < routes; ++i, r += kRouteEntry) {
    const NodeId dest = r[0];
    const uint16_t seq = get16(r + 1), metric = get16(r + 3);
    if (!validNode(dest)) continue;
    if (dest == cfg_.id) {
      // The swarm remembers a newer seq than ours (we rebooted): jump past it.
      if (newer(seq, route_seq_)) route_seq_ = seq + 1;
      continue;
    }
    if (now < quiet_until_) continue;
    present[dest] = true;
    Advert& a = nb.adv[dest];
    a.feasible = a.valid && a.seq == seq && a.feasible < metric ? a.feasible : metric;
    a.valid = true;
    a.seq = seq;
    a.metric = metric;
    a.hops = r[5];
  }
  for (int d = 1; d < N; ++d)
    if (!present[d]) nb.adv[d].valid = false;  // a hello is a full snapshot
  if (now >= quiet_until_) selectRoutes(now);
}

void MeshNode::killLink(NodeId id, uint64_t now) {
  ++stats_.link_kills;
  // Must earn its way back with fresh hellos in both directions.
  nb_[id].up = false;
  nb_[id].history = 0;
  nb_[id].fails = 0;
  for (auto& a : nb_[id].adv) a.valid = false;
  selectRoutes(now);
}

void MeshNode::selectRoutes(uint64_t now) {
  next_select_ = now + 50000;
  uint32_t link[N];  // 0 = unusable
  for (int i = 1; i < N; ++i) link[i] = updateLink(nb_[i], now) ? linkCost(nb_[i], now) : 0;

  for (int d = 1; d < N; ++d) {
    if (d == cfg_.id) continue;
    Route& rt = rt_[d];
    int best = 0;
    uint32_t best_cost = 0, current_cost = 0;
    bool infeasible = false;
    for (int i = 1; i < N; ++i) {
      const Advert& a = nb_[i].adv[d];
      if (!link[i] || !a.valid) continue;
      const bool feasible = !rt.fd_valid || newer(a.seq, rt.fd_seq) ||
                            (a.seq == rt.fd_seq && a.feasible < rt.fd_metric);
      if (!feasible) { infeasible = true; continue; }
      const uint32_t cost = a.metric + link[i];
      if (cost > 0xFFFF) continue;
      if (i == rt.next) current_cost = cost;
      if (!best || cost < best_cost) { best = i; best_cost = cost; }
    }
    // Hysteresis: do not flap between near-equal paths.
    if (current_cost && best_cost + best_cost / 8 + 4 >= current_cost) {
      best = rt.next;
      best_cost = current_cost;
    }

    const NodeId old = rt.next;
    const uint16_t old_seq = rt.seq;
    rt.next = static_cast<NodeId>(best);
    if (best) {
      const Advert& a = nb_[best].adv[d];
      rt.seq = a.seq;
      rt.metric = static_cast<uint16_t>(best_cost);
      rt.hops = a.hops < 254 ? a.hops + 1 : 255;
      if (now < rt.wanted_until && newer(rt.seq, old_seq)) {
        rt.wanted_until = 0;
        trigger_ = true;
      }
    } else {
      rt.metric = 0;
      rt.hops = 0;
      // A path exists but cannot be proven loop-free: ask the destination for a new seq.
      if (infeasible && now >= rt.next_request) requestSeq(d, rt.fd_seq, now);
    }
    if (old != rt.next) {
      if (!old || !best) trigger_ = true;
      app_.onRoute(d, rt.next);
    }
  }
}

void MeshNode::requestSeq(NodeId dest, uint16_t wanted, uint64_t now) {
  rt_[dest].next_request = now + kSeqRequestGapUs;
  rt_[dest].wanted_until = now + 500000;
  uint8_t p[3] = {dest};
  put16(p + 1, wanted);
  Header h;
  h.type = Type::SeqReq;
  h.origin = cfg_.id;
  h.dest = kBroadcast;
  h.ttl = kTtl;
  h.seq = ++seq_[kCtrl];
  enqueue(h, p, sizeof p, now);
}

void MeshNode::handleSeqReq(const Header& h, const uint8_t* p, size_t n, uint64_t now) {
  if (n != 3 || !validNode(p[0]) || h.dest != kBroadcast) return;
  const NodeId dest = p[0];
  const uint16_t wanted = get16(p + 1);
  if (dest == cfg_.id) {
    if (!newer(route_seq_, wanted)) route_seq_ = wanted + 1;
    trigger_ = true;
  } else if (rt_[dest].next && newer(rt_[dest].seq, wanted)) {
    trigger_ = true;  // we already have something fresh enough
  } else if (h.ttl > 1) {
    rt_[dest].wanted_until = now + 500000;
    Header fwd = h;
    --fwd.ttl;
    enqueue(fwd, p, n, now);
  }
  pump(now);
}

bool MeshNode::sendHello(uint64_t now) {
  uint8_t* f = hello_;
  uint8_t* p = f + kHeader;
  const bool booting = now < quiet_until_;
  if (++hellos_since_bump_ >= kSeqBumpEvery) { ++route_seq_; hellos_since_bump_ = 0; }
  uint8_t routes = 0, links = 0;
  uint8_t* w = p + 2;
  auto entry = [&](NodeId d, uint16_t seq, uint16_t metric, uint8_t hops) {
    w[0] = d; put16(w + 1, seq); put16(w + 3, metric); w[5] = hops;
    w += kRouteEntry;
    ++routes;
  };
  if (!booting) entry(cfg_.id, route_seq_, 0, 0);
  for (int d = 1; d < N; ++d) {
    Route& rt = rt_[d];
    if (!rt.next) continue;
    entry(d, rt.seq, rt.metric, rt.hops);
    if (!rt.fd_valid || newer(rt.seq, rt.fd_seq)) {
      rt.fd_valid = true;
      rt.fd_seq = rt.seq;
      rt.fd_metric = rt.metric;
    } else if (rt.seq == rt.fd_seq && rt.metric < rt.fd_metric) {
      rt.fd_metric = rt.metric;
    }
  }
  for (int i = 1; i < N; ++i) {
    if (booting || !nb_[i].known || now - nb_[i].heard >= kNeighborTimeoutUs) continue;
    *w++ = i;
    *w++ = helloCount(nb_[i], now);
    ++links;
    if (nb_[i].up && nb_[i].hears_us <= kHellosWeak) repeat_hello_ |= 1u << i;
  }
  p[0] = routes;
  p[1] = links;
  Header h;
  h.net = cfg_.net;
  h.type = Type::Hello;
  h.src = h.origin = cfg_.id;
  h.dest = kBroadcast;
  h.ttl = 1;
  h.seq = ++hello_seq_;
  hello_len_ = sealFrame(f, h, w - p, cfg_.key);
  inflight_to_ = kBroadcast;
  return radio_.send(kBroadcast, f, hello_len_);
}

// Hidden terminals can destroy every broadcast hello on a link whose unicast works fine.
// Same frame, same hello_seq: a neighbour that did hear the broadcast ignores the copy.
bool MeshNode::repeatHello(uint64_t now) {
  while (repeat_hello_) {
    const NodeId to = static_cast<NodeId>(__builtin_ctz(repeat_hello_));
    repeat_hello_ &= repeat_hello_ - 1;
    if (!nb_[to].up || !radio_.send(to, hello_, hello_len_)) continue;
    busy_ = true;
    inflight_ = nullptr;
    inflight_to_ = to;
    inflight_at_ = now;
    return true;
  }
  return false;
}

// ---------------------------------------------------------------- queues

MeshNode::Packet* MeshNode::allocate(Class c, uint64_t now) {
  Packet* q = slots_ + slotBase(c, kDepth);
  Packet* oldest = nullptr;
  for (int i = 0; i < kDepth[c]; ++i) {
    Packet& k = q[i];
    if (k.used && &k != inflight_ && now - k.queued > kMaxAgeUs[c]) {
      k.used = false;
      ++stats_.dropped_expired;
    }
    if (!k.used) return &k;
    if (&k != inflight_ && (!oldest || static_cast<int32_t>(k.order - oldest->order) < 0))
      oldest = &k;
  }
  ++stats_.dropped_queue;
  if (c == kCmd || !oldest) return nullptr;  // end-to-end retry covers commands
  if (c == kVideo) {
    // A frame with several holes is worthless: drop the rest of it too, freeing room.
    const NodeId origin = oldest->h.origin;
    const uint16_t id = get16(oldest->frame + kHeader);
    for (int i = 0; i < kDepth[c]; ++i)
      if (&q[i] != inflight_ && q[i].h.origin == origin && get16(q[i].frame + kHeader) == id)
        q[i].used = false;
  }
  oldest->used = false;
  return oldest;
}

bool MeshNode::enqueue(Header h, const uint8_t* payload, size_t len, uint64_t now) {
  if (len > kMaxPayload) return false;
  Packet* k = allocate(classOf(h.type), now);
  if (!k) return false;
  h.net = cfg_.net;
  h.src = cfg_.id;
  k->used = true;
  k->h = h;
  k->attempts = 0;
  k->tried = kNoNode;
  k->order = ++order_;
  k->queued = now;
  k->len = static_cast<uint8_t>(len);
  std::memcpy(k->frame + kHeader, payload, len);
  return true;
}

void MeshNode::pump(uint64_t now) {
  if (busy_ || now < quiet_until_ || now < retry_radio_at_) return;

  if (now >= next_hello_ || (trigger_ && now - last_hello_ >= kTriggerGapUs)) {
    if (!sendHello(now)) { retry_radio_at_ = now + 2000; return; }
    trigger_ = false;
    last_hello_ = now;
    next_hello_ = now + kHelloUs * 3 / 4 + random() % (kHelloUs / 2);
    busy_ = true;
    inflight_ = nullptr;
    inflight_at_ = now;
    return;
  }

  if (repeatHello(now)) return;

  Packet* q = slots_;
  for (int c = 0; c < kClasses; q += kDepth[c], ++c) {
    Packet* pick = nullptr;
    for (int i = 0; i < kDepth[c]; ++i) {
      Packet& k = q[i];
      if (!k.used) continue;
      if (now - k.queued > kMaxAgeUs[c]) { k.used = false; ++stats_.dropped_expired; continue; }
      // No route right now: keep it, the route may be back before it expires.
      if (k.h.dest != kBroadcast && !rt_[k.h.dest].next) continue;
      if (!pick || static_cast<int32_t>(k.order - pick->order) < 0) pick = &k;
    }
    if (!pick) continue;
    // The next hop is looked up per attempt, so queued traffic follows a reroute.
    const NodeId to = pick->h.dest == kBroadcast ? kBroadcast : rt_[pick->h.dest].next;
    const size_t n = sealFrame(pick->frame, pick->h, pick->len, cfg_.key);
    if (!radio_.send(to, pick->frame, n)) { retry_radio_at_ = now + 2000; return; }
    busy_ = true;
    inflight_ = pick;
    inflight_to_ = to;
    inflight_at_ = now;
    return;
  }
}

void MeshNode::onTxDone(bool acked, uint64_t now) {
  if (!busy_) return;
  busy_ = false;
  Packet* k = inflight_;
  inflight_ = nullptr;
  if (inflight_to_ == kBroadcast) {
    if (k) k->used = false;
  } else {
    const uint32_t took = static_cast<uint32_t>(now - inflight_at_);
    if (acked) {
      ++stats_.tx_ok;
      nb_[inflight_to_].fails = 0;
      if (k) {
        service_us_ = (service_us_ * 7 + took) / 8;
        if (k->tried && k->tried != inflight_to_) ++stats_.rescued;
        k->used = false;
      }
    } else {
      ++stats_.tx_fail;
      if (k) {
        k->tried = inflight_to_;
        if (++k->attempts >= kMaxAttempts) { k->used = false; ++stats_.dropped_attempts; }
      }
      if (++nb_[inflight_to_].fails >= kFailsToKill) killLink(inflight_to_, now);
    }
  }
  pumpVideo(now);
  pump(now);
}

// ---------------------------------------------------------------- commands
//
// Command: session(u32) counter(u32) data...     Ack: session counter last status(u8)
// `session` is the DRONE's per-boot random. A command recorded before a reboot carries
// the old session and is refused; within a boot the counter must strictly increase.

bool MeshNode::sendCommand(NodeId dest, uint32_t tag, const uint8_t* data, size_t len,
                           uint32_t timeout_ms, uint64_t now) {
  if (!validNode(dest) || dest == cfg_.id || len == 0 || len > kMaxCommand) return false;
  if (cfg_.id != cfg_.ground) return false;
  for (auto& c : cmds_) {
    if (c.used) continue;
    c = PendingCommand{};
    c.used = true;
    c.dest = dest;
    c.tag = tag;
    c.order = ++order_;
    c.deadline = now + uint64_t{timeout_ms} * 1000;
    c.len = static_cast<uint8_t>(len);
    std::memcpy(c.data, data, len);
    pumpCommands(now);
    pump(now);
    return true;
  }
  return false;
}

void MeshNode::pumpCommands(uint64_t now) {
  if (cfg_.id != cfg_.ground) return;
  for (auto& c : cmds_) {
    if (c.used && now >= c.deadline) {
      c.used = false;
      app_.onCommandResult(c.dest, c.tag,
                           c.sent ? CommandResult::Unconfirmed : CommandResult::NotSent);
    }
  }
  for (auto& c : cmds_) {
    if (!c.used || !rt_[c.dest].next || now < c.next_at) continue;
    if (!c.active) {  // one outstanding command per drone keeps them in order
      bool first = true;
      for (auto& o : cmds_)
        if (o.used && o.dest == c.dest && static_cast<int32_t>(o.order - c.order) < 0) first = false;
      if (!first) continue;
      c.active = true;
      c.counter = ++peer_counter_[c.dest];
      c.rto = 60000 + 30000 * rt_[c.dest].hops;
    }
    uint8_t p[kCmdHeader + kMaxCommand];
    put32(p, peer_session_[c.dest]);
    put32(p + 4, c.counter);
    std::memcpy(p + kCmdHeader, c.data, c.len);
    Header h;
    h.type = Type::Command;
    h.origin = cfg_.id;
    h.dest = c.dest;
    h.ttl = kTtl;
    h.seq = ++seq_[kCmd];
    if (enqueue(h, p, kCmdHeader + c.len, now)) c.sent = true;
    c.next_at = now + c.rto;
    c.rto = c.rto * 2 > 500000 ? 500000 : c.rto * 2;
  }
}

void MeshNode::handleCommand(const Header& h, const uint8_t* p, size_t n, uint64_t now) {
  if (h.origin != cfg_.ground || n <= kCmdHeader) return;
  const uint32_t session = get32(p), counter = get32(p + 4);
  AckStatus status = kOk;
  bool run = false;
  if (session != cfg_.session) status = kBadSession;
  else if (counter < last_counter_) status = kStale;
  else if (counter > last_counter_) { last_counter_ = counter; run = true; }
  // counter == last: our ack was lost. Ack again, do not run it twice.
  uint8_t a[kAckLen];
  put32(a, cfg_.session);
  put32(a + 4, counter);
  put32(a + 8, last_counter_);
  a[12] = status;
  Header r;
  r.type = Type::Ack;
  r.origin = cfg_.id;
  r.dest = h.origin;
  r.ttl = kTtl;
  r.seq = ++seq_[kCmd];
  enqueue(r, a, sizeof a, now);
  if (run) app_.onCommand(h.origin, p + kCmdHeader, n - kCmdHeader);
  pump(now);
}

void MeshNode::handleAck(const Header& h, const uint8_t* p, size_t n, uint64_t now) {
  if (n != kAckLen) return;
  const uint32_t session = get32(p), counter = get32(p + 4), last = get32(p + 8);
  for (auto& c : cmds_) {
    if (!c.used || !c.active || c.dest != h.origin || c.counter != counter) continue;
    if (p[12] == kOk) {
      c.used = false;
      app_.onCommandResult(c.dest, c.tag, CommandResult::Delivered);
    } else if (p[12] == kBadSession) {  // first contact, or the drone rebooted
      peer_session_[c.dest] = session;
      c.next_at = now;
    } else if (p[12] == kStale) {  // we rebooted: continue after its last counter
      c.counter = peer_counter_[c.dest] = last + 1;
      c.next_at = now;
    }
    break;
  }
  pumpCommands(now);
  pump(now);
}

// ---------------------------------------------------------------- telemetry, video

bool MeshNode::sendTelemetry(NodeId dest, const uint8_t* data, size_t len, uint64_t now) {
  if (!validNode(dest) || dest == cfg_.id || len > kMaxTelemetry) return false;
  Header h;
  h.type = Type::Telemetry;
  h.origin = cfg_.id;
  h.dest = dest;
  h.ttl = kTtl;
  h.seq = ++seq_[kTelem];
  const bool ok = enqueue(h, data, len, now);
  pump(now);
  return ok;
}

bool MeshNode::offerVideo(NodeId dest, const uint8_t* data, size_t len, uint64_t now) {
  if (!vbuf_ || vtx_.active || !validNode(dest) || dest == cfg_.id) return false;
  if (len == 0 || len > kMaxVideoFrame || !rt_[dest].next) return false;
  std::memcpy(vbuf_.get(), data, len);
  vtx_.active = true;
  vtx_.dest = dest;
  ++vtx_.id;
  vtx_.len = static_cast<uint16_t>(len);
  vtx_.next = 0;
  vtx_.started = now;
  if (vtx_.next_at < now) vtx_.next_at = now;
  pumpVideo(now);
  pump(now);
  return true;
}

void MeshNode::pumpVideo(uint64_t now) {
  if (!vtx_.active || now < vtx_.next_at) return;
  if (now - vtx_.started > kVideoFrameBudgetUs) { vtx_.active = false; return; }
  const Route& rt = rt_[vtx_.dest];
  if (!rt.next) return;
  // Never queue more than two of our own fragments: relayed traffic needs the room.
  int own = 0;
  const Packet* q = slots_ + slotBase(kVideo, kDepth);
  for (int i = 0; i < kDepth[kVideo]; ++i) own += q[i].used && q[i].h.origin == cfg_.id;
  if (own >= 2) return;

  uint8_t p[kMaxPayload];
  const size_t n = buildFragment(vbuf_.get(), vtx_.len, vtx_.id, vtx_.next, p);
  Header h;
  h.type = Type::Video;
  h.origin = cfg_.id;
  h.dest = vtx_.dest;
  h.ttl = kTtl;
  h.seq = ++seq_[kVideo];
  enqueue(h, p, n, now);
  if (++vtx_.next >= dataCount(vtx_.len) + parityCount(vtx_.len)) vtx_.active = false;
  // Each fragment is repeated by every relay on the same channel. Leave air for up to
  // two of them; beyond three hops the far relays are out of interference range.
  const uint32_t share = rt.hops < 1 ? 1 : rt.hops > 3 ? 3 : rt.hops;
  vtx_.next_at = now + (share > 1 ? service_us_ * share : 0);
}

}  // namespace swarm
