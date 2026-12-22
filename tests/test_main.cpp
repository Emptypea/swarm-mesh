#include <algorithm>
#include <cstdio>
#include <set>

#include "../sim/sim.h"
#include "serial_link.h"

using namespace swarm;
using namespace sim;

static int g_failed = 0;
#define CHECK(c) do { if (!(c)) { ++g_failed; std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

static bool command(World& w, NodeId dest, uint32_t tag, uint32_t timeout_ms = 2000) {
  uint8_t p[4];
  put32(p, tag);
  return w.at(1).node->sendCommand(dest, tag, p, 4, timeout_ms, w.now);
}

// ---- units

static void siphash_reference_vector() {
  uint8_t key[16], msg[15];
  for (int i = 0; i < 16; ++i) key[i] = i;
  for (int i = 0; i < 15; ++i) msg[i] = i;
  CHECK(siphash24(key, msg, 15) == 0xa129ca6149be45e5ULL);  // from the SipHash paper
}

static void frames_reject_any_bit_flip() {
  uint8_t key[16] = {1, 2, 3}, f[kMaxFrame] = {};
  Header h, out;
  h.net = 7; h.type = Type::Telemetry; h.src = 2; h.origin = 3; h.dest = 1; h.ttl = 5; h.seq = 0xBEEF;
  const size_t n = sealFrame(f, h, 20, key);
  CHECK(openFrame(f, n, 7, key, out) && out.seq == 0xBEEF && out.origin == 3 && out.ttl == 5);
  CHECK(!openFrame(f, n, 8, key, out));
  for (size_t b = 0; b < n * 8; ++b) {
    f[b / 8] ^= 1 << (b % 8);
    CHECK(!openFrame(f, n, 7, key, out));
    f[b / 8] ^= 1 << (b % 8);
  }
  for (size_t k = 0; k < n; ++k) CHECK(!openFrame(f, k, 7, key, out));
}

static void fec_repairs_one_loss_per_group() {
  std::mt19937 rng(1);
  for (size_t total : {size_t{1}, kChunk - 1, kChunk, kChunk + 1, size_t{5000}, kMaxVideoFrame}) {
    std::vector<uint8_t> img(total);
    for (auto& b : img) b = rng();
    const int count = dataCount(total), groups = parityCount(total);
    for (int burst = 0; burst <= count - std::min(groups, count); ++burst) {
      Reassembler r;
      Reassembler::Frame out;
      bool done = false;
      uint8_t p[kMaxPayload];
      for (int i = 0; i < count + groups; ++i) {
        if (i >= burst && i < burst + groups) continue;  // a burst as long as the group count
        const size_t n = buildFragment(img.data(), total, 9, i, p);
        if (r.add(2, p, n, 1000 + i, out)) {
          done = true;
          CHECK(out.len == total && std::equal(img.begin(), img.end(), out.data));
        }
      }
      CHECK(done);
    }
    // Two losses in the same group are not repairable and must not yield a frame.
    if (count > groups) {
      Reassembler r;
      Reassembler::Frame out;
      uint8_t p[kMaxPayload];
      for (int i = 0; i < count + groups; ++i)
        if (i != 0 && i != groups) CHECK(!r.add(2, p, buildFragment(img.data(), total, 9, i, p), 1000, out));
    }
  }
}

static void serial_roundtrip_and_resync() {
  std::mt19937 rng(2);
  std::vector<std::vector<uint8_t>> got;
  SerialDecoder dec(20000, [&](SerialType t, uint8_t node, const uint8_t* b, size_t n) {
    CHECK(t == SerialType::Video && node == 3);
    got.emplace_back(b, b + n);
  });
  for (size_t len : {0, 1, 249, 250, 251, 252, 253, 254, 255, 508, 509, 16384})
    for (int mode = 0; mode < 3; ++mode) {
      std::vector<uint8_t> body(len);
      for (auto& b : body) b = mode == 0 ? 0 : mode == 1 ? 0xFF : rng();
      got.clear();
      for (uint8_t b : {0x11, 0x22, 0x33}) dec.feed(b);  // noise, e.g. boot log
      auto enc = encodeSerial(SerialType::Video, 3, body.data(), len);
      CHECK(std::count(enc.begin(), enc.end(), 0) == 2);
      for (uint8_t b : enc) dec.feed(b);
      CHECK(got.size() == 1 && got[0] == body);
    }
}

// Authenticated-but-malformed input must not crash or corrupt (run under ASan/UBSan).
static void survives_malformed_payloads() {
  World w(3);
  auto& gs = w.add(0, 0, true);
  auto& d = w.add(50, 0);
  w.run(3);
  uint8_t f[300];
  for (int i = 0; i < 300000; ++i) {
    for (auto& b : f) b = w.rng();
    Header h;
    h.net = 1;
    h.type = static_cast<Type>(1 + w.rng() % 6);
    h.src = 1 + w.rng() % 16; h.origin = 1 + w.rng() % 16;
    h.dest = w.rng() % 3 ? 1 + w.rng() % 16 : kBroadcast;
    h.ttl = w.rng(); h.seq = w.rng();
    if (h.type == Type::Hello) { h.origin = h.src; f[kHeader] = w.rng() % 18; f[kHeader + 1] = w.rng() % 18; }
    size_t len = w.rng() % (kMaxPayload + 1);
    if (h.type == Type::Hello && w.rng() % 2) len = std::min<size_t>(kMaxPayload, 2 + f[kHeader] * 6 + f[kHeader + 1] * 2);
    if (h.type == Type::Video) { put16(f + kHeader + 3, w.rng() % 17000); f[kHeader + 2] = w.rng() % 90; }
    const size_t n = sealFrame(f, h, len, gs.cfg.key);
    SimNode& t = w.rng() % 2 ? gs : d;
    t.node->onReceive(f, w.rng() % 10 ? n : w.rng() % n, -60, w.now);
    if (i % 100 == 0) w.run(0.001);
  }
  w.run(5);
  CHECK(command(w, 2, 1));
  w.run(2);
  CHECK(gs.results[1] == CommandResult::Delivered);  // healed after the storm
}

// ---- mesh behaviour

constexpr double kGap = 300;  // about 11 dB above sensitivity at 6 Mbps

static void diamond(World& w) {  // ground 1 - relays {2, 3} - drone 4
  w.add(0, 0, true);
  w.add(kGap, 80);
  w.add(kGap, -80);
  w.add(2 * kGap, 0);
  w.obstruct(1, 4);
}

static void chain_delivers_both_ways() {
  World w(4);
  w.addChain(5, kGap);
  w.run(5);
  CHECK(w.at(5).node->route(1).hops == 4);
  for (uint32_t t = 1; t <= 50; ++t) {
    CHECK(command(w, 5, t));
    uint8_t x = t;
    w.at(5).node->sendTelemetry(1, &x, 1, w.now);
    w.run(0.2);
  }
  w.run(2);
  CHECK(w.at(5).commands.size() == 50);
  for (uint32_t t = 1; t <= 50; ++t) CHECK(w.at(1).results[t] == CommandResult::Delivered);
  CHECK(w.at(1).telemetry[5] >= 48);  // best effort
}

// GS - {R1, R2} - D. Kill whichever relay D is using, under traffic.
static void relay_death_fails_over() {
  std::vector<double> gaps;
  for (int seed = 0; seed < 40; ++seed) {
    World w(100 + seed);
    diamond(w);
    auto& d = w.at(4);
    uint64_t last = 0, worst = 0, killed = 0;
    w.at(1).on_telemetry = [&](NodeId, const uint8_t*, size_t) {
      if (killed && last) worst = std::max(worst, w.now - std::max(last, killed));
      last = w.now;
    };
    w.run(5);
    std::function<void()> talk = [&] {
      uint8_t x = 0;
      d.node->sendTelemetry(1, &x, 1, w.now);
      w.after(10000, talk);
    };
    talk();
    w.run(2);
    const NodeId relay = d.node->route(1).next;
    CHECK(relay == 2 || relay == 3);
    if (relay != 2 && relay != 3) continue;
    killed = w.now;
    w.kill(w.at(relay));
    w.run(3);
    CHECK(d.node->route(1).next == 5 - relay);
    gaps.push_back(worst / 1000.0);
  }
  std::sort(gaps.begin(), gaps.end());
  std::printf("  telemetry gap after relay death: median %.0f ms, worst %.0f ms (n=%zu)\n",
              gaps[gaps.size() / 2], gaps.back(), gaps.size());
  CHECK(gaps.back() < 1000);
}

static void commands_run_exactly_once_and_in_order() {
  for (int seed = 0; seed < 10; ++seed) {
    World w(200 + seed);
    w.addChain(4, kGap);
    w.extra_loss = 0.35;  // on top of fading: MAC acks get lost constantly
    w.run(8);
    int accepted = 0;
    for (uint32_t t = 1; t <= 60; ++t) { accepted += command(w, 4, t, 3000); w.run(0.3); }
    w.run(4);
    std::vector<uint32_t> ran;
    for (auto& c : w.at(4).commands) ran.push_back(get32(c.data()));
    CHECK(std::is_sorted(ran.begin(), ran.end()));
    CHECK(std::set<uint32_t>(ran.begin(), ran.end()).size() == ran.size());
    int delivered = 0;
    for (auto& [tag, r] : w.at(1).results) {
      const bool did = std::count(ran.begin(), ran.end(), tag) > 0;
      if (r == CommandResult::Delivered) { ++delivered; CHECK(did); }
      if (r == CommandResult::NotSent) CHECK(!did);
    }
    CHECK((int)w.at(1).results.size() == accepted);  // every command gets a verdict
    CHECK(delivered > accepted / 2);
  }
}

static void recorded_commands_cannot_be_replayed() {
  World w(5);
  w.addChain(2, kGap);
  std::vector<std::vector<uint8_t>> recorded;
  w.sniffer = [&](NodeId, NodeId, const std::vector<uint8_t>& f) {
    if (f[2] == static_cast<uint8_t>(Type::Command)) recorded.push_back(f);
  };
  w.run(4);
  for (uint32_t t = 1; t <= 5; ++t) { command(w, 2, t); w.run(0.5); }
  CHECK(w.at(2).commands.size() == 5 && recorded.size() >= 5);
  auto replay = [&] {
    w.run(3);  // outlive the duplicate filter
    for (auto& f : recorded) { w.at(2).node->onReceive(f.data(), f.size(), -50, w.now); w.run(0.01); }
  };
  replay();
  CHECK(w.at(2).commands.size() == 5);
  w.boot(w.at(2));  // reboot forgets the counter; the session must catch it
  replay();
  CHECK(w.at(2).commands.size() == 5);
}

static void either_end_can_reboot() {
  World w(6);
  w.addChain(3, kGap);
  w.run(4);
  uint32_t tag = 0;
  for (int round = 0; round < 6; ++round) {
    const uint32_t t = ++tag;
    CHECK(command(w, 3, t));
    w.run(2);
    CHECK(w.at(1).results[t] == CommandResult::Delivered);
    w.boot(w.at(round % 3 + 1));  // ground, relay, drone in turn
    w.run(5);
  }
  CHECK(w.at(3).commands.size() == 6);
}

static void unreachable_is_reported_as_not_sent() {
  World w(7);
  w.add(0, 0, true);
  w.add(50000, 0);
  w.run(3);
  CHECK(command(w, 2, 1, 500));
  w.run(1);
  CHECK(w.at(1).results.count(1) && w.at(1).results[1] == CommandResult::NotSent);
}

// Is there a path to ground over links with a comfortable margin?
static std::vector<bool> connected(World& w) {
  std::vector<bool> seen(w.nodes.size() + 1);
  std::vector<NodeId> q{1};
  seen[1] = true;
  for (size_t i = 0; i < q.size(); ++i)
    for (auto& n : w.nodes)
      if (!seen[n->cfg.id] && n->alive && w.rssi(w.at(q[i]), *n) > w.phy.sensitivity + 6) {
        seen[n->cfg.id] = true;
        q.push_back(n->cfg.id);
      }
  return seen;
}

// Random flight, deaths and reboots, checked every 2 ms by an omniscient observer.
static void never_forms_a_routing_loop() {
  uint64_t checks = 0, loops = 0;
  int routed = 0, reachable = 0;
  for (int seed = 0; seed < 40; ++seed) {
    World w(300 + seed);
    for (int i = 0; i < 12; ++i) w.add(w.uniform() * 1500, w.uniform() * 1500, i == 0);
    std::vector<uint64_t> up_since(13, 0);
    for (int step = 0; step < 60 * 500; ++step) {
      if (step % 1000 == 0)
        for (auto& n : w.nodes) { n->vx = (w.uniform() - .5) * 60; n->vy = (w.uniform() - .5) * 60; }
      if (step % 400 == 399) {
        SimNode& n = *w.nodes[1 + w.rng() % 11];
        if (n.alive) w.kill(n); else w.boot(n);
        up_since[n.cfg.id] = w.now;
      }
      w.run(0.002);
      ++checks;
      loops += w.hasLoop();
      if (step % 100 == 0 && step > 2500) {
        const auto c = connected(w);
        for (auto& n : w.nodes)
          if (n->cfg.id != 1 && c[n->cfg.id] && w.now - up_since[n->cfg.id] > 4000000) {
            ++reachable;
            routed += n->node->route(1).next != 0;
          }
      }
    }
  }
  std::printf("  %llu snapshots, %llu loops; route to ground present in %.1f%% of physically connected samples\n",
              (unsigned long long)checks, (unsigned long long)loops, 100.0 * routed / reachable);
  CHECK(loops == 0);
  CHECK(routed > 0.95 * reachable);
}

static void video_survives_relay_death() {
  World w(8);
  diamond(w);
  auto& d = w.at(4);
  uint64_t last = 0, worst = 0;
  int frames = 0;
  w.at(1).on_video = [&](const Reassembler::Frame& f) {
    ++frames;
    CHECK(f.len == 6000);
    if (last) worst = std::max(worst, w.now - last);
    last = w.now;
  };
  w.run(4);
  cameraLoop(w, d, 6000, 15);
  w.run(5);
  const int before = frames;
  w.kill(w.at(d.node->route(1).next));
  w.run(5);
  std::printf("  %.1f fps before, %.1f fps after, longest freeze %.0f ms\n", before / 5.0,
              (frames - before) / 5.0, worst / 1000.0);
  CHECK(before > 40 && frames - before > 40);
  CHECK(worst < 1000000);
}

// Hellos are broadcast, so they get no MAC retries and suffer most from collisions. Heavy
// video must not make healthy links look dead.
static void routes_hold_under_heavy_video() {
  double without = 0, total = 0;
  for (int seed = 0; seed < 10; ++seed) {
    World w(500 + seed);
    diamond(w);
    w.add(3 * kGap, 0);
    for (NodeId i = 1; i <= 3; ++i) w.obstruct(i, 5);
    w.run(4);
    cameraLoop(w, w.at(4), 7000, 15);
    cameraLoop(w, w.at(5), 7000, 15);
    for (int i = 0; i < 3000; ++i) {
      w.run(0.01);
      for (NodeId d = 2; d <= 5; ++d) { ++total; without += w.at(1).node->route(d).next == 0; }
    }
  }
  std::printf("  ground without a route %.2f%% of the time\n", 100 * without / total);
  CHECK(without / total < 0.001);
}

static void commands_overtake_video() {
  World w(9);
  w.addChain(3, kGap);
  w.run(4);
  cameraLoop(w, w.at(2), 12000, 30);
  cameraLoop(w, w.at(3), 12000, 30);
  w.run(1);
  std::vector<double> rtt;
  for (uint32_t t = 1; t <= 100; ++t) {
    const uint64_t start = w.now;
    w.at(1).on_result = [&](NodeId, uint32_t, CommandResult r) {
      CHECK(r == CommandResult::Delivered);
      rtt.push_back((w.now - start) / 1000.0);
    };
    command(w, 3, t);
    w.run(0.6);
  }
  std::sort(rtt.begin(), rtt.end());
  std::printf("  2-hop command round trip on a saturated channel: p50 %.0f ms, p95 %.0f ms\n",
              rtt[rtt.size() / 2], rtt[rtt.size() * 95 / 100]);
  CHECK(rtt.size() == 100 && rtt[95] < 300);
}

int main(int argc, char** argv) {
  const std::string only = argc > 1 ? argv[1] : "";
#define RUN(t) if (only.empty() || only == #t) { std::printf("%s\n", #t); std::fflush(stdout); t(); }
  RUN(siphash_reference_vector)
  RUN(frames_reject_any_bit_flip)
  RUN(fec_repairs_one_loss_per_group)
  RUN(serial_roundtrip_and_resync)
  RUN(survives_malformed_payloads)
  RUN(chain_delivers_both_ways)
  RUN(relay_death_fails_over)
  RUN(commands_run_exactly_once_and_in_order)
  RUN(recorded_commands_cannot_be_replayed)
  RUN(either_end_can_reboot)
  RUN(unreachable_is_reported_as_not_sent)
  RUN(never_forms_a_routing_loop)
  RUN(video_survives_relay_death)
  RUN(routes_hold_under_heavy_video)
  RUN(commands_overtake_video)
  std::printf(g_failed ? "\n%d check(s) FAILED\n" : "\nall tests passed\n", g_failed);
  return g_failed != 0;
}
