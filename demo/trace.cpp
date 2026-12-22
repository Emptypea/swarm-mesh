// Runs one simulated flight and writes everything that happened as JSON for replay.html.
// Nothing in the video is scripted except the inputs: two relay failures and four commands.
#include <cstdio>
#include <string>

#include "../sim/sim.h"
using namespace sim;

static std::string base64(const uint8_t* d, size_t n) {
  static const char* k = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string s;
  for (size_t i = 0; i < n; i += 3) {
    const uint32_t v = d[i] << 16 | (i + 1 < n ? d[i + 1] << 8 : 0) | (i + 2 < n ? d[i + 2] : 0);
    s += k[v >> 18];
    s += k[v >> 12 & 63];
    s += i + 1 < n ? k[v >> 6 & 63] : '=';
    s += i + 2 < n ? k[v & 63] : '=';
  }
  return s;
}

int main() {
  constexpr double kStart = 4, kEnd = 15;
  World w(7);
  w.add(0, 0, true);
  w.add(300, 90);
  w.add(300, -90);
  w.add(600, 0);
  w.add(900, 0);
  w.obstruct(1, 4); w.obstruct(1, 5); w.obstruct(2, 5); w.obstruct(3, 5);
  uint64_t t0 = 0;
  auto ms = [&] { return (w.now - t0) / 1000.0; };

  std::string packets, routes, images, log;
  auto note = [&](const char* kind, const std::string& text) {
    char b[200];
    std::snprintf(b, sizeof b, "%s[%.2f,\"%s\",\"%s\"]", log.empty() ? "" : ",", ms(), kind, text.c_str());
    log += b;
  };

  w.run(kStart);
  t0 = w.now;
  w.sniffer = [&](NodeId from, NodeId to, const std::vector<uint8_t>& f) {
    char b[80];
    std::snprintf(b, sizeof b, "%s[%.2f,%d,%d,%d]", packets.empty() ? "" : ",", ms(), from, to, f[2]);
    packets += b;
  };

  // Camera: a moving test pattern, 7 KB per image, sent through the mesh byte for byte.
  int frame = 0;
  std::map<std::pair<int, uint32_t>, std::vector<uint8_t>> sent;
  std::function<void()> camera = [&] {
    ++frame;
    for (NodeId id : {4, 5}) {
      constexpr int W = 96, H = 72;
      std::vector<uint8_t> p(8 + W * H);
      put32(&p[0], frame);
      put32(&p[4], static_cast<uint32_t>(w.now - t0));
      for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) p[8 + y * W + x] = ((x + frame * 2) % W) * 2 + y / 2;
      if (w.at(id).node->offerVideo(1, p.data(), p.size(), w.now)) sent[{id, (uint32_t)frame}] = p;
    }
    w.after(80000, camera);
  };
  camera();
  int corrupt = 0;
  w.at(1).on_video = [&](const Reassembler::Frame& f) {
    const auto it = sent.find({f.origin, get32(f.data)});
    if (it == sent.end() || it->second != std::vector<uint8_t>(f.data, f.data + f.len)) ++corrupt;
    char b[80];
    std::snprintf(b, sizeof b, "%s[%.2f,%d,%.2f,\"", images.empty() ? "" : ",", ms(), f.origin,
                  ms() - get32(f.data + 4) / 1000.0);
    images += b + base64(f.data + 8, f.len - 8) + "\"]";
  };

  // Telemetry every 10 ms from drone 4 measures the outage as the ground sees it.
  double last = 0, gap = 0, gap_from = -1;
  std::string gaps;
  std::function<void()> telemetry = [&] {
    uint8_t x = 0;
    w.at(4).node->sendTelemetry(1, &x, 1, w.now);
    w.after(10000, telemetry);
  };
  telemetry();
  w.at(1).on_telemetry = [&](NodeId from, const uint8_t*, size_t) {
    if (from != 4) return;
    if (gap_from >= 0) gap = std::max(gap, ms() - std::max(last, gap_from));
    last = ms();
  };

  std::map<uint32_t, std::pair<std::string, double>> issued;
  uint32_t tag = 0;
  auto command = [&](NodeId to, const std::string& text) {
    issued[++tag] = {"node " + std::to_string(to) + " '" + text + "'", ms()};
    w.at(1).node->sendCommand(to, tag, reinterpret_cast<const uint8_t*>(text.data()), text.size(), 2000, w.now);
    note("cmd", "command to " + issued[tag].first);
  };
  w.at(1).on_result = [&](NodeId, uint32_t t, CommandResult r) {
    char b[80];
    std::snprintf(b, sizeof b, " %s after %.0f ms", r == CommandResult::Delivered ? "delivered" : "FAILED", ms() - issued[t].second);
    note(r == CommandResult::Delivered ? "ok" : "bad", issued[t].first + b);
  };

  NodeId dead = 0;
  auto fail = [&] {
    dead = w.at(4).node->route(1).next;
    w.kill(w.at(dead));
    note("kill", "relay " + std::to_string(dead) + " lost power");
    gap = 0;
    gap_from = ms();
    w.after(1000000, [&] {
      char b[80];
      std::snprintf(b, sizeof b, "%s[%.2f,%.1f]", gaps.empty() ? "" : ",", gap_from, gap);
      gaps += b;
      gap_from = -1;
    });
  };
  auto revive = [&] { w.boot(w.at(dead)); note("ok", "relay " + std::to_string(dead) + " powered on"); };
  w.after(1500000, [&] { command(5, "survey"); });
  w.after(3000000, fail);
  w.after(3005000, [&] { command(5, "hold"); });
  w.after(5000000, revive);
  w.after(6500000, [&] { command(4, "climb"); });
  w.after(8000000, fail);
  w.after(8005000, [&] { command(4, "return"); });

  std::string previous;
  for (int i = 0; i < (kEnd - kStart) * 1000; ++i) {
    w.run(0.001);
    std::string s;
    for (auto& n : w.nodes) {
      s += (s.empty() ? "[" : ",[") + std::to_string(n->alive);
      for (NodeId d = 1; d <= 5; ++d) s += "," + std::to_string(n->alive ? n->node->route(d).next : 0);
      s += "]";
    }
    if (s != previous) {
      char b[40];
      std::snprintf(b, sizeof b, "%s[%.2f,[", routes.empty() ? "" : ",", ms());
      routes += b + s + "]]";
      previous = s;
    }
  }
  std::printf("window.TRACE={\"end\":%.0f,\"corrupt\":%d,\"gaps\":[%s],\"log\":[%s],\n\"routes\":[%s],\n\"packets\":[%s],\n\"images\":[%s]}\n",
              (kEnd - kStart) * 1000, corrupt, gaps.c_str(), log.c_str(), routes.c_str(), packets.c_str(), images.c_str());
}
