// Flies the mesh along a flight recorded in Gazebo: node positions come from poses.csv,
// buildings block the radio, and the drones' own camera JPEGs are sent through the mesh.
// The coupling is one-way: the network does not steer the drones.
//
// Usage: gazebo_trace <recording> <buildings.txt> <failing node> <failure time> <end time> <seed>
// Exits with 3 if the failing relay was not in use, since that run shows no failover.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>

#include "../../sim/sim.h"
using namespace sim;
namespace fs = std::filesystem;

constexpr double kBuildingLoss = 35;  // dB per building in the way; no diffraction or reflection
constexpr int kNodes = 5;

struct Box { double x, y, w, d, h; };
struct Pose { double t, x, y, z; };

static bool crosses(const SimNode& a, const SimNode& b, const Box& box) {
  const double p[3] = {a.x, a.y, a.z}, q[3] = {b.x, b.y, b.z};
  const double lo[3] = {box.x - box.w / 2, box.y - box.d / 2, 0}, hi[3] = {box.x + box.w / 2, box.y + box.d / 2, box.h};
  double enter = 0, leave = 1;
  for (int i = 0; i < 3; ++i) {
    const double d = q[i] - p[i];
    if (std::abs(d) < 1e-9) {
      if (p[i] < lo[i] || p[i] > hi[i]) return false;
      continue;
    }
    enter = std::max(enter, std::min((lo[i] - p[i]) / d, (hi[i] - p[i]) / d));
    leave = std::min(leave, std::max((lo[i] - p[i]) / d, (hi[i] - p[i]) / d));
  }
  return enter < leave;
}

int main(int argc, char** argv) {
  if (argc != 7) { std::fprintf(stderr, "usage: gazebo_trace recording buildings.txt node fail_time end seed\n"); return 2; }
  const fs::path rec = argv[1];
  const int failing = std::atoi(argv[3]);
  const double fail_at = std::atof(argv[4]), end = std::atof(argv[5]);

  std::vector<Box> boxes;
  std::ifstream bf(argv[2]);
  for (Box b; bf >> b.x >> b.y >> b.w >> b.d >> b.h;) boxes.push_back(b);
  std::vector<std::vector<Pose>> track(kNodes + 1);
  std::ifstream pf(rec / "poses.csv");
  for (std::string line; std::getline(pf, line);) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream s(line);
    Pose p; int id;
    if (s >> p.t >> id >> p.x >> p.y >> p.z && id >= 2 && id <= kNodes) track[id].push_back(p);
  }
  std::vector<std::vector<std::pair<double, std::string>>> photos(kNodes + 1);
  for (int id : {4, 5}) {
    for (auto& e : fs::directory_iterator(rec / ("cam" + std::to_string(id))))
      photos[id].push_back({std::stod(e.path().stem().string()) / 1000, e.path().string()});
    std::sort(photos[id].begin(), photos[id].end());
  }
  for (int id = 2; id <= kNodes; ++id)
    if (track[id].empty()) { std::fprintf(stderr, "no poses for node %d\n", id); return 1; }
  if (boxes.empty() || photos[4].empty() || photos[5].empty()) { std::fprintf(stderr, "recording incomplete\n"); return 1; }

  World w(std::atoi(argv[6]));
  w.add(0, -70, true).z = 3;
  for (int id = 2; id <= kNodes; ++id) w.add(0, 0);
  bool blocked[kNodes + 1][kNodes + 1] = {};
  int blockers[kNodes + 1][kNodes + 1] = {};
  w.obstruction = [&](const SimNode& a, const SimNode& b) { return kBuildingLoss * blockers[a.cfg.id][b.cfg.id]; };
  std::vector<size_t> at(kNodes + 1, 0);
  auto move = [&](double t) {
    for (int id = 2; id <= kNodes; ++id) {
      auto& tr = track[id];
      while (at[id] + 1 < tr.size() && tr[at[id] + 1].t <= t) ++at[id];
      w.at(id).x = tr[at[id]].x; w.at(id).y = tr[at[id]].y; w.at(id).z = tr[at[id]].z;
    }
    for (int a = 1; a <= kNodes; ++a)
      for (int b = 1; b <= kNodes; ++b) {
        int n = 0;
        for (auto& box : boxes) n += a != b && crosses(w.at(a), w.at(b), box);
        blockers[a][b] = n;
        blocked[a][b] = n > 0;
      }
  };
  move(0);

  auto now = [&] { return w.now / 1000.0; };  // ms of flight
  std::string packets, routes, images, log, links;
  auto add = [](std::string& list, const char* f, auto... v) {
    char b[300];
    std::snprintf(b, sizeof b, f, v...);
    list += (list.empty() ? "" : ",") + std::string(b);
  };
  w.sniffer = [&](NodeId from, NodeId to, const std::vector<uint8_t>& f) {
    if (to != kBroadcast) add(packets, "[%.2f,%d,%d,%d]", now(), from, to, f[2]);
  };

  // Offer the newest photo whenever the mesh can take one, as the firmware's camera loop does.
  std::vector<size_t> last_offer(kNodes + 1, SIZE_MAX);
  std::map<std::pair<int, size_t>, std::vector<uint8_t>> sent;
  size_t bytes = 0;
  auto camera = [&](int id) {
    auto& ph = photos[id];
    const double t = w.now / 1e6;
    auto it = std::upper_bound(ph.begin(), ph.end(), t, [](double v, auto& p) { return v < p.first; });
    if (it == ph.begin()) return;
    const size_t i = it - ph.begin() - 1;
    if (i == last_offer[id] || !w.at(id).node->videoIdle()) return;
    std::ifstream f(ph[i].second, std::ios::binary);
    std::vector<uint8_t> jpeg((std::istreambuf_iterator<char>(f)), {});
    if (!w.at(id).node->offerVideo(1, jpeg.data(), jpeg.size(), w.now)) return;
    last_offer[id] = i;
    bytes += jpeg.size();
    sent[{id, i}] = std::move(jpeg);
  };
  int corrupt = 0, received = 0;
  w.at(1).on_video = [&](const Reassembler::Frame& f) {
    const std::vector<uint8_t> got(f.data, f.data + f.len);
    // Match the received bytes to the photo they came from; no match means corruption.
    for (auto it = sent.rbegin(); it != sent.rend(); ++it)
      if (it->first.first == f.origin && it->second == got) {
        ++received;
        const auto& p = photos[f.origin][it->first.second];
        add(images, "[%.2f,%d,%.0f,\"%s\"]", now(), f.origin, now() - p.first * 1000, fs::path(p.second).filename().c_str());
        return;
      }
    ++corrupt;
  };

  double last = -1, gap = 0;
  w.at(1).on_telemetry = [&](NodeId from, const uint8_t*, size_t) {
    if (from != 4) return;
    if (now() > fail_at * 1000 && now() < fail_at * 1000 + 3000) gap = std::max(gap, now() - std::max(last, fail_at * 1000));
    last = now();
  };

  std::map<uint32_t, std::pair<std::string, double>> issued;
  uint32_t tag = 0;
  int delivered = 0;
  auto command = [&](NodeId to, const char* text) {
    issued[++tag] = {"\\\"" + std::string(text) + "\\\" to drone " + std::to_string(to), now()};
    w.at(1).node->sendCommand(to, tag, reinterpret_cast<const uint8_t*>(text), std::strlen(text), 2000, w.now);
    add(log, "[%.2f,\"cmd\",\"command %s\"]", now(), issued[tag].first.c_str());
  };
  w.at(1).on_result = [&](NodeId, uint32_t t, CommandResult r) {
    const bool ok = r == CommandResult::Delivered;
    delivered += ok;
    add(log, "[%.2f,\"%s\",\"%s %s, %.0f ms\"]", now(), ok ? "ok" : "bad", issued[t].first.c_str(), ok ? "delivered" : "FAILED", now() - issued[t].second);
  };

  std::string before, before_links;
  NodeId used = 0;
  for (int ms = 1; ms <= end * 1000; ++ms) {
    w.run(ms / 1000.0 - w.now / 1e6);
    const double t = ms / 1000.0;
    if (ms % 20 == 0) move(t);
    for (int id : {4, 5}) camera(id);
    if (ms % 10 == 0) { uint8_t x = 0; w.at(4).node->sendTelemetry(1, &x, 1, w.now); }
    if (ms == 20000) command(5, "survey");
    if (ms == static_cast<int>(fail_at * 1000) - 2500) command(5, "photograph");
    if (ms == static_cast<int>(fail_at * 1000)) {
      used = w.at(4).node->route(1).next;
      w.kill(w.at(failing));
      add(log, "[%.2f,\"bad\",\"relay %d loses power\"]", now(), failing);
    }
    if (ms == static_cast<int>(fail_at * 1000) + 5) command(5, "hold position");
    if (ms == static_cast<int>(fail_at * 1000) + 5000) command(4, "return home");

    std::string s;
    for (auto& n : w.nodes) {
      s += (s.empty() ? "[" : ",[") + std::to_string(n->alive);
      for (NodeId d = 1; d <= kNodes; ++d) s += "," + std::to_string(n->alive ? n->node->route(d).next : 0);
      s += "]";
    }
    if (s != before) { routes += (routes.empty() ? "" : ",") + ("[" + std::to_string(ms) + ",[" + s + "]]"); before = s; }
    std::string l;
    for (int a = 1; a <= kNodes; ++a)
      for (int b = a + 1; b <= kNodes; ++b) l += blocked[a][b] ? '0' : '1';
    if (l != before_links) { add(links, "[%d,\"%s\"]", ms, l.c_str()); before_links = l; }
  }
  std::fprintf(stderr, "relay in use at failure: %d, outage %.1f ms, commands %d/%u, images %d (%d corrupt), mean %zu bytes\n",
               used, gap, delivered, tag, received, corrupt, bytes / std::max<size_t>(1, sent.size()));
  if (used != failing) { std::fprintf(stderr, "the failing relay was not carrying drone 4's traffic\n"); return 3; }
  std::printf("window.TRACE={\"fail\":%.0f,\"end\":%.0f,\"dead\":%d,\"gap\":%.1f,\"corrupt\":%d,\"commands\":[%d,%u],\"log\":[%s],\n\"links\":[%s],\n\"routes\":[%s],\n\"images\":[%s],\n\"packets\":[%s]}\n",
              fail_at * 1000, end * 1000, failing, gap, corrupt, delivered, tag, log.c_str(), links.c_str(), routes.c_str(), images.c_str(), packets.c_str());
}
