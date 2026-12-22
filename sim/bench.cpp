// Prints the latency / reliability / range trade-off tables quoted in docs/DESIGN.md.
#include <algorithm>
#include <cstdio>

#include "sim.h"
using namespace sim;

int main() {
  std::printf("| PHY | hop length m | hops | video fps (6 KB) | video latency p50 / p95 ms | command RTT p50 / p95 ms | commands acked |\n");
  std::printf("|---|---|---|---|---|---|---|\n");
  for (Phy phy : {k1M, k6M, k24M})
    for (int hops = 1; hops <= 4; ++hops) {
      // Space nodes for a 15 dB margin, so each PHY is compared at its own useful range.
      const double gap = std::pow(10, (-20 - (phy.sensitivity + 15)) / 24);
      std::vector<double> vlat, rtt;
      int sent = 0;
      for (int seed = 0; seed < 5; ++seed) {
        World w(1000 + seed, phy);
        w.addChain(hops + 1, gap);
        w.at(1).on_video = [&](const Reassembler::Frame& f) {
          vlat.push_back((static_cast<uint32_t>(w.now) - get32(f.data)) / 1000.0);
        };
        w.run(6);
        SimNode& far = w.at(hops + 1);
        cameraLoop(w, far, 6000, 30);
        for (uint32_t t = 1; t <= 40; ++t) {
          const uint64_t start = w.now;
          w.at(1).on_result = [&, start](NodeId, uint32_t, CommandResult r) {
            if (r == CommandResult::Delivered) rtt.push_back((w.now - start) / 1000.0);
          };
          uint8_t x = 1;
          sent += w.at(1).node->sendCommand(hops + 1, t, &x, 1, 1000, w.now);
          w.run(0.5);
        }
        w.run(1);
      }
      std::sort(vlat.begin(), vlat.end());
      std::sort(rtt.begin(), rtt.end());
      auto q = [](std::vector<double>& v, double p) { return v.empty() ? -1 : v[size_t(p * (v.size() - 1))]; };
      std::printf("| %s | %.0f | %d | %.1f | %.0f / %.0f | %.0f / %.0f | %zu/%d |\n", phy.name, gap, hops,
                  vlat.size() / (5 * 21.0), q(vlat, .5), q(vlat, .95), q(rtt, .5), q(rtt, .95), rtt.size(), sent);
      std::fflush(stdout);
    }
}
