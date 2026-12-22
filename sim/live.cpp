// Runs a simulated swarm in real time and exposes the ground node on a pseudo-terminal,
// byte-for-byte like the real ESP32 on USB. Point tools/ground.py at the printed path.
//
//   1 (ground) --- {2, 3} --- 4 --- 5      drones 4 and 5 send video; a relay in {2, 3}
//                                          dies every 10 s and comes back 5 s later
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "host_port.h"
#include "sim.h"
using namespace sim;

// A moving bar in an 8-bit BMP: a real image without needing a JPEG encoder.
static std::vector<uint8_t> picture(int node, int t) {
  constexpr int W = 96, H = 64, kOff = 54 + 1024;
  std::vector<uint8_t> b(kOff + W * H);
  b[0] = 'B'; b[1] = 'M';
  put32(&b[2], b.size()); put32(&b[10], kOff); put32(&b[14], 40);
  put32(&b[18], W); put32(&b[22], H); put16(&b[26], 1); put16(&b[28], 8);
  put32(&b[46], 256);
  for (int i = 0; i < 256; ++i) {
    uint8_t* c = &b[54 + i * 4];
    c[0] = i; c[1] = node == 4 ? i : i / 3; c[2] = node == 4 ? i / 3 : i;
  }
  for (int y = 0; y < H; ++y)
    for (int x = 0; x < W; ++x) b[kOff + y * W + x] = ((x + t * 2) % W) * 2 + y;
  return b;
}

int main() {
  const int fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0 || grantpt(fd) || unlockpt(fd)) { std::perror("pty"); return 1; }
  // Hold the far side open in raw mode so nothing is echoed or lost between clients.
  const int hold = open(ptsname(fd), O_RDWR | O_NOCTTY);
  termios tio;
  tcgetattr(hold, &tio);
  cfmakeraw(&tio);
  tcsetattr(hold, TCSANOW, &tio);
  std::printf("%s\n", ptsname(fd));
  std::fflush(stdout);

  World w(std::random_device{}());
  std::vector<uint8_t> out;
  HostPort port([&](const std::vector<uint8_t>& b, bool) {
    if (out.size() < 200000) out.insert(out.end(), b.begin(), b.end());
  });
  w.add(0, 0, true);
  w.add(300, 80);
  w.add(300, -80);
  w.add(600, 0);
  w.add(900, 0);
  w.obstruct(1, 4); w.obstruct(1, 5); w.obstruct(2, 5); w.obstruct(3, 5);
  w.at(1).app = &port;
  w.boot(w.at(1));
  port.attach(*w.at(1).node, 1);

  for (NodeId id = 2; id <= 5; ++id) {
    SimNode& n = w.at(id);
    n.on_command = [&n, &w](const std::vector<uint8_t>& c) {
      std::string s = "ran: " + std::string(c.begin(), c.end());
      n.node->sendTelemetry(1, reinterpret_cast<const uint8_t*>(s.data()), s.size(), w.now);
    };
  }
  int t = 0;
  std::function<void()> cam = [&] {
    ++t;
    for (NodeId id : {4, 5}) {
      const auto p = picture(id, t);
      w.at(id).node->offerVideo(1, p.data(), p.size(), w.now);
    }
    w.after(100000, cam);
  };
  cam();
  NodeId victim = 2;
  std::function<void()> chaos = [&] {
    SimNode& n = w.at(victim);
    if (n.alive) {
      std::fprintf(stderr, "[%.0fs] relay %d down\n", w.now / 1e6, victim);
      w.kill(n);
    } else {
      std::fprintf(stderr, "[%.0fs] relay %d back\n", w.now / 1e6, victim);
      w.boot(n);
      victim = 5 - victim;
    }
    w.after(5000000, chaos);
  };
  w.after(10000000, chaos);

  auto next = std::chrono::steady_clock::now();
  for (;;) {
    uint8_t buf[512];
    for (ssize_t n; (n = read(fd, buf, sizeof buf)) > 0;)
      for (ssize_t i = 0; i < n; ++i) port.feed(buf[i], w.now);
    w.run(0.005);
    port.tick(w.now);
    if (!out.empty()) {
      const ssize_t n = write(fd, out.data(), out.size());
      if (n > 0) out.erase(out.begin(), out.begin() + n);
    }
    next += std::chrono::milliseconds(5);
    std::this_thread::sleep_until(next);
  }
}
