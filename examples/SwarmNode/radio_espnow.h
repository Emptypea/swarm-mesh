#pragma once
#include <SwarmMesh.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

// ESP-NOW driver. Callbacks run in the Wi-Fi task, so they only copy data and notify
// `task`; all mesh logic stays in that one task.
class EspNowRadio : public swarm::Radio {
 public:
  static constexpr uint32_t kTxOk = 1, kTxFail = 2, kRx = 4;  // notification bits
  struct RxFrame {
    int8_t rssi;
    uint8_t len;
    uint8_t data[swarm::kMaxFrame];
  };

  bool begin(swarm::NodeId id, uint8_t net, uint8_t channel, int mbps);
  void setTask(TaskHandle_t t);
  bool send(swarm::NodeId to, const uint8_t* data, size_t len) override;
  bool receive(RxFrame& out);
};

// Receiver sensitivity (dBm) the routing metric should assume at a PHY rate.
int rssiFloor(int mbps);
