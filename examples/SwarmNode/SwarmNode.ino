// One firmware for every board. NODE_ID == GROUND_ID makes it the ground station.
#include <SwarmMesh.h>
#include <atomic>

#include "camera.h"
#include "config.h"
#include "radio_espnow.h"
#if !__has_include("secrets.h")
#error "Copy secrets.h.example to secrets.h and put your own random key in it"
#endif
#include "secrets.h"

using namespace swarm;
static_assert(NODE_ID >= 1 && NODE_ID <= kMaxNodes, "NODE_ID must be 1..16");

static constexpr uint8_t kKey[] = SWARM_KEY;
static_assert(sizeof kKey == 16, "SWARM_KEY must be exactly 16 bytes");

static constexpr bool kIsGround = NODE_ID == GROUND_ID;
static constexpr size_t kUartTx = kIsGround ? 24 * 1024 : 1024;

static EspNowRadio radio;
static MeshNode* node;
static HardwareSerial* host = &Serial;

// Never block the mesh task on the UART: drop instead, video first.
static void writeHost(const std::vector<uint8_t>& b, bool bulk) {
  const size_t reserve = bulk ? 1024 : 0;
  if (static_cast<size_t>(host->availableForWrite()) >= b.size() + reserve) host->write(b.data(), b.size());
}
static HostPort port(writeHost);

#if HAS_CAMERA
static QueueHandle_t camera_queue;  // one frame, handed from loop() to the mesh task
static std::atomic<bool> video_idle{false};
#endif

static void meshTask(void*) {
  EspNowRadio::RxFrame f;
  uint64_t next_status = 0;
  node->begin(esp_timer_get_time());
  for (;;) {
    uint32_t bits = 0;
    xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(1));
    if (bits & (EspNowRadio::kTxOk | EspNowRadio::kTxFail))
      node->onTxDone(bits & EspNowRadio::kTxOk, esp_timer_get_time());
    while (radio.receive(f)) node->onReceive(f.data, f.len, f.rssi, esp_timer_get_time());
    for (int n = host->available(); n > 0; --n) port.feed(host->read(), esp_timer_get_time());

    const uint64_t now = esp_timer_get_time();
    node->tick(now);
    port.tick(now);
#if HAS_CAMERA
    camera_fb_t* fb;
    if (xQueueReceive(camera_queue, &fb, 0) == pdTRUE) {
      node->offerVideo(GROUND_ID, fb->buf, fb->len, now);
      esp_camera_fb_return(fb);
    }
    video_idle = node->videoIdle() && node->route(GROUND_ID).next != kNoNode;
#endif
    if (!kIsGround && now >= next_status) {
      next_status = now + 1000000;
      const auto r = node->route(GROUND_ID);
      const auto& s = node->stats();
      char t[120];
      const int n = snprintf(t, sizeof t, "#next=%u hops=%u ok=%lu fail=%lu rescued=%lu kills=%lu heap=%lu",
                             r.next, r.hops, (unsigned long)s.tx_ok, (unsigned long)s.tx_fail,
                             (unsigned long)s.rescued, (unsigned long)s.link_kills,
                             (unsigned long)ESP.getFreeHeap());
      node->sendTelemetry(GROUND_ID, reinterpret_cast<uint8_t*>(t), n, now);
    }
  }
}

static void halt(const char* why) {
  for (;;) { Serial.println(why); delay(1000); }
}

void setup() {
  Serial.setTxBufferSize(kUartTx);
  Serial.begin(HOST_BAUD);
#if FC_RX_PIN >= 0 && FC_TX_PIN >= 0
  if (!kIsGround) {
    Serial2.setTxBufferSize(kUartTx);
    Serial2.begin(HOST_BAUD, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);
    host = &Serial2;
  }
#endif

  if (!radio.begin(NODE_ID, NET_ID, WIFI_CHANNEL, PHY_MBPS)) halt("radio init failed");

  Config c;
  c.id = NODE_ID;
  c.ground = GROUND_ID;
  c.net = NET_ID;
  memcpy(c.key, kKey, sizeof c.key);
  c.seed = esp_random();  // Wi-Fi is on, so this is true hardware randomness
  c.session = esp_random();
  c.video_tx = HAS_CAMERA && !kIsGround;
  c.video_rx = kIsGround;
  c.rssi_floor = rssiFloor(PHY_MBPS);
  node = new MeshNode(c, radio, port);
  port.attach(*node, GROUND_ID);

#if HAS_CAMERA
  camera_queue = xQueueCreate(1, sizeof(camera_fb_t*));
  if (!cameraBegin()) halt("camera init failed");
#endif
  TaskHandle_t t;
  // Core 1: the Wi-Fi task owns core 0.
  if (xTaskCreatePinnedToCore(meshTask, "mesh", 8192, nullptr, 5, &t, 1) != pdPASS) halt("task failed");
  radio.setTask(t);
}

void loop() {
#if HAS_CAMERA
  // Capture only when the mesh can take a frame: the frame rate follows the link.
  if (video_idle.exchange(false)) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb && xQueueSend(camera_queue, &fb, pdMS_TO_TICKS(100)) != pdTRUE) esp_camera_fb_return(fb);
  }
  delay(1);
#else
  delay(1000);
#endif
}
