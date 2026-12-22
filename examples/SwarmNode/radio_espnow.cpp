#include "radio_espnow.h"

#include <WiFi.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_wifi.h>

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 0)
#error "Needs the Arduino-ESP32 core 3.x"
#endif

using namespace swarm;

static QueueHandle_t rx_queue;
static TaskHandle_t mesh_task;
static uint8_t net_id;

// The MAC is derived from the node id, so no pairing or discovery is needed.
static void macOf(NodeId id, uint8_t mac[6]) {
  if (id == kBroadcast) { memset(mac, 0xFF, 6); return; }
  const uint8_t m[6] = {0x02, 'S', 'W', 'M', net_id, id};  // 0x02 = locally administered
  memcpy(mac, m, 6);
}

static void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (!mesh_task || len <= 0 || len > static_cast<int>(kMaxFrame)) return;
  EspNowRadio::RxFrame f;
  f.rssi = info->rx_ctrl->rssi;
  f.len = len;
  memcpy(f.data, data, len);
  if (xQueueSend(rx_queue, &f, 0) == pdTRUE) xTaskNotify(mesh_task, EspNowRadio::kRx, eSetBits);
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void onSent(const esp_now_send_info_t*, esp_now_send_status_t s) {
#else
static void onSent(const uint8_t*, esp_now_send_status_t s) {
#endif
  if (mesh_task)
    xTaskNotify(mesh_task, s == ESP_NOW_SEND_SUCCESS ? EspNowRadio::kTxOk : EspNowRadio::kTxFail, eSetBits);
}

int rssiFloor(int mbps) { return mbps <= 1 ? -97 : mbps <= 6 ? -91 : -83; }

bool EspNowRadio::begin(NodeId id, uint8_t net, uint8_t channel, int mbps) {
  net_id = net;
  rx_queue = xQueueCreate(24, sizeof(RxFrame));
  uint8_t mac[6], actual[6];
  macOf(id, mac);
  if (!rx_queue || esp_iface_mac_addr_set(mac, ESP_MAC_WIFI_STA) != ESP_OK) return false;
  WiFi.persistent(false);
  if (!WiFi.mode(WIFI_STA)) return false;
  if (esp_wifi_get_mac(WIFI_IF_STA, actual) != ESP_OK || memcmp(mac, actual, 6) != 0) return false;
  esp_wifi_set_ps(WIFI_PS_NONE);  // modem sleep would miss most frames
  if (esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
  if (esp_now_init() != ESP_OK) return false;

  // Broadcast hellos must use the same rate as data. At the default 1 Mbps they would
  // reach farther than the data does, and routing would pick links that cannot carry it.
  esp_now_rate_config_t rate = {};
  rate.phymode = mbps <= 1 ? WIFI_PHY_MODE_11B : WIFI_PHY_MODE_11G;
  rate.rate = mbps <= 1 ? WIFI_PHY_RATE_1M_L : mbps <= 6 ? WIFI_PHY_RATE_6M : WIFI_PHY_RATE_24M;
  for (int i = 0; i <= kMaxNodes; ++i) {
    const NodeId peer = i == 0 ? kBroadcast : i;
    if (peer == id) continue;
    esp_now_peer_info_t p = {};
    macOf(peer, p.peer_addr);
    p.ifidx = WIFI_IF_STA;
    if (esp_now_add_peer(&p) != ESP_OK) return false;
    if (esp_now_set_peer_rate_config(p.peer_addr, &rate) != ESP_OK) return false;
  }
  return esp_now_register_recv_cb(onReceive) == ESP_OK && esp_now_register_send_cb(onSent) == ESP_OK;
}

void EspNowRadio::setTask(TaskHandle_t t) { mesh_task = t; }

bool EspNowRadio::send(NodeId to, const uint8_t* data, size_t len) {
  uint8_t mac[6];
  macOf(to, mac);
  return esp_now_send(mac, data, len) == ESP_OK;
}

bool EspNowRadio::receive(RxFrame& out) { return xQueueReceive(rx_queue, &out, 0) == pdTRUE; }
