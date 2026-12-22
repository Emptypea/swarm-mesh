#pragma once
// Every value can be overridden with -D at build time (see README "Flash").

#ifndef NODE_ID
#define NODE_ID 1  // 1..16, unique per board
#endif
#ifndef GROUND_ID
#define GROUND_ID 1  // the board whose NODE_ID equals this is the ground station
#endif
#ifndef NET_ID
#define NET_ID 1
#endif
#ifndef WIFI_CHANNEL
#define WIFI_CHANNEL 1  // all boards must match; survey the site and pick a quiet one
#endif

// 1, 6 or 24 Mbps. Lower = more range, higher = more video. All boards must match.
#ifndef PHY_MBPS
#define PHY_MBPS 6
#endif

#ifndef HOST_BAUD
#define HOST_BAUD 921600
#endif

// Set to 1 on an AI-Thinker ESP32-CAM.
#ifndef HAS_CAMERA
#define HAS_CAMERA 0
#endif

// Flight-controller UART on drones. -1 = use the USB serial port instead.
#ifndef FC_RX_PIN
#define FC_RX_PIN -1
#endif
#ifndef FC_TX_PIN
#define FC_TX_PIN -1
#endif
