# SwarmMesh

A self-healing multi-hop mesh for small drone swarms on ESP32, over ESP-NOW. It carries
video and telemetry from drones to a ground station, and commands back, through whichever
drones happen to be in between. When a relay dies, traffic moves to another path.

**Status:** the protocol is tested in simulation and the firmware compiles for ESP32 and
ESP32-CAM. It has **not** been run on hardware or flown. Bench-test it before trusting it.

- Up to 16 nodes, any of which can relay. No pairing, no router, no fixed topology.
- Loop-free routing (Babel's feasibility condition), with links scored on delivery rate and RSSI.
- Commands run at most once, in order, with a definite verdict: delivered, not sent, or unconfirmed.
- Video uses parity fragments to repair losses, and its frame rate adapts to the path.
- Every frame is authenticated. Recorded commands cannot be replayed. Traffic is not encrypted.

## Try it without hardware

```bash
cmake -B build && cmake --build build -j4 && ctest --test-dir build --output-on-failure
```

`build/live` runs a five-node simulated swarm in real time, killing a relay every so often,
and prints a serial port path:

```bash
./build/live
```

In a second terminal, with that path (`pip install pyserial` first):

```bash
python3 tools/ground.py /dev/pts/3 --http 8080
```

Open http://127.0.0.1:8080 for video, and type `5 hello` or `all land` in the terminal.

## Flash

Needs Arduino-ESP32 core 3.x. Put (or symlink) this folder in your Arduino `libraries/`.
Create the key once and use the same file for every board:

```bash
cp examples/SwarmNode/secrets.h.example examples/SwarmNode/secrets.h
```

Edit it as its comments describe. Then build with a different `NODE_ID` for each board:

```bash
arduino-cli compile -u -p /dev/ttyUSB0 -b esp32:esp32:esp32 --build-property "compiler.cpp.extra_flags=-DNODE_ID=1" examples/SwarmNode
```

Node 1 is the ground station. For an AI-Thinker camera drone use `-b esp32:esp32:esp32cam` and
add `-DHAS_CAMERA=1`. All options are in `examples/SwarmNode/config.h`.

## Connecting a flight controller

A drone passes commands to its UART (`FC_RX_PIN`, `FC_TX_PIN`) in the framing described in
`src/serial_link.h`. The mesh does not interpret them: you write the adapter to MAVLink, MSP
or whatever you fly. That adapter must also do the following:

- **Fail safe on link loss.** A `Link` message arrives every 0.5 s. Treat `up=0` *or silence*
  as lost link. Never make the mesh the only way to stop an aircraft: keep an RC kill switch.
- **Make commands idempotent** ("go to X", not "move 5 m"). `UNCONFIRMED` means the command
  may have run, and only you can decide whether repeating it is safe.
- `delivered` means the drone's node handed the command to the UART, not that it was obeyed.

## Layout

| Path | Contents |
|---|---|
| `src/` | The protocol, plain C++17 with no Arduino dependency |
| `examples/SwarmNode/` | ESP32 firmware: ESP-NOW driver, camera, UART |
| `sim/` | Radio simulator, benchmark, live demo |
| `tests/` | Unit tests and simulated-swarm tests |
| `tools/ground.py` | Ground-station console and web view |
| `docs/DESIGN.md` | How it works, trade-offs, measurements, limits |

## Privacy and rules

- The software collects no analytics and contacts no internet service. The web view listens on
  `127.0.0.1` only, and video is written to disk only with `--save`.
- Drone video can show people and private property, and it is sent **unencrypted**: anyone in
  radio range can receive it. You are responsible for following local privacy, drone and
  radio-transmission rules.

## License

MIT, see [LICENSE](LICENSE). Dependencies are not included here and keep their own licenses:
Arduino-ESP32 (LGPL-2.1-or-later), ESP-IDF and esp32-camera (Apache-2.0), pyserial (BSD). If you
distribute compiled firmware, their terms apply to it too.

The routing rule follows [RFC 8966](https://www.rfc-editor.org/rfc/rfc8966) (Babel). Frame
authentication uses SipHash-2-4 by Jean-Philippe Aumasson and Daniel J. Bernstein.
