#pragma once
// Connects a mesh node to whatever sits on its UART: the ground PC, or a drone's flight
// controller. The firmware and the live simulator both use this class.
#include "mesh_node.h"
#include "serial_link.h"

namespace swarm {

class HostPort : public App {
 public:
  // `write` must not block. `bulk` frames (video) may be dropped when the UART is behind.
  using Writer = std::function<void(const std::vector<uint8_t>& bytes, bool bulk)>;
  explicit HostPort(Writer w);
  void attach(MeshNode& node, NodeId ground) { node_ = &node; ground_ = ground; }

  void feed(uint8_t byte, uint64_t now);
  void tick(uint64_t now);

  void onCommand(NodeId from, const uint8_t* data, size_t len) override;
  void onCommandResult(NodeId dest, uint32_t tag, CommandResult r) override;
  void onTelemetry(NodeId from, const uint8_t* data, size_t len) override;
  void onVideoFrame(const Reassembler::Frame& f) override;

 private:
  void handle(SerialType type, uint8_t node, const uint8_t* body, size_t len);

  Writer write_;
  SerialDecoder decoder_;
  MeshNode* node_ = nullptr;
  NodeId ground_ = 1;
  uint64_t now_ = 0, next_report_ = 0, last_route_ = 0;
};

}  // namespace swarm
