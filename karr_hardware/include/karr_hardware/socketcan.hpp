// Minimal non-blocking SocketCAN raw socket (classic CAN, 8-byte frames). No ROS.
#pragma once

#include <linux/can.h>

#include <optional>
#include <string>

namespace karr_hardware
{

class SocketCan
{
public:
  SocketCan() = default;
  ~SocketCan();
  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;

  // Opens and binds to the interface (e.g. "can_karr"). Returns false and fills error() on failure.
  bool open(const std::string & ifname);
  void close();
  bool is_open() const { return fd_ >= 0; }

  // false if the kernel TX queue is full or the interface is down
  bool send(const can_frame & frame);
  // Next queued frame, or nullopt when nothing is waiting (never blocks)
  std::optional<can_frame> receive();

  const std::string & error() const { return error_; }

private:
  int fd_{-1};
  std::string error_;
};

}  // namespace karr_hardware
