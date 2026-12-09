#include "karr_hardware/socketcan.hpp"

#include <fcntl.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace karr_hardware
{

SocketCan::~SocketCan() { close(); }

bool SocketCan::open(const std::string & ifname)
{
  close();
  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) {
    error_ = std::string("socket: ") + std::strerror(errno);
    return false;
  }
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    error_ = "interface '" + ifname + "' not found: " + std::strerror(errno);
    close();
    return false;
  }
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    error_ = std::string("bind: ") + std::strerror(errno);
    close();
    return false;
  }
  const int flags = ::fcntl(fd_, F_GETFL, 0);
  ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
  return true;
}

void SocketCan::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SocketCan::send(const can_frame & frame)
{
  if (fd_ < 0) {
    return false;
  }
  return ::write(fd_, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
}

std::optional<can_frame> SocketCan::receive()
{
  if (fd_ < 0) {
    return std::nullopt;
  }
  can_frame frame{};
  const ssize_t n = ::read(fd_, &frame, sizeof(frame));
  if (n != static_cast<ssize_t>(sizeof(frame))) {
    return std::nullopt;
  }
  return frame;
}

}  // namespace karr_hardware
