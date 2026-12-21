// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <arpa/inet.h>
#include <cerrno>
#include <charconv>
#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <sys/socket.h>
#include <unistd.h>

namespace usv_px4_hitl {

// Must outlive the standalone sensor node and precede the first Gazebo Node in
// this process. gz-transport 13.6 discovers unrelated services and sleeps 100ms
// with the same mutex used by topic reception. A topic-only process needs no
// world service discovery. Keep message discovery/partition unchanged, but
// reserve a process-private service discovery port. This does NOT relax clocks,
// drop stale samples, change the world, or support Gazebo service clients.
class HitlTopicOnlyDiscovery {
public:
  HitlTopicOnlyDiscovery()
  {
    const unsigned messagePort = ConfiguredPort("GZ_DISCOVERY_MSG_PORT", 10317);
    const unsigned worldServicePort = ConfiguredPort("GZ_DISCOVERY_SRV_PORT", 10318);
    if (const char *previous = std::getenv("GZ_DISCOVERY_SRV_PORT"))
      previousServicePort_ = previous;
    const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) throw std::system_error(errno, std::generic_category(), "discovery socket");
    try {
      // Gazebo's multicast receiver also uses SO_REUSEADDR. Keep this
      // reservation open while it binds, rather than close/reselect a port.
      const int reuse = 1;
      if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) != 0)
        throw std::system_error(errno, std::generic_category(), "discovery SO_REUSEADDR");
      sockaddr_in address{};
      address.sin_family = AF_INET;
      address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      address.sin_port = 0;
      if (bind(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0)
        throw std::system_error(errno, std::generic_category(), "discovery bind");
      socklen_t size = sizeof(address);
      if (getsockname(fd, reinterpret_cast<sockaddr *>(&address), &size) != 0)
        throw std::system_error(errno, std::generic_category(), "discovery getsockname");
      port_ = ntohs(address.sin_port);
      if (port_ == 0 || port_ == messagePort || port_ == worldServicePort)
        throw std::runtime_error("topic-only discovery port conflicts with world discovery");
      const auto value = std::to_string(port_);
      if (setenv("GZ_DISCOVERY_SRV_PORT", value.c_str(), 1) != 0)
        throw std::system_error(errno, std::generic_category(), "discovery setenv");
      socket_ = fd;
    } catch (...) {
      close(fd);
      throw;
    }
  }

  ~HitlTopicOnlyDiscovery()
  {
    // This scope belongs to a single-purpose process. Restore its environment
    // for tests/clean teardown, never while a live node is using the scope.
    if (previousServicePort_)
      setenv("GZ_DISCOVERY_SRV_PORT", previousServicePort_->c_str(), 1);
    else
      unsetenv("GZ_DISCOVERY_SRV_PORT");
    if (socket_ >= 0) close(socket_);
  }
  HitlTopicOnlyDiscovery(const HitlTopicOnlyDiscovery &) = delete;
  HitlTopicOnlyDiscovery &operator=(const HitlTopicOnlyDiscovery &) = delete;

  unsigned Port() const {return port_;}

private:
  static unsigned ConfiguredPort(const char *name, unsigned fallback)
  {
    const char *text = std::getenv(name);
    if (!text) return fallback;
    const std::string value(text);
    int port = 0;
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), port);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() ||
      port < 1 || port > 65535)
      throw std::invalid_argument(std::string(name) + " must be a port in 1..65535");
    return static_cast<unsigned>(port);
  }
  int socket_{-1};
  unsigned port_{0};
  std::optional<std::string> previousServicePort_;
};
}  // namespace usv_px4_hitl
