#pragma once
#include <filesystem>
#include <nlohmann/json.hpp>

#include "process.hpp"

// The helper authenticates first, then waits for explicit release on the same
// socket. Never run NetworkManager or wait for DHCP on the ROS control loop.
class Network {
  const std::filesystem::path dir;
  int fd = -1;
  std::string result;
  Clock::time_point deadline{}, still{}, last{};
  void finish(const std::string& status);

 public:
  Network();
  ~Network();
  bool busy() const { return fd != -1; }
  nlohmann::json status() const;
  bool start(const std::string& packet);
  void feedback(double v, double w);
  void tick(bool online);
};
