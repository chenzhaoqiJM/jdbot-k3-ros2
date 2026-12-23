#pragma once
#include <sys/types.h>

#include <chrono>
#include <string>
#include <vector>
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

// Each launch owns a separate process group, including its ROS child nodes.
class Process {
  pid_t pid_ = 0;
  Clock::time_point deadline_{};

 public:
  Process() = default;
  Process(const Process&) = delete;
  Process& operator=(const Process&) = delete;
  ~Process();
  bool start(std::vector<std::string> args);
  void stop();
  bool poll();
  bool active() const { return pid_ > 0; }
  bool stopping() const { return active() && deadline_ != Clock::time_point{}; }
  bool success = false;
};
