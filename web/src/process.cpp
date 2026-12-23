#include "process.hpp"

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <thread>

#include "launch_args.hpp"

bool Process::start(std::vector<std::string> args) {
  if (active()) return false;
  try {
    prepareLaunch(args);
  } catch (const std::exception &error) {
    fprintf(stderr, "launch configuration: %s\n", error.what());
    return false;
  }
  std::vector<char *> argv;
  for (auto &s : args) argv.push_back(s.data());
  argv.push_back(nullptr);
  posix_spawnattr_t attr;
  posix_spawnattr_init(&attr);
  posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
  posix_spawnattr_setpgroup(&attr, 0);
  pid_t child;
  int error = posix_spawnp(&child, argv[0], nullptr, &attr, argv.data(), environ);
  posix_spawnattr_destroy(&attr);
  if (error) {
    fprintf(stderr, "spawn %s: %s\n", argv[0], strerror(error));
    return false;
  }
  pid_ = child;
  deadline_ = {};
  success = false;
  return true;
}

void Process::stop() {
  if (!active() || stopping()) return;
  // ros2 launch forwards SIGINT to its nodes. Signal the group only for forced cleanup.
  kill(pid_, SIGINT);
  deadline_ = Clock::now() + 6s;
}

bool Process::poll() {
  if (!active()) return false;
  if (stopping() && Clock::now() > deadline_) kill(-pid_, SIGKILL);
  int status;
  if (waitpid(pid_, &status, WNOHANG) != pid_) return false;
  success = !stopping() && WIFEXITED(status) && WEXITSTATUS(status) == 0;
  kill(-pid_, SIGKILL);  // Clean up orphans if launch itself failed.
  pid_ = 0;
  return true;
}

Process::~Process() {
  stop();
  while (active() && !poll()) std::this_thread::sleep_for(30ms);
}
