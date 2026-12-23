#include "network.hpp"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <fstream>

#include "http.hpp"

using json = nlohmann::json;

Network::Network() : dir(setting("JDBOT_NETWORK_DIR", "/run/jdbot-network")) {}
Network::~Network() {
  if (busy()) close(fd);
}

json Network::status() const {
  std::ifstream file(dir / "state.json");
  auto state = file ? json::parse(file, nullptr, false) : json();
  if (!state.is_object()) state = json::object();
  state["switching"] = busy();
  state["result"] = result;
  return state;
}

void Network::finish(const std::string& status) {
  close(fd);
  fd = -1;
  result = status;
}

bool Network::start(const std::string& packet) {
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  auto path = (dir / "control.sock").string();
  if (busy() || path.size() >= sizeof(addr.sun_path) || packet.empty() || packet.size() > 940)
    return false;
  path.copy(addr.sun_path, path.size());
  fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd == -1) return false;
  if (connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) ||
      send(fd, packet.data(), packet.size(), MSG_NOSIGNAL) != ssize_t(packet.size())) {
    finish("offline");
    return false;
  }
  result = "checking";
  deadline = Clock::now() + 4s;
  return true;
}

void Network::feedback(double v, double w) {
  if (result != "braking") return;
  auto now = Clock::now();
  if (now - last > 200ms || !(std::abs(v) < 0.01 && std::abs(w) < 0.03))
    still = {};
  else if (still == Clock::time_point{})
    still = now;
  last = now;
}

void Network::tick(bool online) {
  if (!busy()) return;
  const auto now = Clock::now();
  if (now >= deadline) return finish(result == "braking" ? "unsafe" : "timeout");
  char buf[64];
  auto n = recv(fd, buf, sizeof(buf), 0);
  if (n > 0) {
    std::string reply(buf, n);
    if (reply != "ready" || result != "checking") return finish(reply);
    result = "braking";
    still = last = {};
    deadline = now + 4s;
  } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
    return finish("offline");
  }
  if (result != "braking") return;
  if (!online) return finish("unsafe");
  if (still != Clock::time_point{} && last - still >= 600ms && now - last < 150ms) {
    if (send(fd, "go", 2, MSG_NOSIGNAL) != 2) return finish("offline");
    result = "changing";
    deadline = now + 100s;
  }
}
