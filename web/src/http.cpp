#include "http.hpp"

#include <arpa/inet.h>
#include <event2/bufferevent.h>
#include <event2/buffer.h>
#include <event2/event.h>
#include <event2/http.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>

std::string setting(const char* name, const std::string& fallback) {
  const char* value = std::getenv(name);
  return value && *value ? value : fallback;
}

namespace {
// Read the netmask of the actual destination address. A DHCP change must not
// require a restart or leave clients from the previous network authorized.
bool onLink(in_addr local, in_addr peer) {
  ifaddrs* list = nullptr;
  if (getifaddrs(&list) != 0) return false;
  std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> interfaces(list, freeifaddrs);
  for (auto* i = list; i; i = i->ifa_next) {
    if (!i->ifa_addr || !i->ifa_netmask || i->ifa_addr->sa_family != AF_INET ||
        !(i->ifa_flags & IFF_UP) || (i->ifa_flags & IFF_POINTOPOINT))
      continue;
    const auto ip = reinterpret_cast<sockaddr_in*>(i->ifa_addr)->sin_addr.s_addr;
    if (ip != local.s_addr) continue;
    const auto mask = reinterpret_cast<sockaddr_in*>(i->ifa_netmask)->sin_addr.s_addr;
    if (mask && (ip & mask) == (peer.s_addr & mask)) return true;
  }
  return false;
}

struct Server {
  Handler handler;
  std::string client, mdns;

  bool allowed(evhttp_connection* conn, const char* ip, const std::string& host) const {
    sockaddr_in local{};
    socklen_t len = sizeof(local);
    auto fd = bufferevent_getfd(evhttp_connection_get_bufferevent(conn));
    if (getsockname(fd, reinterpret_cast<sockaddr*>(&local), &len) || local.sin_family != AF_INET)
      return false;
    char address[INET_ADDRSTRLEN];
    if (!inet_ntop(AF_INET, &local.sin_addr, address, sizeof(address))) return false;
    auto port = ntohs(local.sin_port);
    auto suffix = port == 80 ? std::string{} : ":" + std::to_string(port);
    if (host != address + suffix && (mdns.empty() || host != mdns + suffix)) return false;
    if (!ip) return false;
    if (client == "all" || std::string_view(ip) == "127.0.0.1") return true;
    if (client != "lan") return client == ip;
    in_addr peer{};
    return inet_pton(AF_INET, ip, &peer) == 1 && onLink(local.sin_addr, peer);
  }

  Reply handle(evhttp_request* req) {
    char* ip = nullptr;
    uint16_t port = 0;
    auto conn = evhttp_request_get_connection(req);
    evhttp_connection_get_peer(conn, &ip, &port);
    auto headers = evhttp_request_get_input_headers(req);
    auto header = [headers](const char* name) -> std::string {
      auto value = evhttp_find_header(headers, name);
      return value ? value : "";
    };
    const bool post = evhttp_request_get_command(req) == EVHTTP_REQ_POST;
    const auto host = header("Host");
    if (!allowed(conn, ip, host) ||
        (post &&
         (header("Origin") != "http://" + host || header("Content-Type") != "application/json"))) {
      return {403, "Forbidden", "text/plain"};
    }
    auto input = evhttp_request_get_input_buffer(req);
    std::string body(evbuffer_get_length(input), 0);
    evbuffer_remove(input, body.data(), body.size());
    return handler(evhttp_request_get_uri(req), body, post);
  }
};
void dispatch(evhttp_request* req, void* ctx) {
  Reply reply;
  try {
    reply = static_cast<Server*>(ctx)->handle(req);
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    reply = {400, R"({"error":"请求失败，请检查服务日志"})"};
  }
  auto headers = evhttp_request_get_output_headers(req);
  evhttp_add_header(headers, "Content-Type", reply.type.c_str());
  evhttp_add_header(headers, "Cache-Control", "no-store");
  evhttp_add_header(headers, "X-Content-Type-Options", "nosniff");
  evhttp_add_header(headers, "Content-Security-Policy",
                    "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'");
  auto out = evhttp_request_get_output_buffer(req);
  evbuffer_add(out, reply.data.data(), reply.data.size());
  evhttp_send_reply(req, reply.status, nullptr, out);
}
}  // namespace

void serve(Handler handler, std::function<void()> start, std::function<bool()> tick) {
  // A browser can cancel a preview while libevent is still writing the response.
  std::signal(SIGPIPE, SIG_IGN);
  auto ip = setting("JDBOT_BIND", "0.0.0.0");
  int port = std::stoi(setting("JDBOT_PORT", "8080"));
  char hostname[256]{};
  std::string mdns;
  if (gethostname(hostname, sizeof(hostname)) == 0 && hostname[0])
    mdns = std::string(hostname) + ".local";
  Server server{handler, setting("JDBOT_CLIENT", "all"), mdns};
  auto endpoint = ip + ":" + std::to_string(port);
  std::unique_ptr<event_base, decltype(&event_base_free)> loop(event_base_new(), event_base_free);
  std::unique_ptr<evhttp, decltype(&evhttp_free)> http(evhttp_new(loop.get()), evhttp_free);
  evhttp_set_max_body_size(http.get(), 1024);
  evhttp_set_max_headers_size(http.get(), 8192);
  evhttp_set_timeout(http.get(), 5);
  evhttp_set_allowed_methods(http.get(), EVHTTP_REQ_GET | EVHTTP_REQ_POST);
  evhttp_set_gencb(http.get(), dispatch, &server);
  if (port <= 0 || port > 65535 || evhttp_bind_socket(http.get(), ip.c_str(), port) != 0)
    throw std::runtime_error("Cannot bind " + endpoint);
  start();
  if (ip == "0.0.0.0" && !mdns.empty()) endpoint = mdns + ":" + std::to_string(port);
  std::cout << "http://" << endpoint << "  client=" << server.client << std::endl;
  while (tick()) {
    event_base_loop(loop.get(), EVLOOP_NONBLOCK | EVLOOP_ONCE);
    std::this_thread::sleep_for(std::chrono::milliseconds(8));
  }
}
