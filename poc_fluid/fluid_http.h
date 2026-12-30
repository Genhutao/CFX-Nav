#pragma once
// Small cross-platform HTTP/1.1 transport. One request per socket except SSE.
#include <cerrno>
#include <string_view>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
using Socket = SOCKET;
constexpr Socket invalidSocket = INVALID_SOCKET;
static void closeSocket(Socket s) { closesocket(s); }
static bool interrupted() { return WSAGetLastError() == WSAEINTR; }
#else
#include <csignal>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
using Socket = int;
constexpr Socket invalidSocket = -1;
static void closeSocket(Socket s) { close(s); }
static bool interrupted() { return errno == EINTR; }
#endif

static Socket listenLocal(int port) {
#ifdef _WIN32
  WSADATA data{};
  if (WSAStartup(MAKEWORD(2,2), &data)) return invalidSocket;
#else
  std::signal(SIGPIPE, SIG_IGN);
#endif
  Socket fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd == invalidSocket) return fd;
  const int one = 1;
#ifdef _WIN32
  setsockopt(fd, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char*)&one, sizeof(one));
#else
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
#endif
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons((uint16_t)port);
  if (bind(fd, (sockaddr*)&addr, sizeof(addr)) || listen(fd, 64)) {
    closeSocket(fd);
    return invalidSocket;
  }
  return fd;
}

static bool configureSocket(Socket fd) {
#ifdef _WIN32
  const DWORD timeout = 2500;
#else
  const timeval timeout{2, 500000};
#endif
  const int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof(one));
  return !setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, (const char*)&timeout, sizeof(timeout)) &&
         !setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&timeout, sizeof(timeout));
}

static bool sendAll(Socket fd, std::string_view data) {
  while (!data.empty()) {
    int n = send(fd, data.data(), int(data.size()), 0);
    if (n < 0 && interrupted()) continue;
    if (n <= 0) return false;
    data.remove_prefix(n);
  }
  return true;
}
static void respond(Socket fd, const std::string& body, const char* status = "200 OK",
                    const char* type = "application/json") {
  std::string header = std::string("HTTP/1.1 ") + status + "\r\nContent-Type: " + type +
    "\r\nContent-Length: " + std::to_string(body.size()) +
    "\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
  if (sendAll(fd, header)) sendAll(fd, body);
}

static bool readRequest(Socket fd, std::string& method, std::string& url) {
  std::string buf;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (buf.find("\r\n\r\n") == std::string::npos) {
    if (buf.size() >= 16384 || std::chrono::steady_clock::now() >= deadline) return false;
    char tmp[2048];
    int n = recv(fd, tmp, sizeof(tmp), 0);
    if (n < 0 && interrupted()) continue;
    if (n <= 0) return false;
    buf.append(tmp, n);
  }
  const auto first = buf.find(' '), second = buf.find(' ', first + 1);
  if (!first || first == std::string::npos || second >= buf.find("\r\n")) return false;
  method = buf.substr(0, first);
  url = buf.substr(first+1, second-first-1);
  return !url.empty() && url.front() == '/';
}

static std::string query(const std::string& url, const std::string& key,
                         const char* fallback = "") {
  auto i = url.find('?');
  while (i != std::string::npos) {
    auto end = url.find('&', ++i);
    if (!url.compare(i, key.size()+1, key+"=")) {
      const size_t start = i + key.size()+1;
      return url.substr(start, end-start);
    }
    i = end;
  }
  return fallback;
}
template<class T>
static bool number(const std::string& s, T& v, T lo, T hi) {
  auto result = std::from_chars(s.data(), s.data()+s.size(), v);
  return result.ec == std::errc{} && result.ptr == s.data()+s.size() && v >= lo && v <= hi;
}

// Resolve from the binary (also when built inside poc_fluid/build), not from the caller's cwd.
static std::string loadUI(const char* argv0) {
  namespace fs = std::filesystem;
  std::error_code error;
#ifdef _WIN32
  wchar_t path[32768];
  DWORD n = GetModuleFileNameW(nullptr, path, 32768);
  fs::path exe = n && n < 32768 ? fs::path(std::wstring(path,n)) : fs::path();
#else
  fs::path exe = fs::read_symlink("/proc/self/exe", error);
#endif
  if (exe.empty()) exe = fs::absolute(argv0, error);
  const auto dir = exe.parent_path();
  for (const auto& p : {dir/"ui.html", dir/"../pathfinder/native/ui.html",
                        dir/"../../pathfinder/native/ui.html", dir/"pathfinder/native/ui.html",
                        fs::path(__FILE__).parent_path()/"../pathfinder/native/ui.html",
                        fs::path("pathfinder/native/ui.html")}) {
    std::ifstream in(p, std::ios::binary);
    if (in) return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  }
  return {};
}
