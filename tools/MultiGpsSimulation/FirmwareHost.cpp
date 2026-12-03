#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <thread>
#include <array>
#include <cerrno>
#include <csignal>
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include "../../firmware/arduino/RS232-RWM-GPS_V4-1/RS232-RWM-GPS_V4-1.ino"

// Linux TCP replaces the wire, not the firmware's parser or socket scheduler.
// SEND_OK below means accepted by the host kernel, NOT acknowledged by FWM.
void require(bool ok, const char* operation) {
  if (!ok) throw std::runtime_error(std::string(operation) + ": " + strerror(errno));
}

int listener(const char* ip, int port) {
  int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
  require(fd >= 0, "socket");
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  require(inet_pton(AF_INET, ip, &address.sin_addr) == 1, "inet_pton");
  require(bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0, "bind");
  require(listen(fd, 8) == 0, "listen");
  return fd;
}

std::string gga(unsigned device) {
  char payload[160], line[180];
  snprintf(payload, sizeof(payload),
    "GNGGA,123519.00,4807.%u380,N,01131.0000,E,5,12,0.8,545.4,M,0.0,M,,", device);
  unsigned checksum = 0;
  for (const char* p = payload; *p; ++p) checksum ^= static_cast<unsigned char>(*p);
  snprintf(line, sizeof(line), "$%s*%02X\r\n", payload, checksum);
  return line;
}

int main(int argc, char** argv) {
  if (argc != 5) {
    fprintf(stderr, "Usage: FirmwareHost IP NMEA_PORT DIAG_PORT DEVICE_0_TO_2\n");
    return 2;
  }
  try {
    std::signal(SIGPIPE, SIG_IGN);
    int servers[] = {listener(argv[1], std::stoi(argv[2])), listener(argv[1], std::stoi(argv[3]))};
    uint16_t ports[] = {NMEA_TCP_PORT, DIAG_TCP_PORT};
    std::array<int, 8> peers;
    peers.fill(-1);
    std::array<std::string, 8> pending;
    testMillis = 1000;
    lastOutputMs = testMillis;
    gnssStarted = true;
    imuAvailable = false;
    currentYaw = NAN;
    movementState = MOVING;
    tcpDiagnosticEnabled = false;
    initializeCOM2();
    require(initializeEthernet(false), "initializeEthernet");
    auto start = std::chrono::steady_clock::now();
    uint32_t lastInput = 0;
    puts("READY");
    fflush(stdout);
    while (true) {
      testMillis = 1000 + std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start).count();
      for (unsigned server = 0; server < 2; ++server) {
        for (auto& transport : tcpTransport.sockets) {
          if (transport.port != ports[server] ||
              transport.phase != Rev41::Socket<W5500TransportIO>::Listening) continue;
          int fd = accept(servers[server], nullptr, nullptr);
          if (fd < 0) {
            require(errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR, "accept");
            break;
          }
          require(fcntl(fd, F_SETFL, O_NONBLOCK) == 0, "fcntl");
          peers[transport.id] = fd;
          W5100.sockets[transport.id].status = Rev41::Established;
          break;
        }
      }
      for (unsigned id = 0; id < peers.size(); ++id) {
        auto& chip = W5100.sockets[id];
        chip.ackSend = false;
        if (peers[id] < 0) continue;
        if (chip.status != Rev41::Established) {
          close(peers[id]);
          peers[id] = -1;
          pending[id].clear();
          chip.sends.clear();
          continue;
        }
        char input[64];
        size_t room = std::min(sizeof(input), size_t(FakeW5500::SSIZE - chip.rxSize));
        if (room) {
          ssize_t count = recv(peers[id], input, room, 0);
          if (count > 0) W5100.feed(id, std::string(input, count));
          else if (count == 0) chip.status = 0x1c;
          else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            require(errno == ECONNRESET, "recv");
            chip.status = 0x1c;
          }
        }
        for (const auto& frame : chip.sends) pending[id] += frame;
        chip.sends.clear();
        if (!pending[id].empty()) {
          ssize_t count = send(peers[id], pending[id].data(), pending[id].size(), MSG_NOSIGNAL);
          if (count > 0) {
            pending[id].erase(0, count);
            if (pending[id].empty()) chip.interrupt |= Rev41::SendOK;
          } else if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            require(errno == EPIPE || errno == ECONNRESET, "send");
            chip.status = 0x1c;
          }
        }
      }
      if (testMillis - lastInput >= 100) {
        lastInput = testMillis;
        Serial1.feed(gga(std::stoul(argv[4])));
      }
      readGNSS();
      serviceTCPClients();
      transmitGCGGA();
      serviceCOM2();
      Serial.output.clear();
      com2Serial.output.clear();
      pinWrites.clear();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  } catch (const std::exception& error) {
    fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
