// Tests of the firmware on the board simulator (docs/SIMULATOR.md), without
// libppuc and without a ROM: a small host written against PPUCProtocolV2.h
// drives simulated boards over the bus, and the state API says what their
// outputs did.
//
//   pio run -e sim_tests && .pio/build/sim_tests/program sim/bin
//
// sim/bin is where sim/build.sh put ppuc-io-sim and its board programs.
// The simulator runs in real time with the bus paced at 250000 baud, so
// pulse lengths are checked within a tolerance, not exactly; the unit tests
// in test/ check them exactly.

#include <poll.h>
#include <signal.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "EventDispatcher/Event.h"
#include "PPUCProtocolV2.h"

namespace v2 = ppuc::v2;

namespace {

int g_failures = 0;
int g_checks = 0;
std::string g_simDir;
std::string g_currentTest;
// Arguments every simulator in this run gets, e.g. --pio all.
std::vector<std::string> g_extraArgs;

std::vector<std::string> Split(const std::string& text) {
  std::vector<std::string> out;
  size_t start = 0;
  while (start < text.size()) {
    size_t end = text.find(' ', start);
    if (end == std::string::npos) end = text.size();
    if (end > start) out.push_back(text.substr(start, end - start));
    start = end + 1;
  }
  return out;
}

#define CHECK(cond)                                                    \
  do {                                                                 \
    g_checks++;                                                        \
    if (!(cond)) {                                                     \
      g_failures++;                                                    \
      fprintf(stderr, "  FAILED %s:%d [%s]: %s\n", __FILE__, __LINE__, \
              g_currentTest.c_str(), #cond);                           \
    }                                                                  \
  } while (0)

#define REQUIRE(cond)                                                       \
  do {                                                                      \
    g_checks++;                                                             \
    if (!(cond)) {                                                          \
      g_failures++;                                                         \
      fprintf(stderr, "  FAILED %s:%d [%s]: %s (test stopped)\n", __FILE__, \
              __LINE__, g_currentTest.c_str(), #cond);                      \
      return;                                                               \
    }                                                                       \
  } while (0)

using Clock = std::chrono::steady_clock;

int ConnectUnix(const std::string& path) {
  const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  sockaddr_un addr = {};
  addr.sun_family = AF_UNIX;
  strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
  if (connect(fd, (sockaddr*)&addr, sizeof(addr)) != 0) {
    close(fd);
    return -1;
  }
  return fd;
}

std::string Value(const std::string& line, const char* key) {
  const std::string needle = std::string("\"") + key + "\":";
  size_t at = line.find(needle);
  if (at == std::string::npos) return "";
  at += needle.size();
  if (at < line.size() && line[at] == '"') {
    const size_t end = line.find('"', at + 1);
    return line.substr(at + 1, end - at - 1);
  }
  size_t end = at;
  while (end < line.size() && line[end] != ',' && line[end] != '}') end++;
  return line.substr(at, end - at);
}

// ppuc-io-sim for one test, with its state API subscribed.
class Simulator {
 public:
  explicit Simulator(const std::string& boards, const std::string& extra = "") {
    static int counter = 0;
    m_socket = "/tmp/ppuc-sim-iob-" + std::to_string(getpid()) + "-" +
               std::to_string(counter++) + ".sock";
    int out[2];
    if (pipe(out) != 0) return;
    const std::string binary = g_simDir + "/ppuc-io-sim";
    m_pid = fork();
    if (m_pid == 0) {
      dup2(out[1], STDOUT_FILENO);
      close(out[0]);
      close(out[1]);
      std::vector<std::string> args = {binary, "--boards", boards, "--socket",
                                       m_socket};
      for (const std::string& a : Split(extra)) args.push_back(a);
      for (const std::string& a : g_extraArgs) args.push_back(a);
      std::vector<char*> argv;
      for (auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
      argv.push_back(nullptr);
      execv(binary.c_str(), argv.data());
      _exit(127);
    }
    close(out[1]);
    std::string text;
    char c;
    while (text.find("READY") == std::string::npos && read(out[0], &c, 1) == 1)
      text += c;
    close(out[0]);
    m_ok = text.find("READY") != std::string::npos;
    if (!m_ok) return;
    m_stateFd = ConnectUnix(m_socket + ".state");
    Send("{\"cmd\":\"subscribe\"}");
    m_reader = std::thread([this] { ReadState(); });
    m_busFd = ConnectUnix(m_socket);
    m_ok = m_stateFd >= 0 && m_busFd >= 0;
  }

  ~Simulator() {
    if (m_stateFd >= 0) {
      Send("{\"cmd\":\"quit\"}");
      shutdown(m_stateFd, SHUT_RDWR);
    }
    if (m_reader.joinable()) m_reader.join();
    if (m_stateFd >= 0) close(m_stateFd);
    if (m_busFd >= 0) close(m_busFd);
    if (m_pid > 0) {
      for (int i = 0; i < 50 && waitpid(m_pid, nullptr, WNOHANG) == 0; i++)
        usleep(20000);
      kill(m_pid, SIGKILL);
      waitpid(m_pid, nullptr, 0);
    }
  }

  bool ok() const { return m_ok; }
  pid_t pid() const { return m_pid; }
  std::string StatePath() const { return m_socket + ".state"; }

  void Send(const std::string& line) {
    const std::string out = line + "\n";
    (void)!write(m_stateFd, out.data(), out.size());
  }

  void Switch(int number, bool closed) {
    Send("{\"cmd\":\"switch\",\"number\":" + std::to_string(number) +
         ",\"closed\":" + (closed ? "true" : "false") + "}");
  }

  void PulseSwitch(int number, int ms) {
    Send("{\"cmd\":\"switch\",\"number\":" + std::to_string(number) +
         ",\"pulseMs\":" + std::to_string(ms) + "}");
  }

  size_t Mark() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lines.size();
  }

  std::string WaitFor(const std::function<bool(const std::string&)>& accept,
                      int timeoutMs, size_t from = 0) {
    std::unique_lock<std::mutex> lock(m_mutex);
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    size_t next = from;
    for (;;) {
      for (; next < m_lines.size(); next++)
        if (accept(m_lines[next])) return m_lines[next];
      if (m_cv.wait_until(lock, deadline) == std::cv_status::timeout) {
        for (; next < m_lines.size(); next++)
          if (accept(m_lines[next])) return m_lines[next];
        return "";
      }
    }
  }

  // --- the host side of the bus
  // ------------------------------------------------

  void Write(const uint8_t* frame, size_t size) {
    (void)!write(m_busFd, frame, size);
  }

  // Reads one frame from a board, or returns false after `timeoutMs`.
  bool ReadFrame(std::vector<uint8_t>& frame, int timeoutMs,
                 const v2::RuntimeConfig& cfg) {
    frame.clear();
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    auto readByte = [&](uint8_t& b) {
      for (;;) {
        const int left =
            (int)std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - Clock::now())
                .count();
        if (left <= 0) return false;
        pollfd pfd = {m_busFd, POLLIN, 0};
        if (poll(&pfd, 1, left) <= 0) return false;
        if (read(m_busFd, &b, 1) == 1) return true;
      }
    };
    uint8_t b = 0;
    do {
      if (!readByte(b)) return false;
    } while (b != v2::kSyncByte);
    frame.push_back(b);
    for (size_t i = 1; i < v2::kHeaderBytes; i++) {
      if (!readByte(b)) return false;
      frame.push_back(b);
    }
    size_t payload = 0;
    switch (frame[1] & 0x0F) {
      case v2::kFrameConfigAck:
        payload = v2::kConfigAckPayloadBytes;
        break;
      case v2::kFrameSwitchNoChange:
        payload = v2::kSwitchStatusBytes;
        break;
      case v2::kFrameSwitchState:
        payload = v2::SwitchPayloadBytes(cfg);
        break;
      default:
        payload = 0;
        break;
    }
    for (size_t i = 0; i < payload + v2::kCrcBytes; i++) {
      if (!readByte(b)) return false;
      frame.push_back(b);
    }
    return true;
  }

  void Drain() {
    uint8_t scratch[512];
    for (;;) {
      pollfd pfd = {m_busFd, POLLIN, 0};
      if (poll(&pfd, 1, 20) <= 0) return;
      if (read(m_busFd, scratch, sizeof(scratch)) <= 0) return;
    }
  }

 private:
  void ReadState() {
    std::string pending;
    char buffer[8192];
    for (;;) {
      const ssize_t n = read(m_stateFd, buffer, sizeof(buffer));
      if (n <= 0) return;
      pending.append(buffer, (size_t)n);
      size_t eol;
      std::lock_guard<std::mutex> lock(m_mutex);
      while ((eol = pending.find('\n')) != std::string::npos) {
        m_lines.push_back(pending.substr(0, eol));
        pending.erase(0, eol + 1);
      }
      m_cv.notify_all();
    }
  }

  std::string m_socket;
  pid_t m_pid = -1;
  int m_stateFd = -1;
  int m_busFd = -1;
  bool m_ok = false;
  std::thread m_reader;
  std::mutex m_mutex;
  std::condition_variable m_cv;
  std::vector<std::string> m_lines;
};

struct Config {
  uint8_t board, topic, index, key;
  uint32_t value;
};

// What libppuc would do at startup, reduced to one board: restart, the
// configuration (each acknowledged), setup and mapping.
class Host {
 public:
  Host(Simulator& sim, uint8_t board) : m_sim(sim), m_board(board) {}

  v2::RuntimeConfig cfg;
  std::vector<uint16_t> coils, lamps, switches;  // index -> number
  uint8_t epoch = 1;
  uint8_t sequence = 0;
  int acked = 0;
  int rejected = 0;

  void Restart() {
    uint8_t frame[32];
    const size_t n =
        v2::BuildBareFrame(frame, v2::kFrameRestart, v2::kFlagKeyframe,
                           v2::kNoBoard, sequence++, epoch);
    m_sim.Write(frame, n);
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    m_sim.Drain();
  }

  bool Configure(const std::vector<Config>& configs) {
    std::vector<uint8_t> reply;
    for (const auto& c : configs) {
      uint8_t frame[64];
      const size_t n =
          v2::BuildConfigFrame(frame, v2::kNoBoard, sequence++, epoch, c.board,
                               c.topic, c.index, c.key, c.value);
      m_sim.Write(frame, n);
      if (!m_sim.ReadFrame(reply, 200, cfg) ||
          (reply[1] & 0x0F) != v2::kFrameConfigAck) {
        fprintf(stderr, "  no ack: topic %u index %u key %u\n", c.topic,
                c.index, c.key);
        return false;
      }
      if (reply[v2::kHeaderBytes + 4] == v2::kConfigAckAccepted)
        acked++;
      else
        rejected++;
    }
    return true;
  }

  void Start() {
    cfg.coilBits = (uint16_t)std::max<size_t>(1, coils.size());
    cfg.lampBits = (uint16_t)std::max<size_t>(1, lamps.size());
    cfg.switchBits = (uint16_t)std::max<size_t>(1, switches.size());
    uint8_t frame[64];
    size_t n = v2::BuildSetupFrame(frame, v2::kNoBoard, sequence++, epoch, cfg);
    m_sim.Write(frame, n);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto map = [&](uint8_t domain, const std::vector<uint16_t>& numbers) {
      for (size_t i = 0; i < numbers.size(); i++) {
        n = v2::BuildMappingFrame(frame, v2::kNoBoard, sequence++, epoch,
                                  domain, (uint16_t)i, numbers[i]);
        m_sim.Write(frame, n);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    };
    map(v2::kDomainCoil, coils);
    map(v2::kDomainLamp, lamps);
    map(v2::kDomainSwitch, switches);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    m_sim.Drain();
    memset(m_coilBits, 0, sizeof(m_coilBits));
    memset(m_lampBits, 0, sizeof(m_lampBits));
  }

  void SetCoil(uint16_t number, bool on) {
    for (size_t i = 0; i < coils.size(); i++)
      if (coils[i] == number) v2::SetBitmapBit(m_coilBits, (uint16_t)i, on);
  }

  void SetLamp(uint16_t number, bool on) {
    for (size_t i = 0; i < lamps.size(); i++)
      if (lamps[i] == number) v2::SetBitmapBit(m_lampBits, (uint16_t)i, on);
  }

  void SendLampColor(uint16_t lamp, uint32_t rgb) {
    v2::LampColor color;
    color.lamp = lamp;
    color.configured = false;
    color.rgb = rgb;
    uint8_t frame[v2::kLampColorFrameBytes];
    m_sim.Write(frame, v2::BuildLampColorFrame(frame, v2::kNoBoard, sequence++,
                                               epoch, color));
  }

  // One output frame with the poll token for the board, and its reply.
  // Returns the reply's switch bitmap when it sent one.
  bool Cycle(std::vector<uint8_t>* switchBitmap = nullptr) {
    uint8_t frame[512];
    const uint8_t gi[v2::kGiStrings] = {8, 8, 8, 8, 8};
    const size_t n = v2::BuildOutputStateFrame(
        frame, m_board, sequence++, epoch, cfg, m_coilBits, m_lampBits, gi);
    m_sim.Write(frame, n);
    std::vector<uint8_t> reply;
    if (!m_sim.ReadFrame(reply, 30, cfg)) return false;
    const uint8_t type = reply[1] & 0x0F;
    m_lastStatus = reply[v2::kHeaderBytes + 2];
    if (type == v2::kFrameSwitchState && switchBitmap) {
      switchBitmap->assign(
          reply.begin() + v2::kHeaderBytes + v2::kSwitchStatusBytes,
          reply.end() - v2::kCrcBytes);
    }
    return type == v2::kFrameSwitchState || type == v2::kFrameSwitchNoChange;
  }

  // Runs output frames every 4 ms for `ms`, like libppuc's run loop.
  // `onSwitches` sees every switch bitmap a board sends.
  int Run(int ms,
          const std::function<void(const std::vector<uint8_t>&)>& onSwitches =
              nullptr) {
    int replies = 0;
    const auto end = Clock::now() + std::chrono::milliseconds(ms);
    auto next = Clock::now();
    while (Clock::now() < end) {
      std::vector<uint8_t> bitmap;
      if (Cycle(&bitmap)) replies++;
      if (!bitmap.empty() && onSwitches) onSwitches(bitmap);
      next += std::chrono::milliseconds(4);
      std::this_thread::sleep_until(next);
    }
    return replies;
  }

  // Run() for more than one board: reads every reply of the chain.
  void RunChain(int ms) {
    const auto end = Clock::now() + std::chrono::milliseconds(ms);
    auto next = Clock::now();
    while (Clock::now() < end) {
      uint8_t frame[512];
      const uint8_t gi[v2::kGiStrings] = {8, 8, 8, 8, 8};
      m_sim.Write(frame, v2::BuildOutputStateFrame(frame, m_board, sequence++,
                                                   epoch, cfg, m_coilBits,
                                                   m_lampBits, gi));
      std::vector<uint8_t> reply;
      while (m_sim.ReadFrame(reply, 30, cfg) && reply[2] != v2::kNoBoard) {
      }
      next += std::chrono::milliseconds(4);
      std::this_thread::sleep_until(next);
    }
  }

  uint8_t lastStatus() const { return m_lastStatus; }

 private:
  Simulator& m_sim;
  uint8_t m_board;
  uint8_t m_coilBits[v2::kMaxCoilBits / 8] = {0};
  uint8_t m_lampBits[v2::kMaxLampBits / 8] = {0};
  uint8_t m_lastStatus = 0;
};

bool IsPin(const std::string& line, int board, int pin) {
  return Value(line, "ev") == "pin" &&
         Value(line, "board") == std::to_string(board) &&
         Value(line, "pin") == std::to_string(pin);
}

std::string WaitPinOff(Simulator& sim, int board, int pin, size_t from,
                       int timeoutMs) {
  return sim.WaitFor(
      [&](const std::string& l) {
        return IsPin(l, board, pin) && Value(l, "value") == "0" &&
               !Value(l, "onMs").empty();
      },
      timeoutMs, from);
}

// Board 0, an IO_16_8_1: switch 11 on GPIO 3 (standard, 5 ms), switch 12 on
// GPIO 4 (fastFlip debounce), coil 7 on GPIO 19 (20..120 ms), a sling coil 8
// on GPIO 20 fired by switch 12, and a lamp 40 on GPIO 21 that nothing bounds.
std::vector<Config> Board0Config() {
  const uint8_t b = 0;
  std::vector<Config> c = {
      {b, CONFIG_TOPIC_COIN_DOOR_CLOSED_SWITCH, 0, CONFIG_TOPIC_NUMBER, 0},
      {b, CONFIG_TOPIC_GAME_ON_SOLENOID, 0, CONFIG_TOPIC_NUMBER, 0},
      {b, CONFIG_TOPIC_SWITCHES, 0, CONFIG_TOPIC_PORT, 3},
      {b, CONFIG_TOPIC_SWITCHES, 1, CONFIG_TOPIC_NUMBER, 11},
      {b, CONFIG_TOPIC_SWITCHES, 2, CONFIG_TOPIC_DEBOUNCE_TIME, 5},
      {b, CONFIG_TOPIC_SWITCHES, 3, CONFIG_TOPIC_MODE, 0},
      {b, CONFIG_TOPIC_SWITCHES, 0, CONFIG_TOPIC_PORT, 4},
      {b, CONFIG_TOPIC_SWITCHES, 1, CONFIG_TOPIC_NUMBER, 12},
      {b, CONFIG_TOPIC_SWITCHES, 2, CONFIG_TOPIC_DEBOUNCE_TIME, 2},
      {b, CONFIG_TOPIC_SWITCHES, 3, CONFIG_TOPIC_MODE, 0},
  };
  auto pwm = [&](uint8_t port, uint16_t number, uint32_t minPulse,
                 uint32_t maxPulse, uint32_t fastSwitch, uint32_t coolDown,
                 uint8_t type) {
    const std::vector<std::pair<uint8_t, uint32_t>> keys = {
        {CONFIG_TOPIC_PORT, port},
        {CONFIG_TOPIC_NUMBER, number},
        {CONFIG_TOPIC_POWER, 255},
        {CONFIG_TOPIC_MIN_PULSE_TIME, minPulse},
        {CONFIG_TOPIC_MAX_PULSE_TIME, maxPulse},
        {CONFIG_TOPIC_HOLD_POWER, 0},
        {CONFIG_TOPIC_HOLD_POWER_ACTIVATION_TIME, 0},
        {CONFIG_TOPIC_FAST_SWITCH, fastSwitch},
        {CONFIG_TOPIC_COOL_DOWN_TIME, coolDown},
        {CONFIG_TOPIC_TYPE, type},
    };
    uint8_t i = 0;
    for (const auto& k : keys)
      c.push_back({b, CONFIG_TOPIC_PWM, i++, k.first, k.second});
  };
  pwm(19, 7, 20, 120, 0, 0, PWM_TYPE_SOLENOID);
  pwm(20, 8, 0, 40, 12, 100, PWM_TYPE_SOLENOID);
  pwm(21, 40, 0, 0, 0, 0, PWM_TYPE_LAMP);
  c.push_back(
      {b, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, v2::kNoBoard});
  return c;
}

void StartBoard0(Simulator& sim, Host& host) {
  host.coils = {7, 8};
  host.lamps = {40};
  host.switches = {11, 12};
  host.Restart();
  host.Configure(Board0Config());
  host.Start();
  host.Run(200);
}

// --- tests
// -------------------------------------------------------------------------

void TestConfigIsAcknowledged() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  host.Restart();
  REQUIRE(host.Configure(Board0Config()));
  CHECK(host.rejected == 0);
  CHECK(host.acked == (int)Board0Config().size());
  // A coil on a GPIO the board does not have is refused.
  REQUIRE(host.Configure(
      {{0, CONFIG_TOPIC_PWM, 0, CONFIG_TOPIC_PORT, 2},
       {0, CONFIG_TOPIC_PWM, 1, CONFIG_TOPIC_NUMBER, 9},
       {0, CONFIG_TOPIC_PWM, 2, CONFIG_TOPIC_TYPE, PWM_TYPE_SOLENOID}}));
  CHECK(!sim.WaitFor(
                [](const std::string& l) {
                  return Value(l, "kind") == "configRefused";
                },
                1000)
             .empty());
  // What the board took is what it reports.
  CHECK(!sim.WaitFor(
                [](const std::string& l) {
                  return Value(l, "ev") == "wiring" &&
                         l.find("\"number\":8,\"role\":\"solenoid\"") !=
                             std::string::npos &&
                         l.find("\"fastSwitch\":12") != std::string::npos;
                },
                2000)
             .empty());
}

// A frame damaged on the wire (two senders at once, noise) raises EVENT_ERROR
// on every board that hears it. That is the bus, not a refused configuration.
void TestDamagedFrameIsNotARefusal() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  host.Restart();
  REQUIRE(host.Configure(Board0Config()));
  uint8_t frame[64];
  const size_t n = v2::BuildConfigFrame(frame, v2::kNoBoard, host.sequence++,
                                        host.epoch, 0, CONFIG_TOPIC_PWM, 0,
                                        CONFIG_TOPIC_PORT, 3);
  frame[v2::kHeaderBytes] ^= 0x5a;
  const size_t mark = sim.Mark();
  sim.Write(frame, n);
  const std::string damaged = sim.WaitFor(
      [](const std::string& l) { return Value(l, "kind") == "frameDamaged"; },
      1000, mark);
  CHECK(!damaged.empty());
  CHECK(Value(damaged, "crcFailures") == "1");
  CHECK(sim.WaitFor(
                [](const std::string& l) {
                  return Value(l, "kind") == "configRefused";
                },
                300, mark)
            .empty());
}

// Every frame on the wire, decoded, for a client that asked: the host's
// config frame and the board's acknowledgement, a damaged frame with its CRC
// failed, and the output frames with what they switch.
void TestFramesOnTheWire() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  CHECK(sim.WaitFor(
                [](const std::string& l) { return Value(l, "ev") == "frame"; },
                200)
            .empty());
  sim.Send("{\"cmd\":\"frames\",\"on\":true}");
  usleep(50000);
  const size_t mark = sim.Mark();
  Host host(sim, 0);
  host.Restart();
  REQUIRE(host.Configure(Board0Config()));
  const std::string config = sim.WaitFor(
      [](const std::string& l) {
        return Value(l, "ev") == "frame" && Value(l, "type") == "config";
      },
      1000, mark);
  CHECK(!config.empty());
  CHECK(config.find("\"board\":") == std::string::npos);  // the host's
  CHECK(Value(config, "crc") == "true");
  CHECK(Value(config, "len") == "15");
  CHECK(Value(config, "us") == "600");
  CHECK(Value(config, "info").find("board 0, topic") == 0);
  CHECK(Value(config, "hex").size() == 30);
  CHECK(Value(config, "hex").rfind("a5", 0) == 0);
  const std::string ack = sim.WaitFor(
      [](const std::string& l) {
        return Value(l, "ev") == "frame" && Value(l, "type") == "configAck";
      },
      1000, mark);
  CHECK(Value(ack, "board") == "0");
  CHECK(Value(ack, "info").find("accepted") != std::string::npos);

  uint8_t frame[64];
  const size_t n = v2::BuildConfigFrame(frame, v2::kNoBoard, host.sequence++,
                                        host.epoch, 0, CONFIG_TOPIC_PWM, 0,
                                        CONFIG_TOPIC_PORT, 3);
  frame[v2::kHeaderBytes] ^= 0x5a;
  const size_t damagedMark = sim.Mark();
  sim.Write(frame, n);
  const std::string damaged = sim.WaitFor(
      [](const std::string& l) {
        return Value(l, "ev") == "frame" && Value(l, "type") == "config";
      },
      1000, damagedMark);
  CHECK(Value(damaged, "crc") == "false");
  CHECK(Value(damaged, "collision") == "false");

  // Admin frames are as long as their command: a 9-byte stats query, a
  // 41-byte report.
  const size_t statsMark = sim.Mark();
  const size_t q =
      v2::BuildStatsQueryFrame(frame, 0, host.sequence++, host.epoch);
  sim.Write(frame, q);
  const std::string report = sim.WaitFor(
      [](const std::string& l) {
        return Value(l, "ev") == "frame" && Value(l, "type") == "admin" &&
               Value(l, "board") == "0";
      },
      1000, statsMark);
  CHECK(Value(report, "crc") == "true");
  CHECK(Value(report, "len") == "41");
  CHECK(Value(report, "info").find("stats report") == 0);
  CHECK(sim.WaitFor(
                [](const std::string& l) {
                  return Value(l, "ev") == "frame" &&
                         Value(l, "type") == "noise";
                },
                100, statsMark)
            .empty());

  host.coils = {7};
  host.Start();
  uint8_t coils[8] = {0x01}, lamps[32] = {0};
  const uint8_t gi[v2::kGiStrings] = {0};
  const size_t outMark = sim.Mark();
  const size_t size = v2::BuildOutputStateFrame(
      frame, 0, host.sequence++, host.epoch, host.cfg, coils, lamps, gi);
  sim.Write(frame, size);
  const std::string output = sim.WaitFor(
      [](const std::string& l) {
        return Value(l, "ev") == "frame" && Value(l, "type") == "output";
      },
      1000, outMark);
  CHECK(Value(output, "crc") == "true");
  CHECK(Value(output, "info").find("coils 0;") == 0);
  CHECK(Value(output, "next") == "0");
}

void TestSwitchReachesHost() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  bool closed = false;
  sim.Switch(11, true);
  host.Run(300, [&](const std::vector<uint8_t>& bitmap) {
    if (v2::GetBitmapBit(bitmap.data(), 0)) closed = true;
  });
  CHECK(closed);
  CHECK((host.lastStatus() & v2::kStatusMappingIncomplete) == 0);
}

void TestDebounceSwallowsAGlitch() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  // Switch 11 debounces 5 ms (standard): a 1 ms glitch is not an edge.
  bool closed = false;
  sim.PulseSwitch(11, 1);
  host.Run(200, [&](const std::vector<uint8_t>& bitmap) {
    if (v2::GetBitmapBit(bitmap.data(), 0)) closed = true;
  });
  CHECK(!closed);
}

void TestMaxPulseTimeEndsAHeldCoil() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  const size_t mark = sim.Mark();
  host.SetCoil(7, true);
  host.Run(400);
  const std::string off = WaitPinOff(sim, 0, 19, mark, 500);
  REQUIRE(!off.empty());
  const int onMs = atoi(Value(off, "onMs").c_str());
  CHECK(onMs >= 115);
  CHECK(onMs <= 150);
  CHECK(Value(off, "number") == "7");
}

void TestMinPulseTimeOutlastsAShortRequest() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  const size_t mark = sim.Mark();
  host.SetCoil(7, true);
  host.Cycle();
  host.SetCoil(7, false);
  host.Run(200);
  const std::string off = WaitPinOff(sim, 0, 19, mark, 500);
  REQUIRE(!off.empty());
  const int onMs = atoi(Value(off, "onMs").c_str());
  CHECK(onMs >= 18);
  CHECK(onMs <= 40);
}

// A lamp on a single output follows the host: on, and off again. No pulse
// limit may touch it in between. The boards with PWM outputs report the pin,
// Out_8x10, whose outputs a PIO program drives, the lamp.
void CheckLampOnASingleOutput(const std::string& boardType, uint8_t port,
                              bool reportsPin) {
  constexpr uint16_t kLamp = 40;
  Simulator sim("0:" + boardType);
  REQUIRE(sim.ok());
  Host host(sim, 0);
  host.coils = {1};
  host.lamps = {kLamp};
  host.switches = {1};  // every domain needs a mapping
  std::vector<Config> config = {
      {0, CONFIG_TOPIC_COIN_DOOR_CLOSED_SWITCH, 0, CONFIG_TOPIC_NUMBER, 0},
      // Never switched on: the start button is lit while no game runs.
      {0, CONFIG_TOPIC_GAME_ON_SOLENOID, 0, CONFIG_TOPIC_NUMBER, 31},
  };
  const std::vector<std::pair<uint8_t, uint32_t>> keys = {
      {CONFIG_TOPIC_PORT, port},
      {CONFIG_TOPIC_NUMBER, kLamp},
      {CONFIG_TOPIC_POWER, 255},
      {CONFIG_TOPIC_TYPE, PWM_TYPE_LAMP},
  };
  uint8_t index = 0;
  for (const auto& k : keys)
    config.push_back({0, CONFIG_TOPIC_PWM, index++, k.first, k.second});
  config.push_back(
      {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, v2::kNoBoard});
  host.Restart();
  REQUIRE(host.Configure(config));
  CHECK(host.rejected == 0);
  host.Start();
  host.Run(200);

  auto lampIs = [&](bool on) {
    return [&, on](const std::string& l) {
      if (reportsPin)
        return IsPin(l, 0, port) && Value(l, "value") == (on ? "255" : "0");
      return Value(l, "ev") == "lamp" &&
             Value(l, "number") == std::to_string(kLamp) &&
             Value(l, "on") == (on ? "true" : "false");
    };
  };
  // Twice: a lamp that went off has to come on again.
  for (int round = 0; round < 2; round++) {
    size_t mark = sim.Mark();
    host.SetLamp(kLamp, true);
    host.Run(600);
    CHECK(!sim.WaitFor(lampIs(true), 200, mark).empty());
    CHECK(sim.WaitFor(lampIs(false), 50, mark).empty());
    mark = sim.Mark();
    host.SetLamp(kLamp, false);
    host.Run(200);
    CHECK(!sim.WaitFor(lampIs(false), 200, mark).empty());
  }
}

void TestLampOnASingleOutput() {
  CheckLampOnASingleOutput("IO_16_8_1", 20, true);
  CheckLampOnASingleOutput("IO_16x8_matrix", 20, true);
  CheckLampOnASingleOutput("Out_8x10", 3, false);
}

void TestSlingKicksAndCoolsDown() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  size_t mark = sim.Mark();
  sim.PulseSwitch(12, 10);
  host.Run(150);
  const std::string off = WaitPinOff(sim, 0, 20, mark, 500);
  REQUIRE(!off.empty());
  const int onMs = atoi(Value(off, "onMs").c_str());
  // FAST_SWITCH_KICK_DEFAULT_MS without a minPulseTime, capped by 40.
  CHECK(onMs >= 25);
  CHECK(onMs <= 45);
  // The switch is reported first, the kick it causes after it (by seq): what
  // config-tool-qt's timeline links as cause and effect.
  long switchSeq = -1, kickSeq = -1;
  sim.WaitFor(
      [&](const std::string& l) {
        if (Value(l, "ev") == "switch" && Value(l, "number") == "12" &&
            Value(l, "closed") == "true" && switchSeq < 0)
          switchSeq = atol(Value(l, "seq").c_str());
        if (IsPin(l, 0, 20) && Value(l, "value") != "0" && kickSeq < 0)
          kickSeq = atol(Value(l, "seq").c_str());
        return false;
      },
      50, mark);
  CHECK(switchSeq > 0);
  CHECK(kickSeq > switchSeq);

  // A second hit inside the 100 ms cool-down does not fire.
  mark = sim.Mark();
  sim.PulseSwitch(12, 10);
  host.Run(40);
  sim.PulseSwitch(12, 10);
  host.Run(200);
  int kicks = 0;
  sim.WaitFor(
      [&](const std::string& l) {
        if (IsPin(l, 0, 20) && Value(l, "value") != "0") kicks++;
        return false;
      },
      100, mark);
  CHECK(kicks == 1);
}

void TestWatchdogCutsOutputsWhenTheHostGoesQuiet() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  host.lamps = {40};
  // Lamp 40 on GPIO 21 has no bound: only the watchdog ends it.
  uint8_t frame[512];
  uint8_t coils[8] = {0}, lamps[32] = {0};
  v2::SetBitmapBit(lamps, 0, true);
  const uint8_t gi[v2::kGiStrings] = {0};
  const size_t mark = sim.Mark();
  for (int i = 0; i < 20; i++) {
    const size_t n =
        v2::BuildOutputStateFrame(frame, v2::kNoBoard, host.sequence++,
                                  host.epoch, host.cfg, coils, lamps, gi);
    sim.Write(frame, n);
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
  }
  REQUIRE(!sim.WaitFor(
                  [](const std::string& l) {
                    return IsPin(l, 0, 21) && Value(l, "value") != "0";
                  },
                  500, mark)
               .empty());
  // No more frames: the board's watchdog forces it low after 3 s without a
  // poll (main.cpp, watchdog(); HostPollWatch). These frames never hand board 0
  // the token, so this also holds a board without switches to the same rule.
  // Until 2026-12-19 it never fired: the flag that starts the measurement was
  // never set, and only a stalled main loop cut the outputs.
  const std::string off = sim.WaitFor(
      [](const std::string& l) {
        return IsPin(l, 0, 21) && Value(l, "value") == "0";
      },
      6000, mark);
  REQUIRE(!off.empty());
  const int onMs = atoi(Value(off, "onMs").c_str());
  CHECK(onMs >= 2900);
  CHECK(onMs <= 4600);
}

void TestResetFrameRebootsTheBoard() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  const size_t mark = sim.Mark();
  uint8_t frame[32];
  const size_t n =
      v2::BuildBareFrame(frame, v2::kFrameReset, v2::kFlagKeyframe,
                         v2::kNoBoard, host.sequence++, host.epoch);
  sim.Write(frame, n);
  const std::string back = sim.WaitFor(
      [](const std::string& l) {
        return Value(l, "ev") == "boardState" &&
               Value(l, "lastStart") == "watchdog" &&
               Value(l, "state") == "running";
      },
      5000, mark);
  CHECK(!back.empty());
  // It comes back unconfigured and says so.
  host.Restart();
  CHECK(host.Configure(Board0Config()));
}

// A reader of the state API that asks for every frame and reads them slower
// than they come (a busy GUI; here not at all for a while) must not
// slow the bus: it misses frame events, and is told how many, while the host
// keeps its 4 ms cadence. Before, the simulator waited for it while it wrote a
// frame event, and the replies came late.
void TestASlowReaderDoesNotSlowTheBus() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  StartBoard0(sim, host);
  const int slow = ConnectUnix(sim.StatePath());
  REQUIRE(slow >= 0);
  const std::string ask = "{\"cmd\":\"subscribe\"}\n{\"cmd\":\"frames\",\"on\":true}\n";
  REQUIRE(write(slow, ask.data(), ask.size()) == (ssize_t)ask.size());
  const size_t mark = sim.Mark();
  // It reads nothing while the bus runs: the frame events pile up in the
  // socket and then in the simulator. How much the socket takes is the
  // kernel's (on Linux more than on macOS, and reading a little only adds to
  // it); 8 s of frame events, at least 75 KB/s, are more than it and the
  // simulator's 256 KiB allowance together on either.
  const int replies = host.Run(8000);
  CHECK(replies > 1800);
  std::string last;
  sim.WaitFor(
      [&](const std::string& l) {
        if (Value(l, "ev") == "bus") last = l;
        return false;
      },
      50, mark);
  printf("  %s\n", last.c_str());
  REQUIRE(!last.empty());
  CHECK(atof(Value(last, "outputFramesPerSec").c_str()) > 200);
  CHECK(atof(Value(last, "chainUsMax").c_str()) < 3000);

  // Now it reads: what it missed is counted before the next frame it gets.
  std::string text;
  const auto end = Clock::now() + std::chrono::milliseconds(3000);
  fcntl(slow, F_SETFL, fcntl(slow, F_GETFL) | O_NONBLOCK);
  while (Clock::now() < end && text.find("framesDropped") == std::string::npos) {
    char buffer[65536];
    while (true) {
      const ssize_t n = read(slow, buffer, sizeof(buffer));
      if (n <= 0) break;
      text.append(buffer, (size_t)n);
      if (text.size() > 8 * 1024 * 1024) text.erase(0, text.size() / 2);
    }
    host.Cycle();
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
  }
  const size_t at = text.find("\"ev\":\"framesDropped\"");
  REQUIRE(at != std::string::npos);
  const size_t lineStart = text.rfind('\n', at) + 1;
  const std::string line = text.substr(lineStart, text.find('\n', at) - lineStart);
  printf("  %s\n", line.c_str());
  CHECK(atoi(Value(line, "count").c_str()) > 0);
  close(slow);
}

void TestTwoBoardsShareTheChainAndThroughput() {
  Simulator sim("0:IO_16_8_1,1:Opto_16");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  host.coils = {7, 8};
  host.lamps = {40};
  host.switches = {11, 12, 21};
  host.Restart();
  auto config = Board0Config();
  config.back() = {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, 1};
  REQUIRE(host.Configure(config));
  REQUIRE(host.Configure(
      {{1, CONFIG_TOPIC_SWITCHES, 0, CONFIG_TOPIC_PORT, 5},
       {1, CONFIG_TOPIC_SWITCHES, 1, CONFIG_TOPIC_NUMBER, 21},
       {1, CONFIG_TOPIC_SWITCHES, 2, CONFIG_TOPIC_DEBOUNCE_TIME, 2},
       {1, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD,
        v2::kNoBoard}}));
  CHECK(host.rejected == 0);
  host.Start();

  // Board 0 hands the token to board 1; the host reads both replies. The
  // sling on board 0 fires from board 1's switch 21 when told so: here it is
  // switch 12, so 21 only has to arrive.
  const size_t mark = sim.Mark();
  // Pressed once board 1 has said it has switch 21.
  REQUIRE(!sim.WaitFor(
                  [](const std::string& l) {
                    return Value(l, "ev") == "wiring" &&
                           Value(l, "board") == "1" &&
                           l.find("\"switches\":[21]") != std::string::npos;
                  },
                  2000)
               .empty());
  sim.Switch(21, true);
  bool seen = false;
  std::string trace;  // replies: S(tate)/n(o change) > next board / status
  const auto end = Clock::now() + std::chrono::milliseconds(1500);
  auto next = Clock::now();
  uint8_t frame[512];
  const uint8_t gi[v2::kGiStrings] = {0};
  uint8_t coils[8] = {0}, lamps[32] = {0};
  while (Clock::now() < end) {
    const size_t n = v2::BuildOutputStateFrame(
        frame, 0, host.sequence++, host.epoch, host.cfg, coils, lamps, gi);
    sim.Write(frame, n);
    for (int replies = 0; replies < 2; replies++) {
      std::vector<uint8_t> reply;
      if (!sim.ReadFrame(reply, 30, host.cfg)) {
        trace += "timeout ";
        break;
      }
      char t[48];
      snprintf(t, sizeof(t), "%s>%02x/%02x ",
               (reply[1] & 0x0F) == v2::kFrameSwitchState ? "S" : "n", reply[2],
               reply[v2::kHeaderBytes + 2]);
      if (trace.size() < 1500) trace += t;
      if ((reply[1] & 0x0F) == v2::kFrameSwitchState &&
          v2::GetBitmapBit(&reply[v2::kHeaderBytes + v2::kSwitchStatusBytes],
                           2))
        seen = true;
      if (reply[2] == v2::kNoBoard) break;
    }
    next += std::chrono::milliseconds(4);
    std::this_thread::sleep_until(next);
  }
  if (!seen) {
    fprintf(stderr, "  replies: %s\n", trace.c_str());
    sim.WaitFor(
        [](const std::string& l) {
          if (Value(l, "ev") == "finding" || Value(l, "board") == "1")
            if (Value(l, "ev") != "leds") fprintf(stderr, "  %s\n", l.c_str());
          return false;
        },
        50, 0);
  }
  CHECK(seen);
  const std::string bus = sim.WaitFor(
      [](const std::string& l) {
        return Value(l, "ev") == "bus" &&
               atof(Value(l, "outputFramesPerSec").c_str()) > 100;
      },
      2000, mark);
  {
    // In the log: what the simulated bus carried.
    std::string last;
    sim.WaitFor(
        [&](const std::string& l) {
          if (Value(l, "ev") == "bus") last = l;
          return false;
        },
        50, mark);
    printf("  %s\n", last.c_str());
  }
  REQUIRE(!bus.empty());
  // 250 frames a second at 4 ms, and the wire is far from full with two
  // boards.
  CHECK(atof(Value(bus, "outputFramesPerSec").c_str()) > 180);
  CHECK(atof(Value(bus, "wireLoad").c_str()) < 0.9);
  CHECK(Value(bus, "collisions") == "0");
}

// The effects run on core 1, the bus and the switches on core 0. A switch of
// another board and one that fires a coil by fast flip are handled at once on
// core 0; the effects still have to hear of them.
void TestFastAndRemoteSwitchesStartEffects() {
  Simulator sim("0:IO_16_8_1,1:Opto_16");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  host.coils = {7, 8};
  host.lamps = {40};
  host.switches = {11, 12, 21};
  host.Restart();
  auto config = Board0Config();
  config.back() = {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, 1};
  auto add = [&](uint8_t topic,
                 const std::vector<std::pair<uint8_t, uint32_t>>& keys) {
    uint8_t i = 0;
    for (const auto& k : keys)
      config.push_back({0, topic, i++, k.first, k.second});
  };
  // Three segments of two LEDs, each with an effect of its own switch: 11 is
  // an ordinary one, 12 fires the sling, 21 is on board 1.
  const uint32_t kStrip = 29;
  add(CONFIG_TOPIC_LED_STRING, {{CONFIG_TOPIC_PORT, kStrip},
                                {CONFIG_TOPIC_TYPE, 0x52},  // NEO_GRB
                                {CONFIG_TOPIC_BRIGHTNESS, 255},
                                {CONFIG_TOPIC_AMOUNT_LEDS, 6},
                                {CONFIG_TOPIC_AFTER_GLOW, 0},
                                {CONFIG_TOPIC_LIGHT_UP, 0}});
  const uint32_t numbers[] = {11, 12, 21};
  for (uint32_t segment = 0; segment < 3; segment++) {
    add(CONFIG_TOPIC_LED_SEGMENT, {{CONFIG_TOPIC_PORT, kStrip},
                                   {CONFIG_TOPIC_NUMBER, segment},
                                   {CONFIG_TOPIC_FROM, segment * 2},
                                   {CONFIG_TOPIC_TO, segment * 2 + 1}});
  }
  for (uint32_t segment = 0; segment < 3; segment++) {
    add(CONFIG_TOPIC_LED_EFFECT, {{CONFIG_TOPIC_PORT, kStrip},
                                  {CONFIG_TOPIC_LED_SEGMENT, segment},
                                  {CONFIG_TOPIC_COLOR, 0xFF0000},
                                  {CONFIG_TOPIC_DURATION, 0},
                                  {CONFIG_TOPIC_EFFECT, 0},  // static
                                  {CONFIG_TOPIC_SPEED, 1000},
                                  {CONFIG_TOPIC_MODE, 0},
                                  {CONFIG_TOPIC_PRIORITY, 1},
                                  {CONFIG_TOPIC_REPEAT, 0}});
    add(CONFIG_TOPIC_TRIGGER, {{CONFIG_TOPIC_PORT, kStrip},
                               {CONFIG_TOPIC_TYPE, CONFIG_TOPIC_LED_EFFECT},
                               {CONFIG_TOPIC_SOURCE, EVENT_SOURCE_SWITCH},
                               {CONFIG_TOPIC_NUMBER, numbers[segment]},
                               {CONFIG_TOPIC_VALUE, 1}});
  }
  REQUIRE(host.Configure(config));
  REQUIRE(host.Configure(
      {{1, CONFIG_TOPIC_SWITCHES, 0, CONFIG_TOPIC_PORT, 5},
       {1, CONFIG_TOPIC_SWITCHES, 1, CONFIG_TOPIC_NUMBER, 21},
       {1, CONFIG_TOPIC_SWITCHES, 2, CONFIG_TOPIC_DEBOUNCE_TIME, 2},
       {1, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD,
        v2::kNoBoard}}));
  CHECK(host.rejected == 0);
  host.Start();
  host.RunChain(200);

  for (uint32_t segment = 0; segment < 3; segment++) {
    const size_t mark = sim.Mark();
    sim.Switch((int)numbers[segment], true);
    host.RunChain(300);
    const std::string led = std::to_string(segment * 2);
    const bool lit =
        !sim.WaitFor(
                [&](const std::string& l) {
                  const std::string color = Value(l, led.c_str());
                  return Value(l, "ev") == "leds" && Value(l, "board") == "0" &&
                         !color.empty() && color != "000000";
                },
                200, mark)
             .empty();
    if (!lit) {
      fprintf(stderr, "  switch %u started no effect\n",
              (unsigned)numbers[segment]);
    }
    CHECK(lit);
  }
}

// --- switch matrices, in both modes
// ---------------------------------------------------

struct SwitchEvent {
  int number;
  bool closed;
  bool operator==(const SwitchEvent& o) const {
    return number == o.number && closed == o.closed;
  }
};

std::string Describe(const std::vector<SwitchEvent>& events) {
  std::string s;
  for (const auto& e : events)
    s += std::to_string(e.number) + (e.closed ? "+ " : "- ");
  return s.empty() ? "(none)" : s;
}

// A matrix on board 0, configured as libppuc would: rows, polarity, a switch
// numbered 100 + position at every position. Then each step closes or opens
// switches by number, and what the host hears is collected in order.
struct MatrixRun {
  std::string boardType;
  uint8_t rows = 4;
  uint8_t columns = 8;
  bool activeLow = false;
  std::string simArgs;
};

std::vector<SwitchEvent> RunMatrix(
    const MatrixRun& run, const std::vector<std::pair<int, bool>>& steps,
    bool* ok) {
  std::vector<SwitchEvent> heard;
  *ok = false;
  Simulator sim("0:" + run.boardType, run.simArgs);
  if (!sim.ok()) return heard;
  Host host(sim, 0);
  std::vector<Config> config;
  if (run.activeLow)
    config.push_back(
        {0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_ACTIVE_LOW, 1});
  config.push_back(
      {0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_NUM_ROWS, run.rows});
  for (uint8_t pos = 0; pos < run.rows * run.columns; pos++) {
    config.push_back(
        {0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_PORT, pos});
    config.push_back({0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_NUMBER,
                      (uint32_t)(100 + pos)});
    host.switches.push_back((uint16_t)(100 + pos));
  }
  config.push_back(
      {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, v2::kNoBoard});
  host.coils = {1};
  host.lamps = {1};
  host.Restart();
  if (!host.Configure(config) || host.rejected != 0) return heard;
  host.Start();
  std::vector<uint8_t> last;
  auto collect = [&](const std::vector<uint8_t>& bitmap) {
    if (last.empty()) last.assign(bitmap.size(), 0);
    for (size_t i = 0; i < host.switches.size(); i++) {
      const bool now = v2::GetBitmapBit(bitmap.data(), (uint16_t)i);
      if (now != v2::GetBitmapBit(last.data(), (uint16_t)i))
        heard.push_back({host.switches[i], now});
    }
    last = bitmap;
  };
  host.Run(300, collect);
  for (const auto& step : steps) {
    sim.Switch(step.first, step.second);
    host.Run(120, collect);
  }
  host.Run(200, collect);
  // What the board itself reported, for a failed check to show.
  if (getenv("PPUC_SIM_VERBOSE")) {
    sim.WaitFor(
        [](const std::string& l) {
          if (Value(l, "ev") == "finding")
            fprintf(stderr, "  finding: %s\n", l.c_str());
          return false;
        },
        50);
  }
  *ok = true;
  return heard;
}

// A host that goes quiet has the watchdog drive the strobes low. When it polls
// again the scan has to have them back - without the refresh, which restarts
// the reader and hid this - and a switch held all along never reads open.
void TestStrobedMatrixComesBackAfterTheWatchdog() {
  Simulator sim("0:IO_16x8_matrix", "--pio all");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  std::vector<Config> config = {
      {0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_NUM_ROWS, 8},
      {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_SWITCH_IDLE_REFRESH, 0},
      {0, CONFIG_TOPIC_SWITCH_CHAIN, 1, CONFIG_TOPIC_NEXT_BOARD, v2::kNoBoard}};
  for (uint32_t pos : {5u, 20u, 63u}) {
    config.push_back(
        {0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_PORT, pos});
    config.push_back(
        {0, CONFIG_TOPIC_SWITCH_MATRIX, 1, CONFIG_TOPIC_NUMBER, 100 + pos});
    host.switches.push_back((uint16_t)(100 + pos));
  }
  host.coils = {1};
  host.lamps = {1};
  host.Restart();
  REQUIRE(host.Configure(config));
  CHECK(host.rejected == 0);
  host.Start();
  std::vector<uint8_t> last(1, 0);
  int heldReadOpen = 0;
  bool held = false;
  auto see = [&](const std::vector<uint8_t>& bitmap) {
    last = bitmap;
    if (held && !v2::GetBitmapBit(bitmap.data(), 0)) heldReadOpen++;
  };
  host.Run(200, see);
  sim.Switch(105, true);
  sim.Switch(163, true);
  host.Run(200, see);
  CHECK(v2::GetBitmapBit(last.data(), 0));
  CHECK(v2::GetBitmapBit(last.data(), 2));
  held = true;

  // It cuts after 3 s without a poll and looks once a second: by 4.5 s it has.
  std::this_thread::sleep_for(std::chrono::milliseconds(3200));
  // 163 opens while nobody listens.
  sim.Switch(163, false);
  std::this_thread::sleep_for(std::chrono::milliseconds(1300));
  sim.Drain();
  host.Run(1500, see);
  CHECK(heldReadOpen == 0);
  CHECK(v2::GetBitmapBit(last.data(), 0));
  CHECK(!v2::GetBitmapBit(last.data(), 2));
  sim.Switch(120, true);
  host.Run(200, see);
  CHECK(v2::GetBitmapBit(last.data(), 1));
}

// The idle refresh, every 100 polls, is no news: a held matrix switch starts
// its effect once.
void CheckHeldMatrixSwitchStartsItsEffectOnce(const std::string& boardType) {
  Simulator sim("0:" + boardType);
  REQUIRE(sim.ok());
  Host host(sim, 0);
  std::vector<Config> config = {
      {0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_NUM_ROWS, 8},
      {0, CONFIG_TOPIC_SWITCH_MATRIX, 0, CONFIG_TOPIC_PORT, 5},
      {0, CONFIG_TOPIC_SWITCH_MATRIX, 1, CONFIG_TOPIC_NUMBER, 105}};
  auto add = [&](uint8_t topic,
                 const std::vector<std::pair<uint8_t, uint32_t>>& keys) {
    uint8_t i = 0;
    for (const auto& k : keys)
      config.push_back({0, topic, i++, k.first, k.second});
  };
  const uint32_t kStrip = 29;
  add(CONFIG_TOPIC_LED_STRING, {{CONFIG_TOPIC_PORT, kStrip},
                                {CONFIG_TOPIC_TYPE, 0x52},  // NEO_GRB
                                {CONFIG_TOPIC_BRIGHTNESS, 255},
                                {CONFIG_TOPIC_AMOUNT_LEDS, 2},
                                {CONFIG_TOPIC_AFTER_GLOW, 0},
                                {CONFIG_TOPIC_LIGHT_UP, 0}});
  add(CONFIG_TOPIC_LED_SEGMENT, {{CONFIG_TOPIC_PORT, kStrip},
                                 {CONFIG_TOPIC_NUMBER, 0},
                                 {CONFIG_TOPIC_FROM, 0},
                                 {CONFIG_TOPIC_TO, 1}});
  add(CONFIG_TOPIC_LED_EFFECT, {{CONFIG_TOPIC_PORT, kStrip},
                                {CONFIG_TOPIC_LED_SEGMENT, 0},
                                {CONFIG_TOPIC_COLOR, 0xFF0000},
                                {CONFIG_TOPIC_DURATION, 100},
                                {CONFIG_TOPIC_EFFECT, 0},  // static
                                {CONFIG_TOPIC_SPEED, 1000},
                                {CONFIG_TOPIC_MODE, 0},
                                {CONFIG_TOPIC_PRIORITY, 1},
                                {CONFIG_TOPIC_REPEAT, 0}});
  add(CONFIG_TOPIC_TRIGGER, {{CONFIG_TOPIC_PORT, kStrip},
                             {CONFIG_TOPIC_TYPE, CONFIG_TOPIC_LED_EFFECT},
                             {CONFIG_TOPIC_SOURCE, EVENT_SOURCE_SWITCH},
                             {CONFIG_TOPIC_NUMBER, 105},
                             {CONFIG_TOPIC_VALUE, 1}});
  config.push_back(
      {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, v2::kNoBoard});
  host.coils = {1};
  host.lamps = {1};
  host.switches = {105};
  host.Restart();
  REQUIRE(host.Configure(config));
  CHECK(host.rejected == 0);
  host.Start();
  host.Run(300);
  const size_t mark = sim.Mark();
  sim.Switch(105, true);
  int refreshes = 0;
  host.Run(2000, [&](const std::vector<uint8_t>& bitmap) {
    if (v2::GetBitmapBit(bitmap.data(), 0)) refreshes++;
  });
  // The full state still goes out with every refresh.
  CHECK(refreshes >= 3);
  int starts = 0;
  bool lit = false;
  sim.WaitFor(
      [&](const std::string& l) {
        const std::string color =
            Value(l, "ev") == "leds" ? Value(l, "0") : "";
        if (!color.empty()) {
          const bool on = color != "000000";
          if (on && !lit) starts++;
          lit = on;
        }
        return false;
      },
      100, mark);
  if (starts != 1)
    fprintf(stderr, "  %s: %d starts\n", boardType.c_str(), starts);
  CHECK(starts == 1);
}

void TestHeldMatrixSwitchStartsItsEffectOnce() {
  CheckHeldMatrixSwitchStartsItsEffectOnce("IO_16x8_matrix");
  CheckHeldMatrixSwitchStartsItsEffectOnce("IO_16_8_1");
}

// Every color a LED has shown, in order, from the first event after `from`.
std::vector<std::string> LedColors(Simulator& sim, int led, size_t from) {
  std::vector<std::string> colors;
  const std::string key = std::to_string(led);
  sim.WaitFor(
      [&](const std::string& l) {
        const std::string color =
            Value(l, "ev") == "leds" ? Value(l, key.c_str()) : "";
        if (!color.empty() && (colors.empty() || colors.back() != color))
          colors.push_back(color);
        return false;
      },
      100, from);
  return colors;
}

std::string LastLedColor(Simulator& sim, int led) {
  const auto colors = LedColors(sim, led, 0);
  return colors.empty() ? "" : colors.back();
}

// What a channel at 255 is on the strip at brightness 255.
const std::string kOn = "fe";

// A string of three LEDs on GPIO 29: LED 0 follows lamps 101, 102 and 103 with
// its red, green and blue, LED 1 lamp 102 alone (white), LED 2 the lamps
// 103, 103 and 101.
std::vector<Config> RgbLampsConfig(uint32_t heatUp, uint32_t afterGlow) {
  std::vector<Config> config;
  auto add = [&](uint8_t topic,
                 const std::vector<std::pair<uint8_t, uint32_t>>& keys) {
    uint8_t i = 0;
    for (const auto& k : keys)
      config.push_back({0, topic, i++, k.first, k.second});
  };
  const uint32_t kStrip = 29;
  add(CONFIG_TOPIC_LED_STRING, {{CONFIG_TOPIC_PORT, kStrip},
                                {CONFIG_TOPIC_TYPE, 0x52},  // NEO_GRB
                                {CONFIG_TOPIC_BRIGHTNESS, 255},
                                {CONFIG_TOPIC_AMOUNT_LEDS, 3},
                                {CONFIG_TOPIC_AFTER_GLOW, afterGlow},
                                {CONFIG_TOPIC_LIGHT_UP, heatUp}});
  auto led = [&](uint32_t type, uint32_t number, uint32_t position) {
    add(CONFIG_TOPIC_LAMPS, {{CONFIG_TOPIC_PORT, kStrip},
                             {CONFIG_TOPIC_TYPE, type},
                             {CONFIG_TOPIC_NUMBER, number},
                             {CONFIG_TOPIC_LED_NUMBER, position},
                             {CONFIG_TOPIC_COLOR, 0xFFFFFF}});
  };
  led(LED_TYPE_RGB_LAMPS, RgbLampsPack(101, 102, 103), 0);
  led(LED_TYPE_LAMP, 102, 1);
  led(LED_TYPE_RGB_LAMPS, RgbLampsPack(103, 103, 101), 2);
  config.push_back(
      {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, v2::kNoBoard});
  return config;
}

// Three lamps mix the color of one LED, in all eight ways.
void TestThreeLampsMixAColor() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  host.coils = {1};
  host.lamps = {101, 102, 103};
  host.switches = {1};  // every domain needs a mapping
  host.Restart();
  REQUIRE(host.Configure(RgbLampsConfig(0, 0)));
  CHECK(host.rejected == 0);
  host.Start();
  host.Run(100);
  // Counted so that every step changes one lamp or more, and ends dark.
  for (int mix : {1, 3, 2, 6, 7, 5, 4, 0}) {
    host.SetLamp(101, mix & 1);
    host.SetLamp(102, mix & 2);
    host.SetLamp(103, mix & 4);
    host.Run(120);
    const std::string red = mix & 1 ? kOn : "00";
    const std::string green = mix & 2 ? kOn : "00";
    const std::string blue = mix & 4 ? kOn : "00";
    CHECK(LastLedColor(sim, 0) == red + green + blue);
    CHECK(LastLedColor(sim, 1) == green + green + green);
    CHECK(LastLedColor(sim, 2) == blue + blue + red);
  }

  // The three lamps are the color: one the host sets for a lamp reaches the
  // LED that has the lamp to itself, and no other.
  host.SetLamp(102, true);
  host.SendLampColor(102, 0x0000FF);
  host.Run(120);
  CHECK(LastLedColor(sim, 0) == "00" + kOn + "00");
  CHECK(LastLedColor(sim, 1) == "0000" + kOn);
}

// Each channel heats up and glows after on its own: red fades out under a
// green that is on.
void TestChannelsGlowOnTheirOwn() {
  Simulator sim("0:IO_16_8_1");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  host.coils = {1};
  host.lamps = {101, 102, 103};
  host.switches = {1};  // every domain needs a mapping
  host.Restart();
  REQUIRE(host.Configure(RgbLampsConfig(100, 400)));
  CHECK(host.rejected == 0);
  host.Start();
  host.Run(100);
  host.SetLamp(101, true);
  host.SetLamp(102, true);
  host.Run(400);
  CHECK(LastLedColor(sim, 0) == kOn + kOn + "00");

  const size_t mark = sim.Mark();
  host.SetLamp(101, false);
  host.Run(700);
  const auto colors = LedColors(sim, 0, mark);
  // Red comes down in steps, green stays full and blue dark in all of them.
  CHECK(colors.size() > 5);
  int last = 0xFF;
  for (const std::string& color : colors) {
    REQUIRE(color.size() == 6);
    CHECK(color.substr(2) == kOn + "00");
    const int red = (int)strtol(color.substr(0, 2).c_str(), nullptr, 16);
    CHECK(red <= last);
    last = red;
  }
  CHECK(last == 0);
}

// Every position in turn: pressed and released, each heard once, as itself.
void CheckEveryPosition(const MatrixRun& run, const char* what) {
  std::vector<std::pair<int, bool>> steps;
  std::vector<SwitchEvent> expected;
  for (int pos = 0; pos < run.rows * run.columns; pos++) {
    steps.push_back({100 + pos, true});
    steps.push_back({100 + pos, false});
    expected.push_back({100 + pos, true});
    expected.push_back({100 + pos, false});
  }
  bool ok = false;
  const auto heard = RunMatrix(run, steps, &ok);
  REQUIRE(ok);
  if (!(heard == expected)) {
    fprintf(stderr, "  %s\n    expected %s\n    heard    %s\n", what,
            Describe(expected).c_str(), Describe(heard).c_str());
  }
  CHECK(heard == expected);
}

void TestStrobedMatrixEveryPosition() {
  CheckEveryPosition({"IO_16x8_matrix", 4, 8, false, ""}, "FIFO mode");
  CheckEveryPosition({"IO_16x8_matrix", 4, 8, false, "--pio all"}, "PIO mode");
}

// The board's inputs decide the polarity: activeLow changes nothing.
void TestStrobedMatrixActiveLow() {
  CheckEveryPosition({"IO_16x8_matrix", 3, 8, true, "--pio all"},
                     "PIO mode, activeLow set");
}

// Without a matrix the inputs are plain switches, 13 to 16 among them.
void TestMatrixBoardDirectInputs() {
  Simulator sim("0:IO_16x8_matrix", "--pio all");
  REQUIRE(sim.ok());
  Host host(sim, 0);
  std::vector<Config> config;
  for (uint32_t pin : {3u, 14u, 15u, 18u}) {
    config.push_back({0, CONFIG_TOPIC_SWITCHES, 0, CONFIG_TOPIC_PORT, pin});
    config.push_back(
        {0, CONFIG_TOPIC_SWITCHES, 1, CONFIG_TOPIC_NUMBER, 100 + pin});
    config.push_back({0, CONFIG_TOPIC_SWITCHES, 2, CONFIG_TOPIC_DEBOUNCE_TIME, 2});
    host.switches.push_back((uint16_t)(100 + pin));
  }
  config.push_back(
      {0, CONFIG_TOPIC_SWITCH_CHAIN, 0, CONFIG_TOPIC_NEXT_BOARD, v2::kNoBoard});
  host.coils = {1};
  host.lamps = {1};
  host.Restart();
  REQUIRE(host.Configure(config));
  CHECK(host.rejected == 0);
  host.Start();
  std::vector<uint8_t> last(1, 0);
  auto see = [&](const std::vector<uint8_t>& bitmap) { last = bitmap; };
  host.Run(300, see);
  CHECK((last[0] & 0x0F) == 0);
  for (uint16_t i = 0; i < 4; i++) {
    sim.Switch(host.switches[i], true);
    host.Run(100, see);
    CHECK((last[0] & 0x0F) == (1 << i));
    sim.Switch(host.switches[i], false);
    host.Run(100, see);
    CHECK((last[0] & 0x0F) == 0);
  }
}

// Three corners of a rectangle closed: without diodes the fourth reads
// closed too.
void TestStrobedMatrixGhosting() {
  // rows 4: position = column * 4 + row.
  const std::vector<std::pair<int, bool>> steps = {{100 + 0 * 4 + 0, true},
                                                   {100 + 0 * 4 + 1, true},
                                                   {100 + 1 * 4 + 0, true}};
  for (const char* mode : {"", "--pio all"}) {
    bool ok = false;
    const auto withDiodes =
        RunMatrix({"IO_16x8_matrix", 4, 8, false, mode}, steps, &ok);
    REQUIRE(ok);
    const std::vector<SwitchEvent> clean = {
        {100, true}, {101, true}, {104, true}};
    CHECK(withDiodes == clean);
    const auto ghosted = RunMatrix(
        {"IO_16x8_matrix", 4, 8, false, std::string(mode) + " --no-diodes all"},
        steps, &ok);
    REQUIRE(ok);
    const std::vector<SwitchEvent> ghost = {
        {100, true}, {101, true}, {104, true}, {105, true}};
    if (!(ghosted == ghost))
      fprintf(stderr, "  no diodes (%s): heard %s\n", mode[0] ? "PIO" : "FIFO",
              Describe(ghosted).c_str());
    CHECK(ghosted == ghost);
  }
}

// The same inputs give the same switch events in both modes: presses that
// overlap, a quick one, a release order unlike the press order.
void TestFifoAndPioModesAgree() {
  const std::vector<std::pair<int, bool>> steps = {
      {103, true},  {117, true},  {103, false}, {130, true}, {131, true},
      {117, false}, {131, false}, {130, false}, {110, true}, {110, false}};
  bool ok = false;
  const auto fifo = RunMatrix({"IO_16x8_matrix", 4, 8, false, ""}, steps, &ok);
  REQUIRE(ok);
  const auto pio =
      RunMatrix({"IO_16x8_matrix", 4, 8, false, "--pio all"}, steps, &ok);
  REQUIRE(ok);
  if (!(fifo == pio))
    fprintf(stderr, "  FIFO %s\n  PIO  %s\n", Describe(fifo).c_str(),
            Describe(pio).c_str());
  CHECK(fifo == pio);
  CHECK(fifo.size() == steps.size());
}

// IO_16_8_1's four-column matrix on its own inputs: GPIO 15-18 strobe, the
// rows sit below them. Every position in both modes, both row counts and both
// polarities. Until 2026-12-20 its programs did not fit one PIO block, the
// columns program drove no column, and the reader never reported.
void TestFourColumnMatrix() {
  CheckEveryPosition({"IO_16_8_1", 8, 4, true, ""}, "FIFO mode, 8 rows");
  CheckEveryPosition({"IO_16_8_1", 8, 4, true, "--pio all"},
                     "PIO mode, 8 rows");
  CheckEveryPosition({"IO_16_8_1", 4, 4, true, "--pio all"},
                     "PIO mode, 4 rows");
  CheckEveryPosition({"IO_16_8_1", 4, 4, false, "--pio all"},
                     "PIO mode, 4 rows, active-high");
}

// Overlapping presses on the four-column matrix: the same events in both
// modes.
void TestFourColumnMatrixModesAgree() {
  const std::vector<std::pair<int, bool>> steps = {
      {100, true}, {131, true}, {100, false}, {115, true},
      {116, true}, {131, false}, {116, false}, {115, false}};
  bool ok = false;
  const auto fifo = RunMatrix({"IO_16_8_1", 8, 4, true, ""}, steps, &ok);
  REQUIRE(ok);
  const auto pio = RunMatrix({"IO_16_8_1", 8, 4, true, "--pio all"}, steps, &ok);
  REQUIRE(ok);
  if (!(fifo == pio))
    fprintf(stderr, "  FIFO %s\n  PIO  %s\n", Describe(fifo).c_str(),
            Describe(pio).c_str());
  CHECK(fifo == pio);
  CHECK(fifo.size() == steps.size());
}

// The processes a pid has started, by `pgrep -P`.
std::vector<pid_t> ChildrenOf(pid_t pid) {
  std::vector<pid_t> children;
  const std::string command = "pgrep -P " + std::to_string(pid);
  FILE* out = popen(command.c_str(), "r");
  if (!out) return children;
  long child = 0;
  while (fscanf(out, "%ld", &child) == 1) children.push_back((pid_t)child);
  pclose(out);
  return children;
}

bool Alive(pid_t pid) { return kill(pid, 0) == 0; }

bool GoneWithin(const std::vector<pid_t>& pids, int ms) {
  const auto end = Clock::now() + std::chrono::milliseconds(ms);
  for (;;) {
    bool any = false;
    for (pid_t pid : pids) {
      // A child of ours is a zombie until reaped: reap it.
      waitpid(pid, nullptr, WNOHANG);
      any = any || Alive(pid);
    }
    if (!any) return true;
    if (Clock::now() > end) return false;
    usleep(20000);
  }
}

// A simulator whose starter is gone ends, and its boards with it: a test that
// crashed or a tool that was killed leaves nothing spinning.
void TestOrphanedSimulatorEnds() {
  int report[2], go[2];
  REQUIRE(pipe(report) == 0 && pipe(go) == 0);
  const std::string socket = "/tmp/ppuc-sim-orphan-" +
                             std::to_string(getpid()) + ".sock";
  const pid_t starter = fork();
  REQUIRE(starter >= 0);
  if (starter == 0) {
    // Starts the simulator, tells its pid once it is READY, and goes when
    // told.
    int out[2];
    if (pipe(out) != 0) _exit(1);
    const pid_t sim = fork();
    if (sim == 0) {
      dup2(out[1], STDOUT_FILENO);
      close(out[0]);
      close(out[1]);
      const std::string binary = g_simDir + "/ppuc-io-sim";
      execl(binary.c_str(), binary.c_str(), "--boards", "0:IO_16_8_1,1:Opto_16",
            "--socket", socket.c_str(), (char*)nullptr);
      _exit(127);
    }
    close(out[1]);
    std::string text;
    char c;
    while (text.find("READY") == std::string::npos && read(out[0], &c, 1) == 1)
      text += c;
    const long pid = sim;
    (void)!write(report[1], &pid, sizeof(pid));
    (void)!read(go[0], &c, 1);
    _exit(0);
  }
  close(report[1]);
  close(go[0]);
  long sim = 0;
  REQUIRE(read(report[0], &sim, sizeof(sim)) == sizeof(sim));
  close(report[0]);
  const std::vector<pid_t> boards = ChildrenOf((pid_t)sim);
  CHECK(boards.size() == 2);
  CHECK(Alive((pid_t)sim));
  (void)!write(go[1], "x", 1);
  close(go[1]);
  waitpid(starter, nullptr, 0);
  std::vector<pid_t> all = boards;
  all.push_back((pid_t)sim);
  CHECK(GoneWithin(all, 2000));
  for (pid_t pid : all) kill(pid, SIGKILL);
}

// The bus process killed outright: its boards see their sockets close and end.
void TestBoardsEndWithTheirBus() {
  Simulator sim("0:IO_16_8_1,1:Opto_16,2:Out_8x10");
  REQUIRE(sim.ok());
  const std::vector<pid_t> boards = ChildrenOf(sim.pid());
  CHECK(boards.size() == 3);
  kill(sim.pid(), SIGKILL);
  CHECK(GoneWithin(boards, 2000));
  for (pid_t pid : boards) kill(pid, SIGKILL);
}

struct Test {
  const char* name;
  void (*fn)();
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: %s <folder of ppuc-io-sim>\n", argv[0]);
    return 2;
  }
  g_simDir = argv[1];
  signal(SIGPIPE, SIG_IGN);
  const Test tests[] = {
      {"config is acknowledged, a bad pin refused", TestConfigIsAcknowledged},
      {"a damaged frame is the bus, not a refusal", TestDamagedFrameIsNotARefusal},
      {"every frame on the wire, decoded", TestFramesOnTheWire},
      {"an orphaned simulator ends with its boards", TestOrphanedSimulatorEnds},
      {"boards end with their bus process", TestBoardsEndWithTheirBus},
      {"a switch reaches the host", TestSwitchReachesHost},
      {"debounce swallows a glitch", TestDebounceSwallowsAGlitch},
      {"maxPulseTime ends a held coil", TestMaxPulseTimeEndsAHeldCoil},
      {"minPulseTime outlasts a short request",
       TestMinPulseTimeOutlastsAShortRequest},
      {"a lamp on a single output goes on and off", TestLampOnASingleOutput},
      {"a sling kicks and cools down", TestSlingKicksAndCoolsDown},
      {"the watchdog cuts outputs when the host goes quiet",
       TestWatchdogCutsOutputsWhenTheHostGoesQuiet},
      {"a reset frame reboots the board", TestResetFrameRebootsTheBoard},
      {"two boards share the chain; throughput",
       TestTwoBoardsShareTheChainAndThroughput},
      {"fast and other boards' switches start effects",
       TestFastAndRemoteSwitchesStartEffects},
      {"a slow reader does not slow the bus", TestASlowReaderDoesNotSlowTheBus},
      {"strobed matrix: every position, both modes",
       TestStrobedMatrixEveryPosition},
      {"strobed matrix: the board decides the polarity",
       TestStrobedMatrixActiveLow},
      {"matrix board: direct inputs", TestMatrixBoardDirectInputs},
      {"strobed matrix: ghosting without diodes", TestStrobedMatrixGhosting},
      {"strobed matrix: back after the watchdog",
       TestStrobedMatrixComesBackAfterTheWatchdog},
      {"a held matrix switch starts its effect once",
       TestHeldMatrixSwitchStartsItsEffectOnce},
      {"three lamps mix the color of an LED", TestThreeLampsMixAColor},
      {"the channels of an LED glow on their own", TestChannelsGlowOnTheirOwn},
      {"FIFO and PIO mode agree", TestFifoAndPioModesAgree},
      {"four-column matrix: every position", TestFourColumnMatrix},
      {"four-column matrix: FIFO and PIO mode agree",
       TestFourColumnMatrixModesAgree},
  };
  const char* only = argc > 2 && argv[2][0] ? argv[2] : nullptr;
  if (const char* extra = getenv("PPUC_SIM_ARGS")) g_extraArgs = Split(extra);
  for (const auto& t : tests) {
    if (only && !strstr(t.name, only)) continue;
    g_currentTest = t.name;
    const int before = g_failures;
    const auto start = Clock::now();
    t.fn();
    const long ms = (long)std::chrono::duration_cast<std::chrono::milliseconds>(
                        Clock::now() - start)
                        .count();
    printf("%s %s (%ld ms)\n", g_failures == before ? "ok  " : "FAIL", t.name,
           ms);
    fflush(stdout);
  }
  printf("%d checks, %d failed\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
