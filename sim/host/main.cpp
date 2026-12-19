// ppuc-io-sim: the IO boards of one game, simulated. See docs/SIMULATOR.md.
//
//   ppuc-io-sim --config <game>/io-boards.yaml [--socket /tmp/ppuc-io-sim.sock]
//
// Starts one board process per board of the game (sim/board/, the firmware
// built for the host), and is the RS485 bus between them and the host:
//
//   <socket>        the bus. libppuc connects to it for a serial port named
//                   sim:<socket>. Bytes go over the simulated wire at
//                   250000 baud unless --no-pacing.
//   <socket>.state  the state API: one JSON object per line, both ways.
//
// Only the boards: section of io-boards.yaml is read (address and type).
// Everything else the boards learn from the host over the bus, which is what
// is under test.

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

// One byte on the wire: start bit, 8 data bits, stop bit at 250000 baud
// (ppuc::v2::kBaudRate).
constexpr uint64_t kByteUs = 40;
constexpr int kHost = -1;
constexpr uint8_t kSyncByte = 0xA5;
constexpr uint8_t kFrameOutputState = 0x01;

const auto g_start = std::chrono::steady_clock::now();

uint64_t NowUs() {
  return (uint64_t)std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now() - g_start)
      .count();
}

std::string Format(const char* fmt, ...) {
  char buffer[2048];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  return buffer;
}

std::string JsonValue(const std::string& line, const char* key) {
  const std::string needle = std::string("\"") + key + "\"";
  size_t at = line.find(needle);
  if (at == std::string::npos) return "";
  at = line.find(':', at + needle.size());
  if (at == std::string::npos) return "";
  at++;
  while (at < line.size() && line[at] == ' ') at++;
  if (at < line.size() && line[at] == '"') {
    const size_t end = line.find('"', at + 1);
    return line.substr(
        at + 1, end == std::string::npos ? std::string::npos : end - at - 1);
  }
  if (at < line.size() && line[at] == '[') {
    const size_t end = line.find(']', at);
    return line.substr(
        at + 1, end == std::string::npos ? std::string::npos : end - at - 1);
  }
  size_t end = at;
  while (end < line.size() && line[end] != ',' && line[end] != '}' &&
         line[end] != ' ')
    end++;
  return line.substr(at, end - at);
}

std::set<int> NumberList(const std::string& csv) {
  std::set<int> numbers;
  std::stringstream in(csv);
  std::string item;
  while (std::getline(in, item, ',')) {
    if (!item.empty()) numbers.insert(atoi(item.c_str()));
  }
  return numbers;
}

void SetNonBlocking(int fd) {
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
}

// Writes all of it to a non-blocking descriptor, waiting briefly when its
// buffer is full. Returns false when the other end is gone.
bool WriteAll(int fd, const void* data, size_t size) {
  const char* p = static_cast<const char*>(data);
  int spins = 0;
  while (size > 0) {
    const ssize_t n = write(fd, p, size);
    if (n > 0) {
      p += n;
      size -= (size_t)n;
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      if (++spins > 2000) return false;
      usleep(100);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    return false;
  }
  return true;
}

// --- Configuration
// -----------------------------------------------------------------

struct BoardSpec {
  int address = 0;
  std::string type = "IO_16_8_1";
  std::string description;
  // `virtual: true`: a board the host plays itself (the tilt inhibit of a
  // ROM-less game); there is no hardware to simulate.
  bool hostOwned = false;
};

std::string Trim(const std::string& s) {
  size_t a = 0, b = s.size();
  while (a < b && (s[a] == ' ' || s[a] == '\t')) a++;
  while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r'))
    b--;
  std::string out = s.substr(a, b - a);
  if (out.size() >= 2 && (out[0] == '"' || out[0] == '\'') &&
      out.back() == out[0])
    out = out.substr(1, out.size() - 2);
  return out;
}

// The boards: list of an io-boards.yaml, without a YAML library: a list of
// flat maps, which is all that section is.
std::vector<BoardSpec> ReadBoards(const std::string& path) {
  std::ifstream in(path);
  std::vector<BoardSpec> boards;
  if (!in) {
    fprintf(stderr, "ppuc-io-sim: cannot read %s\n", path.c_str());
    return boards;
  }
  std::string line;
  bool inBoards = false;
  while (std::getline(in, line)) {
    const std::string trimmed = Trim(line);
    if (!inBoards) {
      if (line.rfind("boards:", 0) == 0) inBoards = true;
      continue;
    }
    if (trimmed.empty() || trimmed[0] == '#') continue;
    if (line[0] != ' ' && line[0] != '\t' && line[0] != '-') break;
    std::string item = trimmed;
    if (item[0] == '-') {
      boards.emplace_back();
      item = Trim(item.substr(1));
      if (item.empty()) continue;
    }
    if (boards.empty()) continue;
    const size_t colon = item.find(':');
    if (colon == std::string::npos) continue;
    const std::string key = Trim(item.substr(0, colon));
    const std::string value = Trim(item.substr(colon + 1));
    if (key == "number")
      boards.back().address = atoi(value.c_str());
    else if (key == "type")
      boards.back().type = value;
    else if (key == "description")
      boards.back().description = value;
    else if (key == "virtual")
      boards.back().hostOwned = value == "true";
  }
  std::vector<BoardSpec> real;
  for (const auto& b : boards)
    if (!b.hostOwned) real.push_back(b);
  return real;
}

// --- Boards
// ----------------------------------------------------------------------------

struct Board {
  BoardSpec spec;
  std::string binary;
  pid_t pid = -1;
  int busFd = -1;
  int ctlFd = -1;
  std::string ctlPending;
  // "running", "off" (power), "absent" (never started), "crashed"
  std::string state = "absent";
  std::string lastStart = "power-on";
  std::set<int> switches;
  // Set by the board's "reboot" event: start it again as the watchdog would.
  bool rebooting = false;
  uint32_t rebootScratch = 0;
  bool runReset = false;
  bool powerOff = false;
  bool pioMode = false;  // run the real PIO programs (docs/SIMULATOR.md)
  bool diodes = true;
};

struct Client {
  int fd;
  std::string pending;
  bool subscribed = false;
};

std::vector<Board> g_boards;
std::vector<Client> g_clients;
std::string g_boardDir;
bool g_pacing = true;
bool g_verbose = false;

void Broadcast(const std::string& line) {
  const std::string out = line + "\n";
  for (auto it = g_clients.begin(); it != g_clients.end();) {
    if (it->subscribed && !WriteAll(it->fd, out.data(), out.size())) {
      close(it->fd);
      it = g_clients.erase(it);
    } else {
      ++it;
    }
  }
}

// Puts the time and the board in front of a board's event.
// Every event gets a sequence number, in the order the simulator saw them, so
// a reader can put a switch and the outputs it caused in order.
uint64_t g_seq = 0;

std::string Stamp(const std::string& line, int address) {
  std::string prefix = Format("{\"seq\":%llu,\"t\":%.6f",
                              (unsigned long long)++g_seq, NowUs() / 1e6);
  if (address >= 0) prefix += Format(",\"board\":%d", address);
  if (line.size() > 1 && line[0] == '{') return prefix + "," + line.substr(1);
  return prefix + "}";
}

void Event(const std::string& json, int address = -1) {
  Broadcast(Stamp(json, address));
}

void SendToBoard(Board& board, const std::string& line) {
  if (board.state != "running" || board.ctlFd < 0) return;
  const std::string out = line + "\n";
  WriteAll(board.ctlFd, out.data(), out.size());
}

bool StartBoard(Board& board) {
  int bus[2], ctl[2];
  if (socketpair(AF_UNIX, SOCK_STREAM, 0, bus) != 0 ||
      socketpair(AF_UNIX, SOCK_STREAM, 0, ctl) != 0) {
    perror("socketpair");
    return false;
  }
  std::vector<std::string> args = {board.binary,
                                   "--address",
                                   std::to_string(board.spec.address),
                                   "--bus-fd",
                                   std::to_string(bus[1]),
                                   "--ctl-fd",
                                   std::to_string(ctl[1])};
  if (board.pioMode) args.push_back("--pio");
  if (!board.diodes) args.push_back("--no-diodes");
  if (board.rebooting) {
    args.push_back("--watchdog-reboot");
    args.push_back(std::to_string(board.rebootScratch));
  } else if (board.runReset) {
    args.push_back("--run-reset");
  }
  const pid_t pid = fork();
  if (pid < 0) {
    perror("fork");
    return false;
  }
  if (pid == 0) {
    close(bus[0]);
    close(ctl[0]);
    std::vector<char*> argv;
    for (auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    execv(board.binary.c_str(), argv.data());
    fprintf(stderr, "ppuc-io-sim: cannot start %s: %s\n", board.binary.c_str(),
            strerror(errno));
    _exit(127);
  }
  close(bus[1]);
  close(ctl[1]);
  board.pid = pid;
  board.busFd = bus[0];
  board.ctlFd = ctl[0];
  SetNonBlocking(board.busFd);
  SetNonBlocking(board.ctlFd);
  board.ctlPending.clear();
  board.switches.clear();
  board.lastStart =
      board.rebooting ? "watchdog" : (board.runReset ? "run-pin" : "power-on");
  board.rebooting = false;
  board.runReset = false;
  board.powerOff = false;
  board.state = "running";
  return true;
}

void CloseBoard(Board& board) {
  if (board.busFd >= 0) close(board.busFd);
  if (board.ctlFd >= 0) close(board.ctlFd);
  board.busFd = board.ctlFd = -1;
  if (board.pid > 0) {
    kill(board.pid, SIGKILL);
    waitpid(board.pid, nullptr, 0);
  }
  board.pid = -1;
}

std::string BoardStateJson(const Board& b) {
  return Format(
      "{\"ev\":\"boardState\",\"type\":\"%s\",\"state\":\"%s\",\"lastStart\":"
      "\"%s\"}",
      b.spec.type.c_str(), b.state.c_str(), b.lastStart.c_str());
}

// The board process ended. A reboot it announced is started again at once,
// like the chip; anything else is a crash of the simulated firmware.
void BoardEnded(Board& board) {
  int status = 0;
  if (board.pid > 0) waitpid(board.pid, &status, 0);
  board.pid = -1;
  if (board.busFd >= 0) close(board.busFd);
  if (board.ctlFd >= 0) close(board.ctlFd);
  board.busFd = board.ctlFd = -1;
  if (board.powerOff) {
    board.state = "off";
  } else if (board.rebooting) {
    StartBoard(board);
  } else {
    board.state = "crashed";
    Event(Format("{\"ev\":\"finding\",\"kind\":\"boardCrashed\",\"status\":%d}",
                 status),
          board.spec.address);
  }
  Event(BoardStateJson(board), board.spec.address);
}

Board* BoardAt(int address) {
  for (auto& b : g_boards)
    if (b.spec.address == address) return &b;
  return nullptr;
}

// --- The wire
// ---------------------------------------------------------------------------
//
// What one sender writes in one go - in practice one frame - occupies the
// wire for its length at 250000 baud and arrives at everyone else when its
// last byte would have, all at once. Delivering byte by byte at 40 us would
// be more literal, but the firmware gives a frame only its wire time plus a
// small slack to arrive once it has seen the header, and a host scheduler
// that wakes a little late (a container, a loaded CI machine) would then
// break frames the real bus delivers whole. Throughput, cadence and the
// switch chain's timing are the same either way.

int g_hostFd = -1;

struct Chunk {
  int sender;  // kHost or a board index
  std::vector<uint8_t> bytes;
  uint64_t endUs = 0;
  bool garbled = false;
};

std::deque<Chunk> g_waiting;
bool g_inFlight = false;
Chunk g_onWire;
uint64_t g_wireFreeUs = 0;

struct Stats {
  uint64_t hostBytes = 0;
  uint64_t boardBytes = 0;
  uint64_t outputFrames = 0;
  uint64_t collisions = 0;
  uint64_t chainUsSum = 0;
  uint64_t chains = 0;
  uint64_t chainUsMax = 0;
} g_stats;

// Chain timing: from the end of an output frame on the wire to the last
// board reply before the host's next output frame.
uint64_t g_outputFrameEndUs = 0;
uint64_t g_lastBoardByteUs = 0;
bool g_chainOpen = false;

void CloseChain() {
  if (g_chainOpen && g_lastBoardByteUs > g_outputFrameEndUs) {
    const uint64_t us = g_lastBoardByteUs - g_outputFrameEndUs;
    g_stats.chainUsSum += us;
    g_stats.chains++;
    if (us > g_stats.chainUsMax) g_stats.chainUsMax = us;
  }
  g_chainOpen = false;
}

bool IsOutputFrame(const std::vector<uint8_t>& bytes) {
  return bytes.size() >= 2 && bytes[0] == kSyncByte &&
         (bytes[1] & 0x0F) == kFrameOutputState;
}

// Everyone but the sender hears it.
void Deliver(Chunk& chunk, uint64_t endUs) {
  if (chunk.garbled) {
    for (auto& b : chunk.bytes) b ^= 0x5A;
  }
  if (chunk.sender == kHost) {
    g_stats.hostBytes += chunk.bytes.size();
    if (IsOutputFrame(chunk.bytes)) {
      g_outputFrameEndUs = endUs;
      g_chainOpen = true;
    }
  } else {
    g_stats.boardBytes += chunk.bytes.size();
    g_lastBoardByteUs = endUs;
  }
  for (size_t i = 0; i < g_boards.size(); i++) {
    Board& b = g_boards[i];
    if ((int)i == chunk.sender || b.busFd < 0) continue;
    WriteAll(b.busFd, chunk.bytes.data(), chunk.bytes.size());
  }
  if (chunk.sender != kHost && g_hostFd >= 0) {
    if (!WriteAll(g_hostFd, chunk.bytes.data(), chunk.bytes.size())) {
      close(g_hostFd);
      g_hostFd = -1;
    }
  }
}

// A sender starts while another is still on the wire: on RS485 both are
// garbled, which the receivers see as CRC errors.
void Enqueue(int sender, const uint8_t* data, size_t size) {
  Chunk chunk;
  chunk.sender = sender;
  chunk.bytes.assign(data, data + size);
  if (g_pacing && g_inFlight && g_onWire.sender != sender &&
      NowUs() < g_onWire.endUs) {
    g_stats.collisions++;
    g_onWire.garbled = true;
    chunk.garbled = true;
  }
  if (sender == kHost && IsOutputFrame(chunk.bytes)) {
    CloseChain();
    g_stats.outputFrames++;
  }
  g_waiting.push_back(std::move(chunk));
}

bool WirePending() { return g_inFlight || !g_waiting.empty(); }

// When the wire next needs attention, in us from now; 0 when it is idle.
uint64_t WireDueInUs() {
  if (!g_pacing) return WirePending() ? 1 : 0;
  if (!g_inFlight) return g_waiting.empty() ? 0 : 1;
  const uint64_t now = NowUs();
  return g_onWire.endUs > now ? g_onWire.endUs - now : 1;
}

void RunWire() {
  for (;;) {
    const uint64_t now = NowUs();
    if (g_inFlight) {
      if (g_pacing && now < g_onWire.endUs) return;
      g_inFlight = false;
      Deliver(g_onWire, g_onWire.endUs);
      continue;
    }
    if (g_waiting.empty()) return;
    g_onWire = std::move(g_waiting.front());
    g_waiting.pop_front();
    const uint64_t start = std::max(now, g_wireFreeUs);
    g_onWire.endUs = g_pacing ? start + g_onWire.bytes.size() * kByteUs : now;
    g_wireFreeUs = g_onWire.endUs;
    g_inFlight = true;
  }
}

void HostWrote(const uint8_t* data, size_t size) { Enqueue(kHost, data, size); }

// --- Commands
// ---------------------------------------------------------------------------

void RouteSwitch(const std::string& line) {
  const int number = atoi(JsonValue(line, "number").c_str());
  for (auto& b : g_boards) {
    if (b.state == "running" && b.switches.count(number)) {
      SendToBoard(b, line);
      return;
    }
  }
  Event(Format("{\"ev\":\"finding\",\"kind\":\"switchNotWired\",\"number\":%d}",
               number));
}

void HandleClientCommand(Client& client, const std::string& line) {
  const std::string cmd = JsonValue(line, "cmd");
  if (cmd == "subscribe" || cmd == "snapshot") {
    client.subscribed = true;
    for (auto& b : g_boards) {
      Event(BoardStateJson(b), b.spec.address);
      SendToBoard(b, "{\"cmd\":\"snapshot\"}");
    }
  } else if (cmd == "switch") {
    RouteSwitch(line);
  } else if (cmd == "pin") {
    Board* b = BoardAt(atoi(JsonValue(line, "board").c_str()));
    if (b) SendToBoard(*b, line);
  } else if (cmd == "diodes") {
    // {"cmd":"diodes","board":1,"on":false}: the matrix without its diodes.
    Board* b = BoardAt(atoi(JsonValue(line, "board").c_str()));
    if (b) {
      b->diodes = JsonValue(line, "on") != "false";
      SendToBoard(*b, line);
    }
  } else if (cmd == "reset") {
    Board* b = BoardAt(atoi(JsonValue(line, "board").c_str()));
    if (b && b->state != "absent") {
      CloseBoard(*b);
      b->runReset = true;
      StartBoard(*b);
      Event(BoardStateJson(*b), b->spec.address);
    }
  } else if (cmd == "power") {
    Board* b = BoardAt(atoi(JsonValue(line, "board").c_str()));
    if (!b) return;
    if (JsonValue(line, "on") == "true") {
      if (b->state != "running") StartBoard(*b);
    } else if (b->state == "running") {
      b->powerOff = true;
      CloseBoard(*b);
      b->state = "off";
    }
    Event(BoardStateJson(*b), b->spec.address);
  } else if (cmd == "quit") {
    for (auto& b : g_boards) CloseBoard(b);
    exit(0);
  }
}

void HandleBoardLine(Board& board, const std::string& line) {
  const std::string ev = JsonValue(line, "ev");
  if (ev == "wiring") {
    board.switches.clear();
    for (int n : NumberList(JsonValue(line, "switches")))
      board.switches.insert(n);
  } else if (ev == "reboot") {
    board.rebooting = true;
    board.rebootScratch =
        (uint32_t)strtoul(JsonValue(line, "scratch").c_str(), nullptr, 10);
  } else if (ev == "board") {
    Event(BoardStateJson(board), board.spec.address);
  }
  if (g_verbose && ev != "pin" && ev != "leds" && ev != "lamp" &&
      ev != "config")
    fprintf(stderr, "board %d: %s\n", board.spec.address, line.c_str());
  Broadcast(Stamp(line, board.spec.address));
}

int Listen(const std::string& path) {
  unlink(path.c_str());
  const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  sockaddr_un addr = {};
  addr.sun_family = AF_UNIX;
  if (path.size() >= sizeof(addr.sun_path)) {
    fprintf(stderr, "ppuc-io-sim: socket path too long: %s\n", path.c_str());
    exit(2);
  }
  strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
  if (bind(fd, (sockaddr*)&addr, sizeof(addr)) != 0 || listen(fd, 8) != 0) {
    fprintf(stderr, "ppuc-io-sim: cannot listen on %s: %s\n", path.c_str(),
            strerror(errno));
    exit(2);
  }
  SetNonBlocking(fd);
  return fd;
}

std::string Dirname(const std::string& path) {
  const size_t slash = path.rfind('/');
  return slash == std::string::npos ? "." : path.substr(0, slash);
}

std::string g_busPath;
std::string g_statePath;

void Cleanup(int) {
  for (auto& b : g_boards) {
    if (b.pid > 0) kill(b.pid, SIGKILL);
  }
  unlink(g_busPath.c_str());
  unlink(g_statePath.c_str());
  _exit(0);
}

void Usage() {
  fprintf(
      stderr,
      "usage: ppuc-io-sim --config <io-boards.yaml> [options]\n"
      "       ppuc-io-sim --boards 0:IO_16_8_1,1:Opto_16 [options]\n"
      "  --socket <path>    bus socket (default /tmp/ppuc-io-sim.sock); "
      "the state API\n"
      "                     listens on <path>.state. libppuc: serialPort "
      "sim:<path>\n"
      "  --absent <a,b>     boards of the configuration not to start\n"
      "  --board-dir <dir>  where ppuc-io-sim-board-<type> are (default: "
      "beside this)\n"
      "  --no-pacing        bytes cross the bus at once instead of at "
      "250000 baud\n"
      "  --pio all|<a,b>    run the boards' PIO programs on the interpreter\n"
      "                     (slower; default: their FIFO words are modelled)\n"
      "  --no-diodes all|<a,b>  switch matrices without diodes: ghosts\n"
      "  --verbose          board events on stderr\n");
}

}  // namespace

int main(int argc, char** argv) {
  std::string config;
  std::string boardsArg;
  std::string socketPath = "/tmp/ppuc-io-sim.sock";
  std::set<int> absent;
  std::string pioBoards;
  std::string noDiodeBoards;
  g_boardDir = Dirname(argv[0]);
  for (int i = 1; i < argc; i++) {
    const std::string arg = argv[i];
    const bool hasValue = i + 1 < argc;
    if (arg == "--config" && hasValue)
      config = argv[++i];
    else if (arg == "--boards" && hasValue)
      boardsArg = argv[++i];
    else if (arg == "--socket" && hasValue)
      socketPath = argv[++i];
    else if (arg == "--absent" && hasValue)
      absent = NumberList(argv[++i]);
    else if (arg == "--board-dir" && hasValue)
      g_boardDir = argv[++i];
    else if (arg == "--pio" && hasValue)
      pioBoards = argv[++i];
    else if (arg == "--no-diodes" && hasValue)
      noDiodeBoards = argv[++i];
    else if (arg == "--no-pacing")
      g_pacing = false;
    else if (arg == "--verbose")
      g_verbose = true;
    else {
      Usage();
      return 2;
    }
  }

  std::vector<BoardSpec> specs;
  if (!config.empty()) specs = ReadBoards(config);
  std::stringstream in(boardsArg);
  std::string item;
  while (std::getline(in, item, ',')) {
    if (item.empty()) continue;
    BoardSpec spec;
    const size_t colon = item.find(':');
    spec.address = atoi(item.substr(0, colon).c_str());
    if (colon != std::string::npos) spec.type = item.substr(colon + 1);
    specs.push_back(spec);
  }
  if (specs.empty()) {
    Usage();
    return 2;
  }

  signal(SIGPIPE, SIG_IGN);
  signal(SIGINT, Cleanup);
  signal(SIGTERM, Cleanup);

  for (const auto& spec : specs) {
    Board b;
    b.spec = spec;
    b.binary = g_boardDir + "/ppuc-io-sim-board-" + spec.type;
    if (spec.address < 0 || spec.address > 7) {
      fprintf(stderr, "ppuc-io-sim: board %d: an address is 0 to 7\n",
              spec.address);
      return 2;
    }
    if (access(b.binary.c_str(), X_OK) != 0) {
      fprintf(stderr, "ppuc-io-sim: board %d: no simulator for type %s (%s)\n",
              spec.address, spec.type.c_str(), b.binary.c_str());
      return 2;
    }
    g_boards.push_back(b);
  }

  g_busPath = socketPath;
  g_statePath = socketPath + ".state";
  const int busListen = Listen(g_busPath);
  const int stateListen = Listen(g_statePath);

  const std::set<int> pioSet = NumberList(pioBoards);
  const std::set<int> noDiodeSet = NumberList(noDiodeBoards);
  for (auto& b : g_boards) {
    b.pioMode = pioBoards == "all" || pioSet.count(b.spec.address);
    b.diodes = !(noDiodeBoards == "all" || noDiodeSet.count(b.spec.address));
    if (absent.count(b.spec.address)) continue;
    if (!StartBoard(b)) return 1;
  }

  printf("ppuc-io-sim: %zu board(s), bus sim:%s, state %s\n", g_boards.size(),
         g_busPath.c_str(), g_statePath.c_str());
  printf("READY\n");
  fflush(stdout);

  uint64_t nextStatsUs = NowUs() + 1000000;
  for (;;) {
    fd_set readSet;
    FD_ZERO(&readSet);
    int maxFd = 0;
    auto add = [&](int fd) {
      if (fd < 0) return;
      FD_SET(fd, &readSet);
      if (fd > maxFd) maxFd = fd;
    };
    add(busListen);
    add(stateListen);
    add(g_hostFd);
    for (auto& b : g_boards) {
      add(b.busFd);
      add(b.ctlFd);
    }
    for (auto& c : g_clients) add(c.fd);

    timeval timeout = {0, 200000};
    if (WirePending()) {
      uint64_t wait = std::min<uint64_t>(WireDueInUs(), 200000);
      // Host schedulers wake late from short timeouts; spin the last stretch.
      if (wait < 1500) wait = 0;
      timeout = {0, (int)wait};
    }
    const int ready = select(maxFd + 1, &readSet, nullptr, nullptr, &timeout);
    if (ready < 0 && errno != EINTR) {
      perror("select");
      return 1;
    }

    if (ready > 0) {
      if (FD_ISSET(busListen, &readSet)) {
        const int fd = accept(busListen, nullptr, nullptr);
        if (fd >= 0) {
          if (g_hostFd >= 0) close(g_hostFd);  // one host on the bus
          g_hostFd = fd;
          SetNonBlocking(fd);
          Event("{\"ev\":\"host\",\"connected\":true}");
        }
      }
      if (FD_ISSET(stateListen, &readSet)) {
        const int fd = accept(stateListen, nullptr, nullptr);
        if (fd >= 0) {
          SetNonBlocking(fd);
          g_clients.push_back({fd, "", false});
        }
      }
      if (g_hostFd >= 0 && FD_ISSET(g_hostFd, &readSet)) {
        uint8_t buffer[4096];
        const ssize_t n = read(g_hostFd, buffer, sizeof(buffer));
        if (n > 0) {
          HostWrote(buffer, (size_t)n);
        } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
          close(g_hostFd);
          g_hostFd = -1;
          Event("{\"ev\":\"host\",\"connected\":false}");
        }
      }
      for (auto& b : g_boards) {
        if (b.busFd >= 0 && FD_ISSET(b.busFd, &readSet)) {
          uint8_t buffer[4096];
          const ssize_t n = read(b.busFd, buffer, sizeof(buffer));
          if (n > 0) Enqueue((int)(&b - &g_boards[0]), buffer, (size_t)n);
        }
        if (b.ctlFd >= 0 && FD_ISSET(b.ctlFd, &readSet)) {
          char buffer[8192];
          const ssize_t n = read(b.ctlFd, buffer, sizeof(buffer));
          if (n > 0) {
            b.ctlPending.append(buffer, (size_t)n);
            size_t eol;
            while ((eol = b.ctlPending.find('\n')) != std::string::npos) {
              const std::string line = b.ctlPending.substr(0, eol);
              b.ctlPending.erase(0, eol + 1);
              HandleBoardLine(b, line);
            }
          } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
            BoardEnded(b);
          }
        }
      }
      for (size_t i = 0; i < g_clients.size(); i++) {
        Client& c = g_clients[i];
        if (!FD_ISSET(c.fd, &readSet)) continue;
        char buffer[4096];
        const ssize_t n = read(c.fd, buffer, sizeof(buffer));
        if (n > 0) {
          c.pending.append(buffer, (size_t)n);
          size_t eol;
          while ((eol = c.pending.find('\n')) != std::string::npos) {
            const std::string line = c.pending.substr(0, eol);
            c.pending.erase(0, eol + 1);
            HandleClientCommand(g_clients[i], line);
          }
        } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
          close(c.fd);
          g_clients.erase(g_clients.begin() + (long)i);
          i--;
        }
      }
    }

    RunWire();

    const uint64_t now = NowUs();
    if (now >= nextStatsUs) {
      const double seconds = (now - nextStatsUs + 1000000) / 1e6;
      Event(Format(
          "{\"ev\":\"bus\",\"hostBytesPerSec\":%.0f,\"boardBytesPerSec\":%.0f,"
          "\"wireLoad\":%.3f,\"outputFramesPerSec\":%.1f,\"chainUs\":%.0f,"
          "\"chainUsMax\":%llu,\"collisions\":%llu,\"pacing\":%s}",
          g_stats.hostBytes / seconds, g_stats.boardBytes / seconds,
          (g_stats.hostBytes + g_stats.boardBytes) * kByteUs / (seconds * 1e6),
          g_stats.outputFrames / seconds,
          g_stats.chains ? (double)g_stats.chainUsSum / g_stats.chains : 0.0,
          (unsigned long long)g_stats.chainUsMax,
          (unsigned long long)g_stats.collisions, g_pacing ? "true" : "false"));
      g_stats = Stats();
      nextStatsUs = now + 1000000;
    }
  }
}
