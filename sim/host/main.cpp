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
#include <signal.h>

#include "SimPlatform.h"
#ifndef _WIN32
#include <sys/select.h>
#endif
#ifdef __linux__
#include <sys/prctl.h>
#endif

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
#include <thread>
#include <vector>

#include "PPUCProtocolV2.h"

namespace {

namespace v2 = ppuc::v2;
using simplat::kNoSocket;
using simplat::Socket;

// One byte on the wire: start bit, 8 data bits, stop bit at 250000 baud
// (ppuc::v2::kBaudRate).
constexpr uint64_t kByteUs = 40;
constexpr int kHost = -1;
constexpr uint8_t kSyncByte = v2::kSyncByte;
constexpr uint8_t kFrameOutputState = v2::kFrameOutputState;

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

// Not handed to the board processes: a board inheriting another board's end of
// its socket pair, or the listening sockets, kept them open after this process
// was gone, so no board saw EOF and none exited.
void CloseOnExec(Socket fd) { simplat::CloseOnExec(fd); }

void SetNonBlocking(Socket fd) { simplat::SetNonBlocking(fd); }

// Writes all of it to a non-blocking descriptor, waiting briefly when its
// buffer is full. Returns false when the other end is gone.
bool WriteAll(Socket fd, const void* data, size_t size) {
  const char* p = static_cast<const char*>(data);
  int spins = 0;
  while (size > 0) {
    const long n = simplat::Write(fd, p, size);
    if (n > 0) {
      p += n;
      size -= (size_t)n;
      continue;
    }
    if (n < 0 && simplat::WouldBlock()) {
      if (++spins > 2000) return false;
      std::this_thread::sleep_for(std::chrono::microseconds(100));
      continue;
    }
    if (n < 0 && simplat::Interrupted()) continue;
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
  simplat::Process process;
  Socket busFd = kNoSocket;
  Socket ctlFd = kNoSocket;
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
  Socket fd;
  std::string pending;
  bool subscribed = false;
  // Asked for every frame on the wire ({"cmd":"frames","on":true}).
  bool frames = false;
  // What it has not read yet. The bus never waits for a reader: a client
  // that falls behind loses frame events (counted, see BroadcastFrame), not
  // the bus its timing.
  std::string out;
  uint64_t framesDropped = 0;
  bool gone = false;
};

// A client this far behind gets no more frame events until it catches up.
constexpr size_t kFrameBacklogBytes = 256 * 1024;
// One this far behind even on ordinary events is not reading at all.
constexpr size_t kClientBacklogBytes = 16 * 1024 * 1024;

std::vector<Board> g_boards;
std::vector<Client> g_clients;
std::string g_boardDir;
bool g_pacing = true;
// Whoever started the simulator: when it is gone (a test that crashed, a tool
// that was killed) the simulator ends with it rather than spin for nobody.
// --stay keeps it running.
simplat::ParentWatch* g_parent = nullptr;
bool g_stay = false;
bool g_verbose = false;

// Writes what the client can take now, never waiting. False when it is gone.
bool Flush(Client& c) {
  while (!c.out.empty()) {
    const long n = simplat::Write(c.fd, c.out.data(), c.out.size());
    if (n > 0) {
      c.out.erase(0, (size_t)n);
      continue;
    }
    if (n < 0 && simplat::Interrupted()) continue;
    if (n < 0 && simplat::WouldBlock()) return true;
    return false;
  }
  return true;
}

void Queue(Client& c, const std::string& text) {
  if (c.gone) return;
  c.out += text;
  if (!Flush(c) || c.out.size() > kClientBacklogBytes) c.gone = true;
}

// Closes the clients that went away or stopped reading.
void ReapClients() {
  for (auto it = g_clients.begin(); it != g_clients.end();) {
    if (it->gone) {
      simplat::Close(it->fd);
      it = g_clients.erase(it);
    } else {
      ++it;
    }
  }
}

void Broadcast(const std::string& line) {
  const std::string out = line + "\n";
  for (auto& c : g_clients) {
    if (c.subscribed) Queue(c, out);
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

// To the clients that asked for frames only: they are many.
bool WantFrames() {
  for (const auto& c : g_clients)
    if (c.subscribed && c.frames) return true;
  return false;
}

// Frames come about 1500 a second. A reader that cannot keep up (a busy
// GUI) used to stall the simulator here, and with it the bus: replies came
// late, the host's chain timed out, and the cadence it measured was the
// reader's. Now it misses frames instead, and is told how many before the
// next one it gets.
void BroadcastFrame(const std::string& json, int address) {
  const std::string out = Stamp(json, address) + "\n";
  for (auto& c : g_clients) {
    if (!c.subscribed || !c.frames || c.gone) continue;
    if (c.out.size() > kFrameBacklogBytes) {
      c.framesDropped++;
      continue;
    }
    if (c.framesDropped > 0) {
      Queue(c, Format("{\"seq\":%llu,\"t\":%.6f,\"ev\":\"framesDropped\","
                      "\"count\":%llu}\n",
                      (unsigned long long)++g_seq, NowUs() / 1e6,
                      (unsigned long long)c.framesDropped));
      c.framesDropped = 0;
    }
    Queue(c, out);
  }
}

void SendToBoard(Board& board, const std::string& line) {
  if (board.state != "running" || board.ctlFd == kNoSocket) return;
  const std::string out = line + "\n";
  WriteAll(board.ctlFd, out.data(), out.size());
}

bool StartBoard(Board& board) {
  Socket bus[2], ctl[2];
  if (!simplat::SocketPair(bus)) {
    fprintf(stderr, "ppuc-io-sim: socket pair: %s\n",
            simplat::LastError().c_str());
    return false;
  }
  if (!simplat::SocketPair(ctl)) {
    fprintf(stderr, "ppuc-io-sim: socket pair: %s\n",
            simplat::LastError().c_str());
    simplat::Close(bus[0]);
    simplat::Close(bus[1]);
    return false;
  }
  std::vector<std::string> args = {board.binary,
                                   "--address",
                                   std::to_string(board.spec.address),
                                   "--bus-fd",
                                   simplat::ToArg(bus[1]),
                                   "--ctl-fd",
                                   simplat::ToArg(ctl[1])};
  if (board.pioMode) args.push_back("--pio");
  if (!board.diodes) args.push_back("--no-diodes");
  if (board.rebooting) {
    args.push_back("--watchdog-reboot");
    args.push_back(std::to_string(board.rebootScratch));
  } else if (board.runReset) {
    args.push_back("--run-reset");
  }
  // Our ends are not the board's to keep: see CloseOnExec.
  CloseOnExec(bus[0]);
  CloseOnExec(ctl[0]);
  std::string error;
  if (!simplat::Spawn(args, {bus[1], ctl[1]}, &board.process, &error)) {
    fprintf(stderr, "ppuc-io-sim: cannot start %s: %s\n", board.binary.c_str(),
            error.c_str());
    for (Socket s : {bus[0], bus[1], ctl[0], ctl[1]}) simplat::Close(s);
    return false;
  }
  simplat::Close(bus[1]);
  simplat::Close(ctl[1]);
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
  simplat::Close(board.busFd);
  simplat::Close(board.ctlFd);
  board.busFd = board.ctlFd = kNoSocket;
  simplat::Kill(board.process);
  simplat::Reap(&board.process);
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
  const int status = simplat::Reap(&board.process);
  simplat::Close(board.busFd);
  simplat::Close(board.ctlFd);
  board.busFd = board.ctlFd = kNoSocket;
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

Socket g_hostFd = kNoSocket;

struct Chunk {
  int sender;  // kHost or a board index
  std::vector<uint8_t> bytes;
  uint64_t startUs = 0;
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

// --- Frames on the wire
// -----------------------------------------------------------------
// Every frame a sender put on the wire, cut by PPUCProtocolV2.h's framing and
// decoded, for the clients that asked ({"cmd":"frames","on":true}): what a
// logic analyser's RS485 decoder shows. A chunk that collided is one record,
// as the receivers could not frame it either.

// Frame lengths follow the runtime configuration the host's setup frame
// announced, as on the boards (EventDispatcher::getV2PayloadBytes).
v2::RuntimeConfig g_wireConfig;

struct Pending {
  std::vector<uint8_t> bytes;
  std::vector<uint64_t> us;  // when each byte started on the wire
};
std::map<int, Pending> g_pending;  // by sender

// A pause this long ends what a sender had started: the rest never came.
constexpr uint64_t kFrameGapUs = 10 * kByteUs;

const char* FrameTypeName(uint8_t type) {
  switch (type) {
    case v2::kFrameOutputState:
      return "output";
    case v2::kFrameSwitchState:
      return "switches";
    case v2::kFrameHeartbeat:
      return "heartbeat";
    case v2::kFrameError:
      return "error";
    case v2::kFrameSetup:
      return "setup";
    case v2::kFrameMapping:
      return "mapping";
    case v2::kFrameReset:
      return "reset";
    case v2::kFrameConfig:
      return "config";
    case v2::kFrameSwitchNoChange:
      return "noChange";
    case v2::kFrameConfigAck:
      return "configAck";
    case v2::kFrameRestart:
      return "restart";
    case v2::kFrameTrigger:
      return "trigger";
    case v2::kFrameSwitchRefresh:
      return "refresh";
    case v2::kFrameAdmin:
      return "admin";
    default:
      return nullptr;
  }
}

// Admin frames are as long as their command says
// (EventDispatcher::handleV2AdminFrame).
constexpr int kAdminSized = -2;

// An admin frame's payload: -2 until enough bytes are there to tell, -1 for a
// command the protocol does not have.
int AdminPayloadBytes(const std::vector<uint8_t>& b) {
  const size_t prefix = v2::kHeaderBytes + v2::kAdminPrefixBytes;
  if (b.size() < prefix) return -2;
  size_t body = 0;
  switch (b[v2::kHeaderBytes]) {
    case v2::kAdminVersionQuery:
    case v2::kAdminVersionReport:
      body = v2::kAdminDataBytes;
      break;
    case v2::kAdminUpdateBegin:
      body = v2::kUpdateBeginBodyBytes;
      break;
    case v2::kAdminUpdateBeginAck:
    case v2::kAdminUpdateChunkAck:
    case v2::kAdminUpdateResult:
      body = v2::kUpdateAckBodyBytes;
      break;
    case v2::kAdminUpdateCommit:
    case v2::kAdminStatsQuery:
    case v2::kAdminDiagnosticsQuery:
      body = 0;
      break;
    case v2::kAdminStatsReport:
      body = v2::kStatsBodyBytes;
      break;
    case v2::kAdminDiagnosticsReport:
      body = v2::kDiagnosticsBodyBytes;
      break;
    case v2::kAdminGiProgram:
      body = v2::kGiProgramBodyBytes;
      break;
    case v2::kAdminLampColor:
      body = v2::kLampColorBodyBytes;
      break;
    case v2::kAdminUpdateChunk: {
      if (b.size() < prefix + v2::kUpdateChunkHeadBytes) return -2;
      const uint16_t length = v2::ReadU16(&b[prefix + 4]);
      if (length > v2::kAdminChunkBytes) return -1;
      body = v2::kUpdateChunkHeadBytes + length;
      break;
    }
    default:
      return -1;
  }
  return (int)(v2::kAdminPrefixBytes + body);
}

// The payload's length, or -1 for a type the protocol does not have.
int PayloadBytes(uint8_t type) {
  switch (type) {
    case v2::kFrameSetup:
      return (int)v2::kSetupPayloadBytes;
    case v2::kFrameMapping:
      return (int)v2::kMappingPayloadBytes;
    case v2::kFrameConfig:
      return (int)v2::kConfigPayloadBytes;
    case v2::kFrameConfigAck:
      return (int)v2::kConfigAckPayloadBytes;
    case v2::kFrameOutputState:
      return (int)v2::OutputPayloadBytes(g_wireConfig);
    case v2::kFrameSwitchState:
      return (int)v2::SwitchPayloadBytes(g_wireConfig);
    case v2::kFrameSwitchNoChange:
      return (int)v2::SwitchNoChangePayloadBytes();
    case v2::kFrameTrigger:
      return (int)v2::kTriggerPayloadBytes;
    case v2::kFrameAdmin:
      return kAdminSized;
    case v2::kFrameSwitchRefresh:
    case v2::kFrameHeartbeat:
    case v2::kFrameError:
    case v2::kFrameReset:
    case v2::kFrameRestart:
      return 0;
    default:
      return -1;
  }
}

const char* AdminName(uint8_t command) {
  switch (command) {
    case v2::kAdminVersionQuery:
      return "version query";
    case v2::kAdminVersionReport:
      return "version report";
    case v2::kAdminUpdateBegin:
      return "update begin";
    case v2::kAdminUpdateBeginAck:
      return "update begin ack";
    case v2::kAdminUpdateChunk:
      return "update chunk";
    case v2::kAdminUpdateChunkAck:
      return "update chunk ack";
    case v2::kAdminUpdateCommit:
      return "update commit";
    case v2::kAdminUpdateResult:
      return "update result";
    case v2::kAdminStatsQuery:
      return "stats query";
    case v2::kAdminStatsReport:
      return "stats report";
    case v2::kAdminDiagnosticsQuery:
      return "diagnostics query";
    case v2::kAdminDiagnosticsReport:
      return "diagnostics report";
    case v2::kAdminGiProgram:
      return "GI program";
    case v2::kAdminLampColor:
      return "lamp color";
    default:
      return "admin";
  }
}

// The numbers of the set bits, "-" for none.
std::string BitList(const uint8_t* bitmap, size_t bytes) {
  std::string out;
  for (size_t i = 0; i < bytes * 8; i++) {
    if (bitmap[i / 8] & (1u << (i % 8))) {
      if (!out.empty()) out += ",";
      out += std::to_string(i);
    }
  }
  return out.empty() ? "-" : out;
}

// What a frame says, in a few words.
std::string FrameInfo(const uint8_t* f, size_t size) {
  const uint8_t type = f[1] & 0x0F;
  const uint8_t* p = f + v2::kHeaderBytes;
  const size_t payload = size - v2::kHeaderBytes - v2::kCrcBytes;
  switch (type) {
    case v2::kFrameOutputState: {
      const size_t coils = v2::BitsToBytes(g_wireConfig.coilBits);
      const size_t lamps = v2::BitsToBytes(g_wireConfig.lampBits);
      if (payload < coils + lamps + v2::kGiBytes) return "";
      std::string gi;
      for (uint8_t i = 0; i < v2::kGiStrings; i++) {
        const uint8_t byte = p[coils + lamps + i / 2];
        gi += (i ? "/" : "") +
              std::to_string((i & 1) ? (byte & 0x0F) : (byte >> 4));
      }
      return "coils " + BitList(p, coils) + "; lamps " +
             BitList(p + coils, lamps) + "; GI " + gi;
    }
    case v2::kFrameSwitchState:
      return Format(
          "closed %s; status %02x",
          BitList(p + v2::kSwitchStatusBytes, payload - v2::kSwitchStatusBytes)
              .c_str(),
          p[2]);
    case v2::kFrameSwitchNoChange:
      return Format("status %02x", p[2]);
    case v2::kFrameSetup:
      return Format("coils %u, lamps %u, switches %u", v2::ReadU16(p),
                    v2::ReadU16(p + 2), v2::ReadU16(p + 4));
    case v2::kFrameMapping:
      return Format("domain %u, index %u, number %u", p[0], v2::ReadU16(p + 2),
                    v2::ReadU16(p + 4));
    case v2::kFrameConfig:
      return Format("board %u, topic %u, index %u, key %u, value %u", p[0],
                    p[1], p[2], p[3], v2::ReadU32(p + 4));
    case v2::kFrameConfigAck:
      return Format("board %u, topic %u, index %u, key %u, %s", p[0], p[1],
                    p[2], p[3],
                    p[4] == v2::kConfigAckAccepted ? "accepted" : "rejected");
    case v2::kFrameTrigger:
      return Format("source %u, number %u, value %u", p[0], (p[1] << 8) | p[2],
                    p[3]);
    case v2::kFrameAdmin:
      return Format("%s, board %u", AdminName(p[0]), p[1]);
    default:
      return "";
  }
}

std::string Hex(const uint8_t* data, size_t size) {
  std::string out;
  for (size_t i = 0; i < size; i++) out += Format("%02x", data[i]);
  return out;
}

void EmitFrame(int sender, const uint8_t* f, size_t size, uint64_t startUs,
               bool collision, bool partial) {
  const int address = sender == kHost ? -1 : g_boards[sender].spec.address;
  const char* name =
      size >= 2 && f[0] == kSyncByte ? FrameTypeName(f[1] & 0x0F) : nullptr;
  const bool whole = name && !collision && !partial &&
                     size >= v2::kHeaderBytes + v2::kCrcBytes;
  const bool crc = whole && v2::VerifyCrc(f, size);
  std::string json = Format(
      "{\"ev\":\"frame\",\"start\":%.6f,\"us\":%llu,\"len\":%zu,\"type\":\"%"
      "s\","
      "\"crc\":%s,\"collision\":%s",
      startUs / 1e6, (unsigned long long)(size * kByteUs), size,
      collision          ? "collision"
      : partial || !name ? "noise"
                         : name,
      crc ? "true" : "false", collision ? "true" : "false");
  if (whole) {
    json += Format(",\"next\":%d,\"fseq\":%u,\"epoch\":%u,\"flags\":%u",
                   f[2] == v2::kNoBoard ? -1 : f[2], f[3], f[4], f[1] & 0xF0);
    if (crc) {
      std::string info = FrameInfo(f, size);
      if (!info.empty()) json += ",\"info\":\"" + info + "\"";
    }
  }
  json += ",\"hex\":\"" + Hex(f, size) + "\"}";
  BroadcastFrame(json, address);
}

// The host's frames that change how long the next ones are.
void FollowConfiguration(int sender, const uint8_t* f, size_t size) {
  if (sender != kHost || !v2::VerifyCrc(f, size)) return;
  const uint8_t type = f[1] & 0x0F;
  if (type == v2::kFrameSetup) {
    v2::RuntimeConfig cfg;
    cfg.coilBits = v2::ReadU16(f + v2::kHeaderBytes);
    cfg.lampBits = v2::ReadU16(f + v2::kHeaderBytes + 2);
    cfg.switchBits = v2::ReadU16(f + v2::kHeaderBytes + 4);
    if (v2::IsValidRuntimeConfig(cfg)) g_wireConfig = cfg;
  } else if (type == v2::kFrameReset || type == v2::kFrameRestart) {
    g_wireConfig = v2::RuntimeConfig();
  }
}

// Cuts what a sender has put on the wire into frames.
void CutFrames(int sender, bool flush, bool emit) {
  Pending& p = g_pending[sender];
  for (;;) {
    size_t skip = 0;
    while (skip < p.bytes.size() && p.bytes[skip] != kSyncByte) skip++;
    if (skip > 0) {
      if (emit) EmitFrame(sender, p.bytes.data(), skip, p.us[0], false, true);
      p.bytes.erase(p.bytes.begin(), p.bytes.begin() + skip);
      p.us.erase(p.us.begin(), p.us.begin() + skip);
    }
    if (p.bytes.empty()) return;
    int payload = p.bytes.size() >= 2 ? PayloadBytes(p.bytes[1] & 0x0F) : 0;
    if (payload == kAdminSized) payload = AdminPayloadBytes(p.bytes);
    if (payload == kAdminSized) {
      // Not long enough yet to tell its command.
      if (flush) {
        if (emit)
          EmitFrame(sender, p.bytes.data(), p.bytes.size(), p.us[0], false,
                    true);
        p.bytes.clear();
        p.us.clear();
      }
      return;
    }
    if (payload < 0) {
      // Not a frame's start: the sync byte was data.
      if (emit) EmitFrame(sender, p.bytes.data(), 1, p.us[0], false, true);
      p.bytes.erase(p.bytes.begin());
      p.us.erase(p.us.begin());
      continue;
    }
    const size_t total = v2::kHeaderBytes + payload + v2::kCrcBytes;
    if (p.bytes.size() < 2 || p.bytes.size() < total) {
      if (flush) {
        if (emit)
          EmitFrame(sender, p.bytes.data(), p.bytes.size(), p.us[0], false,
                    true);
        p.bytes.clear();
        p.us.clear();
      }
      return;
    }
    FollowConfiguration(sender, p.bytes.data(), total);
    if (emit) EmitFrame(sender, p.bytes.data(), total, p.us[0], false, false);
    p.bytes.erase(p.bytes.begin(), p.bytes.begin() + total);
    p.us.erase(p.us.begin(), p.us.begin() + total);
  }
}

// A chunk crossed the wire.
void FramesHeard(const Chunk& chunk) {
  const bool emit = WantFrames();
  Pending& p = g_pending[chunk.sender];
  if (!p.bytes.empty() && chunk.startUs > p.us.back() + kByteUs + kFrameGapUs)
    CutFrames(chunk.sender, true, emit);
  if (chunk.garbled) {
    // Nobody could frame it.
    CutFrames(chunk.sender, true, emit);
    if (emit)
      EmitFrame(chunk.sender, chunk.bytes.data(), chunk.bytes.size(),
                chunk.startUs, true, false);
    return;
  }
  for (size_t i = 0; i < chunk.bytes.size(); i++) {
    p.bytes.push_back(chunk.bytes[i]);
    p.us.push_back(chunk.startUs + (g_pacing ? i * kByteUs : 0));
  }
  CutFrames(chunk.sender, false, emit);
}

// Everyone but the sender hears it.
void Deliver(Chunk& chunk, uint64_t endUs) {
  if (chunk.garbled) {
    for (auto& b : chunk.bytes) b ^= 0x5A;
  }
  FramesHeard(chunk);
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
    if ((int)i == chunk.sender || b.busFd == kNoSocket) continue;
    WriteAll(b.busFd, chunk.bytes.data(), chunk.bytes.size());
  }
  if (chunk.sender != kHost && g_hostFd != kNoSocket) {
    if (!WriteAll(g_hostFd, chunk.bytes.data(), chunk.bytes.size())) {
      simplat::Close(g_hostFd);
      g_hostFd = kNoSocket;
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
    g_onWire.startUs = g_pacing ? start : now;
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
  } else if (cmd == "frames") {
    // {"cmd":"frames","on":true}: every frame on the wire, as "frame" events.
    client.frames = JsonValue(line, "on") != "false";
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

Socket Listen(const std::string& path) {
  std::string error;
  const Socket fd = simplat::ListenUnix(path, &error);
  if (fd == kNoSocket) {
    fprintf(stderr, "ppuc-io-sim: cannot listen on %s: %s\n", path.c_str(),
            error.c_str());
    exit(2);
  }
  SetNonBlocking(fd);
  CloseOnExec(fd);
  return fd;
}

std::string g_busPath;
std::string g_statePath;

void Cleanup(int) {
  for (auto& b : g_boards) simplat::Kill(b.process);
  simplat::RemovePath(g_busPath);
  simplat::RemovePath(g_statePath);
  _exit(0);
}

void Usage() {
  fprintf(
      stderr,
      "usage: ppuc-io-sim --config <io-boards.yaml> [options]\n"
      "       ppuc-io-sim --boards 0:IO_16_8_1,1:Opto_16 [options]\n"
      "  --socket <path>    bus socket (default ppuc-io-sim.sock in the temp "
      "folder); "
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
      "  --verbose          board events on stderr\n"
      "  --stay             keep running when the process that started it is "
      "gone\n");
}

}  // namespace

int main(int argc, char** argv) {
  std::string config;
  std::string boardsArg;
  simplat::Init();
  std::string socketPath = simplat::DefaultSocketPath();
  std::set<int> absent;
  std::string pioBoards;
  std::string noDiodeBoards;
  g_boardDir = simplat::Dirname(argv[0]);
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
    else if (arg == "--stay")
      g_stay = true;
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

  signal(SIGINT, Cleanup);
  signal(SIGTERM, Cleanup);
#ifdef SIGHUP
  signal(SIGHUP, Cleanup);
#endif
  static simplat::ParentWatch parent;
  g_parent = &parent;
#ifdef __linux__
  if (!g_stay) {
    prctl(PR_SET_PDEATHSIG, SIGTERM);
    // The parent may have gone between fork and here.
    if (g_parent->Gone()) Cleanup(0);
  }
#endif

  for (const auto& spec : specs) {
    Board b;
    b.spec = spec;
    b.binary =
        simplat::ExecutableName(g_boardDir + "/ppuc-io-sim-board-" + spec.type);
    if (spec.address < 0 || spec.address > 7) {
      fprintf(stderr, "ppuc-io-sim: board %d: an address is 0 to 7\n",
              spec.address);
      return 2;
    }
    if (!simplat::IsExecutable(b.binary)) {
      fprintf(stderr, "ppuc-io-sim: board %d: no simulator for type %s (%s)\n",
              spec.address, spec.type.c_str(), b.binary.c_str());
      return 2;
    }
    g_boards.push_back(b);
  }

  g_busPath = socketPath;
  g_statePath = socketPath + ".state";
  const Socket busListen = Listen(g_busPath);
  const Socket stateListen = Listen(g_statePath);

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
    ReapClients();
    fd_set readSet;
    fd_set writeSet;
    FD_ZERO(&readSet);
    FD_ZERO(&writeSet);
    // Ignored on Windows, where fd_set is a list rather than a bitmap.
    int maxFd = 0;
    auto add = [&](Socket fd) {
      if (fd == kNoSocket) return;
      FD_SET(fd, &readSet);
      if ((int)fd > maxFd) maxFd = (int)fd;
    };
    add(busListen);
    add(stateListen);
    add(g_hostFd);
    for (auto& b : g_boards) {
      add(b.busFd);
      add(b.ctlFd);
    }
    for (auto& c : g_clients) {
      add(c.fd);
      if (!c.out.empty()) FD_SET(c.fd, &writeSet);
    }

    timeval timeout = {0, 200000};
    if (WirePending()) {
      uint64_t wait = std::min<uint64_t>(WireDueInUs(), 200000);
      // Host schedulers wake late from short timeouts; spin the last stretch.
      if (wait < 1500) wait = 0;
      timeout = {0, (int)wait};
    }
    const int ready = select(maxFd + 1, &readSet, &writeSet, nullptr, &timeout);
    if (!g_stay && g_parent->Gone()) {
      fprintf(stderr, "ppuc-io-sim: the process that started it is gone\n");
      Cleanup(0);
    }
    if (ready < 0 && !simplat::Interrupted()) {
      fprintf(stderr, "ppuc-io-sim: select: %s\n",
              simplat::LastError().c_str());
      return 1;
    }

    if (ready > 0) {
      if (FD_ISSET(busListen, &readSet)) {
        const Socket fd = accept(busListen, nullptr, nullptr);
        if (fd != kNoSocket) {
          CloseOnExec(fd);
          simplat::Close(g_hostFd);  // one host on the bus
          g_hostFd = fd;
          SetNonBlocking(fd);
          Event("{\"ev\":\"host\",\"connected\":true}");
        }
      }
      if (FD_ISSET(stateListen, &readSet)) {
        const Socket fd = accept(stateListen, nullptr, nullptr);
        if (fd != kNoSocket) {
          CloseOnExec(fd);
          SetNonBlocking(fd);
          g_clients.push_back({fd, "", false});
        }
      }
      if (g_hostFd != kNoSocket && FD_ISSET(g_hostFd, &readSet)) {
        uint8_t buffer[4096];
        const long n = simplat::Read(g_hostFd, buffer, sizeof(buffer));
        if (n > 0) {
          HostWrote(buffer, (size_t)n);
        } else if (n == 0 ||
                   (!simplat::WouldBlock() && !simplat::Interrupted())) {
          simplat::Close(g_hostFd);
          g_hostFd = kNoSocket;
          Event("{\"ev\":\"host\",\"connected\":false}");
        }
      }
      for (auto& b : g_boards) {
        if (b.busFd != kNoSocket && FD_ISSET(b.busFd, &readSet)) {
          uint8_t buffer[4096];
          const long n = simplat::Read(b.busFd, buffer, sizeof(buffer));
          if (n > 0) Enqueue((int)(&b - &g_boards[0]), buffer, (size_t)n);
        }
        if (b.ctlFd != kNoSocket && FD_ISSET(b.ctlFd, &readSet)) {
          char buffer[8192];
          const long n = simplat::Read(b.ctlFd, buffer, sizeof(buffer));
          if (n > 0) {
            b.ctlPending.append(buffer, (size_t)n);
            size_t eol;
            while ((eol = b.ctlPending.find('\n')) != std::string::npos) {
              const std::string line = b.ctlPending.substr(0, eol);
              b.ctlPending.erase(0, eol + 1);
              HandleBoardLine(b, line);
            }
          } else if (n == 0 ||
                     (!simplat::WouldBlock() && !simplat::Interrupted())) {
            BoardEnded(b);
          }
        }
      }
      for (auto& c : g_clients) {
        if (FD_ISSET(c.fd, &writeSet) && !Flush(c)) c.gone = true;
      }
      for (size_t i = 0; i < g_clients.size(); i++) {
        Client& c = g_clients[i];
        if (!FD_ISSET(c.fd, &readSet)) continue;
        char buffer[4096];
        const long n = simplat::Read(c.fd, buffer, sizeof(buffer));
        if (n > 0) {
          c.pending.append(buffer, (size_t)n);
          size_t eol;
          while ((eol = c.pending.find('\n')) != std::string::npos) {
            const std::string line = c.pending.substr(0, eol);
            c.pending.erase(0, eol + 1);
            HandleClientCommand(g_clients[i], line);
          }
        } else if (n == 0 ||
                   (!simplat::WouldBlock() && !simplat::Interrupted())) {
          simplat::Close(c.fd);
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
