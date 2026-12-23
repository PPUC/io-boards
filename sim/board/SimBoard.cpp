// One simulated IO board: the firmware in src/, unchanged, as a host process.
//
// Started by ppuc-io-sim (sim/host/), one process per board, see
// docs/SIMULATOR.md. Two file descriptors connect it to the simulator:
//
//   --bus-fd   raw RS485 bytes, both directions; the simulator is the bus
//   --ctl-fd   one JSON object per line: events out, commands in
//
// The board learns its configuration only from the bus, as on the chip. What
// it was told is mirrored here (BoardModel, from the same config events
// IOBoardController receives) so that its outputs can be reported with the
// meaning the host gave them, and a switch can be found by its number.

#include <Arduino.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../hal/SimHal.h"
#include "EventDispatcher/Event.h"
#include "EventDispatcher/EventListener.h"
#include "IOBoardController.h"
#include "PPUC.h"
#include "PPUCBoardTypes.h"
#include "PPUCProtocolV2.h"
#include "SimBoardIo.h"
#include "hardware/structs/vreg_and_chip_reset.h"

extern IOBoardController ioBoardController;
extern void setup();
extern void loop();

namespace {

constexpr ppuc::board::Profile kProfile = ppuc::board::self();

simboard::Handle g_busFd = 0;
simboard::Handle g_ctlFd = 0;
uint8_t g_address = 0;
std::mutex g_ctlWriteMutex;

void SendLine(const std::string& line) {
  std::lock_guard<std::mutex> lock(g_ctlWriteMutex);
  std::string out = line;
  out.push_back('\n');
  const char* p = out.data();
  size_t left = out.size();
  while (left > 0) {
    const long n = simboard::Write(g_ctlFd, p, left);
    if (n <= 0) {
      if (n < 0 && simboard::Interrupted()) continue;
      std::_Exit(0);  // the simulator is gone
    }
    p += n;
    left -= (size_t)n;
  }
}

std::string Format(const char* fmt, ...) {
  char buffer[1024];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  return buffer;
}

const char* PwmTypeName(uint8_t type) {
  switch (type) {
    case PWM_TYPE_SOLENOID:
      return "solenoid";
    case PWM_TYPE_FLASHER:
      return "flasher";
    case PWM_TYPE_LAMP:
      return "lamp";
    case PWM_TYPE_MOTOR:
      return "motor";
    case PWM_TYPE_SHAKER:
      return "shaker";
  }
  return "unknown";
}

// --- What the board was configured with
// ---------------------------------------

struct PwmOutput {
  uint8_t port = 0;
  uint16_t number = 0;
  uint8_t type = 0;
  uint32_t power = 0;
  uint32_t minPulse = 0;
  uint32_t maxPulse = 0;
  uint32_t holdPower = 0;
  uint32_t fastSwitch = 0;
};

struct BoardModel : public EventListener {
  std::mutex mutex;
  // Dedicated switches: number -> GPIO.
  std::map<uint16_t, uint8_t> switchPorts;
  // Matrix switches (4-column or strobed): number -> position.
  std::map<uint16_t, uint8_t> matrixPositions;
  uint8_t matrixRows = 0;
  bool matrixActiveLow = false;
  // What a closed switch does to its row's pin: wired by the board where it has
  // its own matrix inputs, by the configuration otherwise.
  bool matrixReadsLow() const {
    return kProfile.strobedMatrix.strobes
               ? kProfile.strobedMatrix.returnsActiveLow
               : matrixActiveLow;
  }
  // Outputs: GPIO -> what the host said it is.
  std::map<uint8_t, PwmOutput> outputs;
  // Lamp matrix: position -> number, and lamps on one output: GPIO -> number.
  std::map<uint8_t, uint16_t> lampPositions;
  std::map<uint8_t, uint16_t> directLamps;
  uint8_t lampRows = 0;
  bool wiringDirty = false;

  // Scratch of the block being received, mirroring IOBoardController.
  uint32_t port = 0;
  uint32_t number = 0;
  PwmOutput pwm;
  uint32_t matrixPort = 0;
  uint32_t lampPort = 0;
  ConfigEvent last = ConfigEvent((uint8_t)0);
  bool running = false;  // EVENT_RUN seen: configuration is over
  // Frames with a bad CRC already reported: EVENT_ERROR for one of them is the
  // bus, not a refused configuration.
  uint32_t crcFailures = 0;

  void clear() {
    switchPorts.clear();
    matrixPositions.clear();
    outputs.clear();
    lampPositions.clear();
    directLamps.clear();
    matrixRows = 0;
    matrixActiveLow = false;
    lampRows = 0;
    wiringDirty = true;
    sim::SetMatrixGeometry(0, false);
  }

  void handleEvent(Event* event) override {
    std::lock_guard<std::mutex> lock(mutex);
    switch (event->sourceId) {
      case EVENT_RESTART:
      case EVENT_RESET:
        clear();
        running = false;
        break;
      case EVENT_RUN:
        running = event->value != 0;
        break;
      case EVENT_ERROR: {
        // A frame with a bad CRC raises it too, on every board at once: two
        // senders on the wire (a collision) or noise. That is the bus, not
        // the configuration.
        const uint32_t failures =
            ioBoardController.eventDispatcher()->rxCrcFailures();
        if (failures != crcFailures) {
          crcFailures = failures;
          SendLine(
              Format("{\"ev\":\"finding\",\"kind\":\"frameDamaged\","
                     "\"crcFailures\":%u}",
                     failures));
          break;
        }
        // While configuring, the tuple just received is what the board
        // refused. Once running it is a resource the board could not claim,
        // such as PIO program space for a reader it was asked to start.
        SendLine(Format(
            "{\"ev\":\"finding\",\"kind\":\"%s\",\"topic\":%u,\"index\":%u,"
            "\"key\":%u,\"value\":%u}",
            running ? "boardError" : "configRefused", last.topic, last.index,
            last.key, last.value));
        break;
      }
    }
  }

  void handleEvent(ConfigEvent* event) override {
    if (event->boardId != g_address) return;
    std::lock_guard<std::mutex> lock(mutex);
    last = ConfigEvent(event);
    SendLine(Format(
        "{\"ev\":\"config\",\"topic\":%u,\"index\":%u,\"key\":%u,\"value\":%u}",
        event->topic, event->index, event->key, event->value));
    switch (event->topic) {
      case CONFIG_TOPIC_SWITCHES:
        switch (event->key) {
          case CONFIG_TOPIC_PORT:
            port = event->value;
            break;
          case CONFIG_TOPIC_NUMBER:
            number = event->value;
            break;
          case CONFIG_TOPIC_DEBOUNCE_TIME:
            if (kProfile.allowsSwitch((uint8_t)port)) {
              switchPorts[(uint16_t)number] = (uint8_t)port;
              wiringDirty = true;
            }
            break;
        }
        break;

      case CONFIG_TOPIC_SWITCH_MATRIX:
        switch (event->key) {
          case CONFIG_TOPIC_ACTIVE_LOW:
            if (event->value) matrixActiveLow = true;
            sim::SetMatrixGeometry(matrixRows, matrixReadsLow());
            break;
          case CONFIG_TOPIC_NUM_ROWS:
            matrixRows = (uint8_t)event->value;
            sim::SetMatrixGeometry(matrixRows, matrixReadsLow());
            break;
          case CONFIG_TOPIC_PORT:
            matrixPort = event->value;
            break;
          case CONFIG_TOPIC_NUMBER:
            matrixPositions[(uint16_t)event->value] = (uint8_t)matrixPort;
            wiringDirty = true;
            break;
        }
        break;

      case CONFIG_TOPIC_LAMP_MATRIX:
        switch (event->key) {
          case CONFIG_TOPIC_NUM_ROWS:
            lampRows = (uint8_t)event->value;
            break;
          case CONFIG_TOPIC_PORT:
            lampPort = event->value;
            break;
          case CONFIG_TOPIC_NUMBER:
            lampPositions[(uint8_t)lampPort] = (uint16_t)event->value;
            wiringDirty = true;
            break;
        }
        break;

      case CONFIG_TOPIC_PWM:
        switch (event->key) {
          case CONFIG_TOPIC_PORT:
            pwm = PwmOutput();
            pwm.port = (uint8_t)event->value;
            break;
          case CONFIG_TOPIC_NUMBER:
            pwm.number = (uint16_t)event->value;
            break;
          case CONFIG_TOPIC_POWER:
            pwm.power = event->value;
            break;
          case CONFIG_TOPIC_MIN_PULSE_TIME:
            pwm.minPulse = event->value;
            break;
          case CONFIG_TOPIC_MAX_PULSE_TIME:
            pwm.maxPulse = event->value;
            break;
          case CONFIG_TOPIC_HOLD_POWER:
            pwm.holdPower = event->value;
            break;
          case CONFIG_TOPIC_FAST_SWITCH:
            pwm.fastSwitch = event->value;
            break;
          case CONFIG_TOPIC_TYPE:
            pwm.type = (uint8_t)event->value;
            if (kProfile.has(ppuc::board::kCapLampMatrix)) {
              if (pwm.type == PWM_TYPE_LAMP) directLamps[pwm.port] = pwm.number;
            } else {
              outputs[pwm.port] = pwm;
            }
            wiringDirty = true;
            break;
        }
        break;
    }
  }

  // The numbers of everything this board serves, for the simulator to route
  // switches and to tell what no board serves.
  std::string wiringJson() {
    std::string s = "{\"ev\":\"wiring\",\"switches\":[";
    bool first = true;
    for (const auto& e : switchPorts) {
      s += Format("%s%u", first ? "" : ",", e.first);
      first = false;
    }
    for (const auto& e : matrixPositions) {
      s += Format("%s%u", first ? "" : ",", e.first);
      first = false;
    }
    s += "],\"outputs\":[";
    first = true;
    for (const auto& e : outputs) {
      const PwmOutput& o = e.second;
      s += Format(
          "%s{\"pin\":%u,\"number\":%u,\"role\":\"%s\",\"power\":%u,"
          "\"minPulseTime\":%u,"
          "\"maxPulseTime\":%u,\"holdPower\":%u,\"fastSwitch\":%u}",
          first ? "" : ",", o.port, o.number, PwmTypeName(o.type), o.power,
          o.minPulse, o.maxPulse, o.holdPower, o.fastSwitch);
      first = false;
    }
    s += "],\"lamps\":[";
    first = true;
    for (const auto& e : lampPositions) {
      s += Format("%s%u", first ? "" : ",", e.second);
      first = false;
    }
    for (const auto& e : directLamps) {
      s += Format("%s%u", first ? "" : ",", e.second);
      first = false;
    }
    s += "]}";
    return s;
  }
};

BoardModel g_model;

// --- Output state
// ---------------------------------------------------------------

struct PinState {
  uint32_t value = 0;
  uint32_t range = 1;
  uint64_t onSinceUs = 0;
  bool reportedStaysOn = false;
};

std::mutex g_pinMutex;
std::map<uint8_t, PinState> g_pins;

std::string PinJson(uint8_t pin, const PinState& state, int64_t onMs) {
  std::string s = Format("{\"ev\":\"pin\",\"pin\":%u,\"value\":%u,\"range\":%u",
                         pin, state.value, state.range);
  {
    std::lock_guard<std::mutex> lock(g_model.mutex);
    const auto it = g_model.outputs.find(pin);
    if (it != g_model.outputs.end()) {
      s += Format(",\"role\":\"%s\",\"number\":%u",
                  PwmTypeName(it->second.type), it->second.number);
    }
  }
  if (onMs >= 0) s += Format(",\"onMs\":%lld", (long long)onMs);
  s += "}";
  return s;
}

bool IsBusPin(uint8_t pin) { return pin <= 2 || pin == LED_BUILTIN; }

void OnPinChanged(uint8_t pin, uint32_t value, uint32_t range) {
  if (IsBusPin(pin)) return;
  std::string line;
  {
    std::lock_guard<std::mutex> lock(g_pinMutex);
    PinState& state = g_pins[pin];
    if (state.value == value && state.range == range) return;
    int64_t onMs = -1;
    const uint64_t now = sim::NowUs();
    if (state.value == 0 && value != 0) {
      state.onSinceUs = now;
      state.reportedStaysOn = false;
    } else if (state.value != 0 && value == 0) {
      onMs = (int64_t)((now - state.onSinceUs + 500) / 1000);
    }
    state.value = value;
    state.range = range;
    line = PinJson(pin, state, onMs);
  }
  SendLine(line);
}

// A coil, motor or flasher still at full power after a second: either
// nothing bounds it (no maxPulseTime, no hold power), or the host keeps
// asking for it. Whether that is right (a hold winding, a held flipper) is
// for whoever reads it to decide.
void CheckOutputsStayingOn() {
  std::vector<std::string> lines;
  const uint64_t now = sim::NowUs();
  std::lock_guard<std::mutex> lock(g_pinMutex);
  for (auto& entry : g_pins) {
    PinState& state = entry.second;
    if (state.value == 0 || state.reportedStaysOn ||
        now - state.onSinceUs < 1000000)
      continue;
    std::lock_guard<std::mutex> modelLock(g_model.mutex);
    const auto it = g_model.outputs.find(entry.first);
    if (it == g_model.outputs.end()) continue;
    const PwmOutput& o = it->second;
    if (o.type != PWM_TYPE_SOLENOID && o.type != PWM_TYPE_MOTOR &&
        o.type != PWM_TYPE_FLASHER)
      continue;
    if (o.holdPower != 0 && state.value <= o.holdPower) continue;
    state.reportedStaysOn = true;
    lines.push_back(Format(
        "{\"ev\":\"finding\",\"kind\":\"outputStaysOn\",\"pin\":%u,\"number\":%"
        "u,"
        "\"role\":\"%s\",\"maxPulseTime\":%u,\"holdPower\":%u,\"ms\":%llu}",
        entry.first, o.number, PwmTypeName(o.type), o.maxPulse, o.holdPower,
        (unsigned long long)((now - state.onSinceUs) / 1000)));
  }
  for (const auto& line : lines) SendLine(line);
}

// --- WS2812 strings
// -----------------------------------------------------------------

struct Strip {
  std::vector<uint32_t> latest;  // 0xWWRRGGBB per pixel
  std::vector<uint32_t> sent;
  bool dirty = false;
  bool everSent = false;
};

std::mutex g_stripMutex;
std::map<int16_t, Strip> g_strips;

void OnLedShow(int16_t pin, const uint8_t* pixels, uint16_t numBytes, uint8_t r,
               uint8_t g, uint8_t b, uint8_t w) {
  const bool rgbw = w != r;
  const uint16_t step = rgbw ? 4 : 3;
  std::lock_guard<std::mutex> lock(g_stripMutex);
  Strip& strip = g_strips[pin];
  const size_t count = numBytes / step;
  strip.latest.resize(count);
  for (size_t i = 0; i < count; i++) {
    const uint8_t* p = pixels + i * step;
    strip.latest[i] = ((uint32_t)(rgbw ? p[w] : 0) << 24) |
                      ((uint32_t)p[r] << 16) | ((uint32_t)p[g] << 8) | p[b];
  }
  strip.dirty = true;
}

// At most 50 times a second per string: the pixels that changed.
void FlushStrips(bool full) {
  std::vector<std::string> lines;
  {
    std::lock_guard<std::mutex> lock(g_stripMutex);
    for (auto& entry : g_strips) {
      Strip& strip = entry.second;
      if (!strip.dirty && !full) continue;
      const bool all =
          full || !strip.everSent || strip.sent.size() != strip.latest.size();
      std::string s =
          Format("{\"ev\":\"leds\",\"pin\":%d,\"count\":%u,\"pixels\":{",
                 entry.first, (unsigned)strip.latest.size());
      bool first = true;
      for (size_t i = 0; i < strip.latest.size(); i++) {
        if (!all && strip.sent[i] == strip.latest[i]) continue;
        const uint32_t c = strip.latest[i];
        if (c >> 24)
          s += Format("%s\"%u\":\"%08x\"", first ? "" : ",", (unsigned)i, c);
        else
          s += Format("%s\"%u\":\"%06x\"", first ? "" : ",", (unsigned)i,
                      c & 0xFFFFFFu);
        first = false;
      }
      s += "}}";
      strip.sent = strip.latest;
      strip.dirty = false;
      strip.everSent = true;
      if (!first || all) lines.push_back(s);
    }
  }
  for (const auto& line : lines) SendLine(line);
}

// --- Lamp matrix (Out_8x10)
// -----------------------------------------------------------

std::mutex g_lampMutex;
std::map<uint16_t, uint64_t> g_lampLastLitUs;
std::map<uint16_t, bool> g_lampOn;

void OnLampWord(uint32_t pinsHigh) {
  const auto& p = kProfile.lampMatrix;
  const uint64_t now = sim::NowUs();
  std::lock_guard<std::mutex> modelLock(g_model.mutex);
  std::lock_guard<std::mutex> lock(g_lampMutex);
  if (g_model.lampRows > 0) {
    for (const auto& entry : g_model.lampPositions) {
      const uint8_t column = entry.first / g_model.lampRows;
      const uint8_t row = entry.first % g_model.lampRows;
      if (column >= p.columns || row >= p.rows) continue;
      if ((pinsHigh >> p.columnPins[column] & 1u) &&
          (pinsHigh >> p.rowPins[row] & 1u)) {
        g_lampLastLitUs[entry.second] = now;
      }
    }
  }
  for (const auto& entry : g_model.directLamps) {
    if (pinsHigh >> entry.first & 1u) g_lampLastLitUs[entry.second] = now;
  }
}

// A lamp counts as lit when its column slot lit it within the last full scan
// or two (8 columns of 266 us).
void CheckLamps(bool full) {
  std::vector<std::string> lines;
  const uint64_t now = sim::NowUs();
  std::lock_guard<std::mutex> modelLock(g_model.mutex);
  std::lock_guard<std::mutex> lock(g_lampMutex);
  std::vector<uint16_t> numbers;
  for (const auto& e : g_model.lampPositions) numbers.push_back(e.second);
  for (const auto& e : g_model.directLamps) numbers.push_back(e.second);
  for (const uint16_t number : numbers) {
    const auto lit = g_lampLastLitUs.find(number);
    const bool on = lit != g_lampLastLitUs.end() && now - lit->second < 6000;
    bool& was = g_lampOn[number];
    if (on != was || full) {
      was = on;
      lines.push_back(Format("{\"ev\":\"lamp\",\"number\":%u,\"on\":%s}",
                             number, on ? "true" : "false"));
    }
  }
  for (const auto& line : lines) SendLine(line);
}

// --- Commands
// -----------------------------------------------------------------------

// The value of "key" in a flat JSON object, as text; empty when absent.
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
  size_t end = at;
  while (end < line.size() && line[end] != ',' && line[end] != '}' &&
         line[end] != ' ')
    end++;
  return line.substr(at, end - at);
}

// Closes or opens a switch by number. Returns false when this board was not
// told about it.
bool SetSwitch(uint16_t number, bool closed) {
  // Looked up under the model's lock, set outside it: setting an input runs
  // the PIO at once, and its outputs reach the model again (the lamp matrix).
  int port = -1, position = -1;
  {
    std::lock_guard<std::mutex> lock(g_model.mutex);
    const auto p = g_model.switchPorts.find(number);
    if (p != g_model.switchPorts.end()) port = p->second;
    const auto m = g_model.matrixPositions.find(number);
    if (m != g_model.matrixPositions.end()) position = m->second;
  }
  // Reported before the input changes, so the switch comes first in the
  // simulator's order (seq) and what follows from it after.
  if (port >= 0) {
    SendLine(
        Format("{\"ev\":\"switch\",\"number\":%u,\"closed\":%s,\"pin\":%d}",
               number, closed ? "true" : "false", port));
    sim::SetInputLevel((uint8_t)port,
                       kProfile.inputsActiveHigh ? closed : !closed);
    return true;
  }
  if (position >= 0) {
    SendLine(Format(
        "{\"ev\":\"switch\",\"number\":%u,\"closed\":%s,\"position\":%d}",
        number, closed ? "true" : "false", position));
    sim::SetMatrixClosed((uint8_t)position, closed);
    return true;
  }
  return false;
}

void Snapshot() {
  {
    std::lock_guard<std::mutex> lock(g_model.mutex);
    SendLine(g_model.wiringJson());
  }
  std::vector<std::string> lines;
  {
    std::lock_guard<std::mutex> lock(g_pinMutex);
    for (const auto& e : g_pins)
      lines.push_back(PinJson(e.first, e.second, -1));
  }
  for (const auto& line : lines) SendLine(line);
  FlushStrips(true);
  CheckLamps(true);
}

void HandleCommand(const std::string& line) {
  const std::string cmd = JsonValue(line, "cmd");
  if (cmd == "switch") {
    const uint16_t number = (uint16_t)atoi(JsonValue(line, "number").c_str());
    const std::string pulse = JsonValue(line, "pulseMs");
    if (!pulse.empty()) {
      const int ms = atoi(pulse.c_str());
      if (!SetSwitch(number, true)) return;
      std::thread([number, ms] {
        // A short pulse is timed by spinning: a sleep can overrun a few
        // milliseconds on a busy host, and a glitch shorter than a debounce
        // window must stay that short.
        const uint64_t end = sim::NowUs() + (uint64_t)ms * 1000u;
        if (ms > 20)
          std::this_thread::sleep_for(std::chrono::milliseconds(ms - 5));
        while (sim::NowUs() < end) {
        }
        SetSwitch(number, false);
      }).detach();
      return;
    }
    SetSwitch(number, JsonValue(line, "closed") == "true");
  } else if (cmd == "pin") {
    sim::SetInputLevel((uint8_t)atoi(JsonValue(line, "pin").c_str()),
                       JsonValue(line, "high") == "true");
  } else if (cmd == "diodes") {
    sim::SetDiodes(JsonValue(line, "on") != "false");
  } else if (cmd == "snapshot") {
    Snapshot();
  }
}

void ReadCommands() {
  std::string pending;
  char buffer[4096];
  for (;;) {
    const long n = simboard::Read(g_ctlFd, buffer, sizeof(buffer));
    if (n <= 0) {
      if (n < 0 && simboard::Interrupted()) continue;
      std::_Exit(0);
    }
    pending.append(buffer, (size_t)n);
    size_t eol;
    while ((eol = pending.find('\n')) != std::string::npos) {
      HandleCommand(pending.substr(0, eol));
      pending.erase(0, eol + 1);
    }
  }
}

void ReadBus() {
  uint8_t buffer[1024];
  for (;;) {
    const long n = simboard::Read(g_busFd, buffer, sizeof(buffer));
    if (n <= 0) {
      if (n < 0 && simboard::Interrupted()) continue;
      std::_Exit(0);
    }
    sim::BusReceive(buffer, (size_t)n);
  }
}

void WriteBus(const uint8_t* data, size_t size) {
  while (size > 0) {
    const long n = simboard::Write(g_busFd, data, size);
    if (n <= 0) {
      if (n < 0 && simboard::Interrupted()) continue;
      std::_Exit(0);
    }
    data += n;
    size -= (size_t)n;
  }
}

void Tick() {
  sim::SetCore(0);
  uint32_t passes = 0;
  uint32_t lastDropped = 0;
  for (;;) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    sim::PioTick();
    passes++;
    if (passes % 5 == 0) CheckLamps(false);
    if (passes % 20 == 0) FlushStrips(false);
    // What the board was told, soon after: the simulator routes switches by
    // it, and a switch pressed right after configuring must find its board.
    if (passes % 10 == 0) {
      std::lock_guard<std::mutex> lock(g_model.mutex);
      if (g_model.wiringDirty) {
        g_model.wiringDirty = false;
        SendLine(g_model.wiringJson());
      }
    }
    if (passes % 100 == 0) {
      // The bus process is gone: nothing reads or feeds this board any more.
      // EOF on the bus and control sockets ends it first; this is for a
      // socket something else still holds open.
      if (simboard::ParentGone()) std::_Exit(0);
      CheckOutputsStayingOn();
      const uint32_t dropped = sim::BusRxDropped();
      if (dropped != lastDropped) {
        SendLine(Format(
            "{\"ev\":\"finding\",\"kind\":\"uartOverflow\",\"bytes\":%u}",
            dropped - lastDropped));
        lastDropped = dropped;
      }
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  simboard::Init();
  bool haveBus = false;
  bool haveCtl = false;
  bool watchdogCaused = false;
  bool pioMode = false;
  bool diodes = true;
  uint32_t scratch3 = 0;
  uint32_t chipReset = VREG_AND_CHIP_RESET_CHIP_RESET_HAD_POR_BITS;
  for (int i = 1; i < argc; i++) {
    const std::string arg = argv[i];
    const char* value = i + 1 < argc ? argv[i + 1] : "0";
    if (arg == "--address")
      g_address = (uint8_t)atoi(value), i++;
    else if (arg == "--bus-fd")
      haveBus = simboard::Parse(value, &g_busFd), i++;
    else if (arg == "--ctl-fd")
      haveCtl = simboard::Parse(value, &g_ctlFd), i++;
    else if (arg == "--watchdog-reboot")
      watchdogCaused = true, scratch3 = (uint32_t)strtoul(value, nullptr, 0),
      chipReset = 0, i++;
    else if (arg == "--pio")
      pioMode = true;
    else if (arg == "--no-diodes")
      diodes = false;
    else if (arg == "--run-reset")
      chipReset = VREG_AND_CHIP_RESET_CHIP_RESET_HAD_RUN_BITS;
  }
  if (!haveBus || !haveCtl) {
    fprintf(stderr, "%s is started by ppuc-io-sim, not by hand.\n", argv[0]);
    return 2;
  }
  sim::Hooks hooks;
  hooks.busTx = WriteBus;
  hooks.pinChanged = OnPinChanged;
  hooks.ledShow = OnLedShow;
  hooks.lampWord = OnLampWord;
  hooks.reboot = [](uint32_t scratch, bool byWatchdog, const char* why) {
    SendLine(Format(
        "{\"ev\":\"reboot\",\"scratch\":%u,\"watchdog\":%s,\"why\":\"%s\"}",
        scratch, byWatchdog ? "true" : "false", why));
  };
  sim::Install(hooks);
  sim::SetBoardAddress(g_address);
  sim::SetResetState(watchdogCaused, scratch3, chipReset);
  sim::SetPioMode(pioMode);
  sim::SetDiodes(diodes);
  sim::SetCore(0);
  // Every switch starts open: pulled up where a closed switch pulls the input
  // low, low on a board whose inputs read high while closed (Opto_16).
  for (uint8_t pin = 0; pin < 32; pin++)
    sim::SetInputLevel(pin, !kProfile.inputsActiveHigh);

  ioBoardController.eventDispatcher()->addListener(&g_model,
                                                   EVENT_CONFIGURATION);
  ioBoardController.eventDispatcher()->addListener(&g_model, EVENT_ERROR);
  ioBoardController.eventDispatcher()->addListener(&g_model, EVENT_RESTART);
  ioBoardController.eventDispatcher()->addListener(&g_model, EVENT_RESET);
  ioBoardController.eventDispatcher()->addListener(&g_model, EVENT_RUN);

  SendLine(Format(
      "{\"ev\":\"board\",\"address\":%u,\"type\":\"%s\",\"fw\":\"%d.%d.%d\","
      "\"pio\":\"%s\",\"diodes\":%s}",
      g_address, ppuc::v2::BoardTypeName(PPUC_BOARD_TYPE),
      FIRMWARE_VERSION_MAJOR, FIRMWARE_VERSION_MINOR, FIRMWARE_VERSION_PATCH,
      pioMode ? "interpreter" : "fifo", diodes ? "true" : "false"));

  std::thread(ReadBus).detach();
  std::thread(ReadCommands).detach();
  std::thread(Tick).detach();

  setup();
  for (;;) {
    loop();
    // A pass of the main loop takes microseconds on the chip and nothing is
    // gained by spinning here: wait for the bus, but no longer than a pulse
    // boundary may be late.
    sim::WaitForBusBytes(200);
  }
}
