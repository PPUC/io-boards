#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ppuc {
namespace v2 {

// The ADM3483's rated maximum. Its slew-rate limiting is what keeps the bus
// clean next to coils, and it also caps the rate: there is no headroom above
// this without changing the transceiver. 250000 divides exactly from both the
// RP2040's 125 MHz peripheral clock and the Pi's 48 MHz UART clock, so neither
// side carries a baud-rate error. Boards on firmware before 0.4.0 run at 115200
// and cannot be reached at this rate, not even to update them over the bus:
// they are flashed over USB once.
constexpr uint32_t kBaudRate = 250000;

constexpr uint8_t kSyncByte = 0xA5;
constexpr uint8_t kNoBoard = 0xFF;
constexpr uint8_t kMaxBoards = 8;
constexpr uint8_t kGiStrings = 5;
constexpr uint8_t kMaxGiLevel = 8;
constexpr uint8_t kGiLevelBits = 4;

// Bitmaps are indexed by global device number: bit N => device number N.
// Runtime counts are configured per game and announced with SetupFrame.
constexpr uint16_t kDefaultCoilBits = 24;
constexpr uint16_t kDefaultLampBits = 64;
constexpr uint16_t kDefaultSwitchBits = 64;
constexpr uint16_t kMaxCoilBits = 64;
constexpr uint16_t kMaxLampBits = 256;
constexpr uint16_t kMaxSwitchBits = 256;

constexpr size_t BitsToBytes(uint16_t bits) { return (bits + 7u) / 8u; }

constexpr size_t kDefaultCoilBytes = BitsToBytes(kDefaultCoilBits);
constexpr size_t kDefaultLampBytes = BitsToBytes(kDefaultLampBits);
constexpr size_t kDefaultSwitchBytes = BitsToBytes(kDefaultSwitchBits);
constexpr size_t kMaxCoilBytes = BitsToBytes(kMaxCoilBits);
constexpr size_t kMaxLampBytes = BitsToBytes(kMaxLampBits);
constexpr size_t kMaxSwitchBytes = BitsToBytes(kMaxSwitchBits);
constexpr size_t kGiBytes = (kGiStrings * kGiLevelBits + 7u) / 8u;

constexpr size_t kHeaderBytes = 5;
constexpr size_t kCrcBytes = 2;

enum FrameType : uint8_t {
  kFrameOutputState = 0x01,
  kFrameSwitchState = 0x02,
  kFrameHeartbeat = 0x03,
  kFrameError = 0x04,
  kFrameSetup = 0x05,
  kFrameMapping = 0x06,
  kFrameReset = 0x07,
  kFrameConfig = 0x08,
  kFrameSwitchNoChange = 0x09,
  kFrameConfigAck = 0x0A,
  kFrameRestart = 0x0B,
  kFrameTrigger = 0x0C,
  kFrameSwitchRefresh = 0x0D,
  // Envelope for board administration: version reporting, run-mode selection
  // and, later, firmware transfer.
  //
  // One type rather than one per message, because the type field is the low
  // nibble of typeAndFlags and only 0x0E and 0x0F were left. Administration
  // needs more messages than that, so the command lives in the payload and
  // 0x0F stays available. Reusing this framing also means administration
  // inherits the CRC, sequence, epoch and parser rather than duplicating them.
  kFrameAdmin = 0x0E,
};

// Sub-commands carried in AdminPayload.command.
enum AdminCommand : uint8_t {
  kAdminVersionQuery = 0x01,   // host -> board
  kAdminVersionReport = 0x02,  // board -> host
  kAdminUpdateBegin = 0x03,    // host -> board: image size and CRC
  kAdminUpdateBeginAck = 0x04, // board -> host: staging ready, or refused
  kAdminUpdateChunk = 0x05,    // host -> board: offset + image bytes
  kAdminUpdateChunkAck = 0x06, // board -> host: offset accepted, or error
  kAdminUpdateCommit = 0x07,   // host -> board: verify and install
  kAdminUpdateResult = 0x08,   // board -> host: outcome
  kAdminStatsQuery = 0x09,     // host -> board: ask for transport counters
  kAdminStatsReport = 0x0A,    // board -> host: transport counters
  kAdminDiagnosticsQuery = 0x0B,   // host -> board: ask for the board's diagnostics
  kAdminDiagnosticsReport = 0x0C,  // board -> host: kDiagnosticsFieldCount counters
  // host -> boards: the color program of one GI string. Not administration but
  // runtime, and the one admin command that is gated on the session and may be
  // broadcast (boardId kNoBoard). Never answered. Since firmware 0.5.9.
  kAdminGiProgram = 0x0D,
  // host -> boards: the color of one lamp's LEDs, or back to the configured
  // one. Runtime like kAdminGiProgram: gated on the session, broadcast, never
  // answered. Since firmware 0.5.11.
  kAdminLampColor = 0x0E,
};

// Why a board refused, or how an update ended. Reported rather than inferred
// from silence, so a refusal is distinguishable from a board that is simply
// not answering.
enum AdminUpdateStatus : uint8_t {
  kUpdateOk = 0x00,
  kUpdateBusy = 0x01,           // an update is already in progress
  kUpdateTooLarge = 0x02,       // image will not fit the staging area
  kUpdateBadOffset = 0x03,      // chunk arrived out of order or out of range
  kUpdateCrcMismatch = 0x04,    // staged image does not match the announced CRC
  kUpdateNotStaged = 0x05,      // commit without a complete transfer
  kUpdateWriteFailed = 0x06,    // flash refused the write
  kUpdateUnsupported = 0x07,    // this board cannot self-update
};

// One chunk carries exactly one UF2 block's payload, which is what the image
// is made of, so no repacking is needed on either side.
constexpr size_t kAdminChunkBytes = 256;

// Version of the administration contract itself, independent of the frame
// format. A board reports it so a host can tell what it is able to ask for.
constexpr uint8_t kAdminProtocolMajor = 1;
constexpr uint8_t kAdminProtocolMinor = 0;

// Which board this firmware is built for.
//
// On the wire because firmware is board-specific: the same GPIO is a coil
// output on one board and an input on another, so an image flashed to the
// wrong type does not merely misbehave, it drives outputs into inputs. A
// board reports its type so the host can refuse the mismatch rather than
// discover it electrically.
//
// Values are on the wire and must not be renumbered. Names match the
// PlatformIO environments and the CI artefact names, which is also how images
// are matched to boards on disk.
enum BoardType : uint8_t {
  kBoardTypeUnknown = 0x00,
  kBoardTypeIo16_8_1 = 0x01,     // IO_16_8_1
  kBoardTypeIo16x8Matrix = 0x02, // IO_16x8_matrix
  kBoardTypeOut8x10 = 0x03,      // Out_8x10
  kBoardTypeOpto16 = 0x04,       // Opto_16
};

// Canonical name for a board type, or nullptr if unknown. One definition so
// firmware filenames, config-tool board names and the wire value cannot drift
// apart.
constexpr const char* BoardTypeName(uint8_t type) {
  switch (type) {
    case kBoardTypeIo16_8_1: return "IO_16_8_1";
    case kBoardTypeIo16x8Matrix: return "IO_16x8_matrix";
    case kBoardTypeOut8x10: return "Out_8x10";
    case kBoardTypeOpto16: return "Opto_16";
    default: return nullptr;
  }
}

// Inverse of BoardTypeName. Returns kBoardTypeUnknown for anything unrecognised
// rather than guessing, so an unfamiliar filename cannot be flashed to
// whatever happens to be on the bus.
constexpr uint8_t BoardTypeFromName(const char* name) {
  if (name == nullptr) {
    return kBoardTypeUnknown;
  }
  for (uint8_t type = kBoardTypeIo16_8_1; type <= kBoardTypeOpto16; ++type) {
    const char* candidate = BoardTypeName(type);
    if (candidate == nullptr) {
      continue;
    }
    const char* a = candidate;
    const char* b = name;
    while (*a != '\0' && *a == *b) {
      ++a;
      ++b;
    }
    if (*a == '\0' && *b == '\0') {
      return type;
    }
  }
  return kBoardTypeUnknown;
}

// Whether firmware for this board type has ever been exercised on the real
// hardware.
//
// Here rather than in the firmware's own board table because the host is what
// acts on it: it decides whether to push an image at a board unattended. The
// hazard is the same one that puts board type on the wire in the first place -
// a pin that is an output on one board is an input on another, and a pin
// configuration nobody has checked against a real board can drive an output
// into an input. A person flashing over USB has accepted that; an update that
// happens on its own while the machine boots has not.
//
// Flip an entry when the board's outputs have actually been driven correctly,
// or for a board that only reads, its inputs read correctly - not when its
// firmware compiles or when it first answers on the bus.
constexpr bool BoardTypeValidatedOnHardware(uint8_t type) {
  switch (type) {
    case kBoardTypeIo16_8_1: return true;
    // Read its optos and drove a WS2812 string in a machine, and took 0.3.4 over
    // RS485 from 0.3.3.
    case kBoardTypeOpto16: return true;
    // Neither output stage exists in the firmware yet, and the pin maps are
    // transcribed but unverified. See STABILIZATION_PLAN 4.8 in ppuc.
    case kBoardTypeIo16x8Matrix: return false;
    case kBoardTypeOut8x10: return false;
    default: return false;
  }
}

// What a board is willing to do, reported in a version report.
enum AdminCapability : uint8_t {
  kAdminCapabilityVersionReport = 0x01,
  kAdminCapabilityFirmwareUpdate = 0x02,
};

enum MappingDomain : uint8_t {
  kDomainCoil = 0x01,
  kDomainLamp = 0x02,
  kDomainSwitch = 0x03,
};

enum FrameFlag : uint8_t {
  kFlagNone = 0x00,
  kFlagKeyframe = 0x10,
  kFlagDelta = 0x20,
  kFlagError = 0x80,
};

enum SwitchStatusFlag : uint8_t {
  kStatusInSync = 0x01,
  kStatusNeedsSetup = 0x02,
  kStatusMappingIncomplete = 0x04,
  kStatusSequenceGap = 0x08,
  kStatusParserResynced = 0x10,
  kStatusSwitchOverflow = 0x20,
};

enum ConfigAckStatus : uint8_t {
  kConfigAckAccepted = 0x00,
  kConfigAckRejected = 0x01,
};

struct FrameHeader {
  uint8_t sync;
  uint8_t typeAndFlags;
  uint8_t nextBoard;
  uint8_t sequence;
  uint8_t epoch;
};

struct SetupPayload {
  uint16_t coilBits;
  uint16_t lampBits;
  uint16_t switchBits;
};

struct MappingPayload {
  uint8_t domain;
  uint8_t reserved;
  uint16_t index;
  uint16_t number;
};

struct ConfigPayload {
  uint8_t boardId;
  uint8_t topic;
  uint8_t index;
  uint8_t key;
  uint32_t value;
};

struct OutputPayload {
  // Only first BitsToBytes(coilBits/lampBits) bytes are used at runtime.
  uint8_t coils[kMaxCoilBytes];
  uint8_t lamps[kMaxLampBytes];
  uint8_t gi[kGiBytes];
};

struct ConfigAckPayload {
  uint8_t boardId;
  uint8_t topic;
  uint8_t index;
  uint8_t key;
  uint8_t status;
  uint8_t reserved[3];
};

struct SwitchPayload {
  uint8_t epochSeen;
  uint8_t lastHostSequenceSeen;
  uint8_t statusFlags;
  uint8_t reserved;
  // Only first BitsToBytes(switchBits) bytes are used at runtime.
  uint8_t switches[kMaxSwitchBytes];
};

// Administration envelope.
//
// boardId is explicit rather than inferred from token order: administration
// happens before and outside the switch chain, where there is no token to
// infer from. A board answers only when the id matches its own, so a host that
// polls one board at a time cannot cause two boards to reply at once.
constexpr size_t kAdminDataBytes = 12;
struct AdminPayload {
  uint8_t command;
  uint8_t boardId;
  uint8_t data[kAdminDataBytes];
};

struct TriggerPayload {
  uint8_t source;
  uint8_t numberHi;
  uint8_t numberLow;
  uint8_t value;
};

struct SetupFrame {
  FrameHeader header;
  SetupPayload payload;
  uint16_t crc;
};

struct MappingFrame {
  FrameHeader header;
  MappingPayload payload;
  uint16_t crc;
};

struct ConfigFrame {
  FrameHeader header;
  ConfigPayload payload;
  uint16_t crc;
};

struct OutputStateFrame {
  FrameHeader header;
  OutputPayload payload;
  uint16_t crc;
};

struct ConfigAckFrame {
  FrameHeader header;
  ConfigAckPayload payload;
  uint16_t crc;
};

struct SwitchStateFrame {
  FrameHeader header;
  SwitchPayload payload;
  uint16_t crc;
};

struct TriggerFrame {
  FrameHeader header;
  TriggerPayload payload;
  uint16_t crc;
};

constexpr size_t kSetupPayloadBytes = sizeof(SetupPayload);
constexpr size_t kMappingPayloadBytes = sizeof(MappingPayload);
constexpr size_t kConfigPayloadBytes = sizeof(ConfigPayload);
constexpr size_t kOutputPayloadBytes = sizeof(OutputPayload);
constexpr size_t kConfigAckPayloadBytes = sizeof(ConfigAckPayload);
constexpr size_t kSwitchPayloadBytes = sizeof(SwitchPayload);
constexpr size_t kTriggerPayloadBytes = sizeof(TriggerPayload);
constexpr size_t kAdminPayloadBytes = sizeof(AdminPayload);
constexpr size_t kSwitchStatusBytes = 4;
constexpr size_t kResetFrameBytes = kHeaderBytes + kCrcBytes;
constexpr size_t kRestartFrameBytes = kHeaderBytes + kCrcBytes;
constexpr size_t kSwitchRefreshFrameBytes = kHeaderBytes + kCrcBytes;
constexpr size_t kSetupFrameBytes = kHeaderBytes + kSetupPayloadBytes + kCrcBytes;
constexpr size_t kMappingFrameBytes = kHeaderBytes + kMappingPayloadBytes + kCrcBytes;
constexpr size_t kConfigFrameBytes = kHeaderBytes + kConfigPayloadBytes + kCrcBytes;
constexpr size_t kOutputFrameBytes = kHeaderBytes + kOutputPayloadBytes + kCrcBytes;
constexpr size_t kConfigAckFrameBytes = kHeaderBytes + kConfigAckPayloadBytes + kCrcBytes;
constexpr size_t kSwitchFrameBytes = kHeaderBytes + kSwitchPayloadBytes + kCrcBytes;
constexpr size_t kTriggerFrameBytes = kHeaderBytes + kTriggerPayloadBytes + kCrcBytes;
constexpr size_t kAdminFrameBytes = kHeaderBytes + kAdminPayloadBytes + kCrcBytes;

// The wire format is deliberately assembled byte at a time, never by copying a
// struct, so that host endianness, struct padding and alignment cannot affect
// it. The structs above describe the layout for readers; they are not
// serialized.
//
// The frame size constants are nevertheless derived from sizeof() on those
// structs. If a compiler or ABI padded one, the frame *length* would change
// while the layout did not, and frames would go out the wrong size. These
// assertions pin the sizes to their wire values so that fails at compile time
// on the offending platform rather than silently on the bus.
static_assert(sizeof(FrameHeader) == 5, "FrameHeader must be 5 bytes on the wire");
static_assert(kSetupPayloadBytes == 6, "SetupPayload must be 6 bytes on the wire");
static_assert(kMappingPayloadBytes == 6, "MappingPayload must be 6 bytes on the wire");
static_assert(kConfigPayloadBytes == 8, "ConfigPayload must be 8 bytes on the wire");
static_assert(kConfigAckPayloadBytes == 8, "ConfigAckPayload must be 8 bytes on the wire");
static_assert(kTriggerPayloadBytes == 4, "TriggerPayload must be 4 bytes on the wire");
static_assert(kAdminPayloadBytes == 14, "AdminPayload must be 14 bytes on the wire");
static_assert(kSwitchStatusBytes == 4, "the switch status prefix is 4 bytes on the wire");
static_assert(kGiBytes == 3, "5 GI strings at 4 bits each pack into 3 bytes");

struct RuntimeConfig {
  uint16_t coilBits = kDefaultCoilBits;
  uint16_t lampBits = kDefaultLampBits;
  uint16_t switchBits = kDefaultSwitchBits;
};

inline bool IsValidRuntimeConfig(const RuntimeConfig& cfg) {
  return cfg.coilBits > 0 && cfg.coilBits <= kMaxCoilBits && cfg.lampBits > 0 &&
         cfg.lampBits <= kMaxLampBits && cfg.switchBits > 0 &&
         cfg.switchBits <= kMaxSwitchBits;
}

inline size_t OutputPayloadBytes(const RuntimeConfig& cfg) {
  return BitsToBytes(cfg.coilBits) + BitsToBytes(cfg.lampBits) + kGiBytes;
}

inline size_t SwitchPayloadBytes(const RuntimeConfig& cfg) {
  return kSwitchStatusBytes + BitsToBytes(cfg.switchBits);
}

inline size_t SwitchNoChangePayloadBytes() { return kSwitchStatusBytes; }

inline size_t SwitchNoChangeFrameBytes() {
  return kHeaderBytes + SwitchNoChangePayloadBytes() + kCrcBytes;
}

inline size_t OutputFrameBytes(const RuntimeConfig& cfg) {
  return kHeaderBytes + OutputPayloadBytes(cfg) + kCrcBytes;
}

inline size_t SwitchFrameBytes(const RuntimeConfig& cfg) {
  return kHeaderBytes + SwitchPayloadBytes(cfg) + kCrcBytes;
}

inline uint16_t Crc16Ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x8000) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

inline uint8_t ComposeTypeAndFlags(FrameType type, uint8_t flags) {
  return static_cast<uint8_t>(static_cast<uint8_t>(type) | flags);
}

inline FrameType ExtractType(uint8_t typeAndFlags) {
  return static_cast<FrameType>(typeAndFlags & 0x0F);
}

inline uint8_t ExtractFlags(uint8_t typeAndFlags) {
  return static_cast<uint8_t>(typeAndFlags & 0xF0);
}

inline bool IsValidBoard(uint8_t board) {
  return board == kNoBoard || board < kMaxBoards;
}

inline void SetBitmapBit(uint8_t* bitmap, uint16_t number, bool on) {
  const uint16_t byteIndex = number / 8u;
  const uint8_t bitMask = static_cast<uint8_t>(1u << (number % 8u));
  if (on) {
    bitmap[byteIndex] |= bitMask;
  } else {
    bitmap[byteIndex] &= static_cast<uint8_t>(~bitMask);
  }
}

inline bool GetBitmapBit(const uint8_t* bitmap, uint16_t number) {
  const uint16_t byteIndex = number / 8u;
  const uint8_t bitMask = static_cast<uint8_t>(1u << (number % 8u));
  return (bitmap[byteIndex] & bitMask) != 0;
}

inline uint8_t ClampGiLevel(uint8_t level) {
  return level > kMaxGiLevel ? kMaxGiLevel : level;
}

inline void SetPackedNibble(uint8_t* data, uint8_t index, uint8_t value) {
  const uint8_t clampedValue = static_cast<uint8_t>(value & 0x0F);
  const uint8_t byteIndex = index / 2u;
  if ((index & 1u) == 0) {
    data[byteIndex] =
        static_cast<uint8_t>((data[byteIndex] & 0x0F) | (clampedValue << 4));
  } else {
    data[byteIndex] =
        static_cast<uint8_t>((data[byteIndex] & 0xF0) | clampedValue);
  }
}

// ---------------------------------------------------------------------------
// Wire codec
// ---------------------------------------------------------------------------
//
// Every multi-byte field on the bus is big-endian, and until now both sides
// open-coded that: libppuc shifted bytes into a buffer by hand, the firmware
// reassembled them with word() by hand. Two hand-written implementations of one
// format is exactly where drift happens, and no test could catch the two
// disagreeing because neither shared any code.
//
// These helpers are the single definition. They are header-only and operate on
// caller-provided buffers, so they add no allocation, no linkage and nothing
// the RP2040 cannot afford.
//
// Layout, for reference:
//   [0] sync  [1] typeAndFlags  [2] nextBoard  [3] sequence  [4] epoch
//   [5..]     payload
//   [last-1], [last]  CRC-16/CCITT over header + payload, big-endian

inline void WriteU16(uint8_t* p, uint16_t value) {
  p[0] = static_cast<uint8_t>((value >> 8) & 0xFF);
  p[1] = static_cast<uint8_t>(value & 0xFF);
}

inline uint16_t ReadU16(const uint8_t* p) {
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline void WriteU32(uint8_t* p, uint32_t value) {
  p[0] = static_cast<uint8_t>((value >> 24) & 0xFF);
  p[1] = static_cast<uint8_t>((value >> 16) & 0xFF);
  p[2] = static_cast<uint8_t>((value >> 8) & 0xFF);
  p[3] = static_cast<uint8_t>(value & 0xFF);
}

inline uint32_t ReadU32(const uint8_t* p) {
  return (static_cast<uint32_t>(p[0]) << 24) |
         (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

inline void WriteHeader(uint8_t* frame, FrameType type, uint8_t flags,
                        uint8_t nextBoard, uint8_t sequence, uint8_t epoch) {
  frame[0] = kSyncByte;
  frame[1] = ComposeTypeAndFlags(type, flags);
  frame[2] = nextBoard;
  frame[3] = sequence;
  frame[4] = epoch;
}

// Returns false when the sync byte is wrong, which is the caller's cue to
// resynchronise rather than trust the rest of the buffer.
inline bool ReadHeader(const uint8_t* frame, FrameHeader& out) {
  if (frame[0] != kSyncByte) {
    return false;
  }
  out.sync = frame[0];
  out.typeAndFlags = frame[1];
  out.nextBoard = frame[2];
  out.sequence = frame[3];
  out.epoch = frame[4];
  return true;
}

// Appends the CRC over header + payload. Returns the total frame length, so a
// caller can write `const size_t len = AppendCrc(buf, kHeaderBytes + payload);`
inline size_t AppendCrc(uint8_t* frame, size_t headerAndPayloadBytes) {
  const uint16_t crc = Crc16Ccitt(frame, headerAndPayloadBytes);
  WriteU16(frame + headerAndPayloadBytes, crc);
  return headerAndPayloadBytes + kCrcBytes;
}

// Verifies a complete frame, CRC included. `totalBytes` counts the CRC.
inline bool VerifyCrc(const uint8_t* frame, size_t totalBytes) {
  if (totalBytes < kHeaderBytes + kCrcBytes) {
    return false;
  }
  const size_t bodyBytes = totalBytes - kCrcBytes;
  return ReadU16(frame + bodyBytes) == Crc16Ccitt(frame, bodyBytes);
}

// --- payloads with multi-byte fields ---------------------------------------

inline void WriteSetupPayload(uint8_t* payload, const RuntimeConfig& cfg) {
  WriteU16(payload, cfg.coilBits);
  WriteU16(payload + 2, cfg.lampBits);
  WriteU16(payload + 4, cfg.switchBits);
}

inline void ReadSetupPayload(const uint8_t* payload, RuntimeConfig& cfg) {
  cfg.coilBits = ReadU16(payload);
  cfg.lampBits = ReadU16(payload + 2);
  cfg.switchBits = ReadU16(payload + 4);
}

inline void WriteMappingPayload(uint8_t* payload, uint8_t domain, uint16_t index,
                                uint16_t number) {
  payload[0] = domain;
  payload[1] = 0;  // reserved
  WriteU16(payload + 2, index);
  WriteU16(payload + 4, number);
}

inline void ReadMappingPayload(const uint8_t* payload, uint8_t& domain,
                               uint16_t& index, uint16_t& number) {
  domain = payload[0];
  index = ReadU16(payload + 2);
  number = ReadU16(payload + 4);
}

inline void WriteConfigPayload(uint8_t* payload, uint8_t boardId, uint8_t topic,
                               uint8_t index, uint8_t key, uint32_t value) {
  payload[0] = boardId;
  payload[1] = topic;
  payload[2] = index;
  payload[3] = key;
  WriteU32(payload + 4, value);
}

inline void ReadConfigPayload(const uint8_t* payload, uint8_t& boardId,
                              uint8_t& topic, uint8_t& index, uint8_t& key,
                              uint32_t& value) {
  boardId = payload[0];
  topic = payload[1];
  index = payload[2];
  key = payload[3];
  value = ReadU32(payload + 4);
}

// --- whole-frame builders ---------------------------------------------------
// Each returns the total frame length including CRC.

inline size_t BuildSetupFrame(uint8_t* frame, uint8_t nextBoard,
                              uint8_t sequence, uint8_t epoch,
                              const RuntimeConfig& cfg) {
  WriteHeader(frame, kFrameSetup, kFlagKeyframe, nextBoard, sequence, epoch);
  WriteSetupPayload(frame + kHeaderBytes, cfg);
  return AppendCrc(frame, kHeaderBytes + kSetupPayloadBytes);
}

inline size_t BuildMappingFrame(uint8_t* frame, uint8_t nextBoard,
                                uint8_t sequence, uint8_t epoch, uint8_t domain,
                                uint16_t index, uint16_t number) {
  WriteHeader(frame, kFrameMapping, kFlagKeyframe, nextBoard, sequence, epoch);
  WriteMappingPayload(frame + kHeaderBytes, domain, index, number);
  return AppendCrc(frame, kHeaderBytes + kMappingPayloadBytes);
}

inline size_t BuildConfigFrame(uint8_t* frame, uint8_t nextBoard,
                               uint8_t sequence, uint8_t epoch, uint8_t boardId,
                               uint8_t topic, uint8_t index, uint8_t key,
                               uint32_t value) {
  WriteHeader(frame, kFrameConfig, kFlagKeyframe, nextBoard, sequence, epoch);
  WriteConfigPayload(frame + kHeaderBytes, boardId, topic, index, key, value);
  return AppendCrc(frame, kHeaderBytes + kConfigPayloadBytes);
}

inline void WriteConfigAckPayload(uint8_t* payload, uint8_t boardId,
                                  uint8_t topic, uint8_t index, uint8_t key,
                                  uint8_t status) {
  payload[0] = boardId;
  payload[1] = topic;
  payload[2] = index;
  payload[3] = key;
  payload[4] = status;
  payload[5] = 0;  // reserved
  payload[6] = 0;
  payload[7] = 0;
}

inline void ReadConfigAckPayload(const uint8_t* payload, uint8_t& boardId,
                                 uint8_t& topic, uint8_t& index, uint8_t& key,
                                 uint8_t& status) {
  boardId = payload[0];
  topic = payload[1];
  index = payload[2];
  key = payload[3];
  status = payload[4];
}

inline size_t BuildConfigAckFrame(uint8_t* frame, uint8_t nextBoard,
                                  uint8_t sequence, uint8_t epoch,
                                  uint8_t boardId, uint8_t topic, uint8_t index,
                                  uint8_t key, uint8_t status) {
  WriteHeader(frame, kFrameConfigAck, kFlagNone, nextBoard, sequence, epoch);
  WriteConfigAckPayload(frame + kHeaderBytes, boardId, topic, index, key,
                        status);
  return AppendCrc(frame, kHeaderBytes + kConfigAckPayloadBytes);
}

inline void WriteAdminPayload(uint8_t* payload, uint8_t command,
                              uint8_t boardId, const uint8_t* data) {
  payload[0] = command;
  payload[1] = boardId;
  for (size_t i = 0; i < kAdminDataBytes; ++i) {
    payload[2 + i] = data ? data[i] : 0;
  }
}

inline void ReadAdminPayload(const uint8_t* payload, uint8_t& command,
                             uint8_t& boardId, uint8_t* data) {
  command = payload[0];
  boardId = payload[1];
  if (data) {
    for (size_t i = 0; i < kAdminDataBytes; ++i) {
      data[i] = payload[2 + i];
    }
  }
}

inline size_t BuildAdminFrame(uint8_t* frame, uint8_t command, uint8_t boardId,
                              uint8_t nextBoard, uint8_t sequence,
                              uint8_t epoch, const uint8_t* data) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, nextBoard, sequence, epoch);
  WriteAdminPayload(frame + kHeaderBytes, command, boardId, data);
  return AppendCrc(frame, kHeaderBytes + kAdminPayloadBytes);
}

// Layout of the data area for kAdminVersionReport. Named so both sides index
// it the same way rather than each counting offsets by hand.
enum AdminVersionField : uint8_t {
  kAdminVersionFirmwareMajor = 0,
  kAdminVersionFirmwareMinor = 1,
  kAdminVersionFirmwarePatch = 2,
  kAdminVersionProtocolMajor = 3,
  kAdminVersionProtocolMinor = 4,
  kAdminVersionCapabilities = 5,
  kAdminVersionBoardType = 6,
  // 7 reserved
  // 8..11: build id, big-endian.
  //
  // Which build this is, as opposed to which version it calls itself. The
  // firmware version is maintained by hand and does not move between
  // snapshots, so two materially different images routinely claim the same
  // version - which makes "is the board out of date" unanswerable from the
  // version alone. The build id is the io-boards commit the image was built
  // from, truncated to 32 bits.
  //
  // Zero means "not recorded": a local build with no id injected. A host must
  // not treat zero as a distinct build, or every such board looks perpetually
  // out of date.
  kAdminVersionBuildId = 8,
};

inline size_t BuildVersionQueryFrame(uint8_t* frame, uint8_t boardId,
                                     uint8_t sequence, uint8_t epoch) {
  const uint8_t data[kAdminDataBytes] = {0};
  return BuildAdminFrame(frame, kAdminVersionQuery, boardId, kNoBoard, sequence,
                         epoch, data);
}

inline size_t BuildVersionReportFrame(uint8_t* frame, uint8_t boardId,
                                      uint8_t sequence, uint8_t epoch,
                                      uint8_t firmwareMajor,
                                      uint8_t firmwareMinor,
                                      uint8_t firmwarePatch,
                                      uint8_t capabilities,
                                      uint8_t boardType,
                                      uint32_t buildId) {
  uint8_t data[kAdminDataBytes] = {0};
  data[kAdminVersionFirmwareMajor] = firmwareMajor;
  data[kAdminVersionFirmwareMinor] = firmwareMinor;
  data[kAdminVersionFirmwarePatch] = firmwarePatch;
  data[kAdminVersionProtocolMajor] = kAdminProtocolMajor;
  data[kAdminVersionProtocolMinor] = kAdminProtocolMinor;
  data[kAdminVersionCapabilities] = capabilities;
  data[kAdminVersionBoardType] = boardType;
  WriteU32(&data[kAdminVersionBuildId], buildId);
  return BuildAdminFrame(frame, kAdminVersionReport, boardId, kNoBoard,
                         sequence, epoch, data);
}

// --- firmware update ---------------------------------------------------------
//
// Update frames reuse the admin envelope's command/boardId prefix and then
// carry their own payload, so their sizes are computed rather than fixed. The
// chunk frame is the only large one on the bus.

constexpr size_t kAdminPrefixBytes = 2;  // command, boardId
constexpr size_t kUpdateBeginBodyBytes = 6;   // size (4) + crc (2)
constexpr size_t kUpdateAckBodyBytes = 5;     // status (1) + offset (4)
constexpr size_t kUpdateChunkHeadBytes = 6;   // offset (4) + length (2)

constexpr size_t kUpdateBeginFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kUpdateBeginBodyBytes + kCrcBytes;
constexpr size_t kUpdateAckFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kUpdateAckBodyBytes + kCrcBytes;
constexpr size_t kUpdateChunkMaxFrameBytes = kHeaderBytes + kAdminPrefixBytes +
                                             kUpdateChunkHeadBytes +
                                             kAdminChunkBytes + kCrcBytes;
constexpr size_t kUpdateCommitFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kCrcBytes;

// --- transport counters ------------------------------------------------------
//
// Diagnostics only. The host can see that a board did not answer, but not why:
// a board that never received the frame selecting it and a board that received
// it and did not transmit look identical from the other end of the wire. These
// are that board's own view, read out of band after the fact.
constexpr size_t kStatsBodyBytes = 32;
constexpr size_t kStatsQueryFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kCrcBytes;
constexpr size_t kStatsReportFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kStatsBodyBytes + kCrcBytes;

// Why the board last started, in bits 24-31 of the stats report's gate word.
//
// A board that restarts in a game loses its configuration, and the host ends
// the game. Whether that was the board's own watchdog - its main loop hung - or
// its supply dropping out is the first thing to know, and nothing else on the
// bus can tell the two apart. Firmware before 0.5.2 leaves the bits at 0.
enum ResetCause : uint8_t {
  kResetCauseNotReported = 0,
  kResetCausePowerOn = 1,       // power-on or brown-out
  kResetCauseRunPin = 2,        // the RUN pin was pulled
  kResetCauseMainLoopStalled = 3,  // the board's watchdog: main loop hung
  kResetCauseResetFrame = 4,    // the host's kFrameReset
  kResetCauseFirmwareUpdate = 5,   // into a new image
  kResetCauseWatchdogOther = 6,    // the watchdog, with no reason recorded
  kResetCauseDebugger = 7,      // a debugger restarted the chip
  // The chip's own watchdog: nothing fed it, so the timer interrupt that runs
  // the board's watchdog had stopped too - a hard fault, or interrupts left
  // off. Or a reboot that recorded no reason of its own. Since 0.5.6.
  kResetCauseHardwareWatchdog = 8,
};

constexpr uint32_t kStatsResetCauseShift = 24;

inline uint8_t StatsResetCause(uint32_t gateBits) {
  return static_cast<uint8_t>(gateBits >> kStatsResetCauseShift);
}

inline const char* ResetCauseName(uint8_t cause) {
  switch (cause) {
    case kResetCausePowerOn:
      return "power-on or brown-out";
    case kResetCauseRunPin:
      return "reset pin";
    case kResetCauseMainLoopStalled:
      return "watchdog, main loop stalled";
    case kResetCauseResetFrame:
      return "reset by the host";
    case kResetCauseFirmwareUpdate:
      return "firmware update";
    case kResetCauseWatchdogOther:
      return "watchdog, no reason recorded";
    case kResetCauseDebugger:
      return "debugger";
    case kResetCauseHardwareWatchdog:
      return "hardware watchdog, the board had stopped";
    default:
      return "not reported";
  }
}

// --- board diagnostics -------------------------------------------------------
//
// What the board saw of itself, read over the bus. This replaces the USB debug
// mode, which changed the timing it was meant to show: everything here is a
// counter in RAM, and the host reads it only after a run or a board problem,
// outside the switch chain. Since firmware 0.5.7; older firmware does not
// answer the query.
//
// Counted since the board started, except kDiagLoopMaxUs, which is since the
// last report. The order is the wire order; append, never reorder.
enum DiagnosticsField : uint8_t {
  kDiagLoopMaxUs = 0,           // longest main loop pass since the last report
  kDiagSafeOffs,                // times the watchdog forced the outputs low
  kDiagSessionsStarted,         // setup frames: startup and every resync
  kDiagOutputFramesIgnored,     // output frames dropped while the mapping was incomplete
  kDiagSwitchEventDrops,        // switch transitions lost to a full queue
  kDiagSwitchReportOverflows,   // switch report snapshots lost before a token
  kDiagCrossCoreEventDrops,     // events core 0 could not hand to core 1
  kDiagStopSwitchCuts,          // outputs a stop switch (an EOS) cut
  kDiagKicks,                   // slings and jets fired by their switch
  kDiagFlipperEnableTimeouts,   // board flippers turned off for host silence
  kDiagnosticsFieldCount
};

constexpr size_t kDiagnosticsBodyBytes = kDiagnosticsFieldCount * 4;
constexpr size_t kDiagnosticsQueryFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kCrcBytes;
constexpr size_t kDiagnosticsReportFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kDiagnosticsBodyBytes + kCrcBytes;

inline const char* DiagnosticsFieldName(uint8_t field) {
  switch (field) {
    case kDiagLoopMaxUs: return "loopMaxUs";
    case kDiagSafeOffs: return "safeOffs";
    case kDiagSessionsStarted: return "sessions";
    case kDiagOutputFramesIgnored: return "outputFramesIgnored";
    case kDiagSwitchEventDrops: return "switchEventDrops";
    case kDiagSwitchReportOverflows: return "switchReportOverflows";
    case kDiagCrossCoreEventDrops: return "crossCoreDrops";
    case kDiagStopSwitchCuts: return "stopSwitchCuts";
    case kDiagKicks: return "kicks";
    case kDiagFlipperEnableTimeouts: return "flipperEnableTimeouts";
    default: return "unknown";
  }
}

inline size_t BuildDiagnosticsQueryFrame(uint8_t* frame, uint8_t boardId,
                                         uint8_t sequence, uint8_t epoch) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminDiagnosticsQuery;
  p[1] = boardId;
  return AppendCrc(frame, kHeaderBytes + kAdminPrefixBytes);
}

inline size_t BuildDiagnosticsReportFrame(
    uint8_t* frame, uint8_t boardId, uint8_t sequence, uint8_t epoch,
    const uint32_t (&values)[kDiagnosticsFieldCount]) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminDiagnosticsReport;
  p[1] = boardId;
  for (size_t i = 0; i < kDiagnosticsFieldCount; ++i) {
    WriteU32(&p[kAdminPrefixBytes + i * 4], values[i]);
  }
  return AppendCrc(frame,
                   kHeaderBytes + kAdminPrefixBytes + kDiagnosticsBodyBytes);
}

inline void ReadDiagnosticsReport(const uint8_t* payload,
                                  uint32_t (&values)[kDiagnosticsFieldCount]) {
  for (size_t i = 0; i < kDiagnosticsFieldCount; ++i) {
    values[i] = ReadU32(&payload[kAdminPrefixBytes + i * 4]);
  }
}

// --- GI color programs ------------------------------------------------------
//
// The output frame carries a GI string's brightness, 0-8, and nothing else; the
// color of its LEDs is configuration. A custom game gives a mode a color, and
// while the mode runs the GI takes it, cycling or cross-fading when several
// colored modes run at once. Streaming colors from the host would put a frame
// on the bus for every fade step, so the host sends the *program* once and the
// board renders it on the WS2812 LEDs of that string, scaled by the brightness
// that keeps arriving in the output frame. One frame per change of program.
//
// Requirement: a GI string is wired as one LED segment, on one board. The
// frame is broadcast all the same, so the host does not need to know where.
//
// Body behind the admin prefix (boardId kNoBoard = every board):
//
//   0     string, 1..kGiStrings
//   1     high nibble: color count 0..kGiProgramMaxColors, low nibble: effect
//   2..3  period in ms, big-endian: time per color for cycle and fade
//   4..15 kGiProgramMaxColors x R, G, B; unused colors are zero
//
// kGiEffectDefault puts the configured per-LED colors back and needs no color.
// A board that is sent an identical program again keeps running the one it has
// rather than restarting it, so the host may repeat a program (after a resync)
// without a visible jump.
//
// Gated on the session like a trigger: dropped without a valid setup or from
// another epoch. Firmware before 0.5.9 does not know the command and resyncs
// its parser on it, which the host sees as kStatusParserResynced.
enum GiEffect : uint8_t {
  kGiEffectDefault = 0,  // the configured colors of each LED
  kGiEffectStatic = 1,   // the first color
  kGiEffectCycle = 2,    // hard switch to the next color every period
  kGiEffectFade = 3,     // cross-fade to the next color over every period
};

constexpr uint8_t kGiProgramMaxColors = 4;
constexpr size_t kGiProgramBodyBytes = 4 + 3 * kGiProgramMaxColors;
constexpr size_t kGiProgramFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kGiProgramBodyBytes + kCrcBytes;

struct GiProgram {
  uint8_t string = 0;  // 1..kGiStrings
  uint8_t effect = kGiEffectDefault;
  uint8_t colorCount = 0;
  uint16_t periodMs = 0;
  uint32_t colors[kGiProgramMaxColors] = {0, 0, 0, 0};  // 0x00RRGGBB

  bool operator==(const GiProgram& other) const {
    if (string != other.string || effect != other.effect ||
        colorCount != other.colorCount || periodMs != other.periodMs) {
      return false;
    }
    for (uint8_t i = 0; i < colorCount && i < kGiProgramMaxColors; ++i) {
      if (colors[i] != other.colors[i]) return false;
    }
    return true;
  }
  bool operator!=(const GiProgram& other) const { return !(*this == other); }
};

// What a board accepts. The default needs no color; every other effect needs
// at least one. A period of 0 is allowed and shows the first color.
inline bool IsValidGiProgram(const GiProgram& program) {
  if (program.string < 1 || program.string > kGiStrings) return false;
  if (program.effect > kGiEffectFade) return false;
  if (program.colorCount > kGiProgramMaxColors) return false;
  if (program.effect != kGiEffectDefault && program.colorCount == 0) {
    return false;
  }
  return true;
}

inline size_t BuildGiProgramFrame(uint8_t* frame, uint8_t boardId,
                                  uint8_t sequence, uint8_t epoch,
                                  const GiProgram& program) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminGiProgram;
  p[1] = boardId;
  uint8_t* body = p + kAdminPrefixBytes;
  for (size_t i = 0; i < kGiProgramBodyBytes; ++i) body[i] = 0;
  const uint8_t count = program.colorCount > kGiProgramMaxColors
                            ? kGiProgramMaxColors
                            : program.colorCount;
  body[0] = program.string;
  body[1] = static_cast<uint8_t>((count << 4) | (program.effect & 0x0F));
  WriteU16(&body[2], program.periodMs);
  for (uint8_t i = 0; i < count; ++i) {
    body[4 + i * 3] = static_cast<uint8_t>(program.colors[i] >> 16);
    body[5 + i * 3] = static_cast<uint8_t>(program.colors[i] >> 8);
    body[6 + i * 3] = static_cast<uint8_t>(program.colors[i]);
  }
  return AppendCrc(frame,
                   kHeaderBytes + kAdminPrefixBytes + kGiProgramBodyBytes);
}

// payload starts at the admin prefix, as for the other Read* helpers.
inline void ReadGiProgram(const uint8_t* payload, GiProgram& program) {
  const uint8_t* body = payload + kAdminPrefixBytes;
  program.string = body[0];
  program.colorCount = static_cast<uint8_t>(body[1] >> 4);
  program.effect = static_cast<uint8_t>(body[1] & 0x0F);
  program.periodMs = ReadU16(&body[2]);
  for (uint8_t i = 0; i < kGiProgramMaxColors; ++i) {
    program.colors[i] = (static_cast<uint32_t>(body[4 + i * 3]) << 16) |
                        (static_cast<uint32_t>(body[5 + i * 3]) << 8) |
                        static_cast<uint32_t>(body[6 + i * 3]);
  }
}

// The color a program shows after it has run for elapsedMs, 0x00RRGGBB. Not
// meaningful for kGiEffectDefault, which has no color of its own.
inline uint32_t GiProgramColorAt(const GiProgram& program, uint32_t elapsedMs) {
  const uint8_t count = program.colorCount > kGiProgramMaxColors
                            ? kGiProgramMaxColors
                            : program.colorCount;
  if (count == 0) return 0;
  if (count == 1 || program.periodMs == 0 ||
      program.effect == kGiEffectStatic || program.effect == kGiEffectDefault) {
    return program.colors[0];
  }
  const uint32_t period = program.periodMs;
  const uint32_t step = (elapsedMs / period) % count;
  const uint32_t from = program.colors[step];
  if (program.effect == kGiEffectCycle) {
    return from;
  }
  const uint32_t to = program.colors[(step + 1) % count];
  const uint32_t at = elapsedMs % period;
  uint32_t color = 0;
  for (int shift = 16; shift >= 0; shift -= 8) {
    const uint32_t a = (from >> shift) & 0xFF;
    const uint32_t b = (to >> shift) & 0xFF;
    const uint32_t mixed = (a * (period - at) + b * at) / period;
    color |= mixed << shift;
  }
  return color;
}

// Whether the board has to keep repainting a string for this program.
inline bool GiProgramIsAnimated(const GiProgram& program) {
  return (program.effect == kGiEffectCycle ||
          program.effect == kGiEffectFade) &&
         program.colorCount > 1 && program.periodMs > 0;
}

// The output frame carries a lamp's state, on or off, and nothing else; the
// color of its LEDs is configuration (CONFIG_TOPIC_COLOR under
// CONFIG_TOPIC_LAMPS). A custom game gives an RGB insert another color for a
// while: red or green for a selection, white for something else. The host
// sends the color once per change and the board keeps it for the lamp's LEDs:
// they show it whenever the output frame has the lamp on, heat-up and
// afterglow included, until they are given another one or told to go back to
// their configured color. A blinking lamp blinks in it, since the blink stays
// in the output frame. One 15-byte frame per change.
//
// Body behind the admin prefix (boardId kNoBoard = every board):
//
//   0..1  lamp number, big-endian: the logical number the mapping frame binds,
//         as for the lamp's state
//   2     flags: kLampColorConfigured puts the configured color back, and the
//         color bytes are ignored
//   3..5  R, G, B
//
// Every LED of that lamp on the board takes it; a board without one ignores
// the frame. The number is the one
// on the bus: boards keep lamp numbers in a byte, and the host gives lamps above
// 255 free numbers there.
// The color is the LED's whole color: a white channel is only ever in the
// configured one.
//
// Gated on the session like a trigger: dropped without a valid setup or from
// another epoch. A restart clears it with the rest of the configuration.
// Firmware before 0.5.11 does not know the command and resyncs its parser on
// it, which the host sees as kStatusParserResynced.
constexpr uint8_t kLampColorConfigured = 0x01;
constexpr size_t kLampColorBodyBytes = 6;
constexpr size_t kLampColorFrameBytes =
    kHeaderBytes + kAdminPrefixBytes + kLampColorBodyBytes + kCrcBytes;

struct LampColor {
  uint16_t lamp = 0;
  bool configured = true;  // the configured color; rgb is ignored
  uint32_t rgb = 0;        // 0x00RRGGBB

  bool operator==(const LampColor& other) const {
    if (lamp != other.lamp || configured != other.configured) return false;
    return configured || rgb == other.rgb;
  }
  bool operator!=(const LampColor& other) const { return !(*this == other); }
};

inline size_t BuildLampColorFrame(uint8_t* frame, uint8_t boardId,
                                  uint8_t sequence, uint8_t epoch,
                                  const LampColor& color) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminLampColor;
  p[1] = boardId;
  uint8_t* body = p + kAdminPrefixBytes;
  WriteU16(&body[0], color.lamp);
  body[2] = color.configured ? kLampColorConfigured : 0;
  const uint32_t rgb = color.configured ? 0 : color.rgb;
  body[3] = static_cast<uint8_t>(rgb >> 16);
  body[4] = static_cast<uint8_t>(rgb >> 8);
  body[5] = static_cast<uint8_t>(rgb);
  return AppendCrc(frame,
                   kHeaderBytes + kAdminPrefixBytes + kLampColorBodyBytes);
}

// payload starts at the admin prefix, as for the other Read* helpers.
inline void ReadLampColor(const uint8_t* payload, LampColor& color) {
  const uint8_t* body = payload + kAdminPrefixBytes;
  color.lamp = ReadU16(&body[0]);
  color.configured = (body[2] & kLampColorConfigured) != 0;
  color.rgb = color.configured ? 0
                               : (static_cast<uint32_t>(body[3]) << 16) |
                                     (static_cast<uint32_t>(body[4]) << 8) |
                                     static_cast<uint32_t>(body[5]);
}

inline size_t BuildStatsQueryFrame(uint8_t* frame, uint8_t boardId,
                                   uint8_t sequence, uint8_t epoch) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminStatsQuery;
  p[1] = boardId;
  return AppendCrc(frame, kHeaderBytes + kAdminPrefixBytes);
}

inline size_t BuildStatsReportFrame(uint8_t* frame, uint8_t boardId,
                                    uint8_t sequence, uint8_t epoch,
                                    uint32_t rxFrames, uint32_t rxCrcFail,
                                    uint32_t rawBytes, uint32_t txFrames,
                                    uint32_t rawSync, uint32_t versionQueries,
                                    uint32_t versionReplies,
                                    uint32_t gateBits) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminStatsReport;
  p[1] = boardId;
  WriteU32(&p[kAdminPrefixBytes + 0], rxFrames);
  WriteU32(&p[kAdminPrefixBytes + 4], rxCrcFail);
  WriteU32(&p[kAdminPrefixBytes + 8], rawBytes);
  WriteU32(&p[kAdminPrefixBytes + 12], txFrames);
  WriteU32(&p[kAdminPrefixBytes + 16], rawSync);
  WriteU32(&p[kAdminPrefixBytes + 20], versionQueries);
  WriteU32(&p[kAdminPrefixBytes + 24], versionReplies);
  WriteU32(&p[kAdminPrefixBytes + 28], gateBits);
  return AppendCrc(frame, kHeaderBytes + kAdminPrefixBytes + kStatsBodyBytes);
}

inline void ReadStatsReport(const uint8_t* payload, uint32_t& rxFrames,
                            uint32_t& rxCrcFail, uint32_t& rawBytes,
                            uint32_t& txFrames, uint32_t& rawSync,
                            uint32_t& versionQueries,
                            uint32_t& versionReplies, uint32_t& gateBits) {
  rxFrames = ReadU32(&payload[kAdminPrefixBytes + 0]);
  rxCrcFail = ReadU32(&payload[kAdminPrefixBytes + 4]);
  rawBytes = ReadU32(&payload[kAdminPrefixBytes + 8]);
  txFrames = ReadU32(&payload[kAdminPrefixBytes + 12]);
  rawSync = ReadU32(&payload[kAdminPrefixBytes + 16]);
  versionQueries = ReadU32(&payload[kAdminPrefixBytes + 20]);
  versionReplies = ReadU32(&payload[kAdminPrefixBytes + 24]);
  gateBits = ReadU32(&payload[kAdminPrefixBytes + 28]);
}

inline size_t BuildUpdateBeginFrame(uint8_t* frame, uint8_t boardId,
                                    uint8_t sequence, uint8_t epoch,
                                    uint32_t imageBytes, uint16_t imageCrc) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminUpdateBegin;
  p[1] = boardId;
  WriteU32(&p[2], imageBytes);
  WriteU16(&p[6], imageCrc);
  return AppendCrc(frame, kHeaderBytes + kAdminPrefixBytes +
                              kUpdateBeginBodyBytes);
}

inline void ReadUpdateBegin(const uint8_t* payload, uint32_t& imageBytes,
                            uint16_t& imageCrc) {
  imageBytes = ReadU32(&payload[kAdminPrefixBytes]);
  imageCrc = ReadU16(&payload[kAdminPrefixBytes + 4]);
}

// Used for both UpdateBeginAck and UpdateChunkAck: same shape, and the command
// byte says which. `offset` echoes the chunk being acknowledged, or the number
// of bytes staged so far for a begin.
inline size_t BuildUpdateAckFrame(uint8_t* frame, uint8_t command,
                                  uint8_t boardId, uint8_t sequence,
                                  uint8_t epoch, uint8_t status,
                                  uint32_t offset) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = command;
  p[1] = boardId;
  p[2] = status;
  WriteU32(&p[3], offset);
  return AppendCrc(frame, kHeaderBytes + kAdminPrefixBytes +
                              kUpdateAckBodyBytes);
}

inline void ReadUpdateAck(const uint8_t* payload, uint8_t& status,
                          uint32_t& offset) {
  status = payload[kAdminPrefixBytes];
  offset = ReadU32(&payload[kAdminPrefixBytes + 1]);
}

inline size_t BuildUpdateChunkFrame(uint8_t* frame, uint8_t boardId,
                                    uint8_t sequence, uint8_t epoch,
                                    uint32_t offset, const uint8_t* data,
                                    uint16_t length) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminUpdateChunk;
  p[1] = boardId;
  WriteU32(&p[2], offset);
  WriteU16(&p[6], length);
  for (uint16_t i = 0; i < length; ++i) {
    p[kAdminPrefixBytes + kUpdateChunkHeadBytes + i] = data[i];
  }
  return AppendCrc(frame, kHeaderBytes + kAdminPrefixBytes +
                              kUpdateChunkHeadBytes + length);
}

inline void ReadUpdateChunkHead(const uint8_t* payload, uint32_t& offset,
                                uint16_t& length) {
  offset = ReadU32(&payload[kAdminPrefixBytes]);
  length = ReadU16(&payload[kAdminPrefixBytes + 4]);
}

inline size_t UpdateChunkFrameBytes(uint16_t length) {
  return kHeaderBytes + kAdminPrefixBytes + kUpdateChunkHeadBytes + length +
         kCrcBytes;
}

// The largest frame that can appear on the bus, in either direction.
//
// Receive buffers must be at least this big. Sizing a buffer to the largest
// *runtime* frame is not enough: a firmware chunk is five times larger than
// anything the runtime protocol sends, and a short buffer would be a silent
// overrun rather than a rejected frame.
constexpr size_t kMaxRuntimeOutputFrameBytes =
    kHeaderBytes + kMaxCoilBytes + kMaxLampBytes + kGiBytes + kCrcBytes;
constexpr size_t kMaxRuntimeSwitchFrameBytes =
    kHeaderBytes + kSwitchStatusBytes + kMaxSwitchBytes + kCrcBytes;

constexpr size_t kMaxFrameBytes =
    kUpdateChunkMaxFrameBytes > kMaxRuntimeOutputFrameBytes
        ? (kUpdateChunkMaxFrameBytes > kMaxRuntimeSwitchFrameBytes
               ? kUpdateChunkMaxFrameBytes
               : kMaxRuntimeSwitchFrameBytes)
        : (kMaxRuntimeOutputFrameBytes > kMaxRuntimeSwitchFrameBytes
               ? kMaxRuntimeOutputFrameBytes
               : kMaxRuntimeSwitchFrameBytes);

inline size_t BuildUpdateCommitFrame(uint8_t* frame, uint8_t boardId,
                                     uint8_t sequence, uint8_t epoch) {
  WriteHeader(frame, kFrameAdmin, kFlagNone, kNoBoard, sequence, epoch);
  uint8_t* p = frame + kHeaderBytes;
  p[0] = kAdminUpdateCommit;
  p[1] = boardId;
  return AppendCrc(frame, kHeaderBytes + kAdminPrefixBytes);
}

// Reset, Restart and SwitchRefresh carry no payload.
inline size_t BuildBareFrame(uint8_t* frame, FrameType type, uint8_t flags,
                             uint8_t nextBoard, uint8_t sequence,
                             uint8_t epoch) {
  WriteHeader(frame, type, flags, nextBoard, sequence, epoch);
  return AppendCrc(frame, kHeaderBytes);
}

inline void WriteTriggerPayload(uint8_t* payload, uint8_t source,
                                uint16_t number, uint8_t value) {
  payload[0] = source;
  WriteU16(payload + 1, number);
  payload[3] = value;
}

inline void ReadTriggerPayload(const uint8_t* payload, uint8_t& source,
                               uint16_t& number, uint8_t& value) {
  source = payload[0];
  number = ReadU16(payload + 1);
  value = payload[3];
}

inline size_t BuildTriggerFrame(uint8_t* frame, uint8_t nextBoard,
                                uint8_t sequence, uint8_t epoch, uint8_t source,
                                uint16_t number, uint8_t value) {
  WriteHeader(frame, kFrameTrigger, kFlagNone, nextBoard, sequence, epoch);
  WriteTriggerPayload(frame + kHeaderBytes, source, number, value);
  return AppendCrc(frame, kHeaderBytes + kTriggerPayloadBytes);
}

// The switch status prefix carried by both switch reply variants.
inline void WriteSwitchStatus(uint8_t* payload, uint8_t epochSeen,
                              uint8_t lastHostSequenceSeen, uint8_t flags) {
  payload[0] = epochSeen;
  payload[1] = lastHostSequenceSeen;
  payload[2] = flags;
  payload[3] = 0;  // reserved
}

inline void ReadSwitchStatus(const uint8_t* payload, uint8_t& epochSeen,
                             uint8_t& lastHostSequenceSeen, uint8_t& flags) {
  epochSeen = payload[0];
  lastHostSequenceSeen = payload[1];
  flags = payload[2];
}

// A SwitchNoChange reply is the status prefix alone; a SwitchState reply
// appends the switch bitmap. Pass switchBytes == 0 for no-change.
inline size_t BuildSwitchReplyFrame(uint8_t* frame, bool sendState,
                                    uint8_t nextBoard, uint8_t sequence,
                                    uint8_t epoch, uint8_t epochSeen,
                                    uint8_t lastHostSequenceSeen, uint8_t flags,
                                    const uint8_t* switchBitmap,
                                    size_t switchBytes) {
  WriteHeader(frame, sendState ? kFrameSwitchState : kFrameSwitchNoChange,
              sendState ? kFlagKeyframe : kFlagNone, nextBoard, sequence,
              epoch);
  WriteSwitchStatus(frame + kHeaderBytes, epochSeen, lastHostSequenceSeen,
                    flags);

  size_t payloadBytes = kSwitchStatusBytes;
  if (sendState && switchBitmap != nullptr) {
    for (size_t i = 0; i < switchBytes; ++i) {
      frame[kHeaderBytes + kSwitchStatusBytes + i] = switchBitmap[i];
    }
    payloadBytes += switchBytes;
  }
  return AppendCrc(frame, kHeaderBytes + payloadBytes);
}

// OutputState is variable length: dense coil bitmap, dense lamp bitmap, then
// packed GI levels. giLevels is one byte per string, clamped on the way in.
inline void WriteOutputPayload(uint8_t* payload, const RuntimeConfig& cfg,
                               const uint8_t* coils, const uint8_t* lamps,
                               const uint8_t* giLevels) {
  const size_t coilBytes = BitsToBytes(cfg.coilBits);
  const size_t lampBytes = BitsToBytes(cfg.lampBits);

  for (size_t i = 0; i < coilBytes; ++i) payload[i] = coils[i];
  for (size_t i = 0; i < lampBytes; ++i) payload[coilBytes + i] = lamps[i];

  uint8_t* gi = payload + coilBytes + lampBytes;
  for (size_t i = 0; i < kGiBytes; ++i) gi[i] = 0;
  for (uint8_t s = 0; s < kGiStrings; ++s) {
    SetPackedNibble(gi, s, ClampGiLevel(giLevels[s]));
  }
}

inline size_t BuildOutputStateFrame(uint8_t* frame, uint8_t nextBoard,
                                    uint8_t sequence, uint8_t epoch,
                                    const RuntimeConfig& cfg,
                                    const uint8_t* coils, const uint8_t* lamps,
                                    const uint8_t* giLevels) {
  WriteHeader(frame, kFrameOutputState, kFlagKeyframe, nextBoard, sequence,
              epoch);
  WriteOutputPayload(frame + kHeaderBytes, cfg, coils, lamps, giLevels);
  return AppendCrc(frame, kHeaderBytes + OutputPayloadBytes(cfg));
}

inline uint8_t GetPackedNibble(const uint8_t* data, uint8_t index) {
  const uint8_t byteIndex = index / 2u;
  if ((index & 1u) == 0) {
    return static_cast<uint8_t>((data[byteIndex] >> 4) & 0x0F);
  }
  return static_cast<uint8_t>(data[byteIndex] & 0x0F);
}

}  // namespace v2
}  // namespace ppuc
