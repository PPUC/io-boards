/*
  EventDispatcher.h
  Created by Markus Kalkbrenner, 2020-2021.

  Play more pinball!
*/

#ifndef EVENTDISPATCHER_h
#define EVENTDISPATCHER_h

#include <Arduino.h>

#include <queue>

#include "../FirmwareUpdater.h"
#include "../PPUCProtocolV2.h"
#include "Event.h"
#include "EventListener.h"
#include "HostPollWatch.h"
#include "MappingProgress.h"
#include "MultiCoreCrossLink.h"
#include "SwitchBitmapLogic.h"
#include "SwitchNumberStates.h"

#ifndef MAX_EVENT_LISTENERS
#define MAX_EVENT_LISTENERS 32
#endif

#ifndef EVENT_STACK_SIZE
#define EVENT_STACK_SIZE 100
#endif

#ifndef SWITCH_REPORT_HISTORY_SIZE
#define SWITCH_REPORT_HISTORY_SIZE 32
#endif

// Replies a board may answer "nothing changed" before volunteering its full
// switch state anyway.
//
// This is the backstop for a switch change the host never saw. It was 20, which
// at the measured ~99 replies per second per board is a full state every 0.2 s -
// five a second, each carrying the whole switch bitmap. That rate made sense
// while the boards were silently dropping frames for want of a UART receive
// buffer, because losses were routine and invisible. With the buffer sized
// properly they are neither.
//
// 100 is about a second, still well inside a ball's flight, and costs a fifth
// as much. It is deliberately not longer than that: the cost scales with the
// machine's switch count, so a value tuned to feel free on a small playfield
// stops being free on a large one, and this is also what recovers a board that
// restarted mid-game before the host notices its kStatusNeedsSetup.
//
// Losses the host *can* see - a failed CRC, a chain that did not complete - no
// longer wait for this at all. libppuc asks for a refresh the moment it detects
// one, which is what makes a slower blind interval safe.
//
// The host can change it, or turn it off with 0, through
// CONFIG_TOPIC_SWITCH_IDLE_REFRESH.
// What it triggers is not only a report: the board re-reads every dedicated
// input raw, without debounce, and restarts its switch reader, dropping any
// debounce in progress and any switch event not yet dispatched. A host that
// polls fast - a Pi on its own UART reaches 100 quiet polls in under a second -
// does that to a flipper button the player is holding, and that is suspected of
// releasing flippers that were not released. The host's own explicit refresh
// (SwitchRefreshFrame) is unaffected.
//
// SWITCH_IDLE_REFRESH_DEFAULT overrides the default for a test build, e.g.
// PLATFORMIO_BUILD_FLAGS=-DSWITCH_IDLE_REFRESH_DEFAULT=0 to flash one board
// with it off before any host knows the setting.
#ifndef SWITCH_IDLE_REFRESH_DEFAULT
#define SWITCH_IDLE_REFRESH_DEFAULT 100
#endif
static constexpr uint8_t kDefaultSwitchIdleRefreshReplies =
    SWITCH_IDLE_REFRESH_DEFAULT;

class EventDispatcher {
 public:
  EventDispatcher();

  void setRS485ModePin(int pin);

  void setBoard(byte b);

  void setMultiCoreCrossLink(MultiCoreCrossLink* mccl);

  MultiCoreCrossLink* getMultiCoreCrossLink();

  void setCrossLinkSerial(HardwareSerial& reference);
  void setDebug(bool enabled);
  void setNextSwitchBoard(byte boardId);
  void setSwitchReplyDelayUs(uint32_t delayUs);
  // Quiet replies before an idle refresh; 0 turns it off.
  void setSwitchIdleRefreshReplies(uint8_t replies);

  void addListener(EventListener* eventListener, char sourceId);

  void addListener(EventListener* eventListener);
  void removeListener(EventListener* eventListener);
  // By number, independent of the session's mapping. See SwitchNumberStates.
  bool getSwitchState(uint16_t number) const;
  void refreshDedicatedSwitchState(uint16_t number, bool state);
  void resetSwitchNoChangeReplies();

  void dispatch(Event* event);

  void update();

  // When the host last polled this session, for the watchdog in main.cpp.
  // "Now" outside a session. See HostPollWatch.
  uint32_t getLastPoll();
  // Frames received with a bad CRC since the board started: on RS485 two
  // senders at once, or noise.
  uint32_t rxCrcFailures() const { return v2RxCrcFail; }
  bool sawRs485Activity() const;

 private:
  bool readBytes(byte* buffer, size_t len);
  bool handleV2Frame();
  bool handleV2AdminFrame();
  size_t getV2PayloadBytes(ppuc::v2::FrameType frameType);
  bool processV2Frame(const byte* frame, size_t payloadBytes);
  void forwardGiProgram(const ppuc::v2::GiProgram& program);
  void sendConfigAckFrame(uint8_t boardId, uint8_t topic, uint8_t index,
                          uint8_t key, uint8_t status);
  void sendSwitchStateFrame(byte nextBoard);
  void sendSwitchNoChangeFrame(byte nextBoard);
  void sendVersionReportFrame();
  void sendStatsReportFrame();
  void sendDiagnosticsReportFrame();
  void sendUpdateAckFrame(uint8_t command, uint8_t status, uint32_t offset);

  // Receives firmware images and hands them to the OTA bootloader. Owned here
  // because the admin frames that drive it arrive here.
  FirmwareUpdater firmwareUpdater;
  // afterHostFrame: the token came in the host's own frame, so this reply
  // follows the host on the wire rather than another board.
  void forwardSwitchTokenIfSelected(uint8_t selectedBoard, bool afterHostFrame);
  // The pre-reply delay this reply needs. See switchReplyDelayUs.
  uint32_t replyDelayUs() const;
  void applyOutputStates(const byte* coils, size_t coilBytes, const byte* lamps,
                         size_t lampBytes, const byte* giLevels);
  void applySwitchStates(const byte* switches, size_t switchBytes);
  void announceLocalSwitchStates();
  void updateSwitchBitmap(Event* event);
  void clearSessionState();
  void resetSessionState(uint8_t newEpoch, const ppuc::v2::RuntimeConfig& cfg);
  void releaseCoilsForNewSession();
  uint8_t currentStatusFlags() const;
  void clearReportedStatusFlags();
  int16_t findMappedIndex(const uint16_t* table, uint16_t count,
                          uint16_t number) const;
  bool shouldDropOnCrossCoreBackpressure(const Event* event) const;

  void callListeners(Event* event, bool sendToOtherCore);

  void callListeners(ConfigEvent* event, bool sendToOtherCore);

  std::queue<Event*> eventQueue;

  EventListener* eventListeners[MAX_EVENT_LISTENERS];
  char eventListenerFilters[MAX_EVENT_LISTENERS];
  int numListeners = -1;

  // Sized to the largest frame on the bus, which is a firmware chunk rather
  // than anything the runtime protocol sends. Sizing these to the runtime
  // maximum would overrun on the first chunk.
  byte v2Buffer[ppuc::v2::kMaxFrameBytes];
  byte v2TxBuffer[ppuc::v2::kMaxFrameBytes];
  byte outputCoils[ppuc::v2::kMaxCoilBytes] = {0};
  byte outputLamps[ppuc::v2::kMaxLampBytes] = {0};
  byte outputGi[ppuc::v2::kGiStrings] = {0};
  byte switchStates[ppuc::v2::kMaxSwitchBytes] = {0};
  // What getSwitchState() answers from. Not tied to the bitmap positions, so
  // a resync or an incomplete mapping does not change it.
  SwitchNumberStates switchNumberStates;
  byte localReportSwitchStates[ppuc::v2::kMaxSwitchBytes] = {0};
  byte lastSentLocalReportSwitchStates[ppuc::v2::kMaxSwitchBytes] = {0};
  byte localOwnedSwitchMask[ppuc::v2::kMaxSwitchBytes] = {0};
  byte localSwitchReportHistory[SWITCH_REPORT_HISTORY_SIZE]
                               [ppuc::v2::kMaxSwitchBytes] = {{0}};
  uint8_t localSwitchReportHead = 0;
  uint8_t localSwitchReportTail = 0;
  uint16_t coilIndexToNumber[ppuc::v2::kMaxCoilBits];
  uint16_t lampIndexToNumber[ppuc::v2::kMaxLampBits];
  uint16_t switchIndexToNumber[ppuc::v2::kMaxSwitchBits];
  byte txSequence = 0;
  uint8_t consecutiveSwitchNoChangeReplies = 0;
  ppuc::v2::RuntimeConfig runtimeConfig;
  bool debugEnabled = false;
  uint32_t debugLastPrintMs = 0;
  uint32_t v2RxFrames = 0;
  uint32_t v2RxCrcFail = 0;
  uint32_t v2RawBytes = 0;
  uint32_t v2RawA5 = 0;
  uint32_t v2RawFF = 0;
  bool m_sawRs485Activity = false;
  uint32_t v2TxFrames = 0;
  // Times the token named this board. See forwardSwitchTokenIfSelected().
  uint32_t v2Selected = 0;
  // Version queries addressed to this board, counted on arrival.
  uint32_t v2VersionQueries = 0;
  // Version reports actually transmitted. See sendVersionReportFrame().
  uint32_t v2VersionReplies = 0;
  // Which coil gates high power; see applyOutputStates().
  uint16_t gameOnSolenoidNumber = 0;
  uint32_t v2SwitchNoChangeTx = 0;
  uint32_t crossCoreEventDrops = 0;
  bool switchOverflow = false;
  bool v2RuntimeInitialized = false;
  bool runtimeConfigValid = false;
  bool mappingComplete = false;
  MappingProgress mappingProgress;
  uint8_t currentEpoch = 0;
  uint8_t lastHostSequenceSeen = 0;
  uint8_t lastHostFrameSequenceSeen = 0;
  bool lastHostFrameSequenceValid = false;
  bool sequenceGapDetected = false;
  bool parserResynced = false;
  bool transportErrorLatched = false;
  bool forceNextSwitchStateReply = false;

  bool rs485 = false;
  uint8_t rs485Pin = 0;
  byte board = 255;
  byte nextSwitchBoard = ppuc::v2::kNoBoard;
  // Waited before answering the token, but only when the token came in the
  // host's frame. That reply is the one that can run into a host still driving
  // the bus: a Pi releases its transceiver in software, after its UART's
  // transmit-done interrupt, and the first board in the chain answers the
  // moment the frame ends. Every later reply follows a board, which releases
  // the bus in firmware the instant its last bit is out, so delaying those only
  // slowed the chain by the delay times the number of boards.
  uint32_t switchReplyDelayUs = 0;
  bool replyFollowsHost = false;
  uint8_t switchIdleRefreshReplies = kDefaultSwitchIdleRefreshReplies;
  // What getLastPoll() answers. See HostPollWatch.
  ppuc::v2::HostPollWatch hostPollWatch;

  bool multiCore = false;
  HardwareSerial* hwSerial;
  MultiCoreCrossLink* multiCoreCrossLink;
};

#endif
