/*
  SwitchMatrix_h.
  Created by Markus Kalkbrenner, 2023-2025.
*/

#ifndef SwitchMatrix_h
#define SwitchMatrix_h

#include "../EventDispatcher/Event.h"
#include "../EventDispatcher/EventDispatcher.h"
#include "../PPUCBoardTypes.h"
#include "PioAllocation.h"
#include "SwitchMatrixTiming.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/sync.h"

#define SWITCH_MATRIX_MAX_COLUMNS 10
#define SWITCH_MATRIX_MAX_ROWS 8
#define MATRIX_SWITCH_DEBOUNCE 2
#define MATRIX_SWITCH_EVENT_QUEUE_SIZE 32

// SwitchMatrixProfile lives in PPUCBoardTypes.h, with the rest of what is
// board-specific.

struct PendingMatrixSwitchEvent {
  uint8_t number;
  uint8_t state;
};

class SwitchMatrix : public EventListener {
 public:
  SwitchMatrix(byte bId, EventDispatcher* eD, const SwitchMatrixProfile& p) {
    boardId = bId;
    _eventDispatcher = eD;
    profile = p;
    numRows = profile.maxRows >= 4 ? 4 : profile.maxRows;
    _eventDispatcher->addListener(this, EVENT_POLL_EVENTS);
    _eventDispatcher->addListener(this, EVENT_READ_SWITCHES);
    _eventDispatcher->addListener(this, EVENT_REFRESH_SWITCHES);
  }

  void setActiveLow() { activeLow = true; }
  // How long a column is strobed and when the rows are read, in microseconds;
  // false for a value out of range (SwitchMatrixTiming.h). Taken when the
  // reader starts.
  bool setStrobeTime(uint32_t us);
  bool setReadDelay(uint32_t us);
  uint32_t strobeTime() const { return strobeUs; }
  uint32_t readDelay() const { return readDelayUs; }
  bool setNumRows(uint8_t n);
  void registerSwitch(byte p, byte n);
  void resetConfig();
  uint8_t columns() const { return profile.columns; }
  uint8_t maxRows() const { return profile.maxRows; }
  uint8_t matrixPinsUsed() const { return profile.columns + numRows; }
  bool supportsRows(uint8_t n) const;

  void handleEvent(Event* event);

  void handleEvent(ConfigEvent* event) {}

  void handleRowChanges(uint32_t raw);

  // Claimed together on one PIO block at program-load time. Both state
  // machines must share a block: the columns machine drives the column pins
  // and the rows machine waits on those same pins, and a GPIO can only be
  // routed to one PIO block at a time.
  PIO pio = nullptr;
  uint sm_columns = 0;
  uint sm_rows = 0;

  static SwitchMatrix* instance;

  static void __not_in_flash_func(onRowChanges)() {
    if (!instance || !instance->pio) {
      return;
    }

    // IRQ0 clear, on whichever block this matrix was allocated on
    instance->pio->irq = 1u << 0;

    if (pio_sm_is_rx_fifo_empty(instance->pio, instance->sm_rows)) {
      return;
    }
    uint32_t raw = pio_sm_get_blocking(instance->pio, instance->sm_rows);
    instance->handleRowChanges(raw);
  }

  private:
  void stopReader();
  void startReader();
  void releasePrograms();
  void seedIdleStableState();
  void resendStableStates(bool onlyWrong = false);
  bool isConfiguredGeometrySupported() const;
  byte boardId;
  SwitchMatrixProfile profile = {0, 0, 0, 0};
  bool activeLow = false;
  uint8_t numRows = 4;
  uint32_t strobeUs = switch_matrix_timing::kDefaultStrobeUs;
  uint32_t readDelayUs = switch_matrix_timing::kDefaultReadDelayUs;
  bool running = false;
  bool active = false;
  bool columnsProgramLoaded = false;
  bool rowsProgramLoaded = false;
  uint columnsProgramOffset = 0;
  uint rowsProgramOffset = 0;
  bool loadedActiveLow = false;
  uint8_t loadedNumRows = 4;

  byte mapping[SWITCH_MATRIX_MAX_COLUMNS * SWITCH_MATRIX_MAX_ROWS] = {0};
  // The last stable *raw* sample. Its idle value depends on polarity, so it
  // cannot simply start at zero: on an active-low matrix an open switch reads
  // 1, and zero would mean every switch closed. See seedIdleStableState().
  uint32_t lastStable = 0;
  bool haveScanned = false;
  volatile uint8_t pendingEventHead = 0;
  volatile uint8_t pendingEventTail = 0;
  PendingMatrixSwitchEvent pendingEvents[MATRIX_SWITCH_EVENT_QUEUE_SIZE] = {};
  absolute_time_t debounceTime[SWITCH_MATRIX_MAX_COLUMNS * SWITCH_MATRIX_MAX_ROWS][2] = {0};
  EventDispatcher* _eventDispatcher;
};

#endif
