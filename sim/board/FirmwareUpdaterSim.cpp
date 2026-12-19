// FirmwareUpdater on the simulated board.
//
// The real one stages the image in LittleFS and hands it to the core's OTA
// bootloader. Here the transfer is taken as the board would take it - in
// order, to the announced size - and the image is discarded: commit()
// reboots the board as the bootloader would, with the reset cause of a
// firmware update, into the same simulated firmware.

#include "FirmwareUpdater.h"
#include "ResetCause.h"
#include "hardware/watchdog.h"

uint8_t FirmwareUpdater::begin(uint32_t imageBytes, uint16_t imageCrc) {
  m_state = State::kReceiving;
  m_expectedBytes = imageBytes;
  m_expectedCrc = imageCrc;
  m_received = 0;
  m_buffered = 0;
  return ppuc::v2::kUpdateOk;
}

uint8_t FirmwareUpdater::chunk(uint32_t offset, const uint8_t*,
                               uint16_t length) {
  if (m_state != State::kReceiving) return ppuc::v2::kUpdateNotStaged;
  if (offset != m_received || offset + length > m_expectedBytes) {
    return ppuc::v2::kUpdateBadOffset;
  }
  m_received += length;
  if (m_received == m_expectedBytes) m_state = State::kStaged;
  return ppuc::v2::kUpdateOk;
}

uint8_t FirmwareUpdater::commit() {
  if (m_state != State::kStaged) return ppuc::v2::kUpdateNotStaged;
  NoteRebootCause(ppuc::v2::kResetCauseFirmwareUpdate);
  watchdog_reboot(0, 0, 0);
  return ppuc::v2::kUpdateOk;
}

void FirmwareUpdater::abort() {
  m_state = State::kIdle;
  m_received = 0;
  m_buffered = 0;
}

bool FirmwareUpdater::ensureFilesystem() { return true; }
bool FirmwareUpdater::flushBuffer() { return true; }
