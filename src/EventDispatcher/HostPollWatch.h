/*
  HostPollWatch.h
  Created by Markus Kalkbrenner, 2026.

  What the watchdog's "3 s without a poll" measures.

  Play more pinball!
*/

#ifndef HostPollWatch_h
#define HostPollWatch_h

#include <stdint.h>

namespace ppuc {
namespace v2 {

// How long a board in a session waits for the host's next output frame before
// the watchdog in main.cpp forces its outputs low.
constexpr uint32_t kHostPollTimeoutMs = 3000;

// True once more than kHostPollTimeoutMs have passed since lastPollMs. Unsigned
// arithmetic, so it holds across the 49-day millis() wrap.
inline bool IsHostPollStale(uint32_t lastPollMs, uint32_t nowMs) {
  return static_cast<uint32_t>(nowMs - lastPollMs) > kHostPollTimeoutMs;
}

// The host's polls as the watchdog sees them.
//
// Only a board in a session is watched. Before the first setup frame and after
// a restart or reset the host has given it nothing to keep on, and a quiet bus
// is normal - ppuc-pinmame is simply not running - so lastPoll() answers "just
// now". From an accepted setup frame on, every output or switch refresh frame
// of the session counts as a poll, whether or not it hands this board the
// token: a board without switches is never in the token chain, and judging it
// by its own replies would cut its outputs three seconds into every game.
//
// It decides nothing about rebooting. The watchdog reboots only for a stalled
// main loop; a host that goes quiet gets the outputs switched off, never a
// reboot loop.
class HostPollWatch {
 public:
  // An accepted setup frame: the first of a session or a resync. Starts the
  // clock afresh, so a session begins with the full timeout.
  void startSession(uint32_t nowMs) {
    watching = true;
    lastPollMs = nowMs;
  }

  // A restart or reset frame: the session is over.
  void endSession() { watching = false; }

  // An output state or switch refresh frame of the current session.
  void notePoll(uint32_t nowMs) { lastPollMs = nowMs; }

  bool isWatching() const { return watching; }

  uint32_t lastPoll(uint32_t nowMs) const {
    return watching ? lastPollMs : nowMs;
  }

 private:
  bool watching = false;
  uint32_t lastPollMs = 0;
};

}  // namespace v2
}  // namespace ppuc

#endif
