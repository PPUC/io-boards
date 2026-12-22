// The board program's sockets and its watch on ppuc-io-sim, without the
// operating system's headers: the firmware includes Arduino.h, whose INPUT,
// OUTPUT and boolean collide with windows.h. SimBoardIo.cpp has them
// (SimPlatform.h).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace simboard {

// A socket ppuc-io-sim handed this program, by the value on its command line.
using Handle = uintptr_t;

// Once, first thing.
void Init();
// --bus-fd and --ctl-fd; false for a missing or malformed value.
bool Parse(const char* text, Handle* handle);
// recv and send: > 0 bytes, 0 the other end is gone, < 0 an error.
long Read(Handle handle, void* data, size_t size);
long Write(Handle handle, const void* data, size_t size);
// The last failed call is to be repeated.
bool Interrupted();
// ppuc-io-sim, which started this program, has ended.
bool ParentGone();

}  // namespace simboard
