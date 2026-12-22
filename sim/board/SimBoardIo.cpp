#include "SimBoardIo.h"

#include <stdlib.h>

#include "SimPlatform.h"

namespace simboard {

namespace {
simplat::ParentWatch* g_parent = nullptr;
}

void Init() {
  simplat::Init();
  static simplat::ParentWatch parent;
  g_parent = &parent;
}

bool Parse(const char* text, Handle* handle) {
  if (!text || !*text) return false;
  char* end = nullptr;
  const unsigned long long value = strtoull(text, &end, 10);
  if (*end) return false;
  const simplat::Socket socket = (simplat::Socket)value;
  if (socket == simplat::kNoSocket) return false;
  *handle = (Handle)socket;
  return true;
}

long Read(Handle handle, void* data, size_t size) {
  return simplat::Read((simplat::Socket)handle, data, size);
}

long Write(Handle handle, const void* data, size_t size) {
  return simplat::Write((simplat::Socket)handle, data, size);
}

bool Interrupted() { return simplat::Interrupted(); }

bool ParentGone() { return g_parent && g_parent->Gone(); }

}  // namespace simboard
