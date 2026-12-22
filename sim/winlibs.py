# PlatformIO pre-script for the simulator's host programs on Windows: the
# sockets (Winsock) and the 1 ms timer resolution (winmm) SimPlatform.h uses,
# and the GCC runtime linked in. ppuc ships the programs in sim/, a folder
# below its own DLLs, where Windows would not find libstdc++ and winpthread.
# Nothing elsewhere.

import sys

Import("env")  # noqa: F821

if sys.platform == "win32":
    env.Append(LIBS=["ws2_32", "winmm"])  # noqa: F821
    env.Append(LINKFLAGS=["-static"])  # noqa: F821
