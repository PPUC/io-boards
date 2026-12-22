// What the board simulator needs from the operating system, for POSIX
// (macOS, Linux) and Windows: sockets, the board processes, and noticing that
// the process that started us is gone. ppuc-io-sim (sim/host/) and the board
// programs (sim/board/) both use it.
//
// On POSIX this is what the simulator always did: socketpair(AF_UNIX), fork
// and exec with the board's ends of the pairs as descriptor numbers, getppid.
//
// Windows has none of these, so:
// - A socket pair is two TCP sockets on 127.0.0.1, Nagle off. AF_UNIX on
//   Windows has no socketpair, and the pair never leaves the machine.
// - A board program inherits exactly its two sockets (CreateProcess with a
//   handle list), and gets their handle values as --bus-fd and --ctl-fd.
// - Every board runs in a job object that ends it when ppuc-io-sim ends, by
//   whatever means: Windows does not close a parent's children.
// - The bus and the state API listen on AF_UNIX sockets (Windows 10 1803 and
//   later), so a serial port named sim:<path> means the same everywhere.
// - The timer resolution is raised to 1 ms. At Windows' default 15.6 ms every
//   short wait of the paced bus and of the boards' 1 ms tick was a frame late.
#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
// In this order: winsock2 before windows, and the rest after both.
// clang-format off
#include <winsock2.h>
#include <ws2tcpip.h>
#include <afunix.h>
#include <windows.h>
#include <tlhelp32.h>
#include <timeapi.h>
#include <io.h>
// clang-format on
#else
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace simplat {

#ifdef _WIN32
using Socket = SOCKET;
const Socket kNoSocket = INVALID_SOCKET;
#else
using Socket = int;
const Socket kNoSocket = -1;
#endif

// Once, before any socket.
inline void Init() {
#ifdef _WIN32
  WSADATA data;
  WSAStartup(MAKEWORD(2, 2), &data);
  timeBeginPeriod(1);
#else
  signal(SIGPIPE, SIG_IGN);
#endif
}

// The last socket call failed only because it would have had to wait.
inline bool WouldBlock() {
#ifdef _WIN32
  return WSAGetLastError() == WSAEWOULDBLOCK;
#else
  return errno == EAGAIN || errno == EWOULDBLOCK;
#endif
}

// The last socket call was interrupted and is to be repeated.
inline bool Interrupted() {
#ifdef _WIN32
  return WSAGetLastError() == WSAEINTR;
#else
  return errno == EINTR;
#endif
}

inline std::string LastError() {
#ifdef _WIN32
  return "error " + std::to_string(WSAGetLastError());
#else
  return strerror(errno);
#endif
}

inline long Read(Socket s, void* data, size_t size) {
  return (long)recv(s, static_cast<char*>(data), (int)size, 0);
}

inline long Write(Socket s, const void* data, size_t size) {
#ifdef MSG_NOSIGNAL
  const int flags = MSG_NOSIGNAL;
#else
  const int flags = 0;
#endif
  return (long)send(s, static_cast<const char*>(data), (int)size, flags);
}

inline void Close(Socket s) {
  if (s == kNoSocket) return;
#ifdef _WIN32
  closesocket(s);
#else
  close(s);
#endif
}

inline void SetNonBlocking(Socket s) {
#ifdef _WIN32
  u_long on = 1;
  ioctlsocket(s, FIONBIO, &on);
#else
  fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK);
#endif
}

// Not handed to the board processes. On Windows only the handles a board is
// given are inherited anyway (SpawnBoard), but a socket that cannot be
// inherited is one less thing to get wrong.
inline void CloseOnExec(Socket s) {
  if (s == kNoSocket) return;
#ifdef _WIN32
  SetHandleInformation((HANDLE)s, HANDLE_FLAG_INHERIT, 0);
#else
  fcntl(s, F_SETFD, fcntl(s, F_GETFD) | FD_CLOEXEC);
#endif
}

// A socket's value on a command line, and back.
inline std::string ToArg(Socket s) {
  return std::to_string((unsigned long long)s);
}

inline Socket FromArg(const char* text) {
  if (!text || !*text) return kNoSocket;
  return (Socket)strtoull(text, nullptr, 10);
}

// Two connected stream sockets.
inline bool SocketPair(Socket pair[2]) {
#ifdef _WIN32
  pair[0] = pair[1] = kNoSocket;
  const Socket listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (listener == kNoSocket) return false;
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  int size = sizeof(addr);
  bool ok = bind(listener, (sockaddr*)&addr, sizeof(addr)) == 0 &&
            getsockname(listener, (sockaddr*)&addr, &size) == 0 &&
            listen(listener, 1) == 0;
  if (ok) {
    pair[0] = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    ok = pair[0] != kNoSocket &&
         connect(pair[0], (sockaddr*)&addr, sizeof(addr)) == 0;
  }
  if (ok) {
    pair[1] = accept(listener, nullptr, nullptr);
    ok = pair[1] != kNoSocket;
  }
  closesocket(listener);
  if (!ok) {
    Close(pair[0]);
    Close(pair[1]);
    pair[0] = pair[1] = kNoSocket;
    return false;
  }
  // The bus moves frames of a few bytes, each of which matters at once.
  const BOOL on = TRUE;
  setsockopt(pair[0], IPPROTO_TCP, TCP_NODELAY, (const char*)&on, sizeof(on));
  setsockopt(pair[1], IPPROTO_TCP, TCP_NODELAY, (const char*)&on, sizeof(on));
  return true;
#else
  int fds[2];
  if (socketpair(AF_UNIX, SOCK_STREAM, 0, fds) != 0) return false;
  pair[0] = fds[0];
  pair[1] = fds[1];
  return true;
#endif
}

// Removes a socket's file, if there is one.
inline void RemovePath(const std::string& path) {
#ifdef _WIN32
  DeleteFileA(path.c_str());
#else
  unlink(path.c_str());
#endif
}

// A listening AF_UNIX socket at `path`, or kNoSocket with the reason in
// `error`.
inline Socket ListenUnix(const std::string& path, std::string* error) {
  RemovePath(path);
  sockaddr_un addr = {};
  addr.sun_family = AF_UNIX;
  if (path.size() >= sizeof(addr.sun_path)) {
    *error = "socket path too long";
    return kNoSocket;
  }
  strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
  const Socket s = socket(AF_UNIX, SOCK_STREAM, 0);
  if (s == kNoSocket) {
    *error = LastError();
    return kNoSocket;
  }
  if (bind(s, (sockaddr*)&addr, sizeof(addr)) != 0 || listen(s, 8) != 0) {
    *error = LastError();
    Close(s);
    return kNoSocket;
  }
  return s;
}

// Where the bus socket goes unless --socket says otherwise.
inline std::string DefaultSocketPath() {
#ifdef _WIN32
  char dir[MAX_PATH + 1];
  const DWORD n = GetTempPathA(sizeof(dir), dir);
  std::string path = n > 0 && n < sizeof(dir) ? std::string(dir, n) : ".\\";
  return path + "ppuc-io-sim.sock";
#else
  return "/tmp/ppuc-io-sim.sock";
#endif
}

// --- Processes
// ---------------------------------------------------------------------------

#ifdef _WIN32
struct Process {
  HANDLE handle = nullptr;
  bool valid() const { return handle != nullptr; }
};
#else
struct Process {
  pid_t pid = -1;
  bool valid() const { return pid > 0; }
};
#endif

// What a program file is called: board programs end in .exe on Windows.
inline std::string ExecutableName(const std::string& base) {
#ifdef _WIN32
  return base + ".exe";
#else
  return base;
#endif
}

inline bool IsExecutable(const std::string& path) {
#ifdef _WIN32
  const DWORD attributes = GetFileAttributesA(path.c_str());
  return attributes != INVALID_FILE_ATTRIBUTES &&
         !(attributes & FILE_ATTRIBUTE_DIRECTORY);
#else
  return access(path.c_str(), X_OK) == 0;
#endif
}

// The folder of a path, for either separator.
inline std::string Dirname(const std::string& path) {
  const size_t slash = path.find_last_of("/\\");
  return slash == std::string::npos ? "." : path.substr(0, slash);
}

#ifdef _WIN32
// One argument as CommandLineToArgvW and the C runtime read it back.
inline std::string QuoteArg(const std::string& arg) {
  if (!arg.empty() && arg.find_first_of(" \t\"") == std::string::npos)
    return arg;
  std::string out = "\"";
  size_t backslashes = 0;
  for (char c : arg) {
    if (c == '\\') {
      backslashes++;
      continue;
    }
    if (c == '"')
      out.append(backslashes * 2 + 1, '\\');
    else
      out.append(backslashes, '\\');
    backslashes = 0;
    out.push_back(c);
  }
  out.append(backslashes * 2, '\\');
  out.push_back('"');
  return out;
}

// The job every board runs in: closed with ppuc-io-sim, it ends them all.
inline HANDLE BoardJob() {
  static HANDLE job = [] {
    HANDLE h = CreateJobObjectA(nullptr, nullptr);
    if (h) {
      JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits = {};
      limits.BasicLimitInformation.LimitFlags =
          JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
      SetInformationJobObject(h, JobObjectExtendedLimitInformation, &limits,
                              sizeof(limits));
    }
    return h;
  }();
  return job;
}
#endif

// Starts `args[0]` with `args`, handing it `inherit` (the board's ends of its
// socket pairs) and nothing else. False with the reason in `error`.
inline bool Spawn(const std::vector<std::string>& args,
                  const std::vector<Socket>& inherit, Process* process,
                  std::string* error) {
#ifdef _WIN32
  std::string commandLine;
  for (const auto& a : args) {
    if (!commandLine.empty()) commandLine.push_back(' ');
    commandLine += QuoteArg(a);
  }
  std::vector<HANDLE> handles;
  for (Socket s : inherit) {
    SetHandleInformation((HANDLE)s, HANDLE_FLAG_INHERIT, HANDLE_FLAG_INHERIT);
    handles.push_back((HANDLE)s);
  }
  SIZE_T size = 0;
  InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
  std::vector<char> attributes(size);
  auto* list =
      reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(attributes.data());
  if (!InitializeProcThreadAttributeList(list, 1, 0, &size) ||
      !UpdateProcThreadAttribute(
          list, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, handles.data(),
          handles.size() * sizeof(HANDLE), nullptr, nullptr)) {
    *error =
        "cannot prepare the handles (" + std::to_string(GetLastError()) + ")";
    return false;
  }
  STARTUPINFOEXA startup = {};
  startup.StartupInfo.cb = sizeof(startup);
  startup.lpAttributeList = list;
  PROCESS_INFORMATION info = {};
  std::vector<char> line(commandLine.begin(), commandLine.end());
  line.push_back('\0');
  const BOOL started =
      CreateProcessA(args[0].c_str(), line.data(), nullptr, nullptr, TRUE,
                     EXTENDED_STARTUPINFO_PRESENT | CREATE_SUSPENDED, nullptr,
                     nullptr, &startup.StartupInfo, &info);
  DeleteProcThreadAttributeList(list);
  for (Socket s : inherit)
    SetHandleInformation((HANDLE)s, HANDLE_FLAG_INHERIT, 0);
  if (!started) {
    *error = "cannot start it (" + std::to_string(GetLastError()) + ")";
    return false;
  }
  // In the job before it runs a single instruction.
  if (HANDLE job = BoardJob()) AssignProcessToJobObject(job, info.hProcess);
  ResumeThread(info.hThread);
  CloseHandle(info.hThread);
  process->handle = info.hProcess;
  return true;
#else
  const pid_t pid = fork();
  if (pid < 0) {
    *error = strerror(errno);
    return false;
  }
  if (pid == 0) {
    std::vector<char*> argv;
    for (auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    execv(args[0].c_str(), argv.data());
    fprintf(stderr, "ppuc-io-sim: cannot start %s: %s\n", args[0].c_str(),
            strerror(errno));
    _exit(127);
  }
  (void)inherit;
  process->pid = pid;
  return true;
#endif
}

// Ends a process at once.
inline void Kill(const Process& process) {
  if (!process.valid()) return;
#ifdef _WIN32
  TerminateProcess(process.handle, 137);
#else
  kill(process.pid, SIGKILL);
#endif
}

// Waits for it to end and forgets it. Its exit status.
inline int Reap(Process* process) {
  int status = 0;
  if (!process->valid()) return status;
#ifdef _WIN32
  WaitForSingleObject(process->handle, INFINITE);
  DWORD code = 0;
  GetExitCodeProcess(process->handle, &code);
  CloseHandle(process->handle);
  process->handle = nullptr;
  status = (int)code;
#else
  waitpid(process->pid, &status, 0);
  process->pid = -1;
#endif
  return status;
}

// --- The process that started us
// --------------------------------------------------------------------------
//
// When it is gone (a test that crashed, a tool that was killed) the simulator
// ends with it rather than spin for nobody.

class ParentWatch {
 public:
  ParentWatch() {
#ifdef _WIN32
    const DWORD self = GetCurrentProcessId();
    HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    if (snapshot != INVALID_HANDLE_VALUE) {
      PROCESSENTRY32 entry = {};
      entry.dwSize = sizeof(entry);
      for (BOOL more = Process32First(snapshot, &entry); more;
           more = Process32Next(snapshot, &entry)) {
        if (entry.th32ProcessID == self) {
          m_parent = OpenProcess(SYNCHRONIZE, FALSE, entry.th32ParentProcessID);
          break;
        }
      }
      CloseHandle(snapshot);
    }
#else
    m_parent = getppid();
#endif
  }
  ~ParentWatch() {
#ifdef _WIN32
    if (m_parent) CloseHandle(m_parent);
#endif
  }
  ParentWatch(const ParentWatch&) = delete;
  ParentWatch& operator=(const ParentWatch&) = delete;

  bool Gone() const {
#ifdef _WIN32
    // A parent that could not be opened (already gone, or not ours to look
    // at) is not watched: the job object still ends the boards.
    return m_parent && WaitForSingleObject(m_parent, 0) == WAIT_OBJECT_0;
#else
    return getppid() != m_parent;
#endif
  }

 private:
#ifdef _WIN32
  HANDLE m_parent = nullptr;
#else
  pid_t m_parent = 0;
#endif
};

}  // namespace simplat
