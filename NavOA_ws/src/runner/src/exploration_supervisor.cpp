#include "exploration_supervisor.hpp"

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <utility>

#include <fcntl.h>
#include <sys/syscall.h>
#include <time.h>
#include <sys/wait.h>
#include <unistd.h>

namespace runner {
namespace {

struct FailNote {
    int stage = 0;
    int err = 0;
};

constexpr int kSetsidStage = 1;
constexpr int kExecStage = 2;

ssize_t read_some(int fd, void* buffer, std::size_t size) {
    auto* bytes = static_cast<unsigned char*>(buffer);
    std::size_t got = 0;
    while (got < size) {
        const ssize_t result = ::read(fd, bytes + got, size - got);
        if (result == 0) {
            return static_cast<ssize_t>(got);
        }
        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        got += static_cast<std::size_t>(result);
    }
    return static_cast<ssize_t>(got);
}

void reset_child_signals() {
    sigset_t empty;
    sigemptyset(&empty);
    sigprocmask(SIG_SETMASK, &empty, nullptr);
    for (int number = 1; number < 32; ++number) {
        if (number == SIGKILL || number == SIGSTOP) {
            continue;
        }
        std::signal(number, SIG_DFL);
    }
}

int open_pidfd(pid_t pid) {
    return static_cast<int>(::syscall(__NR_pidfd_open, pid, 0));
}

int probe_pidfd(int pidfd) {
    return static_cast<int>(::syscall(__NR_pidfd_send_signal, pidfd, 0, nullptr, 0));
}

}  // namespace

bool read_process_stat(pid_t pid, ProcessStat& out) {
    const std::string path = "/proc/" + std::to_string(pid) + "/stat";
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    char buffer[1024];
    const ssize_t count = ::read(fd, buffer, sizeof(buffer) - 1);
    ::close(fd);
    if (count <= 0) {
        return false;
    }
    buffer[count] = '\0';
    char* end = std::strrchr(buffer, ')');
    if (end == nullptr || *(end + 1) == '\0') {
        return false;
    }
    std::vector<std::string> fields;
    std::istringstream input(end + 2);
    std::string field;
    while (input >> field) {
        fields.push_back(field);
    }
    if (fields.size() < 20 || fields[0].size() != 1) {
        return false;
    }
    ProcessStat parsed;
    parsed.pid = std::atoi(buffer);
    parsed.state = fields[0][0];
    parsed.ppid = std::atoi(fields[1].c_str());
    parsed.pgrp = std::atoi(fields[2].c_str());
    parsed.session = std::atoi(fields[3].c_str());
    parsed.start_ticks = std::strtoull(fields[19].c_str(), nullptr, 10);
    if (parsed.pid != pid || parsed.start_ticks == 0) {
        return false;
    }
    out = parsed;
    return true;
}

ExplorationProcessSupervisor::ExplorationProcessSupervisor(SupervisorOptions options)
    : options_(std::move(options)), stop_timeout_sec_(options_.stop_timeout_sec) {
    if (!(stop_timeout_sec_ > 0.0)) {
        stop_timeout_sec_ = 3.0;
    }
}

ExplorationProcessSupervisor::~ExplorationProcessSupervisor() {
    stop();
}

void ExplorationProcessSupervisor::emit(LogLevel level, const std::string& text) {
    logs_.push_back(text);
    if (options_.log) {
        options_.log(level, text);
    }
}

void ExplorationProcessSupervisor::refresh() {
    if (!handle_ || handle_->reaped) {
        if (handle_ && handle_->reaped) {
            presence_ = ChildPresence::Exited;
        }
        return;
    }
    int status = 0;
    pid_t result = -1;
    do {
        result = ::waitpid(handle_->id.pid, &status, WNOHANG);
    } while (result < 0 && errno == EINTR);
    if (result == handle_->id.pid) {
        handle_->reaped = true;
        handle_->status = status;
        presence_ = ChildPresence::Exited;
        emit(LogLevel::Info, "exploration child exited pid=" + std::to_string(handle_->id.pid));
        return;
    }
    if (result < 0 && errno == ECHILD) {
        handle_->reaped = true;
        presence_ = ChildPresence::Exited;
        emit(LogLevel::Warn, "exploration child was already reaped pid=" + std::to_string(handle_->id.pid));
        return;
    }
    presence_ = ChildPresence::Running;
}

std::optional<ChildIdentity> ExplorationProcessSupervisor::child() const {
    if (!handle_) {
        return std::nullopt;
    }
    return handle_->id;
}

void ExplorationProcessSupervisor::launch() {
    if (presence_ != ChildPresence::Absent) {
        events_.push_back("query");
        emit(LogLevel::Info, "exploration recorded: query");
        refresh();
        if (presence_ == ChildPresence::Running) {
            events_.push_back("launch_skipped");
            emit(LogLevel::Info, "exploration recorded: launch_skipped");
            return;
        }
    }
    if (!spawn()) {
        return;
    }
    refresh();
    events_.push_back("launch");
    emit(LogLevel::Info, "exploration recorded: launch");
}

void ExplorationProcessSupervisor::stop() {
    if (!handle_) {
        presence_ = ChildPresence::Absent;
        return;
    }
    events_.push_back("stop");
    emit(LogLevel::Info, "exploration recorded: stop");
    refresh();
    last_stop_signal_ = 0;
    if (presence_ == ChildPresence::Running) {
        if (!handle_->id.verified || !identity_matches(*handle_)) {
            emit(LogLevel::Error,
                 "exploration stop refused: process group ownership not verified pid=" +
                     std::to_string(handle_->id.pid));
        } else if (!signal_verified_group(SIGTERM)) {
            emit(LogLevel::Error, "exploration SIGTERM failed pid=" + std::to_string(handle_->id.pid));
        } else {
            last_stop_signal_ = SIGTERM;
            if (!wait_until_dead(stop_timeout_sec_)) {
                refresh();
                if (presence_ == ChildPresence::Running && identity_matches(*handle_) &&
                    signal_verified_group(SIGKILL)) {
                    last_stop_signal_ = SIGKILL;
                    emit(LogLevel::Warn, "exploration SIGKILL after timeout pid=" +
                                             std::to_string(handle_->id.pid));
                    wait_until_dead(1.0);
                } else if (presence_ == ChildPresence::Running) {
                    emit(LogLevel::Error,
                         "exploration SIGKILL refused: ownership not verified pid=" +
                             std::to_string(handle_->id.pid));
                }
            }
        }
    } else {
        emit(LogLevel::Info, "exploration stop found child already exited");
    }
    refresh();
    if (!handle_ || presence_ != ChildPresence::Running || !identity_matches(*handle_)) {
        handle_.reset();
        presence_ = ChildPresence::Absent;
    } else {
        emit(LogLevel::Error, "exploration child still running after stop pid=" +
                                  std::to_string(handle_->id.pid));
    }
}

bool ExplorationProcessSupervisor::spawn() {
    if (options_.argv.empty() || options_.argv.front().empty()) {
        emit(LogLevel::Error, "exploration exec failed: empty command");
        return false;
    }
    if (options_.argv.size() > 32) {
        emit(LogLevel::Error, "exploration exec failed: too many arguments");
        return false;
    }
    char* argv_stack[33];
    for (std::size_t index = 0; index < options_.argv.size(); ++index) {
        argv_stack[index] = options_.argv[index].data();
    }
    argv_stack[options_.argv.size()] = nullptr;
    int pipe_fd[2] = {-1, -1};
    if (::pipe(pipe_fd) != 0) {
        emit(LogLevel::Error, std::string("exploration fork failed: pipe ") + std::strerror(errno));
        return false;
    }
    ::fcntl(pipe_fd[1], F_SETFD, FD_CLOEXEC);
    const pid_t pid = options_.fork_fn ? options_.fork_fn() : ::fork();
    if (pid < 0) {
        const int err = errno;
        ::close(pipe_fd[0]);
        ::close(pipe_fd[1]);
        emit(LogLevel::Error, std::string("exploration fork failed: ") + std::strerror(err));
        return false;
    }
    if (pid == 0) {
        ::close(pipe_fd[0]);
        reset_child_signals();
        if (::setsid() < 0) {
            FailNote note{kSetsidStage, errno};
            if (::write(pipe_fd[1], &note, sizeof(note)) < 0) {
                _exit(126);
            }
            _exit(126);
        }
        const int devnull = ::open("/dev/null", O_RDWR);
        if (devnull >= 0) {
            ::dup2(devnull, STDIN_FILENO);
            ::dup2(devnull, STDOUT_FILENO);
            ::dup2(devnull, STDERR_FILENO);
            if (devnull > STDERR_FILENO) {
                ::close(devnull);
            }
        }
        ::execvp(argv_stack[0], argv_stack);
        FailNote note{kExecStage, errno};
        if (::write(pipe_fd[1], &note, sizeof(note)) < 0) {
            _exit(127);
        }
        _exit(127);
    }

    ::close(pipe_fd[1]);
    FailNote note;
    const ssize_t got = read_some(pipe_fd[0], &note, sizeof(note));
    ::close(pipe_fd[0]);
    if (got != 0) {
        int status = 0;
        while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
        }
        if (got == static_cast<ssize_t>(sizeof(note)) && note.stage == kSetsidStage) {
            emit(LogLevel::Error, std::string("exploration setsid failed: ") + std::strerror(note.err));
        } else if (got == static_cast<ssize_t>(sizeof(note)) && note.stage == kExecStage) {
            emit(LogLevel::Error, std::string("exploration exec failed: ") + std::strerror(note.err) +
                                      " path=" + options_.argv.front());
        } else {
            emit(LogLevel::Error, "exploration exec failed: incomplete startup report");
        }
        return false;
    }

    Handle handle;
    handle.id.pid = pid;
    ProcessStat stat;
    if (read_process_stat(pid, stat) && stat.pgrp == pid && stat.session == pid && stat.pgrp != ::getpgrp()) {
        handle.id.pgid = stat.pgrp;
        handle.id.sid = stat.session;
        handle.id.start_ticks = stat.start_ticks;
        handle.id.verified = true;
    }
    int status = 0;
    const pid_t reaped = ::waitpid(pid, &status, WNOHANG);
    if (reaped == pid) {
        handle.reaped = true;
        handle.status = status;
        handle_ = handle;
        presence_ = ChildPresence::Exited;
        emit(LogLevel::Info, "exploration child exited immediately pid=" + std::to_string(pid));
        return true;
    }
    if (!handle.id.verified) {
        const int pidfd = open_pidfd(pid);
        if (pidfd >= 0) {
            ::syscall(__NR_pidfd_send_signal, pidfd, SIGKILL, nullptr, 0);
            ::close(pidfd);
        }
        while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
        }
        emit(LogLevel::Error, "exploration setsid failed: child stayed in the supervisor group");
        return false;
    }
    handle_ = handle;
    presence_ = ChildPresence::Running;
    emit(LogLevel::Info, "exploration started pid=" + std::to_string(pid) +
                             " pgid=" + std::to_string(handle.id.pgid));
    return true;
}

bool ExplorationProcessSupervisor::identity_matches(const Handle& handle) const {
    if (!handle.id.verified || handle.id.pgid <= 1 || handle.id.pgid == ::getpgrp()) {
        return false;
    }
    ProcessStat stat;
    if (!read_process_stat(handle.id.pid, stat)) {
        return false;
    }
    return stat.pid == handle.id.pid && stat.start_ticks == handle.id.start_ticks &&
           stat.pgrp == handle.id.pgid && stat.session == handle.id.sid;
}

bool ExplorationProcessSupervisor::signal_verified_group(int signal_number) {
    if (!handle_ || !identity_matches(*handle_)) {
        emit(LogLevel::Error, "exploration stop refused: process group ownership not verified");
        return false;
    }
    const int pidfd = open_pidfd(handle_->id.pid);
    if (pidfd < 0) {
        emit(LogLevel::Error, std::string("exploration stop refused: pidfd_open failed: ") +
                                  std::strerror(errno));
        return false;
    }
    if (!identity_matches(*handle_)) {
        ::close(pidfd);
        emit(LogLevel::Error, "exploration stop refused: identity changed before killpg");
        return false;
    }
    const int result = ::killpg(handle_->id.pgid, signal_number);
    const int kill_errno = errno;
    ProcessStat after;
    const bool same = read_process_stat(handle_->id.pid, after) &&
                      after.start_ticks == handle_->id.start_ticks && after.pgrp == handle_->id.pgid;
    const int probe = probe_pidfd(pidfd);
    const int probe_errno = errno;
    ::close(pidfd);
    if (!same && probe != 0 && probe_errno == ESRCH) {
        refresh();
        if (result != 0 && kill_errno == ESRCH) {
            return true;
        }
    }
    if (!same) {
        handle_->id.verified = false;
        emit(LogLevel::Error, "exploration stop refused: identity changed during signal");
        return false;
    }
    if (result != 0) {
        if (kill_errno == ESRCH) {
            refresh();
            return true;
        }
        emit(LogLevel::Error, std::string("exploration signal failed: ") + std::strerror(kill_errno));
        return false;
    }
    return true;
}

bool ExplorationProcessSupervisor::wait_until_dead(double timeout_sec) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                              std::chrono::duration<double>(timeout_sec));
    while (std::chrono::steady_clock::now() < deadline) {
        refresh();
        if (presence_ != ChildPresence::Running) {
            return true;
        }
        timespec delay;
        delay.tv_sec = 0;
        delay.tv_nsec = 20 * 1000 * 1000;
        ::nanosleep(&delay, nullptr);
    }
    refresh();
    return presence_ != ChildPresence::Running;
}

}  // namespace runner
