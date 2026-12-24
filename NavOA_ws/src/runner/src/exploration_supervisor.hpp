// Supervises one exploration child in its own session.
// Signals are sent only after pidfd and /proc start-time still match that child.
// This class never calls pkill or killpg on any other process group.

#ifndef EXPLORATION_SUPERVISOR_HPP
#define EXPLORATION_SUPERVISOR_HPP

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <csignal>
#include <sys/types.h>

namespace runner {

enum class LogLevel { Info, Warn, Error };

struct SupervisorOptions {
    std::vector<std::string> argv;
    double stop_timeout_sec = 3.0;
    std::function<pid_t()> fork_fn;
    std::function<void(LogLevel, const std::string&)> log;
};

struct ProcessStat {
    pid_t pid = -1;
    char state = '?';
    pid_t ppid = -1;
    pid_t pgrp = -1;
    pid_t session = -1;
    unsigned long long start_ticks = 0;
};

struct ChildIdentity {
    pid_t pid = -1;
    pid_t pgid = -1;
    pid_t sid = -1;
    unsigned long long start_ticks = 0;
    bool verified = false;
};

enum class ChildPresence { Absent, Running, Exited };

bool read_process_stat(pid_t pid, ProcessStat& out);

class ExplorationProcessSupervisor {
public:
    explicit ExplorationProcessSupervisor(SupervisorOptions options);
    ~ExplorationProcessSupervisor();

    ExplorationProcessSupervisor(const ExplorationProcessSupervisor&) = delete;
    ExplorationProcessSupervisor& operator=(const ExplorationProcessSupervisor&) = delete;

    void launch();
    void stop();
    void refresh();

    ChildPresence presence() const { return presence_; }
    bool running() const { return presence_ == ChildPresence::Running; }
    std::optional<ChildIdentity> child() const;
    const std::vector<std::string>& events() const { return events_; }
    const std::vector<std::string>& logs() const { return logs_; }
    int last_stop_signal() const { return last_stop_signal_; }
    double stop_timeout_sec() const { return stop_timeout_sec_; }

    // Replace the argv used by the next launch(). Callers must stop() first so
    // the previous command is never mutated underneath a running child.
    void set_command(std::vector<std::string> argv) { options_.argv = std::move(argv); }

private:
    struct Handle {
        ChildIdentity id;
        bool reaped = false;
        int status = 0;
    };

    void emit(LogLevel level, const std::string& text);
    bool spawn();
    bool identity_matches(const Handle& handle) const;
    bool signal_verified_group(int signal_number);
    bool wait_until_dead(double timeout_sec);

    SupervisorOptions options_;
    double stop_timeout_sec_ = 3.0;
    std::optional<Handle> handle_;
    ChildPresence presence_ = ChildPresence::Absent;
    std::vector<std::string> events_;
    std::vector<std::string> logs_;
    int last_stop_signal_ = 0;
};

}  // namespace runner

#endif
