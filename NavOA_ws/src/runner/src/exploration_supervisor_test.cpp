#include "exploration_supervisor.hpp"

#include <chrono>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <dirent.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

namespace {

int g_checks = 0;
int g_fails = 0;
const char* kFake = "/userdata/runner_manager_release/itest/fake_explore";
const char* kWork = "/userdata/runner_manager_release/itest/work";
int g_case = 0;

void expect(bool ok, const char* text, int line) {
    ++g_checks;
    if (!ok) {
        ++g_fails;
        std::cerr << "FAIL " << line << ": " << text << "\n";
    }
}

#define EXPECT(cond) expect(static_cast<bool>(cond), #cond, __LINE__)

bool contains(const std::vector<std::string>& lines, const std::string& needle) {
    for (const std::string& line : lines) {
        if (line.find(needle) != std::string::npos) {
            return true;
        }
    }
    return false;
}

int count_event(const std::vector<std::string>& events, const std::string& name) {
    int count = 0;
    for (const std::string& event : events) {
        if (event == name) {
            ++count;
        }
    }
    return count;
}

class Canary {
public:
    Canary() {
        pid_ = ::fork();
        if (pid_ == 0) {
            if (::setsid() < 0) {
                _exit(1);
            }
            for (;;) {
                ::pause();
            }
        }
        const pid_t parent_group = ::getpgrp();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (pid_ > 0 && std::chrono::steady_clock::now() < deadline) {
            runner::ProcessStat stat;
            if (runner::read_process_stat(pid_, stat) && stat.pgrp == pid_ && stat.session == pid_ &&
                stat.pgrp != parent_group) {
                start_ = stat.start_ticks;
                pgid_ = stat.pgrp;
                break;
            }
            timespec delay{0, 20 * 1000 * 1000};
            ::nanosleep(&delay, nullptr);
        }
    }

    ~Canary() {
        if (pid_ > 0) {
            ::kill(pid_, SIGKILL);
            int status = 0;
            ::waitpid(pid_, &status, 0);
        }
    }

    bool ok() const {
        runner::ProcessStat stat;
        return pid_ > 0 && runner::read_process_stat(pid_, stat) && stat.pid == pid_ &&
               stat.start_ticks == start_ && stat.pgrp == pgid_ && stat.state != 'Z' &&
               stat.pgrp != ::getpgrp();
    }

    pid_t pgid() const { return pgid_; }

private:
    pid_t pid_ = -1;
    pid_t pgid_ = -1;
    unsigned long long start_ = 0;
};

bool zombie_child_of_self() {
    DIR* proc = ::opendir("/proc");
    if (proc == nullptr) {
        return false;
    }
    bool found = false;
    while (dirent* entry = ::readdir(proc)) {
        if (entry->d_name[0] < '1' || entry->d_name[0] > '9') {
            continue;
        }
        runner::ProcessStat stat;
        if (!runner::read_process_stat(std::atoi(entry->d_name), stat)) {
            continue;
        }
        if (stat.ppid == ::getpid() && stat.state == 'Z') {
            found = true;
            break;
        }
    }
    ::closedir(proc);
    return found;
}

std::string make_case(const std::string& mode) {
    const std::string dir = std::string(kWork) + "/" + std::to_string(::getpid()) + "-" +
                            std::to_string(++g_case);
    ::mkdir(kWork, 0755);
    ::mkdir(dir.c_str(), 0755);
    std::ofstream file(dir + "/mode");
    file << mode;
    return dir;
}

runner::SupervisorOptions options_for(const std::string& dir, double timeout) {
    runner::SupervisorOptions options;
    options.argv = {kFake, dir};
    options.stop_timeout_sec = timeout;
    return options;
}

bool wait_file(const std::string& path) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        std::ifstream input(path);
        if (input.good()) {
            return true;
        }
        timespec delay{0, 20 * 1000 * 1000};
        ::nanosleep(&delay, nullptr);
    }
    return false;
}

bool read_ids(const std::string& path, pid_t& pid, pid_t& pgid) {
    std::ifstream input(path);
    int sid = 0;
    int ppid = 0;
    if (!(input >> pid >> pgid >> sid >> ppid)) {
        return false;
    }
    return pid > 1 && pgid > 1;
}

bool wait_gone(pid_t pid) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        runner::ProcessStat stat;
        if (!runner::read_process_stat(pid, stat)) {
            return true;
        }
        timespec delay{0, 20 * 1000 * 1000};
        ::nanosleep(&delay, nullptr);
    }
    return false;
}

bool wait_not_running(runner::ExplorationProcessSupervisor& supervisor) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
        supervisor.refresh();
        if (!supervisor.running()) {
            return true;
        }
        timespec delay{0, 20 * 1000 * 1000};
        ::nanosleep(&delay, nullptr);
    }
    return !supervisor.running();
}

void test_parser_and_timeout() {
    runner::ProcessStat self;
    EXPECT(runner::read_process_stat(::getpid(), self));
    EXPECT(self.pid == ::getpid());
    EXPECT(self.start_ticks != 0);
    runner::ExplorationProcessSupervisor supervisor(runner::SupervisorOptions{});
    EXPECT(supervisor.stop_timeout_sec() == 3.0);
    supervisor.stop();
    EXPECT(supervisor.events().empty());
}

void test_launch_skip_and_term(Canary& canary) {
    const std::string dir = make_case("sleep");
    runner::ExplorationProcessSupervisor supervisor(options_for(dir, 0.4));
    supervisor.launch();
    EXPECT(supervisor.running());
    EXPECT(wait_file(dir + "/child"));
    const auto id = supervisor.child();
    EXPECT(id.has_value());
    EXPECT(id->verified);
    EXPECT(id->pgid == id->pid);
    EXPECT(id->sid == id->pid);
    EXPECT(id->pgid != ::getpgrp());
    EXPECT(id->pgid != canary.pgid());
    EXPECT(count_event(supervisor.events(), "launch") == 1);
    EXPECT(count_event(supervisor.events(), "query") == 0);
    const pid_t first = id->pid;
    const unsigned long long started = id->start_ticks;
    supervisor.launch();
    EXPECT(supervisor.running());
    EXPECT(supervisor.child()->pid == first);
    EXPECT(supervisor.child()->start_ticks == started);
    EXPECT(count_event(supervisor.events(), "launch_skipped") == 1);
    EXPECT(count_event(supervisor.events(), "query") == 1);
    supervisor.stop();
    EXPECT(supervisor.last_stop_signal() == SIGTERM);
    EXPECT(!supervisor.running());
    EXPECT(wait_gone(first));
    EXPECT(canary.ok());
    EXPECT(!zombie_child_of_self());
}

void test_exit_and_relaunch(Canary& canary) {
    const std::string immediate = make_case("exit-now");
    runner::ExplorationProcessSupervisor once(options_for(immediate, 0.4));
    once.launch();
    EXPECT(wait_not_running(once));
    EXPECT(once.presence() == runner::ChildPresence::Exited);
    EXPECT(contains(once.logs(), "exited immediately") || contains(once.logs(), "child exited"));
    EXPECT(!zombie_child_of_self());
    once.stop();
    EXPECT(canary.ok());

    pid_t old_pid = -1;
    {
        const std::string soon = make_case("exit-soon");
        runner::ExplorationProcessSupervisor again(options_for(soon, 0.4));
        again.launch();
        EXPECT(wait_not_running(again));
        EXPECT(again.presence() == runner::ChildPresence::Exited);
        EXPECT(again.child().has_value());
        old_pid = again.child()->pid;
        EXPECT(!zombie_child_of_self());
    }
    const std::string restarted = make_case("sleep");
    runner::ExplorationProcessSupervisor relaunch(options_for(restarted, 0.4));
    relaunch.launch();
    EXPECT(relaunch.running());
    EXPECT(relaunch.child()->pid != old_pid);
    const pid_t live = relaunch.child()->pid;
    ::kill(live, SIGKILL);
    EXPECT(wait_not_running(relaunch));
    EXPECT(!zombie_child_of_self());
    relaunch.launch();
    EXPECT(relaunch.running());
    EXPECT(relaunch.child()->pid != live);
    relaunch.stop();
    EXPECT(canary.ok());
}

void test_ignore_term(Canary& canary) {
    const std::string dir = make_case("ignore-term");
    runner::ExplorationProcessSupervisor supervisor(options_for(dir, 0.4));
    supervisor.launch();
    EXPECT(wait_file(dir + "/child"));
    EXPECT(supervisor.running());
    const pid_t pid = supervisor.child()->pid;
    const auto started = std::chrono::steady_clock::now();
    supervisor.stop();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    EXPECT(supervisor.last_stop_signal() == SIGKILL);
    EXPECT(seconds >= 0.25);
    EXPECT(seconds < 2.0);
    EXPECT(wait_gone(pid));
    EXPECT(contains(supervisor.logs(), "SIGKILL"));
    EXPECT(canary.ok());
    EXPECT(!zombie_child_of_self());
}

void test_group_and_orphan(Canary& canary) {
    const std::string dir = make_case("grandchild");
    runner::ExplorationProcessSupervisor supervisor(options_for(dir, 0.4));
    supervisor.launch();
    EXPECT(wait_file(dir + "/grand"));
    pid_t child_pid = 0;
    pid_t child_pgid = 0;
    pid_t grand_pid = 0;
    pid_t grand_pgid = 0;
    EXPECT(read_ids(dir + "/child", child_pid, child_pgid));
    EXPECT(read_ids(dir + "/grand", grand_pid, grand_pgid));
    EXPECT(child_pgid == supervisor.child()->pgid);
    EXPECT(grand_pgid == child_pgid);
    EXPECT(grand_pgid != canary.pgid());
    supervisor.stop();
    EXPECT(supervisor.last_stop_signal() == SIGTERM);
    EXPECT(wait_gone(child_pid));
    EXPECT(wait_gone(grand_pid));
    EXPECT(canary.ok());

    const std::string orphan_dir = make_case("grandchild");
    runner::ExplorationProcessSupervisor orphan(options_for(orphan_dir, 0.4));
    orphan.launch();
    EXPECT(wait_file(orphan_dir + "/grand"));
    pid_t leader = 0;
    pid_t leader_pgid = 0;
    pid_t leftover = 0;
    pid_t leftover_pgid = 0;
    EXPECT(read_ids(orphan_dir + "/child", leader, leader_pgid));
    EXPECT(read_ids(orphan_dir + "/grand", leftover, leftover_pgid));
    runner::ProcessStat before;
    EXPECT(runner::read_process_stat(leftover, before));
    ::kill(leader, SIGKILL);
    const auto zombie_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    bool leader_zombie = false;
    while (std::chrono::steady_clock::now() < zombie_deadline) {
        runner::ProcessStat leader_stat;
        if (runner::read_process_stat(leader, leader_stat) && leader_stat.state == 'Z') {
            leader_zombie = true;
            break;
        }
        timespec delay;
        delay.tv_sec = 0;
        delay.tv_nsec = 20 * 1000 * 1000;
        ::nanosleep(&delay, nullptr);
    }
    EXPECT(leader_zombie);
    orphan.stop();
    runner::ProcessStat after;
    EXPECT(runner::read_process_stat(leftover, after));
    EXPECT(after.start_ticks == before.start_ticks);
    EXPECT(after.pgrp == leftover_pgid);
    EXPECT(contains(orphan.logs(), "already exited") || !orphan.running());
    EXPECT(canary.ok());
    ::kill(leftover, SIGKILL);
    EXPECT(wait_gone(leftover));
    EXPECT(!zombie_child_of_self());
}

void test_failures(Canary& canary) {
    runner::SupervisorOptions broken;
    broken.argv = {kFake, make_case("sleep")};
    broken.stop_timeout_sec = 0.4;
    broken.fork_fn = []() {
        errno = EAGAIN;
        return static_cast<pid_t>(-1);
    };
    runner::ExplorationProcessSupervisor no_fork(broken);
    no_fork.launch();
    EXPECT(!no_fork.running());
    EXPECT(count_event(no_fork.events(), "launch") == 0);
    EXPECT(contains(no_fork.logs(), "fork failed"));
    EXPECT(canary.ok());

    runner::SupervisorOptions missing;
    missing.argv = {"/userdata/runner_manager_release/itest/does_not_exist"};
    missing.stop_timeout_sec = 0.4;
    runner::ExplorationProcessSupervisor no_exec(missing);
    no_exec.launch();
    EXPECT(!no_exec.running());
    EXPECT(!no_exec.child().has_value());
    EXPECT(contains(no_exec.logs(), "exec failed"));
    EXPECT(!zombie_child_of_self());
    EXPECT(canary.ok());
}

void test_destructor_cleans(Canary& canary) {
    const std::string dir = make_case("sleep");
    pid_t pid = -1;
    {
        runner::ExplorationProcessSupervisor supervisor(options_for(dir, 0.4));
        supervisor.launch();
        EXPECT(supervisor.running());
        pid = supervisor.child()->pid;
    }
    EXPECT(wait_gone(pid));
    EXPECT(canary.ok());
    EXPECT(!zombie_child_of_self());
}

}  // namespace

int main() {
    Canary canary;
    EXPECT(canary.ok());
    test_parser_and_timeout();
    test_launch_skip_and_term(canary);
    test_exit_and_relaunch(canary);
    test_ignore_term(canary);
    test_group_and_orphan(canary);
    test_failures(canary);
    test_destructor_cleans(canary);
    EXPECT(canary.ok());
    EXPECT(!zombie_child_of_self());
    if (g_fails != 0) {
        std::cerr << "SUPERVISOR_FAIL checks=" << g_checks << " fails=" << g_fails << "\n";
        return 1;
    }
    std::cout << "SUPERVISOR_PASS checks=" << g_checks << "\n";
    return 0;
}
