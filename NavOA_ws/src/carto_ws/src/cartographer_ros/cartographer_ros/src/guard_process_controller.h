#pragma once

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace guard_process {

class ProcessController {
 public:
  virtual ~ProcessController() = default;
  virtual void kill_node(const std::string& name) = 0;
  virtual void terminate_group(int pid) = 0;
  virtual bool is_running(int pid) = 0;
  virtual int launch(const std::vector<std::string>& cmd) = 0;
};

class SystemProcessController : public ProcessController {
 public:
  void kill_node(const std::string& name) override {
    const pid_t pid = fork();
    if (pid < 0) {
      throw std::runtime_error(std::strerror(errno));
    }
    if (pid == 0) {
      const int fd = ::open("/dev/null", O_RDWR);
      if (fd >= 0) {
        dup2(fd, STDOUT_FILENO);
        dup2(fd, STDERR_FILENO);
        if (fd > 2) {
          close(fd);
        }
      }
      execlp("rosnode", "rosnode", "kill", name.c_str(), static_cast<char*>(nullptr));
      _exit(127);
    }
    int status = 0;
    waitpid(pid, &status, 0);
  }

  void terminate_group(int pid) override {
    if (pid <= 0) {
      return;
    }
    if (::killpg(pid, SIGTERM) != 0 && errno != ESRCH) {
      return;
    }
  }

  bool is_running(int pid) override {
    if (pid <= 0) {
      return false;
    }
    int status = 0;
    const pid_t got = waitpid(pid, &status, WNOHANG);
    if (got == 0) {
      return true;
    }
    if (got == pid) {
      return false;
    }
    return ::kill(pid, 0) == 0;
  }

  int launch(const std::vector<std::string>& cmd) override {
    if (cmd.empty()) {
      throw std::runtime_error("empty command");
    }
    int pipefd[2];
    if (pipe(pipefd) != 0) {
      throw std::runtime_error(std::strerror(errno));
    }
    const pid_t pid = fork();
    if (pid < 0) {
      close(pipefd[0]);
      close(pipefd[1]);
      throw std::runtime_error(std::strerror(errno));
    }
    if (pid == 0) {
      setsid();
      close(pipefd[0]);
      fcntl(pipefd[1], F_SETFD, FD_CLOEXEC);
      const int fd = ::open("/dev/null", O_RDWR);
      if (fd >= 0) {
        dup2(fd, STDIN_FILENO);
        dup2(fd, STDOUT_FILENO);
        dup2(fd, STDERR_FILENO);
        if (fd > 2) {
          close(fd);
        }
      }
      std::vector<char*> argv;
      argv.reserve(cmd.size() + 1);
      for (const auto& arg : cmd) {
        argv.push_back(const_cast<char*>(arg.c_str()));
      }
      argv.push_back(nullptr);
      execvp(argv[0], argv.data());
      const int err = errno;
      (void)!write(pipefd[1], &err, sizeof(err));
      _exit(127);
    }
    close(pipefd[1]);
    int err = 0;
    const ssize_t n = read(pipefd[0], &err, sizeof(err));
    close(pipefd[0]);
    if (n > 0) {
      int status = 0;
      waitpid(pid, &status, 0);
      throw std::runtime_error(std::string("No such file or directory: '") + cmd[0] + "'");
    }
    return pid;
  }
};

class FakeProcessController : public ProcessController {
 public:
  FakeProcessController(std::string trace, bool launch_fail, bool child_exit)
      : trace_(std::move(trace)), launch_fail_(launch_fail), child_exit_(child_exit) {}

  void kill_node(const std::string& name) override { write("kill " + name); }

  void terminate_group(int pid) override {
    write("term");
    if (pid > 0) {
      ::killpg(pid, SIGTERM);
    }
  }

  bool is_running(int pid) override {
    if (pid <= 0) {
      return false;
    }
    int status = 0;
    const pid_t got = waitpid(pid, &status, WNOHANG);
    if (got == pid) {
      return false;
    }
    return ::kill(pid, 0) == 0;
  }

  int launch(const std::vector<std::string>& cmd) override {
    std::ostringstream line;
    line << "launch";
    for (const auto& arg : cmd) {
      line << " " << arg;
    }
    if (launch_fail_) {
      throw std::runtime_error(std::string("No such file or directory: '") +
                               (cmd.empty() ? "roslaunch" : cmd[0]) + "'");
    }
    write(line.str());
    const pid_t pid = fork();
    if (pid < 0) {
      throw std::runtime_error(std::strerror(errno));
    }
    if (pid == 0) {
      setsid();
      if (child_exit_) {
        _exit(0);
      }
      execlp("sleep", "sleep", "60", static_cast<char*>(nullptr));
      _exit(127);
    }
    write("pid " + std::to_string(pid));
    return pid;
  }

 private:
  void write(const std::string& line) {
    FILE* file = fopen(trace_.c_str(), "a");
    if (file == nullptr) {
      return;
    }
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    fprintf(file, "%.3f %s\n", static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) / 1e9,
            line.c_str());
    fflush(file);
    fclose(file);
  }

  std::string trace_;
  bool launch_fail_ = false;
  bool child_exit_ = false;
};

}  // namespace guard_process
