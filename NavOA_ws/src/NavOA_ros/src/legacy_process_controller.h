#ifndef NAVOA_LEGACY_PROCESS_CONTROLLER_H_
#define NAVOA_LEGACY_PROCESS_CONTROLLER_H_

#include <ros/ros.h>

#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Replaceable process backend for map_control and map_odom_freezer.
// The system backend matches the Python subprocess calls. Tests select
// process_backend=fake so roslaunch, rosnode and map_saver are never executed.
class LegacyProcessController {
 public:
  virtual ~LegacyProcessController() = default;
  virtual pid_t launch(const std::vector<std::string>& argv) = 0;
  virtual void send_signal(pid_t pid, int sig) = 0;
  virtual bool running(pid_t pid) = 0;
  virtual int run_and_wait(const std::vector<std::string>& argv) = 0;
  virtual void kill_node(const std::string& node_name) = 0;
};

class SystemLegacyProcessController : public LegacyProcessController {
 public:
  pid_t launch(const std::vector<std::string>& argv) override {
    return spawn(argv, false);
  }

  void send_signal(pid_t pid, int sig) override {
    if (pid <= 0 || ::kill(pid, sig) != 0) {
      throw std::runtime_error(std::string("kill failed: ") + std::strerror(errno));
    }
  }

  bool running(pid_t pid) override {
    if (pid <= 0) {
      return false;
    }
    int status = 0;
    const pid_t got = ::waitpid(pid, &status, WNOHANG);
    if (got == pid) {
      return false;
    }
    if (got < 0 && errno == ECHILD) {
      return false;
    }
    return ::kill(pid, 0) == 0 || errno == EPERM;
  }

  int run_and_wait(const std::vector<std::string>& argv) override {
    const pid_t pid = spawn(argv, true);
    int status = 0;
    if (::waitpid(pid, &status, 0) < 0) {
      throw std::runtime_error(std::string("wait failed: ") + std::strerror(errno));
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
      throw std::runtime_error("child command failed");
    }
    return 0;
  }

  void kill_node(const std::string& node_name) override {
    run_and_wait({"rosnode", "kill", node_name});
  }

 private:
  static pid_t spawn(const std::vector<std::string>& argv, bool read_output) {
    if (argv.empty()) {
      throw std::runtime_error("empty command");
    }
    int pipefd[2] = {-1, -1};
    int errfd[2] = {-1, -1};
    if (::pipe(pipefd) != 0 || ::pipe(errfd) != 0) {
      throw std::runtime_error(std::string("pipe failed: ") + std::strerror(errno));
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
      ::close(pipefd[0]);
      ::close(pipefd[1]);
      ::close(errfd[0]);
      ::close(errfd[1]);
      throw std::runtime_error(std::string("fork failed: ") + std::strerror(errno));
    }
    if (pid == 0) {
      ::close(pipefd[0]);
      ::close(errfd[0]);
      if (!read_output) {
        ::dup2(pipefd[1], STDOUT_FILENO);
        ::dup2(pipefd[1], STDERR_FILENO);
      }
      ::close(pipefd[1]);
      std::vector<char*> args;
      args.reserve(argv.size() + 1);
      for (const auto& item : argv) {
        args.push_back(const_cast<char*>(item.c_str()));
      }
      args.push_back(nullptr);
      ::execvp(args[0], args.data());
      const int err = errno;
      (void)::write(errfd[1], &err, sizeof(err));
      _exit(127);
    }
    ::close(pipefd[1]);
    ::close(errfd[1]);
    int err = 0;
    const ssize_t got = ::read(errfd[0], &err, sizeof(err));
    ::close(errfd[0]);
    if (got > 0) {
      int status = 0;
      ::waitpid(pid, &status, 0);
      ::close(pipefd[0]);
      throw std::runtime_error(std::string("No such file or directory: '") + argv[0] + "'");
    }
    if (!read_output) {
      // Python keeps stdout/stderr as PIPE and never reads them.
      ::close(pipefd[0]);
      return pid;
    }
    char sink[256];
    while (::read(pipefd[0], sink, sizeof(sink)) > 0) {
    }
    ::close(pipefd[0]);
    return pid;
  }
};

class FakeLegacyProcessController : public LegacyProcessController {
 public:
  FakeLegacyProcessController(std::string trace, bool launch_fail, bool ignore_sigint,
                              bool saver_fail, bool kill_fail)
      : trace_(std::move(trace)),
        launch_fail_(launch_fail),
        ignore_sigint_(ignore_sigint),
        saver_fail_(saver_fail),
        kill_fail_(kill_fail) {}

  pid_t launch(const std::vector<std::string>& argv) override {
    if (launch_fail_) {
      throw std::runtime_error("No such file or directory: 'roslaunch'");
    }
    int pipefd[2] = {-1, -1};
    if (::pipe(pipefd) != 0) {
      throw std::runtime_error("fake pipe failed");
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
      ::close(pipefd[0]);
      ::close(pipefd[1]);
      throw std::runtime_error("fake fork failed");
    }
    if (pid == 0) {
      ::close(pipefd[0]);
      if (ignore_sigint_) {
        std::signal(SIGINT, SIG_IGN);
      } else {
        std::signal(SIGINT, [](int) { _exit(0); });
      }
      std::signal(SIGTERM, [](int) { _exit(0); });
      const char ready = 1;
      (void)::write(pipefd[1], &ready, 1);
      ::close(pipefd[1]);
      for (;;) {
        ::pause();
      }
    }
    ::close(pipefd[1]);
    char ready = 0;
    (void)::read(pipefd[0], &ready, 1);
    ::close(pipefd[0]);
    note("launch " + join(argv));
    note("pid " + std::to_string(pid));
    return pid;
  }

  void send_signal(pid_t pid, int sig) override {
    const char* name = sig == SIGINT ? "SIGINT" : sig == SIGTERM ? "SIGTERM" : "SIG";
    note(std::string("signal ") + name + " " + std::to_string(pid));
    if (pid <= 0 || ::kill(pid, sig) != 0) {
      throw std::runtime_error("fake signal failed");
    }
  }

  bool running(pid_t pid) override {
    if (pid <= 0) {
      return false;
    }
    int status = 0;
    const pid_t got = ::waitpid(pid, &status, WNOHANG);
    if (got == pid || (got < 0 && errno == ECHILD)) {
      return false;
    }
    return ::kill(pid, 0) == 0 || errno == EPERM;
  }

  int run_and_wait(const std::vector<std::string>& argv) override {
    note("saver " + join(argv));
    if (saver_fail_) {
      throw std::runtime_error("map_saver failed");
    }
    return 0;
  }

  void kill_node(const std::string& node_name) override {
    note("kill " + node_name);
    if (kill_fail_) {
      throw std::runtime_error("rosnode kill failed");
    }
  }

 private:
  static std::string join(const std::vector<std::string>& argv) {
    std::ostringstream out;
    for (size_t i = 0; i < argv.size(); ++i) {
      if (i) {
        out << ' ';
      }
      out << argv[i];
    }
    return out.str();
  }

  void note(const std::string& text) const {
    if (trace_.empty()) {
      return;
    }
    struct timespec ts;
    ::clock_gettime(CLOCK_REALTIME, &ts);
    std::ofstream out(trace_, std::ios::app);
    out.setf(std::ios::fixed);
    out.precision(3);
    out << static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) / 1e9
        << " " << text << "\n";
  }

  std::string trace_;
  bool launch_fail_;
  bool ignore_sigint_;
  bool saver_fail_;
  bool kill_fail_;
};

inline std::unique_ptr<LegacyProcessController> make_legacy_process_controller(
    ros::NodeHandle& private_nh) {
  std::string backend = "system";
  private_nh.param("process_backend", backend, backend);
  if (backend == "fake") {
    std::string trace;
    bool launch_fail = false;
    bool ignore_sigint = false;
    bool saver_fail = false;
    bool kill_fail = false;
    private_nh.param("process_trace", trace, trace);
    private_nh.param("fake_launch_fail", launch_fail, launch_fail);
    private_nh.param("fake_ignore_sigint", ignore_sigint, ignore_sigint);
    private_nh.param("fake_saver_fail", saver_fail, saver_fail);
    private_nh.param("fake_kill_fail", kill_fail, kill_fail);
    return std::unique_ptr<LegacyProcessController>(new FakeLegacyProcessController(
        trace, launch_fail, ignore_sigint, saver_fail, kill_fail));
  }
  return std::unique_ptr<LegacyProcessController>(new SystemLegacyProcessController());
}

#endif
