#pragma once
#include <spawn.h>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

extern char **environ;

namespace host {
class BootTool {
public:
    ~BootTool() { cancel(); }
    BootTool() = default;
    BootTool(const BootTool &) = delete;
    BootTool &operator=(const BootTool &) = delete;

    void start(const std::string &executable, const std::string &port, bool bootloader)
    {
        if (pid_ > 0) throw std::runtime_error("Mode tool already running");
        std::vector<std::string> args{executable, "--port", port, "--baud", "115200",
            "--before", "usb_reset", "--after",
            bootloader ? "no_reset" : "hard_reset", "--no-stub", "read_mac"};
        std::vector<char *> argv;
        for (auto &arg : args) argv.push_back(arg.data());
        argv.push_back(nullptr);
        pid_t child;
        int result = posix_spawnp(&child, executable.c_str(), nullptr, nullptr, argv.data(), environ);
        if (result) throw std::runtime_error(std::string("Cannot start esptool: ") + strerror(result));
        pid_ = child;
    }
    std::optional<int> poll()
    {
        if (pid_ < 0) return {};
        int status;
        auto result = waitpid(pid_, &status, WNOHANG);
        if (result == 0 || (result < 0 && errno == EINTR)) return {};
        pid_ = -1;
        if (result < 0) throw std::runtime_error("Cannot wait for esptool");
        if (WIFEXITED(status)) return WEXITSTATUS(status);
        return 128;
    }
    void cancel()
    {
        if (pid_ < 0) return;
        kill(pid_, SIGKILL);
        while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
        pid_ = -1;
    }
private:
    pid_t pid_ = -1;
};
}
