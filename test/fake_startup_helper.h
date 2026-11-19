#pragma once

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>

// Only launches SDK-free shell fixtures; never connects to a robot.
class FakeStartupHelper {
public:
    explicit FakeStartupHelper(const std::string& body) {
        char pattern[] = "/tmp/rokae-startup-test-XXXXXX";
        const auto directory = mkdtemp(pattern);
        if (!directory) throw std::runtime_error("mkdtemp failed");
        directory_ = directory;
        path_ = directory_ + "/helper";
        std::ofstream script(path_);
        script << "#!/bin/sh\n" << body << '\n';
        script.close();
        if (!script || chmod(path_.c_str(), 0700) != 0) throw std::runtime_error("creating fake helper failed");
    }
    ~FakeStartupHelper() { std::filesystem::remove_all(directory_); }
    const std::string& path() const { return path_; }
private:
    std::string directory_, path_;
};
