#include "startup_reset.h"
#include "fake_startup_helper.h"

#include <gtest/gtest.h>
#include <cerrno>
#include <sys/wait.h>
#include <vector>

namespace rokae_ros2_control::detail {
namespace {
struct Backend {
    bool accepted{true}, confirmed{true}, idle_fails{false};
    std::vector<std::string> calls;
    bool claimIfIdleOrRealtime() { calls.emplace_back("inspect"); return accepted; }
    void stopRealtimeMove() { calls.emplace_back("stop"); }
    void stopStateStream() { calls.emplace_back("stream"); }
    void setIdle() {
        calls.emplace_back("idle");
        if (idle_fails) throw std::runtime_error("Idle rejected");
    }
    void powerOff() { calls.emplace_back("off"); }
    bool confirmIdleAndOff() { calls.emplace_back("verify"); return confirmed; }
    void disconnect() { calls.emplace_back("disconnect"); }
};

TEST(StartupReset, DisconnectsOnlyAfterIdleAndPowerOffAreConfirmed) {
    Backend backend;
    EXPECT_EQ(resetStartupSession(backend), StartupResetDecision::complete);
    EXPECT_EQ(backend.calls, (std::vector<std::string>{"inspect", "stop", "stream", "idle", "off", "verify", "disconnect"}));
}

TEST(StartupReset, RefusalNeverStopsPowersOffOrDisconnectsAnotherOperation) {
    Backend backend;
    backend.accepted = false;
    EXPECT_EQ(resetStartupSession(backend), StartupResetDecision::refused);
    EXPECT_EQ(backend.calls, (std::vector<std::string>{"inspect"}));
}

TEST(StartupReset, FailedReadbackCannotCompleteRecovery) {
    Backend backend;
    backend.confirmed = false;
    EXPECT_THROW(resetStartupSession(backend), std::runtime_error);
    EXPECT_EQ(backend.calls.back(), "verify");
}

TEST(StartupReset, RejectedIdleCannotReportSuccessfulRecovery) {
    Backend backend;
    backend.idle_fails = true;
    EXPECT_THROW(resetStartupSession(backend), std::runtime_error);
    EXPECT_EQ(backend.calls.back(), "idle");
}

TEST(StartupResetProcess, DistinguishesSuccessRefusalAndFailureWithoutExitingCaller) {
    for (const auto& item : std::vector<std::pair<int, StartupResetOutcome>>{
             {0, StartupResetOutcome::complete}, {kStartupResetRefused, StartupResetOutcome::refused},
             {1, StartupResetOutcome::failed}}) {
        FakeStartupHelper helper("[ \"$1\" = --startup-reset ] && [ \"$2\" = remote ] && [ \"$3\" = local ] || exit 2\nexit " + std::to_string(item.first));
        EXPECT_EQ(resetBeforeStartup({"remote", "local"}, std::chrono::seconds(1), helper.path()), item.second);
    }
}

TEST(StartupResetProcess, MissingHelperPreventsActivation) {
    EXPECT_EQ(resetBeforeStartup({"remote", "local"}, std::chrono::seconds(1), "/nonexistent/rokae-test-helper"),
              StartupResetOutcome::unavailable);
}

TEST(StartupResetProcess, HungHelperIsKilledWithinStartupBudget) {
    FakeStartupHelper helper("echo $$ > \"$0.pid\"\nwhile :; do :; done");
    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ(resetBeforeStartup({"remote", "local"}, std::chrono::milliseconds(150), helper.path()),
              StartupResetOutcome::timed_out);
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2));
    pid_t pid = -1;
    std::ifstream(helper.path() + ".pid") >> pid;
    ASSERT_GT(pid, 0);
    // Reap the test child if the nonblocking timeout cleanup has not done so.
    int status = 0;
    const auto result = waitpid(pid, &status, 0);
    EXPECT_TRUE((result == pid && WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL) ||
                (result == -1 && errno == ECHILD));
}
} // namespace
} // namespace rokae_ros2_control::detail
