#include <catch2/catch.hpp>
#include <chrono>
#include <iostream>
#include <sstream>
#include <type_traits>
#include <thread>
#include "g1_chassis/daemon_core.hpp"
#include "g1_chassis/loco_client_interface.hpp"
#include "g1_chassis/protocol.hpp"

using namespace g1_chassis;

namespace {

class CaptureDaemonLog {
 public:
  CaptureDaemonLog() : previous_(std::cerr.rdbuf(output_.rdbuf())) {}
  ~CaptureDaemonLog() { std::cerr.rdbuf(previous_); }
  std::string text() const { return output_.str(); }

 private:
  std::ostringstream output_;
  std::streambuf *previous_;
};

class FakeLocoClient final : public ILocoClient {
 public:
  bool Initialize(const std::string &, std::string *) override { return true; }
  int32_t PrepareArm() override { return prepare_result; }
  int32_t GetFsmId(int32_t *value) override {
    ++fsm_id_calls;
    *value = fsm_id;
    return fsm_id_result;
  }
  int32_t GetFsmMode(int32_t *value) override {
    ++fsm_mode_calls;
    *value = fsm_mode;
    return fsm_mode_result;
  }
  int32_t GetBalanceMode(int32_t *value) override {
    ++balance_mode_calls;
    *value = balance_mode;
    return balance_mode_result;
  }
  // Record the exact velocity passed by the daemon without contacting hardware.
  int32_t SetVelocity(float vx, float vy, float omega, float duration) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(velocity_delay_ms));
    ++velocity_calls;
    last_vx = vx;
    last_vy = vy;
    last_omega = omega;
    last_duration = duration;
    if (velocity_failures_remaining > 0) {
      --velocity_failures_remaining;
      return velocity_failure_code;
    }
    return velocity_result;
  }
  int32_t StopMove() override {
    ++stop_calls;
    if (stop_failures_remaining > 0) {
      --stop_failures_remaining;
      return stop_failure_code;
    }
    return stop_result;
  }
  int32_t BalanceStand() override {
    ++balance_stand_calls;
    return 0;
  }
  int32_t Start() override {
    ++start_calls;
    return 0;
  }
  int32_t Damp() override { return 0; }
  int32_t StandUp() override { return 0; }

  int32_t prepare_result{0};
  int32_t velocity_result{0};
  int velocity_delay_ms{0};
  int32_t velocity_failure_code{3104};
  int velocity_failures_remaining{0};
  int32_t stop_result{0};
  int32_t stop_failure_code{3104};
  int stop_failures_remaining{0};
  int32_t fsm_id_result{0};
  int32_t fsm_mode_result{0};
  int32_t balance_mode_result{0};
  int velocity_calls{0};
  int stop_calls{0};
  int balance_stand_calls{0};
  int start_calls{0};
  int fsm_id_calls{0};
  int fsm_mode_calls{0};
  int balance_mode_calls{0};
  int32_t fsm_id{500};
  int32_t fsm_mode{2};
  int32_t balance_mode{1};
  float last_vx{0.0F};
  float last_vy{0.0F};
  float last_omega{0.0F};
  float last_duration{0.0F};
};

// Build a fixed-point IPC command using the same scaling as the ROS adapter.
CommandPacket VelocityCommand(float vx, float vy, float omega) {
  CommandPacket command{};
  command.type = static_cast<uint8_t>(PacketType::kCmd);
  command.vx = static_cast<int32_t>(vx * 10000.0F);
  command.vy = static_cast<int32_t>(vy * 10000.0F);
  command.omega = static_cast<int32_t>(omega * 10000.0F);
  return command;
}

// Enable motion for daemon-core tests without requiring a real SDK connection.
DaemonConfig MotionConfig() {
  DaemonConfig config;
  config.allow_motion = true;
  return config;
}

}  // namespace

TEST_CASE("CommandPacket struct layout is compact", "[ipc]") {
  // Expected: 1(type) + 1(seq) + 4(vx) + 4(vy) + 4(omega) + 10(reserved) = 24
  // The struct should have no padding between fields.
  static_assert(std::is_trivially_copyable<CommandPacket>::value,
                "CommandPacket must be trivially copyable for IPC");
  REQUIRE(sizeof(CommandPacket) == 24);
}

TEST_CASE("ReplyPacket struct layout is compact", "[ipc]") {
  // Expected: 1(type) + 1(seq) + 1(code) + 9(reserved) + 1(armed) + 1(faulted) + 2(reserved2) = 16
  static_assert(std::is_trivially_copyable<ReplyPacket>::value,
                "ReplyPacket must be trivially copyable for IPC");
  REQUIRE(sizeof(ReplyPacket) == 16);
}

TEST_CASE("Reply code values", "[ipc]") {
  REQUIRE(static_cast<uint8_t>(ReplyCode::kOk) == 0);
  REQUIRE(static_cast<uint8_t>(ReplyCode::kDisabled) == 1);
  REQUIRE(static_cast<uint8_t>(ReplyCode::kDisarmed) == 2);
  REQUIRE(static_cast<uint8_t>(ReplyCode::kFaulted) == 3);
  REQUIRE(static_cast<uint8_t>(ReplyCode::kMalformed) == 4);
  REQUIRE(static_cast<uint8_t>(ReplyCode::kSdkError) == 5);
}

TEST_CASE("PacketType values", "[ipc]") {
  REQUIRE(static_cast<uint8_t>(PacketType::kCmd) == 1);
  REQUIRE(static_cast<uint8_t>(PacketType::kReply) == 2);
}

TEST_CASE("velocity forwarding leaves operator locomotion mode untouched", "[daemon]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);

  const ReplyPacket reply = core.Handle(VelocityCommand(0.2F, 0.0F, 0.3F), 1);

  REQUIRE(reply.code == static_cast<uint8_t>(ReplyCode::kOk));
  REQUIRE(client.start_calls == 0);
  REQUIRE(client.balance_stand_calls == 0);
  REQUIRE(client.fsm_id_calls == 0);
  REQUIRE(client.fsm_mode_calls == 0);
  REQUIRE(client.balance_mode_calls == 0);
  REQUIRE(client.velocity_calls == 1);
  REQUIRE(client.last_vx == 0.2F);
  REQUIRE(client.last_omega == 0.3F);
}

TEST_CASE("zero velocity issues one stop after movement", "[daemon]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);

  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);
  const ReplyPacket first_zero = core.Handle(VelocityCommand(0.0F, 0.0F, 0.0F), 2);
  const ReplyPacket second_zero = core.Handle(VelocityCommand(0.0F, 0.0F, 0.0F), 3);

  REQUIRE(first_zero.code == static_cast<uint8_t>(ReplyCode::kOk));
  REQUIRE(second_zero.code == static_cast<uint8_t>(ReplyCode::kOk));
  REQUIRE(client.stop_calls == 1);
}

TEST_CASE("successful SDK command diagnostics are bounded and report actual velocity", "[daemon]") {
  FakeLocoClient client;
  auto config = MotionConfig();
  config.max_vx = 0.1F;
  DaemonCore core(config, client);
  CaptureDaemonLog captured;
  const auto original_flags = std::cerr.flags();
  auto command = VelocityCommand(0.2F, 0.0F, 0.3F);
  command.sequence = 255;
  core.Handle(command, 1'000'000'000ULL);
  const auto initial = captured.text();
  REQUIRE(initial.find("SetVelocity calls=1 cmd_seq=255 rpc=0") != std::string::npos);
  REQUIRE(initial.find("vx=0.100000") != std::string::npos);
  REQUIRE(initial.find("duration=0.300000") != std::string::npos);
  core.Handle(command, 1'060'000'000ULL);
  REQUIRE(captured.text() == initial);
  command.sequence = 0;
  core.Handle(command, 2'000'000'000ULL);
  REQUIRE(captured.text().find("SetVelocity calls=3 cmd_seq=0 rpc=0") != std::string::npos);
  REQUIRE(captured.text().find("gap_ms=940.000000") != std::string::npos);
  REQUIRE(std::cerr.flags() == original_flags);
  REQUIRE(client.fsm_id_calls == 0);
}

TEST_CASE("SDK errors and stop causes are logged without waiting for the summary", "[daemon]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);
  CaptureDaemonLog captured;
  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);
  client.velocity_result = 3104;
  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 60'000'001ULL);
  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 120'000'001ULL);
  REQUIRE(captured.text().find("SetVelocity calls=3 cmd_seq=") != std::string::npos);
  REQUIRE(captured.text().find("retrying on the next command before latching a fault") !=
          std::string::npos);
  REQUIRE(captured.text().find("rpc=3104") != std::string::npos);
  REQUIRE(captured.text().find("StopMove reason=velocity_rpc_error rpc=0") != std::string::npos);
  REQUIRE(core.faulted());
}

TEST_CASE("zero stop and motion resumption have immediate diagnostics", "[daemon]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);
  CaptureDaemonLog captured;
  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);
  core.Handle(VelocityCommand(0.0F, 0.0F, 0.0F), 2);
  REQUIRE(captured.text().find("StopMove reason=zero_command rpc=0") != std::string::npos);
  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 3);
  REQUIRE(captured.text().find("SetVelocity calls=2 cmd_seq=") != std::string::npos);
}

TEST_CASE("SDK velocity failure rejects the command", "[daemon]") {
  FakeLocoClient client;
  client.velocity_result = 3104;
  DaemonCore core(MotionConfig(), client);

  const ReplyPacket first = core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);
  REQUIRE(first.code == static_cast<uint8_t>(ReplyCode::kSdkError));
  REQUIRE(first.faulted == 0);
  REQUIRE_FALSE(core.faulted());

  const ReplyPacket second = core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 60'000'001ULL);

  REQUIRE(second.code == static_cast<uint8_t>(ReplyCode::kSdkError));
  REQUIRE(second.faulted == 1);
  REQUIRE(client.velocity_calls == 2);
  REQUIRE(client.stop_calls == 1);
  REQUIRE(core.faulted());
  REQUIRE_FALSE(core.armed());
}

TEST_CASE("a transient SDK failure is retried on the next command", "[daemon]") {
  FakeLocoClient client;
  client.velocity_failures_remaining = 1;
  DaemonCore core(MotionConfig(), client);

  REQUIRE(core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1).code ==
          static_cast<uint8_t>(ReplyCode::kSdkError));
  REQUIRE_FALSE(core.faulted());
  REQUIRE(core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 60'000'001ULL).code ==
          static_cast<uint8_t>(ReplyCode::kOk));
  REQUIRE(client.velocity_calls == 2);
  REQUIRE(client.stop_calls == 0);
  REQUIRE(core.armed());
}

TEST_CASE("a non-transport SDK rejection latches without a retry", "[daemon]") {
  FakeLocoClient client;
  client.velocity_result = 7301;
  DaemonCore core(MotionConfig(), client);

  const ReplyPacket reply = core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);

  REQUIRE(reply.faulted == 1);
  REQUIRE(client.velocity_calls == 1);
  REQUIRE(client.stop_calls == 1);
  REQUIRE(core.faulted());
}

TEST_CASE("a zero command supersedes a pending velocity retry", "[daemon]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);
  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);
  client.velocity_result = 3104;
  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 60'000'001ULL);

  client.velocity_result = 0;
  const ReplyPacket stop = core.Handle(VelocityCommand(0.0F, 0.0F, 0.0F), 120'000'001ULL);

  REQUIRE(stop.code == static_cast<uint8_t>(ReplyCode::kOk));
  REQUIRE(client.stop_calls == 1);
  REQUIRE_FALSE(core.faulted());
}

TEST_CASE("a slow velocity call starts the watchdog window on return", "[daemon]") {
  FakeLocoClient client;
  client.velocity_delay_ms = 50;
  DaemonCore core(MotionConfig(), client);

  REQUIRE(core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1'000'000'000ULL).code ==
          static_cast<uint8_t>(ReplyCode::kOk));
  REQUIRE_FALSE(core.CheckWatchdog(1'310'000'000ULL));
  REQUIRE(core.CheckWatchdog(1'500'000'000ULL));
}

TEST_CASE("SDK velocity duration stays within the motion watchdog", "[daemon]") {
  FakeLocoClient client;
  DaemonConfig config = MotionConfig();
  config.watchdog_ns = 300'000'000ULL;
  DaemonCore core(config, client);

  REQUIRE(core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1).code ==
          static_cast<uint8_t>(ReplyCode::kOk));
  REQUIRE(client.last_duration == Approx(0.3F));
}

TEST_CASE("watchdog fault rejects later motion commands", "[daemon]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);

  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);
  REQUIRE(core.CheckWatchdog(400'000'002ULL));
  const ReplyPacket reply = core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 400'000'003ULL);

  REQUIRE(reply.code == static_cast<uint8_t>(ReplyCode::kFaulted));
  REQUIRE(client.velocity_calls == 1);
}

TEST_CASE("watchdog retries an unconfirmed StopMove", "[daemon]") {
  FakeLocoClient client;
  client.stop_failures_remaining = 1;
  DaemonCore core(MotionConfig(), client);

  core.Handle(VelocityCommand(0.2F, 0.0F, 0.0F), 1);
  REQUIRE(core.CheckWatchdog(400'000'002ULL));
  REQUIRE(core.stop_unconfirmed());
  REQUIRE_FALSE(core.CheckWatchdog(410'000'002ULL));
  REQUIRE(client.stop_calls == 1);
  REQUIRE(core.CheckWatchdog(600'000'002ULL));
  REQUIRE_FALSE(core.stop_unconfirmed());
  REQUIRE(client.stop_calls == 2);
  REQUIRE(core.faulted());
  REQUIRE_FALSE(core.armed());
}

TEST_CASE("frequent velocities use the latest command without delaying stops", "[daemon]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);
  core.Handle(VelocityCommand(0.1F, 0, 0), 1'000'000'000ULL);
  core.Handle(VelocityCommand(0.2F, 0, 0), 1'020'000'000ULL);
  core.Handle(VelocityCommand(0.3F, 0, 0), 1'040'000'000ULL);
  REQUIRE(client.velocity_calls == 1);
  core.Handle(VelocityCommand(0.4F, 0, 0), 1'060'000'000ULL);
  REQUIRE(client.velocity_calls == 2);
  REQUIRE(client.last_vx == Approx(0.4F));
  core.Handle(VelocityCommand(0, 0, 0), 1'065'000'000ULL);
  REQUIRE(client.stop_calls == 1);
  core.Handle(VelocityCommand(0.2F, 0, 0), 1'070'000'000ULL);
  REQUIRE(client.velocity_calls == 3);
  REQUIRE(client.last_vx == Approx(0.2F));
}

TEST_CASE("unconfirmed stops are rate limited and cannot rearm motion", "[daemon]") {
  FakeLocoClient client;
  client.stop_result = 3104;
  DaemonCore core(MotionConfig(), client);
  core.Handle(VelocityCommand(0.2F, 0, 0), 1);
  REQUIRE(core.CheckWatchdog(400'000'001ULL));
  for (uint64_t now = 410'000'001ULL; now < 500'000'001ULL; now += 10'000'000ULL) {
    REQUIRE_FALSE(core.CheckWatchdog(now));
  }
  REQUIRE(client.stop_calls == 1);
  REQUIRE(core.CheckWatchdog(600'000'001ULL));
  client.stop_result = 0;
  REQUIRE(core.CheckWatchdog(800'000'001ULL));
  REQUIRE_FALSE(core.stop_unconfirmed());
  REQUIRE(core.Handle(VelocityCommand(0.2F, 0, 0), 900'000'001ULL).faulted == 1);
  REQUIRE(client.velocity_calls == 1);
}

TEST_CASE("stop retry spacing includes time spent waiting for velocity failure", "[daemon]") {
  FakeLocoClient client;
  client.velocity_result = client.stop_result = 3104;
  client.velocity_delay_ms = 50;
  DaemonCore core(MotionConfig(), client);
  core.Handle(VelocityCommand(0.2F, 0, 0), 1'000'000'000ULL);
  REQUIRE(client.stop_calls == 0);
  core.Handle(VelocityCommand(0.2F, 0, 0), 1'050'000'000ULL);
  REQUIRE(client.stop_calls == 1);
  REQUIRE_FALSE(core.CheckWatchdog(1'160'000'000ULL));
  REQUIRE(client.stop_calls == 1);
  REQUIRE(core.CheckWatchdog(1'400'000'000ULL));
  REQUIRE(client.stop_calls == 2);
}

TEST_CASE("Losing the NX peer requests a stop after movement", "[ipc]") {
  FakeLocoClient client;
  DaemonCore core(MotionConfig(), client);
  core.Handle(VelocityCommand(0.1F, 0, 0), 1'000'000'000ULL);
  REQUIRE(client.velocity_calls == 1);
  core.OnDisconnect();
  REQUIRE(client.stop_calls == 1);
  REQUIRE_FALSE(core.stop_unconfirmed());
}
