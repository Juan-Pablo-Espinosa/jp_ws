// The ros2_control hardware component driven through its lifecycle against simulated
// RobStride motors (the same simulator as the core tests). No CAN hardware is touched.
#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <regex>
#include <sstream>
#include <thread>

#include "fake_bus.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nova_ros2_control/nova_system.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using nova::test::FakeBus;

namespace {

const std::string kDir = "/tmp/nova_ros2_control_test";

std::string slurp(const std::string& p) {
  std::ifstream in(p);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string run(const std::string& cmd) {
  std::string out;
  FILE* f = popen(cmd.c_str(), "r");
  std::array<char, 4096> b{};
  while (f && fgets(b.data(), b.size(), f)) out += b.data();
  if (f) pclose(f);
  return out;
}

// Copy of the real config with BOTH legs enabled and private state/calibration files.
std::string makeConfig(bool calibrated) {
  std::filesystem::remove_all(kDir);
  std::filesystem::create_directories(kDir);
  std::string y = slurp(NOVA_EXAMPLE_CONFIG);
  y = std::regex_replace(y, std::regex("enabled: false"), "enabled: true");
  // generic front-end tests: zero default pose and clamped/ramped targets (the sim pose and the
  // passthrough mode are tested in nova_motor_core; this front-end only forwards to that core)
  y = std::regex_replace(y, std::regex("default: -?[0-9.]+,"), "default: 0.0,");
  y = std::regex_replace(y, std::regex("policy_targets: passthrough"), "policy_targets: limited");
  y = std::regex_replace(y, std::regex("full_strength: true"), "full_strength: false");
  y = std::regex_replace(y, std::regex("calibration_file: .*"), "calibration_file: " + kDir + "/cal.yaml");
  y = std::regex_replace(y, std::regex("state_dir: .*"), "state_dir: " + kDir + "/state");
  // simulated motors sit at made-up angles: the real robot's measured ranges do not apply
  y = std::regex_replace(y, std::regex("measured_ranges_deg:"), "x-measured-ranges-ignored:");
  std::ofstream(kDir + "/robot.yaml") << y;
  if (calibrated) {
    // simulated motors power up at 0.2 rad (revolute) and 1.57 rad (ankle) = joint zero
    std::ofstream c(kDir + "/cal.yaml");
    c << "zero_offsets:\n";
    for (const char* leg : {"left", "right"}) {
      for (const char* j : {"hip_pitch", "hip_roll", "hip_yaw", "knee_pitch"})
        c << "  " << leg << "_" << j << ": 0.2\n";
      for (const char* j : {"ankle_motor_left", "ankle_motor_right"}) c << "  " << leg << "_" << j << ": 1.57\n";
    }
  }
  return kDir + "/robot.yaml";
}

hardware_interface::HardwareInfo describe(const std::string& cfg) {
  const std::string urdf = run(std::string("python3 -I ") + NOVA_DESCRIPTION_SCRIPT + " " + cfg);
  auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
  EXPECT_EQ(infos.size(), 1u);
  return infos.at(0);
}

// The component with simulated buses instead of SocketCAN.
class SimSystem : public nova_ros2_control::NovaSystem {
 public:
  FakeBus left{"can1"}, right{"can0"};
  explicit SimSystem(const std::string& cfg_path) {
    const auto cfg = nova::loadRobotConfig(cfg_path);
    for (const auto& m : cfg.motors) {
      FakeBus& bus = m.bus == "left_leg" ? left : right;
      double x0 = 0.2;
      if (m.role == nova::MotorRole::Ankle) x0 = 1.57;
      if (m.role == nova::MotorRole::Prismatic) x0 = 0.1;
      bus.add(m.id, m.model, x0);
    }
  }

 protected:
  nova::CanTransport* makeTransport(const nova::BusConfig& b) override {
    return b.name == "left_leg" ? &left : &right;
  }
};

struct Harness {
  std::string cfg;
  hardware_interface::HardwareInfo info;
  std::unique_ptr<SimSystem> sys;
  rclcpp::Clock clock;
  rclcpp_lifecycle::State state{lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured"};

  explicit Harness(bool calibrated = true) : cfg(makeConfig(calibrated)), info(describe(cfg)) {
    sys = std::make_unique<SimSystem>(cfg);
  }
  hardware_interface::CallbackReturn init() {
    hardware_interface::HardwareComponentParams p;
    p.hardware_info = info;
    p.clock = std::make_shared<rclcpp::Clock>();
    const auto r = sys->init(p);
    if (r == hardware_interface::CallbackReturn::SUCCESS) {
      sys->on_export_state_interfaces();
      sys->on_export_command_interfaces();
    }
    return r;
  }
  // real time pacing: the controller uses the steady clock for its timers
  void cycles(int n) {
    auto next = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {
      sys->left.step(0.005);
      sys->right.step(0.005);
      ASSERT_EQ(sys->read(clock.now(), rclcpp::Duration(5ms)), hardware_interface::return_type::OK);
      ASSERT_EQ(sys->write(clock.now(), rclcpp::Duration(5ms)), hardware_interface::return_type::OK);
      next += 5ms;
      std::this_thread::sleep_until(next);
    }
  }
  double st(const std::string& n) { return sys->get_state<double>(n); }
  double cmd(const std::string& n) { return sys->get_command<double>(n); }
};

}  // namespace

class NovaSystemTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(NovaSystemTest, InitRejectsAUrdfThatDoesNotMatchTheConfig) {
  Harness h;
  // a joint the NOVA config does not know
  h.info.joints[0].name = "not_a_nova_joint";
  EXPECT_EQ(h.init(), hardware_interface::CallbackReturn::ERROR);
  // a NOVA joint missing from the URDF
  Harness h2;
  h2.info.joints.pop_back();
  EXPECT_EQ(h2.init(), hardware_interface::CallbackReturn::ERROR);
}

TEST_F(NovaSystemTest, ConfigureKeepsMotorsDisabledAndReportsStates) {
  Harness h;
  ASSERT_EQ(h.init(), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(h.sys->on_configure(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(40);
  EXPECT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Disabled));
  EXPECT_EQ(h.st("nova_status/motors_enabled"), 0.0);
  EXPECT_NEAR(h.st("right_knee_pitch/position"), 0.0, 1e-3);   // calibrated: x = zero
  EXPECT_NEAR(h.st("left_ankle_pitch/position"), 0.0, 1e-3);
  EXPECT_EQ(h.sys->right.motor(13).mode, nova::kModeReset);   // nothing enabled
  EXPECT_EQ(h.sys->on_cleanup(h.state), hardware_interface::CallbackReturn::SUCCESS);
}

TEST_F(NovaSystemTest, ActivationIsRefusedWhenUncalibrated) {
  Harness h(false);
  ASSERT_EQ(h.init(), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(h.sys->on_configure(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(20);
  EXPECT_EQ(h.sys->on_activate(h.state), hardware_interface::CallbackReturn::FAILURE);
  h.cycles(5);
  EXPECT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Disabled));
  EXPECT_EQ(h.sys->right.motor(13).mode, nova::kModeReset);
}

TEST_F(NovaSystemTest, ActivateSoftStartsArmsFollowsAndDeactivates) {
  Harness h;
  ASSERT_EQ(h.init(), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(h.sys->on_configure(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(20);
  ASSERT_EQ(h.sys->on_activate(h.state), hardware_interface::CallbackReturn::SUCCESS);
  // a controller wrote a far target BEFORE the robot was ACTIVE: it must be ignored
  h.sys->set_command("right_knee_pitch/position", 1.5);
  h.cycles(static_cast<int>((h.sys->controller()->config().safety.soft_start_s + 0.5) * 200));
  ASSERT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Active))
      << h.sys->controller()->snapshot().last_event;
  EXPECT_EQ(h.st("nova_status/motors_enabled"), 16.0);
  EXPECT_NEAR(h.st("right_knee_pitch/position"), 0.0, 0.05);  // held at the default pose
  EXPECT_NEAR(h.cmd("right_knee_pitch/position"), 0.0, 1e-6);  // command seeded with the hold
  // prismatic interfaces are SI: an unhomed leadscrew reports NaN, never a made-up value
  EXPECT_TRUE(std::isnan(h.st("right_upperleg_prismatic/position")));

  // follow a command, at the configured rate cap (5 rad/s -> 0.4 rad needs >= 80 ms)
  h.sys->set_command("right_knee_pitch/position", 0.4);
  h.cycles(4);  // 20 ms
  EXPECT_LT(h.st("right_knee_pitch/position"), 0.2);
  h.cycles(80);
  EXPECT_NEAR(h.st("right_knee_pitch/position"), 0.4, 0.05);
  // a target outside the range is clamped, never followed
  h.sys->set_command("right_knee_pitch/position", 9.0);
  h.cycles(160);
  EXPECT_LE(h.st("right_knee_pitch/position"), 2.09 + 0.05);
  h.sys->set_command("right_knee_pitch/position", 0.0);
  h.cycles(160);

  ASSERT_EQ(h.sys->on_deactivate(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(5);
  EXPECT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Disabled));
  EXPECT_EQ(h.sys->right.motor(13).mode, nova::kModeReset);
  EXPECT_EQ(h.sys->on_cleanup(h.state), hardware_interface::CallbackReturn::SUCCESS);
}

TEST_F(NovaSystemTest, FaultDampsAndNeverReArmsByItself) {
  Harness h;
  ASSERT_EQ(h.init(), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(h.sys->on_configure(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(20);
  ASSERT_EQ(h.sys->on_activate(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(static_cast<int>((h.sys->controller()->config().safety.soft_start_s + 0.5) * 200));
  ASSERT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Active));
  h.sys->right.motor(13).faults = 0x04;  // knee motor reports a fault
  h.cycles(10);
  EXPECT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Damp));
  h.sys->right.motor(13).faults = 0;
  h.cycles(600);  // auto-revive brings the motor back INTO DAMPING only
  EXPECT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Damp));
  // operator recovery: deactivate + activate
  ASSERT_EQ(h.sys->on_deactivate(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(10);
  ASSERT_EQ(h.sys->on_activate(h.state), hardware_interface::CallbackReturn::SUCCESS);
  h.cycles(static_cast<int>((h.sys->controller()->config().safety.soft_start_s + 0.5) * 200));
  EXPECT_EQ(h.st("nova_status/mode"), static_cast<double>(nova::RobotMode::Active));
  EXPECT_EQ(h.sys->on_cleanup(h.state), hardware_interface::CallbackReturn::SUCCESS);
}
