// NOVA simulator: the REAL nova::Controller (the exact code that drives the robot) talking to
// simulated RobStride motors on fake CAN buses. Same ROS interface as nova_control, so every tool
// (move.py, bench_check.py, characterize.py, traj_test.py, novactl) works against it unchanged.
//
//   ros2 launch nova_sim nova_sim.launch.py [config_file:=...] [namespace:=/nova]
//
// Always run it in an isolated ROS domain so it can never be confused with the robot:
//   export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
//
// The simulated "plant" (per motor): inertia, Coulomb + viscous friction, gravity, and hard stops at
// the measured ranges of the config (stiff damped springs). Values for the right leg are made up but
// believable; every other motor (left leg, arms) gets generic values. The table is printed at start
// so tools/characterize.py can be checked against the TRUE values.
// Leadscrews start homed at 0 mm (in memory - the robot's state/prismatic_state.yaml is never read
// or written). Joints without a calibration get one (raw angle 0.1 rad or the middle of the range).

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nova_msgs/msg/actions.hpp>
#include <nova_msgs/msg/observation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "fake_bus.hpp"
#include "nova_motor_core/config.hpp"
#include "nova_motor_core/controller.hpp"
#include "nova_motor_core/fall.hpp"

using namespace std::chrono_literals;
using nova::Command;
using nova::test::FakeBus;
using nova::test::SimMotor;

namespace {

struct Plant {
  double inertia, friction_static, friction_viscous, gravity;
};

// believable, NOT measured (except the knee's stiction idea from the 2026-12-01 bench)
const std::map<std::string, Plant> kPlant = {
    {"right_hip_pitch", {0.60, 1.0, 0.30, 8.0}},
    {"right_hip_roll", {0.45, 0.8, 0.20, 0.0}},
    {"right_hip_yaw", {0.15, 0.5, 0.10, 0.0}},
    {"right_knee_pitch", {0.25, 1.2, 0.20, 3.0}},
    {"right_upperleg_prismatic", {0.02, 0.45, 0.02, 0.0}},
    {"right_lowerleg_prismatic", {0.02, 0.45, 0.02, 0.0}},
};

Plant plantFor(const nova::MotorConfig& m) {
  auto it = kPlant.find(m.name);
  if (it != kPlant.end()) return it->second;
  if (m.role == nova::MotorRole::Prismatic) return {0.02, 0.45, 0.02, 0.0};
  if (m.role == nova::MotorRole::Ankle) return {0.02, 0.2, 0.05, 0.0};
  return {0.20, 0.5, 0.10, 0.0};  // any other revolute joint (left leg, arms, ...)
}

}  // namespace

class SimNode : public rclcpp::Node {
 public:
  SimNode() : Node("control", "/nova") {
    const std::string cfg_path = declare_parameter<std::string>(
        "config_file", std::string(std::getenv("HOME")) + "/jp_ws/state/move_medium.yaml");
    cfg_ = nova::loadRobotConfig(cfg_path);
    nova::Calibration cal = nova::loadCalibration(cfg_.calibration_file);

    // ---- buses + motors
    for (const auto& b : cfg_.buses) buses_.push_back(std::make_unique<FakeBus>(b.interface));
    std::map<std::string, nova::PrismaticState> pstates;
    std::printf("nova_sim: %s (%s) on namespace %s\n", cfg_path.c_str(), cfg_.name.c_str(), get_namespace());
    std::printf("simulated plant (TRUE values; characterize.py should find them):\n");
    std::printf("  %-28s %7s %7s %7s %7s  %s\n", "motor", "J", "Fs", "b", "grav", "hard stops (raw deg)");
    for (const auto& m : cfg_.motors) {
      FakeBus& bus = *buses_[m.bus_index];
      double x0 = 0.1;
      if (m.role != nova::MotorRole::Prismatic) {
        auto z = cal.get(m.name);
        if (z) {
          x0 = *z;
        } else {
          if (m.has_raw_range && m.raw_lo < m.raw_hi) x0 = 0.5 * (m.raw_lo + m.raw_hi);
          cal.zero_offset[m.name] = x0;   // simulated calibration (never saved)
        }
      } else {
        pstates[m.name] = nova::PrismaticState{x0, x0, true};   // homed at 0 mm
      }
      bus.add(m.id, m.model, x0);
      SimMotor& s = bus.motor(m.id);
      const Plant p = plantFor(m);
      s.inertia = p.inertia;
      s.friction_static = p.friction_static;
      s.friction_viscous = p.friction_viscous;
      s.gravity = p.gravity;
      s.gravity_zero = x0;  // hangs straight down at the calibrated zero
      std::string stops = "-";
      if (m.has_raw_range && m.raw_lo < m.raw_hi) {
        s.wall_lo = m.raw_lo;
        s.wall_hi = m.raw_hi;
        char b[64];
        std::snprintf(b, sizeof(b), "%.1f .. %.1f", m.raw_lo * 180 / M_PI, m.raw_hi * 180 / M_PI);
        stops = b;
      }
      std::printf("  %-28s %7.3f %7.2f %7.3f %7.1f  %s\n", m.name.c_str(), p.inertia, p.friction_static,
                  p.friction_viscous + 0.05, p.gravity, stops.c_str());
    }
    std::vector<nova::CanTransport*> tr;
    for (auto& b : buses_) tr.push_back(b.get());
    ctl_ = std::make_unique<nova::Controller>(cfg_, tr, cal, pstates);
    std::printf("controller startup report (as the real node prints it):\n");
    for (const auto& l : ctl_->startupReport()) std::printf("  %s\n", l.c_str());
    std::fflush(stdout);

    // ---- ROS interface: same names as nova_control (relative to the namespace)
    obs_pub_ = create_publisher<nova_msgs::msg::Observation>("observations", rclcpp::QoS(1).reliable());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    act_sub_ = create_subscription<nova_msgs::msg::Actions>(
        "actions", rclcpp::SensorDataQoS().keep_last(1),
        [this](nova_msgs::msg::Actions::SharedPtr m) { ctl_->submitActions(m->name, m->position); });
    // fall detection exactly as nova_control does it (IMU: tools/fake_imu.py, source "sensors")
    fall_ = nova::FallDetector(cfg_.safety.fall);
    if (cfg_.safety.fall.enabled)
      fall_sub_ = create_subscription<nova_msgs::msg::Observation>(
          "observations", rclcpp::SensorDataQoS().keep_last(5),
          [this](nova_msgs::msg::Observation::SharedPtr m) {
            if (m->source != "sensors") return;
            nova::ImuSample x;
            x.valid = m->imu_valid;
            x.has_orientation = m->imu.orientation_covariance[0] != -1.0;
            x.qw = m->imu.orientation.w;
            x.qx = m->imu.orientation.x;
            x.qy = m->imu.orientation.y;
            x.qz = m->imu.orientation.z;
            x.ax = m->imu.linear_acceleration.x;
            x.ay = m->imu.linear_acceleration.y;
            x.az = m->imu.linear_acceleration.z;
            const double t =
                std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            const std::string why = fall_.update(t, x);
            if (!why.empty()) {
              ctl_->externalFault(why);
              std::printf("%s -> DAMP\n", why.c_str());
            }
          });
    const std::pair<const char*, Command> services[] = {
        {"enable", Command::Enable}, {"arm", Command::Arm},     {"disarm", Command::Disarm},
        {"damp", Command::Damp},     {"disable", Command::Disable}, {"estop", Command::Estop},
        {"clear_estop", Command::ClearEstop}, {"clear_faults", Command::ClearFaults}};
    for (const auto& [name, cmd] : services) {
      const Command c = cmd;
      srvs_.push_back(create_service<std_srvs::srv::Trigger>(
          std::string("~/") + name,
          [this, c](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
            auto f = ctl_->request(c, {});
            if (f.wait_for(2s) != std::future_status::ready) {
              r->success = false;
              r->message = "simulator did not answer";
              return;
            }
            const auto x = f.get();
            r->success = x.ok;
            r->message = x.message;
          }));
    }
    std::string ns = get_namespace();
    while (!ns.empty() && ns.front() == '/') ns.erase(ns.begin());
    diag_name_ = (ns.empty() ? std::string("nova") : ns) + "/controller";

    running_ = true;
    loop_ = std::thread([this] { run(); });
  }

  ~SimNode() override {
    running_ = false;
    if (loop_.joinable()) loop_.join();
  }

 private:
  void run() {
    auto next = std::chrono::steady_clock::now();
    uint64_t k = 0;
    const double dt = 1.0 / cfg_.rate_hz;
    while (running_ && rclcpp::ok()) {
      for (int i = 0; i < 10; ++i)
        for (auto& b : buses_) b->step(dt / 10.0);
      ctl_->tick(std::chrono::steady_clock::now());
      publish();
      if (++k % static_cast<uint64_t>(cfg_.rate_hz) == 0) diagnostics();
      for (const auto& e : ctl_->drainEvents()) std::printf("EVENT %s\n", e.c_str());
      std::fflush(stdout);
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(dt));
      std::this_thread::sleep_until(next);
    }
  }

  void publish() {
    const auto s = ctl_->snapshot();
    nova_msgs::msg::Observation o;
    o.header.stamp = now();
    o.source = "motors";
    o.seq = s.tick;
    o.controller_mode = nova::modeName(s.mode);
    o.last_event = s.last_event;
    for (const auto& j : s.joints) {
      nova_msgs::msg::JointObservation q;
      q.name = j.name;
      q.type = j.kind == nova::JointKind::Prismatic ? q.TYPE_PRISMATIC : q.TYPE_REVOLUTE;
      q.position = j.position;
      q.velocity = j.velocity;
      q.effort = j.effort;
      q.target = j.target;
      q.requested = j.requested;
      q.valid = j.valid;
      o.joints.push_back(q);
    }
    obs_pub_->publish(o);
  }

  void diagnostics() {
    diagnostic_msgs::msg::DiagnosticArray d;
    d.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = diag_name_;
    st.hardware_id = "nova_sim";
    st.message = std::string(nova::modeName(ctl_->snapshot().mode)) + " (SIMULATOR)";
    for (const auto& [k, v] : {std::pair<std::string, std::string>{"config_hash", cfg_.config_hash},
                               {"body_part", cfg_.name}, {"simulator", "yes"}}) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = k;
      kv.value = v;
      st.values.push_back(kv);
    }
    d.status.push_back(st);
    diag_pub_->publish(d);
  }

  nova::RobotConfig cfg_;
  std::vector<std::unique_ptr<FakeBus>> buses_;
  std::unique_ptr<nova::Controller> ctl_;
  rclcpp::Publisher<nova_msgs::msg::Observation>::SharedPtr obs_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<nova_msgs::msg::Actions>::SharedPtr act_sub_;
  rclcpp::Subscription<nova_msgs::msg::Observation>::SharedPtr fall_sub_;
  nova::FallDetector fall_;
  std::vector<rclcpp::ServiceBase::SharedPtr> srvs_;
  std::string diag_name_;
  std::atomic<bool> running_{false};
  std::thread loop_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SimNode>();
  rclcpp::executors::MultiThreadedExecutor ex;
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}
