// ros2_control SystemInterface for NOVA: a thin wrapper around nova::Controller.
//
// Every safety rule of the stand-alone node applies unchanged (same core library, same config
// file, same calibration and leadscrew memory). Only the front-end differs:
//
//   ros2_control lifecycle            NOVA controller
//   ---------------------------------------------------------------------------------------
//   configure                         load config/calibration/leadscrew state, open CAN.
//                                     Motors stay DISABLED (only polled).
//   activate                          `enable` (refused -> activation FAILS, stays inactive)
//                                     -> soft start -> STANDBY -> ACTIVE automatically
//                                     (auto_arm). Until ACTIVE the command interfaces are
//                                     overwritten with the pose being held.
//   deactivate / cleanup / shutdown   `disable` (motors limp)
//   error                             stop every motor
//
// The controller ticks once per controller_manager cycle inside read(); write() hands the
// command interfaces to it (applied on the next tick). controller_manager update_rate must
// equal robot.rate_hz in the NOVA config (checked; warns if not).
//
// Units on the interfaces are SI, like everything in ros2_control: revolute rad, rad/s, N*m;
// prismatic m, m/s, N*m (motor torque). The NOVA core works in mm internally.
//
// A fault never makes read()/write() return ERROR (that would tear the component down and the
// motors would just go limp); the controller goes to DAMP exactly as in the node, and the
// `nova_status/mode` GPIO state shows it. To recover: deactivate, then activate again.
#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "nova_motor_core/can_transport.hpp"
#include "nova_motor_core/config.hpp"
#include "nova_motor_core/controller.hpp"

namespace nova_ros2_control {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class NovaSystem : public hardware_interface::SystemInterface {
 public:
  NovaSystem() = default;
  ~NovaSystem() override;

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State& previous) override;

  return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  // for tests / tools
  nova::Controller* controller() { return ctl_.get(); }

 protected:
  // CAN transport for one configured bus. Tests override this to inject simulated motors.
  // The returned pointer must stay valid until teardown().
  virtual nova::CanTransport* makeTransport(const nova::BusConfig& bus);

 private:
  struct JointMap {
    std::string name;
    std::string pos_if, vel_if, eff_if, cmd_if;  // "<joint>/<interface>", built once
    int ctl_index = -1;      // index in the controller snapshot (observation order)
    double scale = 1.0;      // interface unit per controller unit (prismatic: 1e-3, mm -> m)
    bool has_vel = false, has_eff = false;
  };

  void teardown();               // stop motors, save leadscrew state, stop thread, close CAN
  void housekeeping();           // non-RT thread: log events, persist leadscrews, black box
  void savePrismatic(const nova::Snapshot& s, bool force);
  nova::CommandResult requestNow(nova::Command c);  // request + one tick, result immediately

  std::string config_path_;
  bool auto_arm_ = true;
  bool allow_full_strength_ = false;
  nova::RobotConfig cfg_;
  std::string prismatic_file_;
  std::vector<std::unique_ptr<nova::CanTransport>> owned_transports_;
  std::unique_ptr<nova::Controller> ctl_;
  // Guards ctl_ (creation/reset) and tick(): read() ticks in the controller_manager loop,
  // lifecycle callbacks tick from another thread. Never held for more than one tick.
  std::mutex ctl_mtx_;
  std::vector<JointMap> joints_;
  std::vector<std::string> gpio_states_;  // declared nova_status/* state interfaces
  std::vector<double> cmd_buf_;
  std::vector<std::string> cmd_names_;

  bool arm_pending_ = false;      // auto-arm once per activation when STANDBY is reached
  bool warned_rate_ = false;
  double period_sum_ = 0;
  int period_n_ = 0;
  uint64_t saved_version_ = 0;
  std::chrono::steady_clock::time_point last_save_{};

  std::atomic<bool> hk_running_{false};
  std::thread hk_thread_;
};

}  // namespace nova_ros2_control
