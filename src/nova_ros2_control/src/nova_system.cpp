#include "nova_ros2_control/nova_system.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "nova_motor_core/blackbox.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nova_ros2_control {

namespace {
constexpr const char* kGpio = "nova_status";
const std::set<std::string> kGpioStates = {"mode", "estop", "motors_enabled", "motors_faulted"};

std::string expandHome(const std::string& p) {
  if (!p.empty() && p[0] == '~') {
    const char* h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}
}  // namespace

NovaSystem::~NovaSystem() { teardown(); }

// ------------------------------------------------------------------------------- init
CallbackReturn NovaSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  const auto& hp = info_.hardware_parameters;
  const auto it = hp.find("config_file");
  if (it == hp.end() || it->second.empty()) {
    RCLCPP_FATAL(get_logger(), "hardware parameter 'config_file' (NOVA robot yaml) is required");
    return CallbackReturn::ERROR;
  }
  config_path_ = expandHome(it->second);
  const auto aa = hp.find("auto_arm");
  auto_arm_ = aa == hp.end() || aa->second == "true" || aa->second == "True" || aa->second == "1";
  const auto af = hp.find("allow_full_strength");
  allow_full_strength_ = af != hp.end() && (af->second == "true" || af->second == "True" || af->second == "1");

  // Validate the URDF <ros2_control> block against the NOVA config now, so a mismatch is a
  // clear error at load time and never a surprise at activation.
  try {
    cfg_ = nova::loadRobotConfig(config_path_);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  if (cfg_.observation_order.empty()) {
    RCLCPP_FATAL(get_logger(), "the NOVA config needs observation_order for ros2_control");
    return CallbackReturn::ERROR;
  }
  std::set<std::string> prismatic;
  for (const auto& m : cfg_.motors)
    if (m.role == nova::MotorRole::Prismatic) prismatic.insert(m.name);

  joints_.clear();
  std::set<std::string> seen;
  for (const auto& j : info_.joints) {
    const auto pos = std::find(cfg_.observation_order.begin(), cfg_.observation_order.end(), j.name);
    if (pos == cfg_.observation_order.end()) {
      RCLCPP_FATAL(get_logger(), "URDF joint '%s' is not a joint of the NOVA config %s", j.name.c_str(),
                   config_path_.c_str());
      return CallbackReturn::ERROR;
    }
    if (j.command_interfaces.size() != 1 ||
        j.command_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(get_logger(), "joint '%s': exactly one command interface, 'position', is supported",
                   j.name.c_str());
      return CallbackReturn::ERROR;
    }
    JointMap jm;
    jm.name = j.name;
    jm.pos_if = j.name + "/" + hardware_interface::HW_IF_POSITION;
    jm.vel_if = j.name + "/" + hardware_interface::HW_IF_VELOCITY;
    jm.eff_if = j.name + "/" + hardware_interface::HW_IF_EFFORT;
    jm.cmd_if = jm.pos_if;
    jm.ctl_index = static_cast<int>(pos - cfg_.observation_order.begin());
    jm.scale = prismatic.count(j.name) ? 1e-3 : 1.0;
    bool has_pos = false;
    for (const auto& s : j.state_interfaces) {
      if (s.name == hardware_interface::HW_IF_POSITION) has_pos = true;
      else if (s.name == hardware_interface::HW_IF_VELOCITY) jm.has_vel = true;
      else if (s.name == hardware_interface::HW_IF_EFFORT) jm.has_eff = true;
      else {
        RCLCPP_FATAL(get_logger(), "joint '%s': unsupported state interface '%s'", j.name.c_str(),
                     s.name.c_str());
        return CallbackReturn::ERROR;
      }
    }
    if (!has_pos) {
      RCLCPP_FATAL(get_logger(), "joint '%s' needs a 'position' state interface", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    seen.insert(j.name);
    joints_.push_back(jm);
  }
  for (const auto& n : cfg_.observation_order) {
    if (!seen.count(n)) {
      RCLCPP_FATAL(get_logger(), "NOVA joint '%s' is missing from the URDF <ros2_control> block "
                   "(every joint must be listed, so nothing is driven without being visible)", n.c_str());
      return CallbackReturn::ERROR;
    }
  }
  gpio_states_.clear();
  for (const auto& g : info_.gpios) {
    if (g.name != kGpio) continue;
    for (const auto& s : g.state_interfaces) {
      if (!kGpioStates.count(s.name)) {
        RCLCPP_FATAL(get_logger(), "gpio %s: unknown state interface '%s'", kGpio, s.name.c_str());
        return CallbackReturn::ERROR;
      }
      gpio_states_.push_back(std::string(kGpio) + "/" + s.name);
    }
  }
  cmd_names_.clear();
  for (const auto& jm : joints_) cmd_names_.push_back(jm.name);
  cmd_buf_.assign(joints_.size(), NAN);
  RCLCPP_INFO(get_logger(), "NOVA ros2_control: %zu joints, config %s (hash %s), auto_arm %s",
              joints_.size(), config_path_.c_str(), cfg_.config_hash.c_str(), auto_arm_ ? "on" : "off");
  return CallbackReturn::SUCCESS;
}

// ------------------------------------------------------------------------------- lifecycle
nova::CanTransport* NovaSystem::makeTransport(const nova::BusConfig& b) {
  auto t = std::make_unique<nova::SocketCanTransport>(b.interface);
  if (!t->open())
    RCLCPP_ERROR(get_logger(), "cannot open %s (%s) yet - will keep retrying. Is it up?",
                 b.interface.c_str(), b.name.c_str());
  nova::CanTransport* raw = t.get();
  owned_transports_.push_back(std::move(t));
  return raw;
}

CallbackReturn NovaSystem::on_configure(const rclcpp_lifecycle::State&) {
  teardown();
  try {
    cfg_ = nova::loadRobotConfig(config_path_);  // re-read: configure picks up file edits
    std::filesystem::create_directories(cfg_.state_dir);
    prismatic_file_ = cfg_.state_dir + "/prismatic_state.yaml";
    const nova::Calibration cal = nova::loadCalibration(cfg_.calibration_file);
    const auto pstates = nova::loadPrismaticStates(prismatic_file_);
    std::vector<nova::CanTransport*> tr;
    for (const auto& b : cfg_.buses) tr.push_back(b.enabled ? makeTransport(b) : nullptr);
    std::lock_guard<std::mutex> lk(ctl_mtx_);
    ctl_ = std::make_unique<nova::Controller>(cfg_, tr, cal, pstates);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(get_logger(), "configure failed: %s", e.what());
    teardown();
    return CallbackReturn::ERROR;
  }
  for (const auto& l : ctl_->startupReport()) RCLCPP_INFO(get_logger(), "  %s", l.c_str());
  saved_version_ = 0;
  hk_running_ = true;
  try {
    hk_thread_ = std::thread([this] { housekeeping(); });
  } catch (const std::exception& e) {
    hk_running_ = false;
    RCLCPP_FATAL(get_logger(), "cannot start the housekeeping thread (%s). If lock_memory is "
                 "true, the memlock limit must be unlimited (README real-time setup).", e.what());
    teardown();
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "configured: motors DISABLED (polled only). Activate the component "
              "to enable -> soft start -> %s.", auto_arm_ ? "ACTIVE" : "STANDBY");
  return CallbackReturn::SUCCESS;
}

nova::CommandResult NovaSystem::requestNow(nova::Command c) {
  // One extra tick from the lifecycle thread (under ctl_mtx_, so never concurrent with
  // read()) processes the request and gives the answer immediately.
  std::lock_guard<std::mutex> lk(ctl_mtx_);
  auto f = ctl_->request(c);
  ctl_->tick(nova::Clock::now());
  return f.get();
}

CallbackReturn NovaSystem::on_activate(const rclcpp_lifecycle::State&) {
  if (!ctl_) return CallbackReturn::ERROR;
  if (cfg_.full_strength && !allow_full_strength_) {
    RCLCPP_ERROR(get_logger(), "activation refused: %s is a FULL-STRENGTH config; set the hardware "
                 "parameter allow_full_strength=true (robot, not bench)", config_path_.c_str());
    return CallbackReturn::FAILURE;
  }
  const auto r = requestNow(nova::Command::Enable);
  if (!r.ok) {
    RCLCPP_ERROR(get_logger(), "activation refused: %s", r.message.c_str());
    return CallbackReturn::FAILURE;  // stays INACTIVE, motors untouched
  }
  RCLCPP_WARN(get_logger(), "%s", r.message.c_str());
  arm_pending_ = auto_arm_;
  return CallbackReturn::SUCCESS;
}

CallbackReturn NovaSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  if (ctl_) {
    const auto r = requestNow(nova::Command::Disable);
    RCLCPP_WARN(get_logger(), "deactivated: %s", r.message.c_str());
  }
  arm_pending_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn NovaSystem::on_cleanup(const rclcpp_lifecycle::State&) {
  teardown();
  return CallbackReturn::SUCCESS;
}

CallbackReturn NovaSystem::on_shutdown(const rclcpp_lifecycle::State&) {
  teardown();
  return CallbackReturn::SUCCESS;
}

CallbackReturn NovaSystem::on_error(const rclcpp_lifecycle::State&) {
  RCLCPP_ERROR(get_logger(), "component error: stopping every motor");
  teardown();
  return CallbackReturn::SUCCESS;
}

void NovaSystem::teardown() {
  if (hk_running_.exchange(false) && hk_thread_.joinable()) hk_thread_.join();
  std::lock_guard<std::mutex> lk(ctl_mtx_);
  if (ctl_) {
    ctl_->stopAllMotors();
    savePrismatic(ctl_->snapshot(), true);
    for (const auto& e : ctl_->drainEvents()) RCLCPP_INFO(get_logger(), "%s", e.c_str());
    ctl_.reset();
    RCLCPP_WARN(get_logger(), "NOVA motors disabled");
  }
  owned_transports_.clear();
  arm_pending_ = false;
}

// ------------------------------------------------------------------------------- cycle
return_type NovaSystem::read(const rclcpp::Time&, const rclcpp::Duration& period) {
  std::lock_guard<std::mutex> lk(ctl_mtx_);
  if (!ctl_) return return_type::OK;
  // update_rate must match rate_hz: check the MEAN period over one second (single cycles
  // jitter, especially without real-time priority).
  if (!warned_rate_ && period.seconds() > 0) {
    period_sum_ += period.seconds();
    if (++period_n_ >= static_cast<int>(cfg_.rate_hz)) {
      const double mean = period_sum_ / period_n_, expected = 1.0 / cfg_.rate_hz;
      if (std::abs(mean - expected) > 0.1 * expected) {
        warned_rate_ = true;
        RCLCPP_WARN(get_logger(), "controller_manager runs at %.1f Hz but NOVA rate_hz is %.0f: set "
                    "update_rate: %.0f (rate caps and timeouts assume it)", 1.0 / mean, cfg_.rate_hz,
                    cfg_.rate_hz);
      }
      period_sum_ = 0;
      period_n_ = 0;
    }
  }
  ctl_->tick(nova::Clock::now());
  const nova::Snapshot s = ctl_->snapshot();

  for (const auto& jm : joints_) {
    const auto& j = s.joints[jm.ctl_index];
    set_state(jm.pos_if, j.position * jm.scale);
    if (jm.has_vel) set_state(jm.vel_if, j.velocity * jm.scale);
    if (jm.has_eff) set_state(jm.eff_if, j.effort);
  }
  if (!gpio_states_.empty()) {
    int enabled = 0, faulted = 0;
    for (const auto& m : s.motors) {
      if (m.enabled) ++enabled;
      if (m.active && (m.faults || m.status.rfind("FAULT", 0) == 0 || m.status.rfind("LOST", 0) == 0))
        ++faulted;
    }
    for (const auto& g : gpio_states_) {
      double v = 0;
      if (g == "nova_status/mode") v = static_cast<double>(s.mode);
      else if (g == "nova_status/estop") v = s.estop ? 1.0 : 0.0;
      else if (g == "nova_status/motors_enabled") v = enabled;
      else if (g == "nova_status/motors_faulted") v = faulted;
      set_state(g, v);
    }
  }

  if (arm_pending_ && s.mode == nova::RobotMode::Standby) {
    arm_pending_ = false;
    (void)ctl_->request(nova::Command::Arm);  // handled on the next tick
  } else if (arm_pending_ && s.mode != nova::RobotMode::Enabling && s.mode != nova::RobotMode::SoftStart) {
    arm_pending_ = false;  // enable did not reach STANDBY (fault): never arm later by surprise
  }
  return return_type::OK;
}

return_type NovaSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  std::lock_guard<std::mutex> lk(ctl_mtx_);
  if (!ctl_) return return_type::OK;
  const nova::Snapshot s = ctl_->snapshot();
  if (s.mode != nova::RobotMode::Active) {
    // Not following commands: show the pose being held on the command interfaces, so the
    // moment the robot goes ACTIVE the commands start from where it is (no jump, and a
    // controller that has not written anything yet means "hold").
    for (const auto& jm : joints_) {
      const auto& j = s.joints[jm.ctl_index];
      const double v = std::isfinite(j.target) ? j.target : j.position;
      if (std::isfinite(v)) set_command(jm.cmd_if, v * jm.scale);
    }
    return return_type::OK;
  }
  for (size_t i = 0; i < joints_.size(); ++i)
    cmd_buf_[i] = get_command<double>(joints_[i].cmd_if) / joints_[i].scale;
  // non-finite values are ignored by the controller (that joint keeps its target)
  ctl_->submitActions(cmd_names_, cmd_buf_);
  return return_type::OK;
}

// ------------------------------------------------------------------------------- housekeeping
void NovaSystem::savePrismatic(const nova::Snapshot& s, bool force) {
  if (s.prismatic.empty()) return;
  if (!force && s.prismatic_version == saved_version_) return;
  const auto t = std::chrono::steady_clock::now();
  if (!force && t - last_save_ < std::chrono::milliseconds(500)) return;
  std::string err;
  if (nova::savePrismaticStates(prismatic_file_, s.prismatic, err)) {
    saved_version_ = s.prismatic_version;
    last_save_ = t;
  } else {
    RCLCPP_ERROR(get_logger(), "prismatic state NOT saved: %s", err.c_str());
  }
}

void NovaSystem::housekeeping() {
  while (hk_running_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    for (const auto& e : ctl_->drainEvents()) {
      if (e.find("FAULT") != std::string::npos || e.find("WARN") != std::string::npos ||
          e.find("lost") != std::string::npos || e.find("failed") != std::string::npos)
        RCLCPP_WARN(get_logger(), "%s", e.c_str());
      else
        RCLCPP_INFO(get_logger(), "%s", e.c_str());
    }
    savePrismatic(ctl_->snapshot(), false);
    nova::BlackBoxDump d;
    if (ctl_->blackbox().take(d)) {
      std::string path, err;
      const std::vector<std::string> hdr = {
          "front-end: ros2_control",
          "config: " + config_path_ + " (hash " + cfg_.config_hash + ")",
          "calibration: " + cfg_.calibration_file};
      if (nova::writeBlackboxCsv(cfg_.state_dir + "/blackbox", d, hdr, path, err))
        RCLCPP_WARN(get_logger(), "black box saved: %s (%s)", path.c_str(), d.reason.c_str());
      else
        RCLCPP_ERROR(get_logger(), "black box NOT saved: %s", err.c_str());
    }
  }
}

}  // namespace nova_ros2_control

PLUGINLIB_EXPORT_CLASS(nova_ros2_control::NovaSystem, hardware_interface::SystemInterface)
