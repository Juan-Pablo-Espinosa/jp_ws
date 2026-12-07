// nova_control_node -- ROS 2 Jazzy front-end of the NOVA lower-body controller.
//
// Threads
//   control  (SCHED_FIFO, pinned)  Controller::tick() at rate_hz with an absolute-time sleep.
//                                  Never touches ROS, never touches the disk.
//   publish                        woken after every tick: /nova/observations, /joint_states,
//                                  /diagnostics (1 Hz), event log, prismatic persistence.
//   blackbox                       writes black-box captures to state_dir/blackbox/*.csv
//                                  (slow SD-card writes never delay the observations).
//   executor (2 threads)           /nova/actions, /nova/estop, services.
//
// Topics
//   sub  /nova/actions        nova_msgs/Actions       (best effort; any subset of joints)
//   sub  /nova/estop          std_msgs/Bool           (true = latch software e-stop)
//   sub  /nova/observations   nova_msgs/Observation   (only source "sensors": IMU -> fall detection)
//   pub  /nova/observations   nova_msgs/Observation   (source "motors", every tick)
//   pub  /joint_states        sensor_msgs/JointState  (for RViz / tools)
//   pub  /diagnostics         diagnostic_msgs/DiagnosticArray (1 Hz)
// Services (/nova/control/...)
//   enable arm disarm damp disable estop clear_estop clear_faults     std_srvs/Trigger
//   blackbox (save the flight recorder now)                           std_srvs/Trigger
//   calibrate_zero prismatic_set_zero                                  nova_msgs/JointNames

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>

#include <atomic>
#include <condition_variable>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <filesystem>
#include <memory>
#include <algorithm>
#include <cstdio>
#include <mutex>
#include "nova_motor_core/fall.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>

#include "nova_motor_core/can_transport.hpp"
#include "nova_motor_core/config.hpp"
#include "nova_motor_core/controller.hpp"
#include "nova_msgs/msg/actions.hpp"
#include "nova_msgs/msg/observation.hpp"
#include "nova_msgs/srv/joint_names.hpp"

using namespace std::chrono_literals;
using nova::Command;
using nova::CommandResult;

namespace {

struct LoopStats {
  std::atomic<double> hz{0.0};
  std::atomic<double> max_late_us{0.0};   // worst wake-up lateness in the last window
  std::atomic<double> max_tick_us{0.0};   // worst tick() duration in the last window
  std::atomic<uint64_t> overruns{0};      // ticks that started more than one period late
  std::atomic<bool> realtime{false};
};

timespec addNs(timespec t, long ns) {
  t.tv_nsec += ns;
  while (t.tv_nsec >= 1000000000L) {
    t.tv_nsec -= 1000000000L;
    ++t.tv_sec;
  }
  return t;
}
double diffUs(const timespec& a, const timespec& b) {
  return (a.tv_sec - b.tv_sec) * 1e6 + (a.tv_nsec - b.tv_nsec) / 1e3;
}

}  // namespace

class NovaControlNode : public rclcpp::Node {
 public:
  NovaControlNode() : Node("control", "/nova") {
    const std::string default_cfg =
        ament_index_cpp_share() + "/config/nova_robot.yaml";
    cfg_path_ = declare_parameter<std::string>("config_file", default_cfg);
    allow_full_strength_ = declare_parameter<bool>("allow_full_strength", false);

    // ---- configuration (throws with a readable message on any problem)
    cfg_ = nova::loadRobotConfig(cfg_path_);
    std::filesystem::create_directories(cfg_.state_dir);
    std::filesystem::create_directories(std::filesystem::path(cfg_.calibration_file).parent_path());
    prismatic_file_ = cfg_.state_dir + "/prismatic_state.yaml";
    nova::Calibration cal = nova::loadCalibration(cfg_.calibration_file);
    auto pstates = nova::loadPrismaticStates(prismatic_file_);

    // ---- CAN
    std::vector<nova::CanTransport*> tr;
    for (const auto& b : cfg_.buses) {
      if (!b.enabled) {
        tr.push_back(nullptr);
        continue;
      }
      auto t = std::make_unique<nova::SocketCanTransport>(b.interface);
      if (!t->open())
        RCLCPP_ERROR(get_logger(), "cannot open %s (%s) yet - will keep retrying. Is it up? "
                     "ip -details link show %s", b.interface.c_str(), b.name.c_str(), b.interface.c_str());
      tr.push_back(t.get());
      transports_.push_back(std::move(t));
    }

    ctl_ = std::make_unique<nova::Controller>(cfg_, tr, cal, pstates);

    RCLCPP_INFO(get_logger(), "%s on namespace %s - config: %s (hash %s)", cfg_.name.c_str(), get_namespace(),
                cfg_path_.c_str(), cfg_.config_hash.c_str());
    if (cfg_.full_strength)
      RCLCPP_WARN(get_logger(), "FULL-STRENGTH config: enable is %s", allow_full_strength_
                  ? "ALLOWED (allow_full_strength:=true) - keep everyone clear of the robot"
                  : "REFUSED unless launched with allow_full_strength:=true (bench: use a move.py config)");
    blackbox_dir_ = cfg_.state_dir + "/blackbox";
    RCLCPP_INFO(get_logger(), "calibration: %s", cfg_.calibration_file.c_str());
    RCLCPP_INFO(get_logger(), "prismatic state: %s", prismatic_file_.c_str());
    for (const auto& l : ctl_->startupReport()) RCLCPP_INFO(get_logger(), "  %s", l.c_str());

    // ---- ROS interfaces
    cb_subs_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_srvs_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions so;
    so.callback_group = cb_subs_;

    actions_sub_ = create_subscription<nova_msgs::msg::Actions>(
        "actions", rclcpp::SensorDataQoS().keep_last(1),
        [this](const nova_msgs::msg::Actions::SharedPtr m) { onActions(*m); }, so);
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        "estop", rclcpp::QoS(10).reliable(),
        [this](const std_msgs::msg::Bool::SharedPtr m) {
          if (m->data) {
            ctl_->request(Command::Estop);
            RCLCPP_ERROR(get_logger(), "SOFTWARE E-STOP received on %s/estop", get_namespace());
          }
        },
        so);

    // Fall detection: the IMU arrives from the sensors node on the same topic we publish to
    // (source "sensors"); our own "motors" messages are skipped. Own callback group so a fast IMU
    // never delays /nova/actions. A fall -> externalFault -> DAMP on the next tick.
    fall_ = nova::FallDetector(cfg_.safety.fall);
    if (cfg_.safety.fall.enabled) {
      cb_fall_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions fo;
      fo.callback_group = cb_fall_;
      fall_sub_ = create_subscription<nova_msgs::msg::Observation>(
          "observations", rclcpp::SensorDataQoS().keep_last(5),
          [this](const nova_msgs::msg::Observation::SharedPtr m) { onSensors(*m); }, fo);
      RCLCPP_INFO(get_logger(), "fall detection: tilt > %.0f deg for %.2f s -> DAMP (IMU from source \"sensors\")",
                  cfg_.safety.fall.max_tilt_deg, cfg_.safety.fall.hold_s);
    } else {
      RCLCPP_WARN(get_logger(), "fall detection OFF (safety.fall.enabled: false)");
    }

    // reliable + depth 1: compatible with both reliable and best-effort subscribers
    // Topic names are RELATIVE to the node's namespace: /nova (lower body, the default) gives
    // /nova/actions, /nova/observations, /nova/control/<service>; an upper-body instance launched
    // with namespace:=/nova/upper gets /nova/upper/... - same library, no clash on one network.
    obs_pub_ = create_publisher<nova_msgs::msg::Observation>("observations", rclcpp::QoS(1).reliable());
    js_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::QoS(1).reliable());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    addTrigger("enable", Command::Enable);
    addTrigger("arm", Command::Arm);
    addTrigger("disarm", Command::Disarm);
    addTrigger("damp", Command::Damp);
    addTrigger("disable", Command::Disable);
    addTrigger("estop", Command::Estop);
    addTrigger("clear_estop", Command::ClearEstop);
    addTrigger("clear_faults", Command::ClearFaults);
    addTrigger("blackbox", Command::DumpBlackbox);
    addNames("calibrate_zero", Command::CalibrateZero);
    addNames("prismatic_set_zero", Command::PrismaticSetZero);

    // ---- threads
    running_ = true;
    control_thread_ = std::thread([this] { controlLoop(); });
    publish_thread_ = std::thread([this] { publishLoop(); });
    blackbox_thread_ = std::thread([this] { blackboxLoop(); });
    RCLCPP_INFO(get_logger(), "NOVA control up at %.0f Hz - mode DISABLED. "
                "Next: ros2 service call /nova/control/enable std_srvs/srv/Trigger", cfg_.rate_hz);
  }

  ~NovaControlNode() override { shutdown(); }

  void shutdown() {
    if (!running_.exchange(false)) return;
    pub_cv_.notify_all();
    if (control_thread_.joinable()) control_thread_.join();
    if (publish_thread_.joinable()) publish_thread_.join();
    if (blackbox_thread_.joinable()) blackbox_thread_.join();
    ctl_->stopAllMotors();  // every motor to Reset mode (limp) - the node is going away
    savePrismatic(ctl_->snapshot(), true);
    RCLCPP_WARN(get_logger(), "NOVA control stopped: all motors disabled");
  }

 private:
  static std::string ament_index_cpp_share();

  // ------------------------------------------------------------------ control thread
  void setupRealtime() {
    if (cfg_.rt.lock_memory) {
      // Only lock when the memlock limit is unlimited: with a small limit, MCL_FUTURE would make
      // later allocations FAIL (crash) instead of just paging.
      rlimit rl{};
      if (getrlimit(RLIMIT_MEMLOCK, &rl) == 0 && rl.rlim_cur == RLIM_INFINITY) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) RCLCPP_WARN(get_logger(), "mlockall failed");
      } else {
        RCLCPP_WARN(get_logger(), "memory not locked (memlock limit is not unlimited; the "
                    "systemd unit sets LimitMEMLOCK=infinity)");
      }
    }
    if (cfg_.rt.cpu >= 0) {
      cpu_set_t set;
      CPU_ZERO(&set);
      CPU_SET(cfg_.rt.cpu, &set);
      if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0)
        RCLCPP_WARN(get_logger(), "could not pin control thread to cpu %d", cfg_.rt.cpu);
    }
    sched_param sp{};
    sp.sched_priority = cfg_.rt.priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0) {
      stats_.realtime = true;
      RCLCPP_INFO(get_logger(), "control thread: SCHED_FIFO priority %d, cpu %d", cfg_.rt.priority, cfg_.rt.cpu);
    } else {
      RCLCPP_WARN(get_logger(), "control thread is NOT real-time (no rtprio permission). It works, "
                  "but timing jitter will be worse. See README 'real-time setup'.");
    }
  }

  void controlLoop() {
    setupRealtime();
    const long period_ns = static_cast<long>(1e9 / cfg_.rate_hz);
    timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    timespec window_start = next;
    uint64_t window_ticks = 0;
    double max_late = 0, max_tick = 0;
    while (running_) {
      next = addNs(next, period_ns);
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
      timespec woke;
      clock_gettime(CLOCK_MONOTONIC, &woke);
      const double late = diffUs(woke, next);
      if (late > period_ns / 1e3) {
        ++stats_.overruns;
        if (late > 5 * period_ns / 1e3) next = woke;  // badly behind: re-anchor, do not burst
      }
      ctl_->tick(nova::Clock::now());
      timespec done;
      clock_gettime(CLOCK_MONOTONIC, &done);
      max_late = std::max(max_late, late);
      max_tick = std::max(max_tick, diffUs(done, woke));
      ++window_ticks;
      const double win = diffUs(done, window_start);
      if (win >= 1e6) {
        stats_.hz = window_ticks / (win / 1e6);
        stats_.max_late_us = max_late;
        stats_.max_tick_us = max_tick;
        window_ticks = 0;
        max_late = max_tick = 0;
        window_start = done;
      }
      {
        std::lock_guard<std::mutex> lk(pub_mtx_);
        ++pub_seq_;
      }
      pub_cv_.notify_one();
    }
  }

  // ------------------------------------------------------------------ black box thread
  void blackboxLoop() {
    while (running_) {
      std::this_thread::sleep_for(50ms);
      nova::BlackBoxDump d;
      if (!ctl_->blackbox().take(d)) continue;
      std::string path, err;
      const std::vector<std::string> hdr = {
          "config: " + cfg_path_ + " (hash " + cfg_.config_hash + ")",
          "calibration: " + cfg_.calibration_file,
          "rate_hz: " + std::to_string(cfg_.rate_hz)};
      if (nova::writeBlackboxCsv(blackbox_dir_, d, hdr, path, err)) {
        ++blackbox_saved_;
        {
          std::lock_guard<std::mutex> lk(bb_mtx_);
          last_blackbox_ = path;
        }
        RCLCPP_WARN(get_logger(), "black box saved: %s  (%s)", path.c_str(), d.reason.c_str());
      } else {
        RCLCPP_ERROR(get_logger(), "black box NOT saved: %s", err.c_str());
      }
    }
  }

  // ------------------------------------------------------------------ publish thread
  void publishLoop() {
    uint64_t seen = 0;
    while (running_) {
      {
        std::unique_lock<std::mutex> lk(pub_mtx_);
        pub_cv_.wait_for(lk, 100ms, [&] { return pub_seq_ != seen || !running_; });
        seen = pub_seq_;
      }
      if (!running_) break;
      try {
        publishOnce();
      } catch (const std::exception& e) {
        // ROS context going down (Ctrl+C) can make publish() throw; never let that kill the
        // process before shutdown() has stopped the motors.
        if (rclcpp::ok()) RCLCPP_ERROR(get_logger(), "publish error: %s", e.what());
      }
    }
  }

  std::chrono::steady_clock::time_point last_diag_ = std::chrono::steady_clock::now();
  void publishOnce() {
    {
      const nova::Snapshot s = ctl_->snapshot();
      if (s.tick == 0) return;
      const rclcpp::Time stamp = now() - rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                             nova::Clock::now() - s.stamp));
      publishObservation(s, stamp);
      for (const auto& e : ctl_->drainEvents()) {
        if (e.find("FAULT") != std::string::npos || e.find("WARN") != std::string::npos ||
            e.find("lost") != std::string::npos || e.find("failed") != std::string::npos)
          RCLCPP_WARN(get_logger(), "%s", e.c_str());
        else
          RCLCPP_INFO(get_logger(), "%s", e.c_str());
      }
      savePrismatic(s, false);
      const auto t = std::chrono::steady_clock::now();
      if (t - last_diag_ >= 1s) {
        last_diag_ = t;
        publishDiagnostics(s);
      }
    }
  }

  void onSensors(const nova_msgs::msg::Observation& m) {
    if (m.source != "sensors") return;
    nova::ImuSample x;
    x.valid = m.imu_valid;
    x.has_orientation = m.imu.orientation_covariance[0] != -1.0;
    x.qw = m.imu.orientation.w;
    x.qx = m.imu.orientation.x;
    x.qy = m.imu.orientation.y;
    x.qz = m.imu.orientation.z;
    x.ax = m.imu.linear_acceleration.x;
    x.ay = m.imu.linear_acceleration.y;
    x.az = m.imu.linear_acceleration.z;
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    const std::string why = fall_.update(t, x);
    if (!why.empty()) {
      ctl_->externalFault(why);
      RCLCPP_ERROR(get_logger(), "%s -> DAMP", why.c_str());
    }
  }

  void publishObservation(const nova::Snapshot& s, const rclcpp::Time& stamp) {
    nova_msgs::msg::Observation o;
    o.header.stamp = stamp;
    o.header.frame_id = "base";
    o.source = "motors";
    o.seq = s.tick;
    o.controller_mode = nova::modeName(s.mode);
    o.last_event = s.last_event;
    o.joints.resize(s.joints.size());
    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    for (size_t i = 0; i < s.joints.size(); ++i) {
      const auto& j = s.joints[i];
      auto& jo = o.joints[i];
      jo.name = j.name;
      jo.type = j.kind == nova::JointKind::Prismatic ? jo.TYPE_PRISMATIC : jo.TYPE_REVOLUTE;
      jo.position = j.position;
      jo.velocity = j.velocity;
      jo.effort = j.effort;
      jo.target = j.target;
      jo.requested = j.requested;
      jo.valid = j.valid;
      js.name.push_back(j.name);
      // /joint_states uses SI units: prismatic in metres
      const double scale = j.kind == nova::JointKind::Prismatic ? 1e-3 : 1.0;
      js.position.push_back(j.position * scale);
      js.velocity.push_back(j.velocity * scale);
      js.effort.push_back(j.effort);
    }
    o.motors.resize(s.motors.size());
    for (size_t i = 0; i < s.motors.size(); ++i) {
      const auto& m = s.motors[i];
      auto& mo = o.motors[i];
      mo.name = m.name;
      mo.bus = m.bus;
      mo.can_id = m.id;
      mo.model = m.model;
      mo.online = m.online;
      mo.enabled = m.enabled;
      mo.mode = m.mode;
      mo.fault_flags = m.faults;
      mo.fault_report = m.fault_report;
      mo.position = m.position;
      mo.velocity = m.velocity;
      mo.torque = m.torque;
      mo.temperature = m.temperature;
      mo.feedback_age_ms = std::isfinite(m.age_ms) ? m.age_ms : -1.0f;
    }
    o.imu_valid = false;  // the sensors node publishes the IMU with source "sensors"
    obs_pub_->publish(o);
    js_pub_->publish(js);
  }

  void publishDiagnostics(const nova::Snapshot& s) {
    using diagnostic_msgs::msg::DiagnosticStatus;
    using diagnostic_msgs::msg::KeyValue;
    auto kv = [](const std::string& k, const std::string& v) {
      KeyValue x;
      x.key = k;
      x.value = v;
      return x;
    };
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    DiagnosticStatus ctl;
    ctl.name = diagPrefix() + "/controller";   // tools match the config hash by this name
    ctl.hardware_id = "raspberry-pi";
    ctl.level = s.mode == nova::RobotMode::Damp ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
    if (!stats_.realtime) ctl.level = std::max<uint8_t>(ctl.level, DiagnosticStatus::WARN);
    ctl.message = std::string(nova::modeName(s.mode)) + (s.estop ? " (E-STOP LATCHED)" : "");
    ctl.values.push_back(kv("loop_hz", std::to_string(stats_.hz.load())));
    ctl.values.push_back(kv("max_wakeup_late_us", std::to_string(stats_.max_late_us.load())));
    ctl.values.push_back(kv("max_tick_us", std::to_string(stats_.max_tick_us.load())));
    ctl.values.push_back(kv("overruns_total", std::to_string(stats_.overruns.load())));
    ctl.values.push_back(kv("realtime", stats_.realtime ? "yes" : "NO"));
    ctl.values.push_back(kv("last_event", s.last_event));
    ctl.values.push_back(kv("config_hash", cfg_.config_hash));
    ctl.values.push_back(kv("body_part", cfg_.name));
    {
      std::lock_guard<std::mutex> lk(lat_mtx_);
      char b[96];
      if (lat_n_ > 0)
        std::snprintf(b, sizeof(b), "mean %.1f / max %.1f ms over %d actions", lat_sum_ / lat_n_, lat_max_, lat_n_);
      else
        std::snprintf(b, sizeof(b), "no stamped actions (policy must copy the observation stamp)");
      ctl.values.push_back(kv("obs_to_action_latency", b));
      lat_sum_ = lat_max_ = 0.0;
      lat_n_ = 0;
    }
    ctl.values.push_back(kv("blackbox_saved", std::to_string(blackbox_saved_.load())));
    {
      std::lock_guard<std::mutex> lk(bb_mtx_);
      ctl.values.push_back(kv("last_blackbox", last_blackbox_));
    }
    arr.status.push_back(ctl);
    for (const auto& b : s.buses) {
      DiagnosticStatus st;
      st.name = diagPrefix() + "/bus/" + b.name;
      st.hardware_id = b.interface;
      if (!b.enabled) {
        st.level = DiagnosticStatus::OK;
        st.message = "disabled in config";
      } else if (b.stats.tx_stuck_s > 1.0) {
        st.level = DiagnosticStatus::ERROR;
        st.message = "TX STUCK " + std::to_string(static_cast<int>(b.stats.tx_stuck_s)) + " s: " +
                     nova::busStuckHint(b.interface, b.stats);
      } else if (!b.stats.open || b.stats.bus_off) {
        st.level = DiagnosticStatus::ERROR;
        st.message = !b.stats.open ? "interface not open" : "BUS-OFF";
      } else {
        st.level = b.stats.error_passive ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
        st.message = b.stats.error_passive ? "error passive (motors unpowered?)" : "ok";
      }
      st.values.push_back(kv("tx_ok", std::to_string(b.stats.tx_ok)));
      st.values.push_back(kv("tx_dropped", std::to_string(b.stats.tx_dropped)));
      st.values.push_back(kv("tx_errors", std::to_string(b.stats.tx_errors)));
      st.values.push_back(kv("rx_frames", std::to_string(b.stats.rx_frames)));
      st.values.push_back(kv("rx_error_frames", std::to_string(b.stats.rx_error_frames)));
      st.values.push_back(kv("reopen_count", std::to_string(b.stats.reopen_count)));
      arr.status.push_back(st);
    }
    for (const auto& m : s.motors) {
      DiagnosticStatus st;
      st.name = diagPrefix() + "/motor/" + m.name;
      st.hardware_id = m.bus + "/id" + std::to_string(m.id) + " " + m.model;
      st.message = m.status;
      if (!m.active) st.level = DiagnosticStatus::OK;
      else if (!m.online || m.faults || m.status.rfind("FAULT", 0) == 0) st.level = DiagnosticStatus::ERROR;
      else if (m.status.find("UNHOMED") != std::string::npos || !m.calibrated || !m.frame_valid)
        st.level = DiagnosticStatus::WARN;
      else st.level = DiagnosticStatus::OK;
      st.values.push_back(kv("position_raw", std::to_string(m.position)));
      st.values.push_back(kv("temperature_c", std::to_string(m.temperature)));
      st.values.push_back(kv("fault_flags", nova::faultString(m.faults)));
      st.values.push_back(kv("fault_report", std::to_string(m.fault_report)));
      st.values.push_back(kv("feedback_age_ms", std::to_string(m.age_ms)));
      arr.status.push_back(st);
    }
    diag_pub_->publish(arr);
  }

  // Called from the publish thread AND from the prismatic_set_zero service: both write the same
  // <file>.tmp, so without this lock one rename fails (seen on the bench 2026-11-23).
  void savePrismatic(const nova::Snapshot& s, bool force) {
    if (s.prismatic.empty()) return;
    std::lock_guard<std::mutex> lk(save_mtx_);
    if (!force && s.prismatic_version == saved_version_) return;
    const auto t = std::chrono::steady_clock::now();
    if (!force && t - last_save_ < 500ms) return;  // at most 2 writes per second
    std::string err;
    if (nova::savePrismaticStates(prismatic_file_, s.prismatic, err)) {
      saved_version_ = s.prismatic_version;
      last_save_ = t;
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "prismatic state NOT saved: %s", err.c_str());
    }
  }

  // ------------------------------------------------------------------ callbacks
  void onActions(const nova_msgs::msg::Actions& m) {
    if (m.name.size() != m.position.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "/nova/actions: name and position have different lengths - ignored");
      return;
    }
    // Latency: the policy copies the header.stamp of the observation it used into the action,
    // so now - stamp = observation -> action received (same Pi clock, no sync needed). Budget
    // from the training: <= 20 ms observation -> torque applied (+ up to one 5 ms tick here).
    const rclcpp::Time st(m.header.stamp, RCL_ROS_TIME);
    if (st.nanoseconds() > 0) {
      const double lat = (now() - st).seconds() * 1000.0;
      if (lat >= 0.0 && lat < 1000.0) {
        {
          std::lock_guard<std::mutex> lk(lat_mtx_);
          lat_sum_ += lat;
          lat_max_ = std::max(lat_max_, lat);
          ++lat_n_;
        }
        if (lat > 20.0)
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "observation -> action latency %.1f ms (budget 20 ms)", lat);
      }
    }
    const auto r = ctl_->submitActions(m.name, m.position);
    if (r.unknown || r.non_finite)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "/nova/actions: %d unknown joint name(s), %d non-finite value(s) ignored",
                           r.unknown, r.non_finite);
  }

  CommandResult wait(std::future<CommandResult> f) {
    if (f.wait_for(500ms) != std::future_status::ready) {
      CommandResult r;
      r.message = "controller did not answer within 500 ms (control thread stalled?)";
      return r;
    }
    return f.get();
  }

  // "/nova" -> "nova", "/nova/upper" -> "nova/upper" (diagnostics names, unique per instance)
  std::string diagPrefix() const {
    std::string ns = get_namespace();
    while (!ns.empty() && ns.front() == '/') ns.erase(ns.begin());
    return ns.empty() ? "nova" : ns;
  }

  void addTrigger(const std::string& name, Command c) {
    services_.push_back(create_service<std_srvs::srv::Trigger>(
        "~/" + name,
        [this, c, name](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          if (c == Command::Enable && cfg_.full_strength && !allow_full_strength_) {
            res->success = false;
            res->message = "REFUSED: " + cfg_path_ + " is a FULL-STRENGTH config. On the bench use a "
                           "tools/move.py config (weak/medium/strong). For the real robot (ground / "
                           "harness) launch with allow_full_strength:=true";
            RCLCPP_WARN(get_logger(), "[enable] %s", res->message.c_str());
            return;
          }
          const auto r = wait(ctl_->request(c));
          res->success = r.ok;
          res->message = r.message;
          if (r.ok) RCLCPP_INFO(get_logger(), "[%s] %s", name.c_str(), r.message.c_str());
          else RCLCPP_WARN(get_logger(), "[%s] REFUSED: %s", name.c_str(), r.message.c_str());
        },
        rclcpp::ServicesQoS(), cb_srvs_));
  }

  void addNames(const std::string& name, Command c) {
    services_.push_back(create_service<nova_msgs::srv::JointNames>(
        "~/" + name,
        [this, c, name](const std::shared_ptr<nova_msgs::srv::JointNames::Request> req,
                        std::shared_ptr<nova_msgs::srv::JointNames::Response> res) {
          auto r = wait(ctl_->request(c, req->names));
          if (r.ok && r.new_calibration) {
            std::string err;
            if (!nova::saveCalibration(cfg_.calibration_file, *r.new_calibration, err)) {
              r.ok = false;
              r.message += " -- BUT SAVING FAILED: " + err;
            } else {
              r.message += " (saved to " + cfg_.calibration_file + ")";
            }
          }
          if (r.ok && c == Command::PrismaticSetZero) savePrismatic(ctl_->snapshot(), true);
          res->success = r.ok;
          res->message = r.message;
          if (r.ok) RCLCPP_INFO(get_logger(), "[%s] %s", name.c_str(), r.message.c_str());
          else RCLCPP_WARN(get_logger(), "[%s] REFUSED: %s", name.c_str(), r.message.c_str());
        },
        rclcpp::ServicesQoS(), cb_srvs_));
  }

  // ------------------------------------------------------------------ members
  std::string cfg_path_, prismatic_file_, blackbox_dir_;
  std::thread blackbox_thread_;
  bool allow_full_strength_ = false;
  std::mutex save_mtx_;  // savePrismatic + its saved_version_/last_save_
  std::mutex lat_mtx_;   // observation -> action latency, per diagnostics period
  double lat_sum_ = 0.0, lat_max_ = 0.0;
  int lat_n_ = 0;
  std::atomic<uint64_t> blackbox_saved_{0};
  std::mutex bb_mtx_;
  std::string last_blackbox_;  // guarded by bb_mtx_
  nova::RobotConfig cfg_;
  std::vector<std::unique_ptr<nova::SocketCanTransport>> transports_;
  std::unique_ptr<nova::Controller> ctl_;
  LoopStats stats_;

  std::atomic<bool> running_{false};
  std::thread control_thread_, publish_thread_;
  std::mutex pub_mtx_;
  std::condition_variable pub_cv_;
  uint64_t pub_seq_ = 0;
  uint64_t saved_version_ = 0;
  std::chrono::steady_clock::time_point last_save_{};

  rclcpp::CallbackGroup::SharedPtr cb_subs_, cb_srvs_;
  rclcpp::Subscription<nova_msgs::msg::Actions>::SharedPtr actions_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::CallbackGroup::SharedPtr cb_fall_;
  rclcpp::Subscription<nova_msgs::msg::Observation>::SharedPtr fall_sub_;
  nova::FallDetector fall_;
  rclcpp::Publisher<nova_msgs::msg::Observation>::SharedPtr obs_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
};

#include <ament_index_cpp/get_package_share_directory.hpp>
std::string NovaControlNode::ament_index_cpp_share() {
  return ament_index_cpp::get_package_share_directory("nova_control");
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  std::shared_ptr<NovaControlNode> node;
  try {
    node = std::make_shared<NovaControlNode>();
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(node);
    exec.spin();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("nova_control"), "startup failed: %s", e.what());
    rc = 1;
  }
  if (node) node->shutdown();
  rclcpp::shutdown();
  return rc;
}
