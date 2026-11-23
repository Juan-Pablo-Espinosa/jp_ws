// Black box (flight recorder), like the trace buffers of industrial drives and robot controllers.
//
// The real-time thread writes one row per tick into a preallocated ring (no allocation, no
// lock). trigger() freezes the FIRST cause: recording continues for `post` more rows, then the
// ring is frozen until a non-RT thread copies it with take(). Later triggers while a capture
// is pending are counted but do not overwrite the first one ("first-out" fault capture).
#pragma once

#include <atomic>
#include <cstddef>
#include <cstring>
#include <string>
#include <vector>

namespace nova {

struct BlackBoxDump {
  std::string reason;
  double trigger_time = 0.0;           // seconds (controller clock)
  std::vector<std::string> columns;    // column 0 is "t"
  std::vector<std::vector<double>> rows;
  unsigned suppressed_triggers = 0;    // triggers that happened while this capture was pending
};

class BlackBox {
 public:
  void init(std::vector<std::string> columns, size_t capacity, size_t post) {
    cols_ = std::move(columns);
    ncol_ = cols_.size();
    cap_ = capacity < 2 ? 2 : capacity;
    post_ = post < cap_ ? post : cap_ - 1;
    data_.assign(cap_ * ncol_, 0.0f);
    t_.assign(cap_, 0.0);
    head_ = count_ = 0;
    state_.store(kRecording);
  }
  size_t columns() const { return ncol_; }

  // ---- RT thread
  float* row() {  // nullptr while frozen
    if (ncol_ == 0 || state_.load(std::memory_order_acquire) == kFrozen) return nullptr;
    return &data_[head_ * ncol_];
  }
  void commit(double t) {
    if (state_.load(std::memory_order_acquire) == kFrozen) return;
    t_[head_] = t;
    head_ = (head_ + 1) % cap_;
    if (count_ < cap_) ++count_;
    if (state_.load(std::memory_order_relaxed) == kPost && post_left_-- == 0)
      state_.store(kFrozen, std::memory_order_release);
  }
  void trigger(const char* why, double t) {
    if (state_.load(std::memory_order_acquire) != kRecording) {
      suppressed_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    std::strncpy(why_, why, sizeof(why_) - 1);
    why_[sizeof(why_) - 1] = 0;
    trig_t_ = t;
    post_left_ = post_;
    state_.store(kPost, std::memory_order_release);
  }

  // ---- any other thread
  bool ready() const { return state_.load(std::memory_order_acquire) == kFrozen; }
  bool take(BlackBoxDump& out) {
    if (!ready()) return false;
    out.reason = why_;
    out.trigger_time = trig_t_;
    out.columns = cols_;
    out.rows.clear();
    out.rows.reserve(count_);
    const size_t start = (head_ + cap_ - count_) % cap_;
    for (size_t k = 0; k < count_; ++k) {
      const size_t i = (start + k) % cap_;
      std::vector<double> r(ncol_ + 1);
      r[0] = t_[i];
      for (size_t c = 0; c < ncol_; ++c) r[c + 1] = data_[i * ncol_ + c];
      out.rows.push_back(std::move(r));
    }
    out.columns.insert(out.columns.begin(), "t");
    out.suppressed_triggers = suppressed_.exchange(0);
    count_ = 0;  // RT thread does not touch count_/head_ while frozen
    head_ = 0;
    state_.store(kRecording, std::memory_order_release);
    return true;
  }

 private:
  enum : int { kRecording = 0, kPost = 1, kFrozen = 2 };
  std::vector<std::string> cols_;
  size_t ncol_ = 0, cap_ = 0, post_ = 0, post_left_ = 0, head_ = 0, count_ = 0;
  std::vector<float> data_;
  std::vector<double> t_;
  std::atomic<int> state_{kRecording};
  std::atomic<unsigned> suppressed_{0};
  char why_[200] = {0};
  double trig_t_ = 0.0;
};

// Writes a dump as CSV into `dir` (created if needed), named <local time>_<reason>.csv, with
// '#' comment lines on top (reason, config file + hash, ...). Keeps only the newest `keep`
// files in `dir`. Not real-time safe: call from a normal thread.
bool writeBlackboxCsv(const std::string& dir, const BlackBoxDump& d,
                      const std::vector<std::string>& header_lines, std::string& path_out,
                      std::string& err, size_t keep = 50);

}  // namespace nova
