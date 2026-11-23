#include "nova_motor_core/blackbox.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "nova_motor_core/config.hpp"

namespace nova {

bool writeBlackboxCsv(const std::string& dir, const BlackBoxDump& d,
                      const std::vector<std::string>& header_lines, std::string& path_out,
                      std::string& err, size_t keep) {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories(dir, ec);
  if (ec) {
    err = "cannot create " + dir + ": " + ec.message();
    return false;
  }
  // file name: local time + a short, file-system safe version of the reason
  char ts[32];
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  std::strftime(ts, sizeof(ts), "%Y%m%d-%H%M%S", &tm);
  std::string tag;
  for (char c : d.reason) {
    if (tag.size() >= 48) break;
    tag += (std::isalnum(static_cast<unsigned char>(c)) || c == '-') ? c : '_';
  }
  std::string base = dir + "/" + ts + "_" + tag;
  path_out = base + ".csv";
  for (int n = 1; fs::exists(path_out); ++n) path_out = base + "_" + std::to_string(n) + ".csv";

  std::ostringstream o;
  o << "# NOVA black box\n# reason: " << d.reason << "\n";
  char b[64];
  std::snprintf(b, sizeof(b), "%.4f", d.trigger_time);
  o << "# trigger_t: " << b << "\n";
  if (d.suppressed_triggers)
    o << "# later triggers while capturing (not shown as reason): " << d.suppressed_triggers << "\n";
  o << "# mode: 0 DISABLED 1 ENABLING 2 SOFT_START 3 STANDBY 4 ACTIVE 5 DAMP;"
       " drive: 0 off 1 enabling 2 on; units: rad, rad/s, N*m, C (prismatic joints: mm, mm/s)\n";
  for (const auto& h : header_lines) o << "# " << h << "\n";
  for (size_t c = 0; c < d.columns.size(); ++c) o << (c ? "," : "") << d.columns[c];
  o << "\n";
  for (const auto& r : d.rows) {
    for (size_t c = 0; c < r.size(); ++c) {
      if (c) o << ',';
      if (std::isfinite(r[c])) {
        std::snprintf(b, sizeof(b), c == 0 ? "%.4f" : "%.5g", r[c]);
        o << b;
      }  // NaN -> empty cell
    }
    o << '\n';
  }
  if (!atomicWriteFile(path_out, o.str(), err)) return false;

  // rotation: keep the newest `keep` csv files
  std::vector<fs::path> files;
  for (const auto& e : fs::directory_iterator(dir, ec))
    if (e.is_regular_file() && e.path().extension() == ".csv") files.push_back(e.path());
  if (files.size() > keep) {
    std::sort(files.begin(), files.end());  // names start with the timestamp
    for (size_t i = 0; i + keep < files.size(); ++i) fs::remove(files[i], ec);
  }
  return true;
}

}  // namespace nova
