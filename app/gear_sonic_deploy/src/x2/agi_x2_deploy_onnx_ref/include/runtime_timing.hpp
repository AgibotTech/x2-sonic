// Observation only: no locks, allocations or file writes on callback paths.
// One producer per ring (control and writer); Save only after executor stops.
#ifndef AGI_X2_RUNTIME_TIMING_HPP
#define AGI_X2_RUNTIME_TIMING_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>

namespace agi_x2 {
inline double TimingNow() noexcept {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
struct ControlTiming {
  std::uint64_t cycle = 0;
  double entry = 0, end = 0, snapshot_end = 0;
  double actor_start = 0, actor_end = 0, run_start = 0, run_end = 0, ready = 0;
  double leg_receipt = 0, waist_receipt = 0, arm_receipt = 0, head_receipt = 0, imu_receipt = 0;
  double reference_receipt = 0;
  int state = -1, head = -1, inference_ok = 0;
};
struct WriterTiming {
  double entry = 0, end = 0, publish_start = 0, publish_end = 0, ready = 0;
  std::uint64_t cycle = 0;
  int state = -1, published = 0;
};
template<class Row> class TimingRing {
 public:
  explicit TimingRing(std::size_t capacity) : rows_(capacity) {}
  void Add(const Row& row) noexcept {
    if (rows_.empty()) return;
    rows_[count_ % rows_.size()] = row;
    ++count_;
  }
  std::uint64_t count() const { return count_; }
  std::size_t retained() const { return std::min<std::uint64_t>(count_, rows_.size()); }
  template<class F> void Each(F emit) const {
    const auto begin = count_ - retained();
    for (auto i = begin; i < count_; ++i) emit(rows_[i % rows_.size()]);
  }
 private:
  std::vector<Row> rows_;
  std::uint64_t count_ = 0;
};
class RuntimeTiming {
 public:
  explicit RuntimeTiming(double seconds)
      : control_(Capacity(seconds, 50)), writer_(Capacity(seconds, 500)), enabled_(seconds > 0) {}
  bool enabled() const { return enabled_; }
  std::uint64_t NextCycle() noexcept { return enabled_ ? ++cycle_ : 0; }
  void Record(const ControlTiming& row) noexcept { control_.Add(row); }
  void Record(const WriterTiming& row) noexcept { writer_.Add(row); }
  void Save(const std::string& directory) const {
    if (!enabled_) return;
    std::filesystem::create_directories(directory);
    std::ofstream c(directory + "/tracker_timing.csv"), w(directory + "/writer_timing.csv");
    if (!c || !w) throw std::runtime_error("cannot open timing CSVs");
    c << std::setprecision(17);
    w << std::setprecision(17);
    c << "cycle,entry_s,end_s,snapshot_end_s,actor_start_s,actor_end_s,run_start_s,run_end_s,ready_s,leg_receipt_s,waist_receipt_s,arm_receipt_s,head_receipt_s,imu_receipt_s,reference_receipt_s,state,head,inference_ok\n";
    control_.Each([&](const auto& r) {
      c << r.cycle << ',' << r.entry << ',' << r.end << ',' << r.snapshot_end << ','
        << r.actor_start << ',' << r.actor_end << ',' << r.run_start << ',' << r.run_end << ','
        << r.ready << ',' << r.leg_receipt << ',' << r.waist_receipt << ',' << r.arm_receipt << ','
        << r.head_receipt << ',' << r.imu_receipt << ',' << r.reference_receipt << ','
        << r.state << ',' << r.head << ',' << r.inference_ok << '\n';
    });
    w << "entry_s,end_s,publish_start_s,publish_end_s,ready_s,cycle,state,published\n";
    writer_.Each([&](const auto& r) {
      w << r.entry << ',' << r.end << ',' << r.publish_start << ',' << r.publish_end << ','
        << r.ready << ',' << r.cycle << ',' << r.state << ',' << r.published << '\n';
    });
    c.flush(); w.flush();
    if (!c || !w) throw std::runtime_error("timing CSV write failed");
    std::ofstream meta(directory + "/timing_retention.json");
    meta << "{\"schema_version\":1,\"clock\":\"PC2 steady_clock seconds\","
         << "\"control_total\":" << control_.count() << ",\"control_retained\":" << control_.retained()
         << ",\"writer_total\":" << writer_.count() << ",\"writer_retained\":" << writer_.retained()
         << ",\"endpoint\":\"ROS PublishCommand return; HAL application unmeasured\"}\n";
    meta.flush();
    if (!meta) throw std::runtime_error("timing metadata write failed");
  }
 private:
  static std::size_t Capacity(double seconds, int hz) {
    if (!std::isfinite(seconds) || seconds < 0 || seconds > 3600)
      throw std::invalid_argument("--timing-seconds must be in [0, 3600]");
    return static_cast<std::size_t>(std::ceil(seconds * hz));
  }
  TimingRing<ControlTiming> control_;
  TimingRing<WriterTiming> writer_;
  bool enabled_;
  std::uint64_t cycle_ = 0;
};
template<class Row> class TimingScope {
 public:
  Row row{};
  explicit TimingScope(RuntimeTiming& recorder) : recorder_(recorder) {}
  ~TimingScope() noexcept {
    if (recorder_.enabled()) { row.end = TimingNow(); recorder_.Record(row); }
  }
 private:
  RuntimeTiming& recorder_;
};
}  // namespace agi_x2
#endif
