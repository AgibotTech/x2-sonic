// The command writer must progress while the model's callback is blocked.
// Give its manually-associated callback group a single, dedicated executor.
#ifndef AGI_X2_ISOLATED_WRITER_EXECUTOR_HPP
#define AGI_X2_ISOLATED_WRITER_EXECUTOR_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include <atomic>
#include <chrono>
#include <exception>
#include <stdexcept>
#include <thread>

namespace agi_x2 {
class IsolatedWriterExecutor {
 public:
  IsolatedWriterExecutor(const rclcpp::Node::SharedPtr& node,
                         const rclcpp::CallbackGroup::SharedPtr& group)
      : context_(node->get_node_base_interface()->get_context()),
        executor_(Options(context_)) {
    if (!group || group->automatically_add_to_executor_with_node())
      throw std::invalid_argument("writer group must be manually associated");
    executor_.add_callback_group(group, node->get_node_base_interface());
  }

  IsolatedWriterExecutor(const IsolatedWriterExecutor&) = delete;
  IsolatedWriterExecutor& operator=(const IsolatedWriterExecutor&) = delete;
  ~IsolatedWriterExecutor() { Stop(); }

  void Start() {
    if (started_) throw std::logic_error("writer executor already started");
    started_ = true;
    thread_ = std::thread([this] {
      try {
        // spin_once waits for the next timer, not for this whole timeout.
        // The finite timeout bounds shutdown even if Stop races startup
        // before cancel() can interrupt an active spin. No polling/sleep.
        while (!stopping_.load(std::memory_order_acquire) && rclcpp::ok(context_))
          executor_.spin_once(std::chrono::milliseconds(10));
      } catch (...) {
        failure_ = std::current_exception();
        // Never silently leave body control running with a dead writer.
        context_->shutdown("command writer executor failed");
      }
    });
  }

  void Stop() noexcept {
    stopping_.store(true, std::memory_order_release);
    // Cancellation can fail after the ROS context has already shut down;
    // finite spin_once timeout still lets the worker observe stopping_.
    try { executor_.cancel(); } catch (...) {}
    if (thread_.joinable()) thread_.join();
  }

  // Call only after Stop joins the worker (synchronizes failure_ access).
  void RethrowIfFailed() const {
    if (failure_) std::rethrow_exception(failure_);
  }

 private:
  static rclcpp::ExecutorOptions Options(const rclcpp::Context::SharedPtr& context) {
    rclcpp::ExecutorOptions options;
    options.context = context;
    return options;
  }
  rclcpp::Context::SharedPtr context_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  std::atomic<bool> stopping_{false};
  bool started_ = false;
  std::exception_ptr failure_;
};
}  // namespace agi_x2
#endif
