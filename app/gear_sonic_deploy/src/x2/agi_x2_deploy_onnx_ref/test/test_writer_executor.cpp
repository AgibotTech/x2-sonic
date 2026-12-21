// Regression for the observed control/writer serialization. Timers only:
// no model, robot topics, publishers, MC requests or motor commands.
#include "isolated_writer_executor.hpp"
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace {
void Require(bool good, const char* message) {
  if (!good) throw std::runtime_error(message);
}
template<class F> bool Wait(F done, std::chrono::milliseconds timeout = 2s) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(1ms);
  return done();
}
rclcpp::Context::SharedPtr Context() {
  auto c = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions opts;
  opts.set_domain_id(227);  // timer-only test, isolated from the robot domain
  c->init(0, nullptr, opts);
  return c;
}
rclcpp::Node::SharedPtr Node(const rclcpp::Context::SharedPtr& context) {
  rclcpp::NodeOptions opts;
  opts.context(context);
  opts.start_parameter_services(false);
  opts.start_parameter_event_publisher(false);
  opts.enable_rosout(false);
  return rclcpp::Node::make_shared("x2_writer_executor_test", opts);
}

void RunBlockedCallback(bool isolated) {
  auto context = Context();
  auto node = Node(context);
  std::atomic<bool> entered{false}, busy{false}, done{false};
  std::atomic<int> during{0}, saw_completed{0}, malformed{0};
  std::mutex mutex;
  // The same copy-under-mutex/latest-slot pattern as the deployment writer.
  struct Command { int cycle = 1, target = 7, kp = 11, kd = 13; } latest;
  auto control = node->create_wall_timer(20ms, [&] {
    if (entered.exchange(true)) return;
    busy.store(true);
    std::this_thread::sleep_for(280ms);  // deliberate slow inference surrogate
    {
      std::lock_guard<std::mutex> lock(mutex);
      latest = {2, 14, 22, 26};
    }
    busy.store(false);
    done.store(true);
  });
  auto group = isolated ? node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false) :
      node->get_node_base_interface()->get_default_callback_group();
  auto writer_timer = node->create_wall_timer(2ms, [&] {
    Command c;
    {
      std::lock_guard<std::mutex> lock(mutex);
      c = latest;
    }
    if (c.target != 7*c.cycle || c.kp != 11*c.cycle || c.kd != 13*c.cycle)
      ++malformed;
    if (busy.load()) ++during;
    if (c.cycle == 2) ++saw_completed;
  }, group);
  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::MultiThreadedExecutor executor(options, 2);
  executor.add_node(node);
  std::unique_ptr<agi_x2::IsolatedWriterExecutor> worker;
  if (isolated) {
    worker = std::make_unique<agi_x2::IsolatedWriterExecutor>(node, group);
    worker->Start();
  }
  std::thread thread([&] { executor.spin(); });
  const bool finished = Wait([&] { return done.load() && saw_completed.load()>0; });
  executor.cancel();
  thread.join();
  if (worker) { worker->Stop(); worker->RethrowIfFailed(); }
  context->shutdown("test done");
  Require(finished, "writer did not consume the completed command");
  Require(malformed.load()==0, "writer observed a torn command");
  if (isolated) Require(during.load()>10, "writer starved during slow control");
  else Require(during.load()==0, "serialization baseline unexpectedly concurrent");
  std::cout << (isolated ? "isolated" : "shared_group")
            << ": writer_callbacks_during_280ms_control=" << during.load()
            << " completed_target_seen=" << saw_completed.load()
            << " torn_commands=" << malformed.load() << '\n';
}

void Lifecycle() {
  auto context = Context();
  auto node = Node(context);
  for (int i=0; i<32; ++i) {
    auto group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    agi_x2::IsolatedWriterExecutor worker(node, group);
    worker.Start();
    worker.Stop();  // exercise Stop racing thread startup, before spin_once
    worker.Stop();
    worker.RethrowIfFailed();
  }
  bool rejected=false;
  try {
    agi_x2::IsolatedWriterExecutor bad(node,
        node->get_node_base_interface()->get_default_callback_group());
  } catch (const std::invalid_argument&) { rejected=true; }
  Require(rejected, "automatically associated group must be rejected");
  context->shutdown("lifecycle test done");
}

void FailureStopsContext() {
  auto context=Context();
  auto node=Node(context);
  auto group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto timer=node->create_wall_timer(2ms, [] { throw std::runtime_error("test writer failure"); }, group);
  agi_x2::IsolatedWriterExecutor worker(node, group);
  worker.Start();
  const bool stopped=Wait([&] { return !rclcpp::ok(context); });
  worker.Stop();
  bool propagated=false;
  try { worker.RethrowIfFailed(); }
  catch (const std::runtime_error&) { propagated=true; }
  Require(stopped && propagated, "writer failure silently left controller context running");
}
}  // namespace

int main() {
  try {
    RunBlockedCallback(false);
    RunBlockedCallback(true);
    Lifecycle();
    FailureStopsContext();
    std::cout << "writer isolation, command coherence, lifecycle, exception propagation: PASS\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
