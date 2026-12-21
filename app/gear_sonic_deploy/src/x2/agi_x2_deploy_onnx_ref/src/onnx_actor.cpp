#include "onnx_actor.hpp"
#include "runtime_timing.hpp"

#include <onnxruntime_cxx_api.h>
#ifdef AGI_X2_ENABLE_CUDA_GRAPH
#include <cuda_runtime_api.h>
#endif

#include <algorithm>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace agi_x2 {

namespace {
// Expected input width for the X2 g1+g1_dyn fused ONNX:
//   tokenizer(680) || proprioception(990) = 1670
constexpr std::int64_t kExpectedObsDim = static_cast<std::int64_t>(TOK_DIM + PROP_DIM);
constexpr std::int64_t kExpectedActDim = static_cast<std::int64_t>(NUM_DOFS);  // 31
// Native dual-head graph (2026-09-04): [g1 680 | smpl 840 | proprio 990 | head 1]
constexpr std::int64_t kDualHeadObsDim = 680 + 840 + PROP_DIM + 1;             // 2511
}  // namespace

struct OnnxActor::CudaGraphState {
#ifdef AGI_X2_ENABLE_CUDA_GRAPH
  cudaStream_t stream = nullptr;
  float *host_input = nullptr, *host_output = nullptr;
  float *device_input = nullptr, *device_output = nullptr;
  std::unique_ptr<Ort::IoBinding> binding;
  std::thread worker;
  std::mutex request_mutex, worker_mutex;
  std::condition_variable changed;
  bool initialized = false, pending = false, done = false, stopping = false;
  std::exception_ptr failure;
  static void Check(cudaError_t rc) {
    if (rc != cudaSuccess)
      throw std::runtime_error(std::string("OnnxActor CUDA: ") + cudaGetErrorString(rc));
  }
  explicit CudaGraphState(bool high_priority) {
    int least = 0, greatest = 0;
    Check(cudaDeviceGetStreamPriorityRange(&least, &greatest));
    Check(cudaStreamCreateWithPriority(&stream, cudaStreamNonBlocking,
                                      high_priority ? greatest : least));
  }
  void Bind(Ort::Session& session, std::int64_t width,
            const char* input_name, const char* output_name) {
    Check(cudaHostAlloc(reinterpret_cast<void**>(&host_input), width*sizeof(float), cudaHostAllocDefault));
    Check(cudaHostAlloc(reinterpret_cast<void**>(&host_output), NUM_DOFS*sizeof(float), cudaHostAllocDefault));
    Check(cudaMalloc(reinterpret_cast<void**>(&device_input), width*sizeof(float)));
    Check(cudaMalloc(reinterpret_cast<void**>(&device_output), NUM_DOFS*sizeof(float)));
    const std::array<std::int64_t, 2> input_shape{1, width}, output_shape{1, NUM_DOFS};
    Ort::MemoryInfo gpu("Cuda", OrtDeviceAllocator, 0, OrtMemTypeDefault);
    auto input = Ort::Value::CreateTensor<float>(gpu, device_input, width, input_shape.data(), 2);
    auto output = Ort::Value::CreateTensor<float>(gpu, device_output, NUM_DOFS, output_shape.data(), 2);
    binding = std::make_unique<Ort::IoBinding>(session);
    binding->BindInput(input_name, input);
    binding->BindOutput(output_name, output);
  }
  void Execute(Ort::Session& session, std::size_t width) {
    Check(cudaMemcpyAsync(device_input, host_input, width*sizeof(float),
                          cudaMemcpyHostToDevice, stream));
    // ORT and both copies use this same caller-owned stream. The output is
    // never consumed until the completion wait has succeeded.
    session.Run(Ort::RunOptions{nullptr}, *binding);
    Check(cudaMemcpyAsync(host_output, device_output, NUM_DOFS*sizeof(float),
                          cudaMemcpyDeviceToHost, stream));
    Check(cudaStreamSynchronize(stream));
  }
  void Start(Ort::Session& session, std::size_t width, bool dual_head) {
    // ORT CUDA capture state is thread-sensitive. ROS workers can alternate
    // callbacks, so all capture/replay calls stay on this one private thread.
    worker = std::thread([this, &session, width, dual_head] {
      try {
        Check(cudaSetDevice(0));
        std::fill_n(host_input, width, 0.f);
        for (int i = 0; i < 16; ++i) {
          if (dual_head) host_input[width-1] = static_cast<float>(i % 2);
          Execute(session, width);
        }
        std::unique_lock<std::mutex> lock(worker_mutex);
        initialized = true;
        changed.notify_all();
        while (true) {
          changed.wait(lock, [this] { return pending || stopping; });
          if (stopping) return;
          lock.unlock();
          Execute(session, width);
          lock.lock();
          pending = false;
          done = true;
          changed.notify_all();
        }
      } catch (...) {
        std::lock_guard<std::mutex> lock(worker_mutex);
        failure = std::current_exception();
        initialized = true;
        changed.notify_all();
      }
    });
    std::unique_lock<std::mutex> lock(worker_mutex);
    changed.wait(lock, [this] { return initialized; });
    if (failure) std::rethrow_exception(failure);
  }
  void Run(const std::vector<float>& input, std::vector<float>& output) {
    std::lock_guard<std::mutex> request(request_mutex);
    std::unique_lock<std::mutex> lock(worker_mutex);
    if (failure) std::rethrow_exception(failure);
    std::copy(input.begin(), input.end(), host_input);
    done = false;
    pending = true;
    changed.notify_all();
    changed.wait(lock, [this] { return done || failure; });
    if (failure) std::rethrow_exception(failure);
    std::copy_n(host_output, output.size(), output.data());
  }
  void Stop() {
    {
      std::lock_guard<std::mutex> lock(worker_mutex);
      stopping = true;
      changed.notify_all();
    }
    if (worker.joinable()) worker.join();
  }
  ~CudaGraphState() {
    Stop();
    if (stream) cudaStreamSynchronize(stream);
    binding.reset();
    if (device_input) cudaFree(device_input);
    if (device_output) cudaFree(device_output);
    if (host_input) cudaFreeHost(host_input);
    if (host_output) cudaFreeHost(host_output);
    if (stream) cudaStreamDestroy(stream);
  }
#endif
};

OnnxActor::OnnxActor(const std::string& model_path, int intra_op_threads,
                     const std::string& provider, const std::string& cuda_mode)
    : model_path_(model_path),
      provider_(provider),
      cuda_mode_(cuda_mode),
      expected_obs_dim_(kExpectedObsDim)
{
  if (provider_ != "cpu" && provider_ != "cuda")
    throw std::runtime_error("OnnxActor: provider must be cpu or cuda");
  if (intra_op_threads < 1)
    throw std::runtime_error("OnnxActor: intra-op threads must be positive");
  if (cuda_mode_ != "standard" && cuda_mode_ != "graph" && cuda_mode_ != "graph-high")
    throw std::runtime_error("OnnxActor: cuda mode must be standard, graph or graph-high");
  if (cuda_mode_ != "standard") {
    if (provider_ != "cuda")
      throw std::runtime_error("OnnxActor: CUDA graph mode requires cuda provider");
#ifdef AGI_X2_ENABLE_CUDA_GRAPH
    cuda_graph_ = std::make_unique<CudaGraphState>(cuda_mode_ == "graph-high");
#else
    throw std::runtime_error("OnnxActor: CUDA graph support was not enabled at build time");
#endif
  }
  runtime_version_ = Ort::GetVersionString();
  env_       = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING,
                                           "agi_x2_deploy_onnx_ref");
  allocator_ = std::make_unique<Ort::AllocatorWithDefaultOptions>();

  Ort::SessionOptions session_opts;
  session_opts.SetIntraOpNumThreads(intra_op_threads);
  session_opts.SetInterOpNumThreads(1);
  session_opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);

  if (provider_ == "cuda") {
    const auto providers = Ort::GetAvailableProviders();
    if (std::find(providers.begin(), providers.end(), "CUDAExecutionProvider") == providers.end())
      throw std::runtime_error("OnnxActor: CUDA requested but this ONNX Runtime has no CUDA provider");
    // Preserve the validated FP32 arithmetic; graph mode only changes how
    // kernels are submitted and where the persistent input/output reside.
    const auto& api = Ort::GetApi();
    OrtCUDAProviderOptionsV2* cuda = nullptr;
    Ort::ThrowOnError(api.CreateCUDAProviderOptions(&cuda));
    try {
      const char* keys[] = {"device_id", "use_tf32", "do_copy_in_default_stream"};
      const char* values[] = {"0", "0", "1"};
      Ort::ThrowOnError(api.UpdateCUDAProviderOptions(cuda, keys, values, 3));
#ifdef AGI_X2_ENABLE_CUDA_GRAPH
      if (cuda_graph_) {
        const char* graph_keys[] = {"enable_cuda_graph"};
        const char* graph_values[] = {"1"};
        Ort::ThrowOnError(api.UpdateCUDAProviderOptions(cuda, graph_keys, graph_values, 1));
        Ort::ThrowOnError(api.UpdateCUDAProviderOptionsWithValue(
            cuda, "user_compute_stream", cuda_graph_->stream));
      }
#endif
      Ort::ThrowOnError(api.SessionOptionsAppendExecutionProvider_CUDA_V2(session_opts, cuda));
    } catch (...) {
      api.ReleaseCUDAProviderOptions(cuda);
      throw;  // Explicit CUDA selection must never silently become CPU.
    }
    api.ReleaseCUDAProviderOptions(cuda);
  }

  try {
    session_ = std::make_unique<Ort::Session>(*env_, model_path.c_str(), session_opts);
  } catch (const Ort::Exception& e) {
    throw std::runtime_error("OnnxActor: failed to load " + model_path +
                             " (" + e.what() + ")");
  }

  if (session_->GetInputCount() != 1) {
    throw std::runtime_error("OnnxActor: expected 1 input on fused X2 ONNX, got " +
                             std::to_string(session_->GetInputCount()) +
                             ". This loader only supports the fused " +
                             "encoder+decoder graph (model_step_*_g1.onnx).");
  }
  if (session_->GetOutputCount() != 1) {
    throw std::runtime_error("OnnxActor: expected 1 output, got " +
                             std::to_string(session_->GetOutputCount()));
  }

  // Cache input/output names + pointer aliases.
  {
    auto in  = session_->GetInputNameAllocated(0, *allocator_);
    auto out = session_->GetOutputNameAllocated(0, *allocator_);
    input_name_  = std::string(in.get());
    output_name_ = std::string(out.get());
  }
  input_name_ptrs_  = { input_name_.c_str() };
  output_name_ptrs_ = { output_name_.c_str() };

  // Validate input shape: [1, 1670] (or [-1, 1670] for dynamic batch).
  // NB: GetTensorTypeAndShapeInfo() returns a non-owning ConstTensorType view
  // into the parent TypeInfo. We MUST bind the TypeInfo to a local first;
  // chaining `GetInputTypeInfo(0).GetTensorTypeAndShapeInfo()` lets the
  // temporary TypeInfo (and its underlying OrtTypeInfo*) be released at
  // end-of-statement, and the subsequent GetShape() call reads through a
  // dangling pointer (manifests as `std::length_error: cannot create
  // std::vector larger than max_size()` because the corrupted dim count is
  // interpreted as a huge size_t).
  {
    const Ort::TypeInfo type_info = session_->GetInputTypeInfo(0);
    const auto info  = type_info.GetTensorTypeAndShapeInfo();
    const auto shape = info.GetShape();
    if (shape.size() != 2 ||
        (shape[1] != kExpectedObsDim && shape[1] != kDualHeadObsDim &&
         shape[1] != -1)) {
      throw std::runtime_error("OnnxActor: input shape mismatch. Expected "
                               "[*, " + std::to_string(kExpectedObsDim) +
                               "] (fused g1) or [*, " +
                               std::to_string(kDualHeadObsDim) +
                               "] (native dual-head), got [*, " +
                               std::to_string(shape[1]) + "].");
    }
    if (shape[1] == kDualHeadObsDim) expected_obs_dim_ = kDualHeadObsDim;
  }
  // Validate output shape: [1, 31].
  {
    const Ort::TypeInfo type_info = session_->GetOutputTypeInfo(0);
    const auto info  = type_info.GetTensorTypeAndShapeInfo();
    const auto shape = info.GetShape();
    if (shape.size() != 2 || (shape[1] != kExpectedActDim && shape[1] != -1)) {
      throw std::runtime_error("OnnxActor: output shape mismatch. Expected "
                               "[*, " + std::to_string(kExpectedActDim) +
                               "], policy may be from a different robot.");
    }
  }

  input_buffer_.assign(static_cast<std::size_t>(expected_obs_dim_), 0.0f);
  output_buffer_.assign(static_cast<std::size_t>(kExpectedActDim), 0.0f);
#ifdef AGI_X2_ENABLE_CUDA_GRAPH
  if (cuda_graph_) {
    try {
      cuda_graph_->Bind(*session_, expected_obs_dim_, input_name_.c_str(), output_name_.c_str());
      cuda_graph_->Start(*session_, static_cast<std::size_t>(expected_obs_dim_),
                         expected_obs_dim_ == kDualHeadObsDim);
    } catch (...) {
      cuda_graph_->Stop();
      cuda_graph_->binding.reset();
      session_.reset();
      cuda_graph_.reset();
      throw;
    }
  }
#endif
}

OnnxActor::~OnnxActor() {
#ifdef AGI_X2_ENABLE_CUDA_GRAPH
  if (cuda_graph_) {
    cuda_graph_->Stop();
    cuda_graph_->binding.reset();
  }
#endif
  session_.reset();
  cuda_graph_.reset();
}

std::array<double, NUM_DOFS> OnnxActor::InferObs(const std::vector<float>& obs,
                                             OnnxRunTiming* timing)
{
  if (static_cast<std::int64_t>(obs.size()) != expected_obs_dim_) {
    throw std::runtime_error("OnnxActor::InferObs: obs size " +
                             std::to_string(obs.size()) + " != expected " +
                             std::to_string(expected_obs_dim_));
  }
  std::copy(obs.begin(), obs.end(), input_buffer_.begin());
  return RunBuffered(timing);
}

std::array<double, NUM_DOFS> OnnxActor::RunBuffered(OnnxRunTiming* timing) {
#ifdef AGI_X2_ENABLE_CUDA_GRAPH
  if (cuda_graph_) {
    if (timing) timing->start = TimingNow();
    try { cuda_graph_->Run(input_buffer_, output_buffer_); }
    catch (...) { if (timing) timing->end = TimingNow(); throw; }
    if (timing) timing->end = TimingNow();
    std::array<double, NUM_DOFS> action_il{};
    std::copy(output_buffer_.begin(), output_buffer_.end(), action_il.begin());
    return action_il;
  }
#endif
  const std::array<std::int64_t, 2> input_shape  = {1, expected_obs_dim_};
  static const std::array<std::int64_t, 2> output_shape = {1, kExpectedActDim};
  Ort::MemoryInfo mem_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,
                                                        OrtMemTypeDefault);
  std::vector<Ort::Value> inputs;
  inputs.emplace_back(Ort::Value::CreateTensor<float>(
      mem_info, input_buffer_.data(), input_buffer_.size(),
      input_shape.data(), input_shape.size()));
  std::vector<Ort::Value> outputs;
  outputs.emplace_back(Ort::Value::CreateTensor<float>(
      mem_info, output_buffer_.data(), output_buffer_.size(),
      output_shape.data(), output_shape.size()));
  if (timing) timing->start = TimingNow();
  try {
    session_->Run(Ort::RunOptions{nullptr},
                input_name_ptrs_.data(), inputs.data(), inputs.size(),
                output_name_ptrs_.data(), outputs.data(), outputs.size());
  } catch (...) { if (timing) timing->end = TimingNow(); throw; }
  if (timing) timing->end = TimingNow();
  std::array<double, NUM_DOFS> action_il{};
  for (std::size_t i = 0; i < NUM_DOFS; ++i) {
    action_il[i] = static_cast<double>(output_buffer_[i]);
  }
  return action_il;
}

std::array<double, NUM_DOFS> OnnxActor::Infer(
    const std::vector<float>& tokenizer_obs,
    const std::vector<float>& proprioception,
    OnnxRunTiming* timing)
{
  if (expected_obs_dim_ != kExpectedObsDim) {
    throw std::runtime_error("OnnxActor::Infer: this session is a dual-head "
                             "graph; use InferObs().");
  }
  if (tokenizer_obs.size() != TOK_DIM) {
    throw std::runtime_error("OnnxActor::Infer: tokenizer obs size " +
                             std::to_string(tokenizer_obs.size()) +
                             " != expected " + std::to_string(TOK_DIM));
  }
  if (proprioception.size() != PROP_DIM) {
    throw std::runtime_error("OnnxActor::Infer: proprioception size " +
                             std::to_string(proprioception.size()) +
                             " != expected " + std::to_string(PROP_DIM));
  }

  // Concat into the persistent input buffer, no allocations.
  std::copy(tokenizer_obs.begin(), tokenizer_obs.end(), input_buffer_.begin());
  std::copy(proprioception.begin(), proprioception.end(),
            input_buffer_.begin() + static_cast<std::ptrdiff_t>(TOK_DIM));

  return RunBuffered(timing);
}

std::string OnnxActor::GetCustomMetadata(const std::string& key) const {
  Ort::AllocatorWithDefaultOptions alloc;
  const Ort::ModelMetadata meta = session_->GetModelMetadata();
  Ort::AllocatedStringPtr v =
      meta.LookupCustomMetadataMapAllocated(key.c_str(), alloc);
  return v ? std::string(v.get()) : std::string();
}

}  // namespace agi_x2
