#include "dynamuhsim_perception/yolo_trt_engine.hpp"

#include <NvInfer.h>
#include <cuda_runtime.h>

#include <cstddef>
#include <fstream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace dynamuhsim_perception
{
namespace
{

class TrtLogger final : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kERROR && msg != nullptr) {
      last_error_ = msg;
    }
  }

  const std::string & last_error() const { return last_error_; }

private:
  std::string last_error_;
};

void check_cuda(cudaError_t err, const char * context)
{
  if (err != cudaSuccess) {
    throw std::runtime_error(
      std::string(context) + ": " + cudaGetErrorString(err));
  }
}

std::size_t element_count(const nvinfer1::Dims & dims)
{
  if (dims.nbDims <= 0) {
    return 0U;
  }
  std::size_t n = 1U;
  for (int i = 0; i < dims.nbDims; ++i) {
    if (dims.d[i] <= 0) {
      return 0U;
    }
    n *= static_cast<std::size_t>(dims.d[i]);
  }
  return n;
}

}  // namespace

struct YoloTrtEngine::Impl
{
  TrtLogger logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  cudaStream_t stream{nullptr};

  std::string input_name;
  std::string output_name;
  std::vector<std::int64_t> output_shape;

  float * d_input{nullptr};
  float * d_output{nullptr};
  std::size_t input_bytes{0U};
  std::size_t output_elems{0U};
  std::size_t output_bytes{0U};

  std::vector<float> h_input;
  std::vector<float> h_output;

  ~Impl()
  {
    if (d_input != nullptr) {
      cudaFree(d_input);
    }
    if (d_output != nullptr) {
      cudaFree(d_output);
    }
    if (stream != nullptr) {
      cudaStreamDestroy(stream);
    }
  }
};

YoloTrtEngine::YoloTrtEngine(const Config & config)
: config_(config), impl_(std::make_unique<Impl>())
{
  if (config_.engine_path.empty()) {
    throw std::invalid_argument("TensorRT engine_path cannot be empty");
  }

  std::ifstream file(config_.engine_path, std::ios::binary | std::ios::ate);
  if (!file.is_open()) {
    throw std::runtime_error("Failed to open TensorRT engine: " + config_.engine_path);
  }
  const std::streamsize size = file.tellg();
  if (size <= 0) {
    throw std::runtime_error("Empty TensorRT engine file: " + config_.engine_path);
  }
  file.seekg(0, std::ios::beg);
  std::vector<char> plan(static_cast<std::size_t>(size));
  if (!file.read(plan.data(), size)) {
    throw std::runtime_error("Failed to read TensorRT engine: " + config_.engine_path);
  }

  // Support both pure TensorRT .engine plans ("ftrt") and Ultralytics-wrapped .engine files.
  std::size_t plan_offset = 0U;
  if (plan.size() > 8U && !(plan[0] == 'f' && plan[1] == 't' && plan[2] == 'r' && plan[3] == 't')) {
    const std::uint32_t meta_len =
      static_cast<std::uint8_t>(plan[0]) |
      (static_cast<std::uint32_t>(static_cast<std::uint8_t>(plan[1])) << 8U) |
      (static_cast<std::uint32_t>(static_cast<std::uint8_t>(plan[2])) << 16U) |
      (static_cast<std::uint32_t>(static_cast<std::uint8_t>(plan[3])) << 24U);
    const std::size_t candidate = 4U + static_cast<std::size_t>(meta_len);
    if (candidate + 4U <= plan.size() &&
        plan[candidate] == 'f' && plan[candidate + 1U] == 't' &&
        plan[candidate + 2U] == 'r' && plan[candidate + 3U] == 't')
    {
      plan_offset = candidate;
    }
  }

  impl_->runtime.reset(nvinfer1::createInferRuntime(impl_->logger));
  if (!impl_->runtime) {
    throw std::runtime_error("Failed to create TensorRT IRuntime: " + impl_->logger.last_error());
  }

  impl_->engine.reset(
    impl_->runtime->deserializeCudaEngine(
      plan.data() + plan_offset, plan.size() - plan_offset));
  if (!impl_->engine) {
    throw std::runtime_error(
      "Failed to deserialize TensorRT engine '" + config_.engine_path + "': " +
      impl_->logger.last_error());
  }

  impl_->context.reset(impl_->engine->createExecutionContext());
  if (!impl_->context) {
    throw std::runtime_error("Failed to create TensorRT execution context");
  }

  const int num_tensors = impl_->engine->getNbIOTensors();
  for (int i = 0; i < num_tensors; ++i) {
    const char * name = impl_->engine->getIOTensorName(i);
    const auto mode = impl_->engine->getTensorIOMode(name);
    if (mode == nvinfer1::TensorIOMode::kINPUT && impl_->input_name.empty()) {
      impl_->input_name = name;
    } else if (mode == nvinfer1::TensorIOMode::kOUTPUT && impl_->output_name.empty()) {
      impl_->output_name = name;
    }
  }
  if (impl_->input_name.empty() || impl_->output_name.empty()) {
    throw std::runtime_error("TensorRT engine must expose at least one input and one output tensor");
  }

  if (impl_->engine->getTensorDataType(impl_->input_name.c_str()) != nvinfer1::DataType::kFLOAT ||
      impl_->engine->getTensorDataType(impl_->output_name.c_str()) != nvinfer1::DataType::kFLOAT)
  {
    throw std::runtime_error("Expected FP32 I/O bindings on TensorRT engine");
  }

  const auto in_dims = impl_->engine->getTensorShape(impl_->input_name.c_str());
  if (in_dims.nbDims != 4 || in_dims.d[0] != 1 || in_dims.d[1] != 3 ||
      in_dims.d[2] <= 0 || in_dims.d[3] <= 0)
  {
    throw std::runtime_error("Expected static NCHW [1, 3, H, W] input tensor");
  }
  input_height_ = static_cast<int>(in_dims.d[2]);
  input_width_ = static_cast<int>(in_dims.d[3]);

  const auto out_dims = impl_->engine->getTensorShape(impl_->output_name.c_str());
  impl_->output_elems = element_count(out_dims);
  if (out_dims.nbDims != 3 || impl_->output_elems == 0U) {
    throw std::runtime_error("Expected static 3D output tensor on TensorRT engine");
  }
  impl_->output_shape.resize(static_cast<std::size_t>(out_dims.nbDims));
  for (int i = 0; i < out_dims.nbDims; ++i) {
    impl_->output_shape[static_cast<std::size_t>(i)] = out_dims.d[i];
  }

  const std::size_t input_elems = element_count(in_dims);
  impl_->input_bytes = input_elems * sizeof(float);
  impl_->output_bytes = impl_->output_elems * sizeof(float);
  impl_->h_input.resize(input_elems);
  impl_->h_output.resize(impl_->output_elems);

  check_cuda(cudaStreamCreate(&impl_->stream), "cudaStreamCreate");
  check_cuda(cudaMalloc(reinterpret_cast<void **>(&impl_->d_input), impl_->input_bytes),
             "cudaMalloc input");
  check_cuda(cudaMalloc(reinterpret_cast<void **>(&impl_->d_output), impl_->output_bytes),
             "cudaMalloc output");

  if (!impl_->context->setTensorAddress(impl_->input_name.c_str(), impl_->d_input) ||
      !impl_->context->setTensorAddress(impl_->output_name.c_str(), impl_->d_output))
  {
    throw std::runtime_error("Failed to bind TensorRT I/O device pointers");
  }
}

YoloTrtEngine::~YoloTrtEngine() = default;

std::vector<RawBboxDetection> YoloTrtEngine::infer(const cv::Mat & rgb_image)
{
  LetterboxInfo letterbox;
  letterbox_and_normalize_rgb(
    rgb_image, input_width_, input_height_, impl_->h_input, letterbox);

  check_cuda(
    cudaMemcpyAsync(
      impl_->d_input, impl_->h_input.data(), impl_->input_bytes,
      cudaMemcpyHostToDevice, impl_->stream),
    "cudaMemcpyAsync H2D");

  if (!impl_->context->enqueueV3(impl_->stream)) {
    throw std::runtime_error("TensorRT enqueueV3 failed");
  }

  check_cuda(
    cudaMemcpyAsync(
      impl_->h_output.data(), impl_->d_output, impl_->output_bytes,
      cudaMemcpyDeviceToHost, impl_->stream),
    "cudaMemcpyAsync D2H");
  check_cuda(cudaStreamSynchronize(impl_->stream), "cudaStreamSynchronize");

  return decode_yolo_detections(
    impl_->h_output.data(), impl_->output_shape,
    config_.target_class_id, config_.conf_threshold, config_.nms_iou_threshold,
    letterbox, rgb_image.cols, rgb_image.rows);
}

}  // namespace dynamuhsim_perception
