#include "detector.hpp"

#include <cuda_fp16.h>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace {

#define CUDA_CHECK(expr)                                                     \
  do {                                                                       \
    cudaError_t err__ = (expr);                                              \
    if (err__ != cudaSuccess) {                                              \
      throw std::runtime_error(std::string("CUDA error: ") +                 \
                               cudaGetErrorString(err__));                   \
    }                                                                        \
  } while (0)

float iou_xyxy(const Detection& a, const Detection& b) {
  const float ix1 = std::max(a.x1, b.x1);
  const float iy1 = std::max(a.y1, b.y1);
  const float ix2 = std::min(a.x2, b.x2);
  const float iy2 = std::min(a.y2, b.y2);
  const float iw = std::max(0.0f, ix2 - ix1);
  const float ih = std::max(0.0f, iy2 - iy1);
  const float inter = iw * ih;
  const float uni = a.area() + b.area() - inter;
  return uni > 0.0f ? inter / uni : 0.0f;
}

size_t dtype_bytes(nvinfer1::DataType dt) {
  switch (dt) {
    case nvinfer1::DataType::kFLOAT:
      return 4;
    case nvinfer1::DataType::kHALF:
      return 2;
    default:
      throw std::runtime_error("unsupported TensorRT tensor dtype");
  }
}

}  // namespace

void PersonDetector::TrtLogger::log(Severity severity, const char* msg) noexcept {
  if (severity <= Severity::kWARNING) {
    std::fprintf(stderr, "[trt] %s\n", msg);
  }
}

PersonDetector::PersonDetector(const std::string& engine_path, float conf,
                               float iou, int max_det)
    : conf_(conf), iou_(iou), max_det_(max_det) {
  std::ifstream f(engine_path, std::ios::binary | std::ios::ate);
  if (!f) {
    throw std::runtime_error("failed to open TensorRT engine: " + engine_path);
  }
  const std::streamsize size = f.tellg();
  if (size <= 0) {
    throw std::runtime_error("empty TensorRT engine: " + engine_path);
  }
  f.seekg(0, std::ios::beg);
  std::vector<char> blob(static_cast<size_t>(size));
  if (!f.read(blob.data(), size)) {
    throw std::runtime_error("failed to read TensorRT engine: " + engine_path);
  }

  runtime_.reset(nvinfer1::createInferRuntime(logger_));
  if (!runtime_) {
    throw std::runtime_error("createInferRuntime failed");
  }
  engine_.reset(runtime_->deserializeCudaEngine(blob.data(), blob.size()));
  if (!engine_) {
    throw std::runtime_error("deserializeCudaEngine failed (engine built for "
                             "different GPU / TensorRT version?)");
  }
  context_.reset(engine_->createExecutionContext());
  if (!context_) {
    throw std::runtime_error("createExecutionContext failed");
  }

  bool has_input = false;
  bool has_output = false;
  for (int32_t i = 0; i < engine_->getNbIOTensors(); ++i) {
    const char* name = engine_->getIOTensorName(i);
    const nvinfer1::TensorIOMode mode = engine_->getTensorIOMode(name);
    const nvinfer1::Dims dims = engine_->getTensorShape(name);
    const nvinfer1::DataType dt = engine_->getTensorDataType(name);
    if (mode == nvinfer1::TensorIOMode::kINPUT) {
      if (has_input) {
        throw std::runtime_error("engine has more than one input tensor");
      }
      if (dims.nbDims != 4 || dims.d[0] != 1 || dims.d[1] != 3 ||
          dims.d[2] <= 0 || dims.d[3] <= 0) {
        throw std::runtime_error("unexpected YOLO input tensor shape");
      }
      input_name_ = name;
      input_h_ = static_cast<int>(dims.d[2]);
      input_w_ = static_cast<int>(dims.d[3]);
      input_dtype_ = dt;
      input_elems_ = static_cast<size_t>(dims.d[0]) * dims.d[1] * dims.d[2] * dims.d[3];
      input_bytes_ = input_elems_ * dtype_bytes(dt);
      has_input = true;
    } else if (mode == nvinfer1::TensorIOMode::kOUTPUT) {
      if (has_output) {
        continue;  // take only the first output (YOLO11 detect has only one)
      }
      if (dims.nbDims != 3 || dims.d[0] != 1 || dims.d[1] != 84 ||
          dims.d[2] <= dims.d[1]) {
        throw std::runtime_error(
            "unexpected YOLO output tensor shape (expected [1,84,N] raw "
            "YOLO11n COCO head; do not export with nms=True)");
      }
      output_name_ = name;
      num_classes_ = static_cast<int>(dims.d[1]) - 4;
      num_anchors_ = static_cast<int>(dims.d[2]);
      output_dtype_ = dt;
      output_elems_ = static_cast<size_t>(dims.d[0]) * dims.d[1] * dims.d[2];
      output_bytes_ = output_elems_ * dtype_bytes(dt);
      has_output = true;
    }
  }
  if (!has_input || !has_output) {
    throw std::runtime_error("engine missing input or output tensor");
  }
  host_in_bytes_.resize(input_bytes_);
  host_out_bytes_.resize(output_bytes_);
  output_f32_.resize(output_elems_);

  try {
    CUDA_CHECK(cudaMalloc(&d_input_, input_bytes_));
    CUDA_CHECK(cudaMalloc(&d_output_, output_bytes_));
    CUDA_CHECK(cudaStreamCreate(&stream_));

    if (!context_->setTensorAddress(input_name_.c_str(), d_input_)) {
      throw std::runtime_error("setTensorAddress(input) failed");
    }
    if (!context_->setTensorAddress(output_name_.c_str(), d_output_)) {
      throw std::runtime_error("setTensorAddress(output) failed");
    }
  } catch (...) {
    release_cuda();
    throw;
  }
}

void PersonDetector::release_cuda() noexcept {
  if (stream_ != nullptr) {
    cudaStreamDestroy(stream_);
    stream_ = nullptr;
  }
  if (d_input_ != nullptr) {
    cudaFree(d_input_);
    d_input_ = nullptr;
  }
  if (d_output_ != nullptr) {
    cudaFree(d_output_);
    d_output_ = nullptr;
  }
}

PersonDetector::~PersonDetector() {
  release_cuda();
}

void PersonDetector::preprocess(const cv::Mat& bgr_frame, int pad_x, int pad_y,
                                float scale) {
  const int new_w = std::max(1, static_cast<int>(std::round(bgr_frame.cols * scale)));
  const int new_h = std::max(1, static_cast<int>(std::round(bgr_frame.rows * scale)));

  cv::Mat resized;
  cv::resize(bgr_frame, resized, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);

  cv::Mat canvas(input_h_, input_w_, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(canvas(cv::Rect(pad_x, pad_y, new_w, new_h)));

  cv::Mat rgb;
  cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);

  cv::Mat blob;
  cv::dnn::blobFromImage(rgb, blob, 1.0 / 255.0, cv::Size(input_w_, input_h_),
                         cv::Scalar(), false, false, CV_32F);
  if (!blob.isContinuous()) {
    blob = blob.clone();
  }
  const float* src = reinterpret_cast<const float*>(blob.data);
  const size_t n = input_elems_;

  if (input_dtype_ == nvinfer1::DataType::kHALF) {
    __half* dst = reinterpret_cast<__half*>(host_in_bytes_.data());
    for (size_t i = 0; i < n; ++i) {
      dst[i] = __float2half_rn(src[i]);
    }
  } else {
    std::memcpy(host_in_bytes_.data(), src, n * sizeof(float));
  }
}

std::vector<Detection> PersonDetector::postprocess(const cv::Mat& frame,
                                                   int pad_x, int pad_y,
                                                   float scale) const {
  const float* out = output_f32_.data();
  const int stride = num_anchors_;
  const float fw = static_cast<float>(frame.cols);
  const float fh = static_cast<float>(frame.rows);

  std::vector<Detection> cands;
  for (int i = 0; i < num_anchors_; ++i) {
    // layout [1, 4 + num_classes, num_anchors]; person is class 0 -> channel 4
    const float score = out[4 * stride + i];
    if (score < conf_) {
      continue;
    }
    const float cx = out[0 * stride + i];
    const float cy = out[1 * stride + i];
    const float w = out[2 * stride + i];
    const float h = out[3 * stride + i];

    auto to_orig_x = [&](float v) {
      return std::max(0.0f, std::min(fw, (v - static_cast<float>(pad_x)) / scale));
    };
    auto to_orig_y = [&](float v) {
      return std::max(0.0f, std::min(fh, (v - static_cast<float>(pad_y)) / scale));
    };

    Detection d;
    d.x1 = to_orig_x(cx - w / 2.0f);
    d.y1 = to_orig_y(cy - h / 2.0f);
    d.x2 = to_orig_x(cx + w / 2.0f);
    d.y2 = to_orig_y(cy + h / 2.0f);
    d.score = score;
    cands.push_back(d);
  }

  std::sort(cands.begin(), cands.end(),
            [](const Detection& a, const Detection& b) { return a.score > b.score; });

  std::vector<Detection> kept;
  kept.reserve(std::min<size_t>(cands.size(), static_cast<size_t>(max_det_)));
  for (const auto& c : cands) {
    bool keep = true;
    for (const auto& k : kept) {
      if (iou_xyxy(c, k) > iou_) {
        keep = false;
        break;
      }
    }
    if (keep) {
      kept.push_back(c);
      if (static_cast<int>(kept.size()) >= max_det_) {
        break;
      }
    }
  }
  return kept;
}

std::vector<Detection> PersonDetector::detect(const cv::Mat& bgr_frame) {
  if (bgr_frame.empty() || bgr_frame.channels() != 3) {
    throw std::runtime_error("detect expects a non-empty BGR 3-channel image");
  }

  const float scale = std::min(static_cast<float>(input_w_) / bgr_frame.cols,
                               static_cast<float>(input_h_) / bgr_frame.rows);
  const int new_w = std::max(1, static_cast<int>(std::round(bgr_frame.cols * scale)));
  const int new_h = std::max(1, static_cast<int>(std::round(bgr_frame.rows * scale)));
  const int pad_x = (input_w_ - new_w) / 2;
  const int pad_y = (input_h_ - new_h) / 2;

  preprocess(bgr_frame, pad_x, pad_y, scale);

  CUDA_CHECK(cudaMemcpyAsync(d_input_, host_in_bytes_.data(), input_bytes_,
                             cudaMemcpyHostToDevice, stream_));
  if (!context_->enqueueV3(stream_)) {
    throw std::runtime_error("TensorRT enqueueV3 failed");
  }
  CUDA_CHECK(cudaMemcpyAsync(host_out_bytes_.data(), d_output_, output_bytes_,
                             cudaMemcpyDeviceToHost, stream_));
  CUDA_CHECK(cudaStreamSynchronize(stream_));

  if (output_dtype_ == nvinfer1::DataType::kHALF) {
    const __half* src = reinterpret_cast<const __half*>(host_out_bytes_.data());
    for (size_t i = 0; i < output_elems_; ++i) {
      output_f32_[i] = __half2float(src[i]);
    }
  } else {
    std::memcpy(output_f32_.data(), host_out_bytes_.data(),
                output_elems_ * sizeof(float));
  }

  return postprocess(bgr_frame, pad_x, pad_y, scale);
}
