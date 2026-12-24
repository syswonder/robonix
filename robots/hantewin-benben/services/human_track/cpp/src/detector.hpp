#pragma once

#include <cuda_runtime.h>
#include <NvInfer.h>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

struct Detection {
  float x1 = 0.0f;
  float y1 = 0.0f;
  float x2 = 0.0f;
  float y2 = 0.0f;
  float score = 0.0f;

  float center_x() const { return (x1 + x2) / 2.0f; }
  float area() const {
    const float w = std::max(0.0f, x2 - x1);
    const float h = std::max(0.0f, y2 - y1);
    return w * h;
  }
};

// YOLO11 person detector: loads the FP16 engine via the TensorRT C++ API and
// outputs only person (COCO class 0) boxes. Preprocessing (letterbox +
// normalization) and NMS postprocessing are done internally.
class PersonDetector {
 public:
  PersonDetector(const std::string& engine_path, float conf = 0.25f,
                 float iou = 0.45f, int max_det = 300);
  ~PersonDetector();

  PersonDetector(const PersonDetector&) = delete;
  PersonDetector& operator=(const PersonDetector&) = delete;

  // Run detection on one BGR frame.
  std::vector<Detection> detect(const cv::Mat& bgr_frame);

  int input_width() const { return input_w_; }
  int input_height() const { return input_h_; }

 private:
  class TrtLogger : public nvinfer1::ILogger {
   public:
    void log(Severity severity, const char* msg) noexcept override;
  };

  void preprocess(const cv::Mat& bgr_frame, int pad_x, int pad_y, float scale);
  std::vector<Detection> postprocess(const cv::Mat& frame, int pad_x, int pad_y,
                                     float scale) const;
  void release_cuda() noexcept;

  TrtLogger logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;

  std::string input_name_;
  std::string output_name_;
  nvinfer1::DataType input_dtype_ = nvinfer1::DataType::kFLOAT;
  nvinfer1::DataType output_dtype_ = nvinfer1::DataType::kFLOAT;

  int input_w_ = 0;
  int input_h_ = 0;
  int num_anchors_ = 0;
  int num_classes_ = 0;
  size_t input_elems_ = 0;
  size_t output_elems_ = 0;
  size_t input_bytes_ = 0;
  size_t output_bytes_ = 0;

  void* d_input_ = nullptr;
  void* d_output_ = nullptr;
  cudaStream_t stream_ = nullptr;

  std::vector<uint8_t> host_in_bytes_;
  std::vector<uint8_t> host_out_bytes_;
  std::vector<float> output_f32_;

  float conf_ = 0.25f;
  float iou_ = 0.45f;
  int max_det_ = 300;
};
