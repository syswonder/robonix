// human_track_node — standalone C++ YOLO/TensorRT person tracker process.
//
// Responsibilities:
//   - Subscribe directly via rclcpp to the RGB topic passed in by Python (sensor_msgs/Image)
//   - Load the FP16 YOLO11 engine with the TensorRT C++ API, detect person (COCO class 0)
//   - Single-target tracking + proportional turn control; publish geometry_msgs/Twist (angular.z only) to the
//     track_cmd_vel relay topic (forwarded by the Python bridge to the real chassis cmd_vel)
//   - Talk to Python over line-delimited JSON stdin/stdout (lifecycle/status)
//
// stdin commands (one JSON object per line):
//   {"cmd": "enable"}
//   {"cmd": "disable"}
//   {"cmd": "status"}
//   {"cmd": "quit"}
//
// stdout status (one JSON object per line):
//   {"type":"status","enabled":true,"has_target":false,"center_x":0.0,
//    "width":640,"angular_z":0.0,"detect_ms":0.0}
//
// All logs go to stderr; stdout only emits JSON status lines.

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <errno.h>
#include <poll.h>
#include <unistd.h>

#include "controller.hpp"
#include "detector.hpp"
#include "tracker.hpp"

namespace {

struct Options {
  std::string rgb_topic;
  std::string out_topic = "/track_cmd_vel";
  std::string engine_path;
  int imgsz = 640;
  float conf = 0.25f;
  float iou = 0.45f;
  int max_det = 300;
  float search_ratio = 0.3f;
  float alpha = 0.3f;
  int lose_frames = 5;
  float angular_gain = 1.5f;
  float max_angular_z = 0.6f;
  float deadband = 0.05f;
  float deadband_on = 0.10f;
  bool invert_turn = false;
  double target_timeout_s = 0.5;
  double control_hz = 50.0;
  std::string rgb_qos = "best_effort";
  bool enabled = true;
  std::string node_name = "human_track_node";
  std::string test_image;
  std::string bench_dir;
  double bench_seconds = 120.0;
  int bench_seed = 0;
  bool help = false;
};

void print_usage() {
  std::fprintf(stderr,
      "Usage: human_track_node --rgb-topic <topic> --engine <engine>\n"
      "         [--out-topic track_cmd_vel]\n"
      "         [--conf 0.25] [--iou 0.45]\n"
      "         [--imgsz 640] [--search-ratio 0.3] [--alpha 0.3]\n"
      "         [--lose-frames 5] [--angular-gain 1.5] [--max-angular-z 0.6]\n"
      "         [--deadband 0.05] [--deadband-on 0.10] [--invert-turn false]\n"
      "         [--target-timeout-s 0.5] [--rgb-qos best_effort]\n"
      "         [--control-hz 50]\n"
      "         [--enabled true] [--node-name human_track_node]\n"
      "         [--test-image <path>]\n"
      "         [--bench-dir <dir>] [--bench-seconds 120] [--bench-seed 0]\n");
}

bool parse_bool(const std::string& s) {
  std::string v = s;
  std::transform(v.begin(), v.end(), v.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return v == "1" || v == "true" || v == "yes" || v == "on";
}

bool parse_args(int argc, char** argv, Options* opt) {
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    std::string key = arg;
    std::string val;
    const auto eq = arg.find('=');
    if (eq != std::string::npos) {
      key = arg.substr(0, eq);
      val = arg.substr(eq + 1);
    } else if (key == "--help" || key == "-h") {
      opt->help = true;
      continue;
    } else if (i + 1 < argc) {
      val = argv[++i];
    } else {
      std::fprintf(stderr, "missing value for %s\n", key.c_str());
      return false;
    }

    try {
      if (key == "--rgb-topic") opt->rgb_topic = val;
      else if (key == "--out-topic") opt->out_topic = val;
      else if (key == "--engine") opt->engine_path = val;
      else if (key == "--imgsz") opt->imgsz = std::stoi(val);
      else if (key == "--conf") opt->conf = std::stof(val);
      else if (key == "--iou") opt->iou = std::stof(val);
      else if (key == "--max-det") opt->max_det = std::stoi(val);
      else if (key == "--search-ratio") opt->search_ratio = std::stof(val);
      else if (key == "--alpha") opt->alpha = std::stof(val);
      else if (key == "--lose-frames") opt->lose_frames = std::stoi(val);
      else if (key == "--angular-gain") opt->angular_gain = std::stof(val);
      else if (key == "--max-angular-z") opt->max_angular_z = std::stof(val);
      else if (key == "--deadband") opt->deadband = std::stof(val);
      else if (key == "--deadband-on") opt->deadband_on = std::stof(val);
      else if (key == "--invert-turn") opt->invert_turn = parse_bool(val);
      else if (key == "--target-timeout-s") opt->target_timeout_s = std::stod(val);
      else if (key == "--control-hz") opt->control_hz = std::stod(val);
      else if (key == "--rgb-qos") opt->rgb_qos = val;
      else if (key == "--enabled") opt->enabled = parse_bool(val);
      else if (key == "--node-name") opt->node_name = val;
      else if (key == "--test-image") opt->test_image = val;
      else if (key == "--bench-dir") opt->bench_dir = val;
      else if (key == "--bench-seconds") opt->bench_seconds = std::stod(val);
      else if (key == "--bench-seed") opt->bench_seed = std::stoi(val);
      else {
        std::fprintf(stderr, "unknown option: %s\n", key.c_str());
        return false;
      }
    } catch (const std::exception& e) {
      std::fprintf(stderr, "invalid value for %s: %s\n", key.c_str(), e.what());
      return false;
    }
  }
  return true;
}

void stderr_log_handler(const rcutils_log_location_t* /*location*/, int /*severity*/,
                        const char* name, rcutils_time_point_value_t /*timestamp*/,
                        const char* format, va_list* args) {
  std::fprintf(stderr, "[%s] ", name != nullptr ? name : "ros");
  std::vfprintf(stderr, format, *args);
  std::fprintf(stderr, "\n");
  std::fflush(stderr);
}

bool image_to_bgr(const sensor_msgs::msg::Image& msg, cv::Mat* out) {
  const int w = static_cast<int>(msg.width);
  const int h = static_cast<int>(msg.height);
  const int step = static_cast<int>(msg.step);
  if (w <= 0 || h <= 0) {
    return false;
  }
  if (msg.encoding == "rgb8" || msg.encoding == "bgr8") {
    if (msg.data.size() < static_cast<size_t>(step) * h || step < w * 3) {
      return false;
    }
    cv::Mat raw(h, w, CV_8UC3, const_cast<uint8_t*>(msg.data.data()), step);
    if (msg.encoding == "rgb8") {
      cv::cvtColor(raw, *out, cv::COLOR_RGB2BGR);
    } else {
      *out = raw.clone();
    }
    return true;
  }
  if (msg.encoding == "mono8" || msg.encoding == "8UC1") {
    if (msg.data.size() < static_cast<size_t>(step) * h || step < w) {
      return false;
    }
    cv::Mat raw(h, w, CV_8UC1, const_cast<uint8_t*>(msg.data.data()), step);
    cv::cvtColor(raw, *out, cv::COLOR_GRAY2BGR);
    return true;
  }
  return false;
}

std::string extract_cmd(const std::string& line) {
  const auto key_pos = line.find("\"cmd\"");
  if (key_pos == std::string::npos) {
    return "";
  }
  auto pos = line.find(':', key_pos);
  if (pos == std::string::npos) {
    return "";
  }
  ++pos;
  while (pos < line.size() && std::isspace(static_cast<unsigned char>(line[pos]))) {
    ++pos;
  }
  if (pos >= line.size() || line[pos] != '"') {
    return "";
  }
  ++pos;
  const auto end = line.find('"', pos);
  if (end == std::string::npos) {
    return "";
  }
  return line.substr(pos, end - pos);
}

void write_status_line(bool enabled, bool has_target, float center_x,
                       int width, double angular_z, double detect_ms,
                       std::mutex* stdout_mtx) {
  std::lock_guard<std::mutex> lock(*stdout_mtx);
  std::fprintf(stdout,
               "{\"type\":\"status\",\"enabled\":%s,\"has_target\":%s,"
               "\"center_x\":%.3f,\"width\":%d,\"angular_z\":%.4f,"
               "\"detect_ms\":%.2f}\n",
               enabled ? "true" : "false",
               has_target ? "true" : "false",
               static_cast<double>(center_x), width,
               static_cast<double>(angular_z),
               static_cast<double>(detect_ms));
  std::fflush(stdout);
}

class TrackWorker {
 public:
  TrackWorker(const Options& opt, rclcpp::Node::SharedPtr node)
      : opt_(opt),
        node_(std::move(node)),
        detector_(opt.engine_path, opt.conf, opt.iou, opt.max_det),
        tracker_(opt.search_ratio, opt.alpha, opt.lose_frames),
        controller_(opt.angular_gain, opt.max_angular_z, opt.deadband,
                    opt.deadband_on, opt.invert_turn),
        enabled_(opt.enabled) {
    if (detector_.input_width() != opt.imgsz ||
        detector_.input_height() != opt.imgsz) {
      std::fprintf(stderr,
                   "[human_track_node] WARNING: engine input is %dx%d but "
                   "--imgsz=%d; using engine input size\n",
                   detector_.input_width(), detector_.input_height(), opt.imgsz);
    }

    rclcpp::QoS img_qos(rclcpp::KeepLast(10));
    if (opt_.rgb_qos == "best_effort" || opt_.rgb_qos == "best-effort") {
      img_qos.best_effort();
    } else {
      img_qos.reliable();
    }
    pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
        opt_.out_topic, rclcpp::QoS(10).reliable());

    // The detection callback is slow, so give it its own callback group run
    // by MultiThreadedExecutor on another thread; put the fixed-rate control
    // timer in the control group so detection inference does not block Twist
    // publishing.
    image_cb_group_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    control_cb_group_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions img_opts;
    img_opts.callback_group = image_cb_group_;
    sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        opt_.rgb_topic, img_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_image(*msg); },
        img_opts);

    const double hz = opt_.control_hz > 0.0 ? opt_.control_hz : 50.0;
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / hz));
    timer_ = node_->create_wall_timer(
        period, [this]() { on_control_tick(); }, control_cb_group_);
    if (!enabled_ && timer_) {
      timer_->cancel();
    }
  }

  void set_enabled(bool enabled) {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      const bool was_enabled = enabled_;
      enabled_ = enabled;
      if (!enabled_) {
        timeout_notified_ = false;
        has_target_ = false;
        vision_wz_ref_ = 0.0;
        if (timer_) {
          timer_->cancel();
        }
        if (was_enabled) {
          publish_locked(0.0);
        }
      } else {
        const auto now = std::chrono::steady_clock::now();
        last_frame_time_ = now;
        timeout_notified_ = false;
        if (timer_) {
          timer_->reset();
        }
      }
    }
    emit_status();
  }

  void emit_status() {
    bool enabled, has_target;
    float center_x;
    int width;
    double angular_z, detect_ms;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      enabled = enabled_;
      has_target = has_target_;
      center_x = center_x_;
      width = width_;
      angular_z = angular_z_;
      detect_ms = detect_ms_;
    }
    // Do not hold the state lock during stdout I/O: avoid a slow Python reader
    // or pipe blockage stalling the control timer.
    write_status_line(enabled, has_target, center_x, width, angular_z,
                      detect_ms, &stdout_mtx_);
  }

  void quit_zero() {
    std::lock_guard<std::mutex> lock(mtx_);
    enabled_ = false;
    if (timer_) {
      timer_->cancel();
    }
    publish_locked(0.0);
  }

 private:
  void publish_locked(double wz) {
    geometry_msgs::msg::Twist twist;
    twist.angular.z = wz;
    pub_->publish(twist);
    angular_z_ = wz;
  }

  void on_image(const sensor_msgs::msg::Image& msg) {
    // Return immediately when disabled: no conversion, no inference, no Twist,
    // avoiding resource waste while idle.
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (!enabled_) {
        return;
      }
    }

    // Bad frame / detection error: ignore the frame, do not clear the target
    // or refresh the frame time (keep the old target so the smoothed output
    // does not suddenly drop to 0); only after consecutive bad frames exceed
    // target_timeout_s does the timeout drop the target and zero the output.
    // Warn only on first occurrence, avoiding stderr flood slowing the process.
    cv::Mat bgr;
    if (!image_to_bgr(msg, &bgr)) {
      bool warn = false;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!enabled_) {
          return;
        }
        warn = !bad_image_reported_;
        bad_image_reported_ = true;
      }
      if (warn) {
        std::fprintf(stderr,
                     "[human_track_node] unsupported/malformed image encoding: %s\n",
                     msg.encoding.c_str());
      }
      return;
    }

    const auto arrive = std::chrono::steady_clock::now();
    std::vector<Detection> dets;
    try {
      dets = detector_.detect(bgr);
    } catch (const std::exception& e) {
      bool warn = false;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!enabled_) {
          return;
        }
        warn = !detect_error_reported_;
        detect_error_reported_ = true;
      }
      if (warn) {
        std::fprintf(stderr, "[human_track_node] detect failed: %s\n", e.what());
      }
      return;
    }
    const auto done = std::chrono::steady_clock::now();
    const double detect_ms =
        std::chrono::duration<double, std::milli>(done - arrive).count();

    const auto center_x =
        tracker_.update(dets, static_cast<float>(msg.width));

    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (!enabled_) {
        // Disabled during inference: discard the result (disable already sent 0)
        return;
      }
      bad_image_reported_ = false;
      detect_error_reported_ = false;
      last_frame_time_ = arrive;
      have_frame_ = true;
      timeout_notified_ = false;
      width_ = static_cast<int>(msg.width);
      detect_ms_ = detect_ms;
      if (!center_x) {
        has_target_ = false;
        center_x_ = static_cast<float>(msg.width) / 2.0f;  // centered when no target
        vision_wz_ref_ = 0.0;
      } else {
        center_x_ = *center_x;
        has_target_ = true;
        vision_wz_ref_ = controller_.compute(*center_x,
                                             static_cast<float>(msg.width));
      }
    }
    // Actual Twist publishing is done by the fixed-rate control timer; here we only update the visual target and report status.
    emit_status();
  }

  // Fixed-rate control loop: open-loop proportional control; visual error directly determines cmd_vel (no odom inner loop, no filtering).
  void on_control_tick() {
    std::unique_lock<std::mutex> lock(mtx_);
    if (!enabled_) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();

    const bool frame_fresh =
        have_frame_ &&
        std::chrono::duration<double>(now - last_frame_time_).count() <=
            opt_.target_timeout_s;
    if (!frame_fresh) {
      bool emit = false;
      if (have_frame_ && !timeout_notified_) {
        timeout_notified_ = true;
        has_target_ = false;
        vision_wz_ref_ = 0.0;
        emit = true;
      }
      publish_locked(0.0);
      lock.unlock();
      if (emit) {
        emit_status();
      }
      return;
    }
    timeout_notified_ = false;

    if (!has_target_ || width_ <= 0) {
      publish_locked(0.0);
      return;
    }

    // Open loop: visual error -> cmd_vel, publish directly
    publish_locked(vision_wz_ref_);
  }

  const Options& opt_;
  rclcpp::Node::SharedPtr node_;
  PersonDetector detector_;
  PersonTracker tracker_;
  TurnController controller_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::CallbackGroup::SharedPtr image_cb_group_;
  rclcpp::CallbackGroup::SharedPtr control_cb_group_;

  std::mutex mtx_;
  std::mutex stdout_mtx_;
  bool enabled_ = true;
  bool have_frame_ = false;
  bool has_target_ = false;
  bool timeout_notified_ = false;
  bool bad_image_reported_ = false;
  bool detect_error_reported_ = false;
  float center_x_ = 0.0f;
  int width_ = 0;
  double vision_wz_ref_ = 0.0;
  double angular_z_ = 0.0;
  double detect_ms_ = 0.0;
  std::chrono::steady_clock::time_point last_frame_time_{};
};

int run_bench(const Options& opt) {
  namespace fs = std::filesystem;
  const fs::path dir(opt.bench_dir);
  std::error_code ec;
  if (!fs::is_directory(dir, ec)) {
    std::fprintf(stderr, "bench dir not found: %s\n", opt.bench_dir.c_str());
    return 2;
  }
  std::vector<fs::path> paths;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    if (!entry.is_regular_file()) continue;
    std::string ext = entry.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp") {
      paths.push_back(entry.path());
    }
  }
  std::sort(paths.begin(), paths.end());
  if (paths.empty()) {
    std::fprintf(stderr, "no images in %s\n", opt.bench_dir.c_str());
    return 2;
  }

  struct Sample {
    std::string name;
    cv::Mat bgr;
  };
  std::vector<Sample> images;
  for (const auto& p : paths) {
    cv::Mat img = cv::imread(p.string(), cv::IMREAD_COLOR);
    if (img.empty()) {
      std::fprintf(stderr, "failed to read image: %s\n", p.string().c_str());
      continue;
    }
    images.push_back({p.filename().string(), img});
  }
  if (images.empty()) {
    std::fprintf(stderr, "no readable images in %s\n", opt.bench_dir.c_str());
    return 2;
  }
  std::fprintf(stderr, "[bench] loaded %zu images, duration %.1fs, seed %d\n",
               images.size(), opt.bench_seconds, opt.bench_seed);

  PersonDetector detector(opt.engine_path, opt.conf, opt.iou, opt.max_det);
  PersonTracker tracker(opt.search_ratio, opt.alpha, opt.lose_frames);
  TurnController controller(opt.angular_gain, opt.max_angular_z, opt.deadband,
                            opt.deadband_on, opt.invert_turn);

  std::mt19937 rng(opt.bench_seed != 0 ? static_cast<uint32_t>(opt.bench_seed)
                                       : std::random_device{}());
  std::uniform_int_distribution<size_t> pick(0, images.size() - 1);

  const auto start = std::chrono::steady_clock::now();
  long long frames = 0;
  while (true) {
    const auto loop_start = std::chrono::steady_clock::now();
    const double elapsed =
        std::chrono::duration<double>(loop_start - start).count();
    if (elapsed >= opt.bench_seconds) {
      break;
    }
    const size_t idx = pick(rng);
    const Sample& s = images[idx];
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<Detection> dets;
    try {
      dets = detector.detect(s.bgr);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "[bench] detect failed on %s: %s\n",
                   s.name.c_str(), e.what());
      continue;
    }
    const auto center_x =
        tracker.update(dets, static_cast<float>(s.bgr.cols));
    const double wz =
        center_x ? controller.compute(*center_x, static_cast<float>(s.bgr.cols))
                 : 0.0;
    const auto t1 = std::chrono::steady_clock::now();
    const double total_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::printf(
        "{\"type\":\"bench\",\"frame\":%lld,\"ts\":%.6f,\"image\":\"%s\","
        "\"total_ms\":%.3f,\"n_det\":%zu,\"center_x\":%.2f,\"angular_z\":%.4f}\n",
        frames, elapsed, s.name.c_str(), total_ms, dets.size(),
        center_x ? *center_x : 0.0, wz);
    std::fflush(stdout);
    ++frames;
  }
  const double total_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::printf(
      "{\"type\":\"bench_summary\",\"frames\":%lld,\"seconds\":%.3f,"
      "\"fps\":%.3f,\"images\":%zu}\n",
      frames, total_s, total_s > 0 ? frames / total_s : 0.0, images.size());
  std::fflush(stdout);
  return 0;
}

int run_test_image(const Options& opt) {
  PersonDetector detector(opt.engine_path, opt.conf, opt.iou, opt.max_det);
  cv::Mat img = cv::imread(opt.test_image, cv::IMREAD_COLOR);
  if (img.empty()) {
    std::fprintf(stderr, "failed to read image: %s\n", opt.test_image.c_str());
    return 2;
  }
  const auto dets = detector.detect(img);
  std::printf("{\"detections\":[");
  for (size_t i = 0; i < dets.size(); ++i) {
    if (i > 0) std::printf(",");
    std::printf("{\"x1\":%.2f,\"y1\":%.2f,\"x2\":%.2f,\"y2\":%.2f,\"score\":%.4f}",
                dets[i].x1, dets[i].y1, dets[i].x2, dets[i].y2, dets[i].score);
  }
  std::printf("]}\n");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  if (!parse_args(argc, argv, &opt)) {
    print_usage();
    return 2;
  }
  if (opt.help) {
    print_usage();
    return 0;
  }
  if (opt.engine_path.empty()) {
    std::fprintf(stderr, "--engine is required\n");
    print_usage();
    return 2;
  }
  if (!opt.test_image.empty()) {
    try {
      return run_test_image(opt);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "test image failed: %s\n", e.what());
      return 1;
    }
  }
  if (!opt.bench_dir.empty()) {
    try {
      return run_bench(opt);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "bench failed: %s\n", e.what());
      return 1;
    }
  }
  if (opt.rgb_topic.empty()) {
    std::fprintf(stderr, "--rgb-topic is required\n");
    print_usage();
    return 2;
  }

  rcutils_logging_set_output_handler(stderr_log_handler);
  rclcpp::init(argc, argv);

  std::shared_ptr<TrackWorker> worker;
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  try {
    auto node = std::make_shared<rclcpp::Node>(opt.node_name);
    worker = std::make_shared<TrackWorker>(opt, node);
    executor.add_node(node);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[human_track_node] init failed: %s\n", e.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }

  worker->emit_status();

  std::thread spin_thread([&executor]() { executor.spin(); });

  std::atomic<bool> running{true};
  std::string stdin_buf;
  const int fd = STDIN_FILENO;
  while (running.load() && rclcpp::ok()) {
    struct pollfd pfd {};
    pfd.fd = fd;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, 100);
    if (pr < 0) {
      if (errno == EINTR) {
        continue;
      }
      std::fprintf(stderr, "[human_track_node] poll(stdin) failed: %s\n",
                   std::strerror(errno));
      break;
    }
    if (pr == 0) {
      continue;
    }
    if ((pfd.revents & (POLLIN | POLLHUP | POLLERR)) == 0) {
      continue;
    }
    char tmp[4096];
    const ssize_t n = ::read(fd, tmp, sizeof(tmp));
    if (n > 0) {
      stdin_buf.append(tmp, static_cast<size_t>(n));
      size_t nl = 0;
      while ((nl = stdin_buf.find('\n')) != std::string::npos) {
        std::string line = stdin_buf.substr(0, nl);
        stdin_buf.erase(0, nl + 1);
        const std::string cmd = extract_cmd(line);
        if (cmd.empty()) {
          if (!line.empty()) {
            std::fprintf(stderr, "[human_track_node] bad command line: %s\n",
                         line.c_str());
          }
          continue;
        }
        if (cmd == "enable") {
          worker->set_enabled(true);
        } else if (cmd == "disable") {
          worker->set_enabled(false);
        } else if (cmd == "status") {
          worker->emit_status();
        } else if (cmd == "quit" || cmd == "shutdown" || cmd == "exit") {
          running.store(false);
        } else {
          std::fprintf(stderr, "[human_track_node] unknown cmd: %s\n",
                       cmd.c_str());
        }
      }
    } else if (n == 0) {
      // Python closed stdin (process exit / crash) -> exit and stop the robot
      running.store(false);
    } else if (errno != EINTR) {
      std::fprintf(stderr, "[human_track_node] read(stdin) failed: %s\n",
                   std::strerror(errno));
      break;
    }
  }

  worker->quit_zero();
  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  worker.reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
