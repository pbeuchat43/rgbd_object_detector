// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include <rgbd_camera_interfaces/zed_detection.hpp>
#include <rgbd_object_detector_interfaces/msg/capture_detections.hpp>
#include <rgbd_object_detector_interfaces/msg/object_tracks.hpp>
#include <rclcpp/rclcpp.hpp>

#include "rgbd_object_detector/core.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <set>
#include <stdexcept>

namespace rgbd_object_detector {
namespace {
using namespace rgbd_camera;
using CaptureDetections = rgbd_object_detector_interfaces::msg::CaptureDetections;
using ObjectTrack = rgbd_object_detector_interfaces::msg::ObjectTrack;
using ObjectTracks = rgbd_object_detector_interfaces::msg::ObjectTracks;
using Clock = std::chrono::steady_clock;
using Boxes = std::vector<std::optional<ZedDetectionBoxes>>;

std::optional<ZedDetectionBoxes> validated_boxes(const CaptureDetections& message, const ModelProfile& profile,
                                               const ZedDetectionFrame& frame) {
  const auto& engine = message.engine_sha256;
  if (message.schema_version != 2 || message.calibration_id != frame.calibration_id ||
      message.source_width != frame.width || message.source_height != frame.height ||
      message.detections.header != frame.header || message.model_id != profile.model_id ||
      message.model_sha256 != profile.onnx_sha256 || message.model_profile_sha256 != profile.profile_sha256 ||
      engine.size() != 64 || engine.find_first_not_of("0123456789abcdef") != std::string::npos ||
      message.inference_backend.empty() || message.inference_backend.size() > 128 ||
      message.detections.detections.size() > 100) return std::nullopt;

  ZedDetectionBoxes output;
  output.engine_sha256 = engine;
  output.inference_backend = message.inference_backend;
  output.truncated = message.truncated;
  for (const auto& detection : message.detections.detections) {
    if (detection.header != frame.header || detection.results.size() != 1 || detection.bbox.center.theta != 0)
      return std::nullopt;
    const auto& hypothesis = detection.results.front().hypothesis;
    const auto label = std::find(profile.classes.begin(), profile.classes.end(), hypothesis.class_id);
    if (label == profile.classes.end() || !std::isfinite(hypothesis.score) ||
        hypothesis.score < 0 || hypothesis.score > 1) return std::nullopt;
    const auto& box = detection.bbox;
    const auto& center = box.center.position;
    const double x1 = center.x - box.size_x / 2, x2 = center.x + box.size_x / 2;
    const double y1 = center.y - box.size_y / 2, y2 = center.y + box.size_y / 2;
    // Permit roundoff from converting continuous corners to centre and size.
    constexpr double epsilon = 1e-6;
    if (!std::isfinite(x1) || !std::isfinite(y1) || !std::isfinite(x2) || !std::isfinite(y2) ||
        x1 < -epsilon || y1 < -epsilon || x2 > frame.width + epsilon || y2 > frame.height + epsilon ||
        x2 <= x1 || y2 <= y1) return std::nullopt;
    output.boxes.push_back({std::clamp(x1, 0.0, double(frame.width)), std::clamp(y1, 0.0, double(frame.height)),
                            std::clamp(x2, 0.0, double(frame.width)), std::clamp(y2, 0.0, double(frame.height)),
                            int(label - profile.classes.begin()), float(hypothesis.score)});
  }
  return output;
}

// There is one active capture and at most one bounded result for each selected
// model. Callbacks own this state independently of bridge and node destruction.
class Inbox {
 public:
  Inbox(size_t count, int wait_ms) : count_(count), wait_(wait_ms) {}

  void arm(const ZedDetectionFrame& frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cancelled_) return;
    frame_ = frame;
    boxes_.assign(count_, std::nullopt);
    deadline_ = Clock::now() + wait_;
  }

  void receive(size_t model, const ModelProfile& profile, const CaptureDetections& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!frame_ || message.capture != frame_->capture || Clock::now() >= deadline_ || boxes_[model]) return;
    auto result = validated_boxes(message, profile, *frame_);
    if (!result || Clock::now() >= deadline_) return;
    boxes_[model] = std::move(result);
    ready_.notify_one();
  }

  Boxes await() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!frame_) return Boxes(count_);
    ready_.wait_until(lock, deadline_, [this] {
      return cancelled_ || std::all_of(boxes_.begin(), boxes_.end(), [](const auto& box) { return box.has_value(); });
    });
    frame_.reset();
    return cancelled_ ? Boxes(count_) : std::move(boxes_);
  }

  void cancel() {
    std::lock_guard<std::mutex> lock(mutex_);
    cancelled_ = true;
    frame_.reset();
    ready_.notify_all();
  }

 private:
  const size_t count_;
  const std::chrono::milliseconds wait_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  bool cancelled_ = false;
  Clock::time_point deadline_;
  std::optional<ZedDetectionFrame> frame_;
  Boxes boxes_;
};

template<class Vector>
void assign_xyz(Vector& output, const std::optional<ZedTrack::Point>& value) {
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  const auto point = value.value_or(ZedTrack::Point{nan, nan, nan});
  output.x = point[0]; output.y = point[1]; output.z = point[2];
}

ObjectTrack to_message(const ZedTrack& track, const ModelProfile& profile) {
  ObjectTrack output;
  output.id = track.id;
  output.state = static_cast<uint8_t>(track.state);
  output.observation = static_cast<uint8_t>(track.observation);
  output.confidence = track.confidence;
  output.raw_label = track.label;
  if (track.label >= 0 && size_t(track.label) < profile.classes.size()) output.class_id = profile.classes[track.label];
  output.box_2d_valid = track.box_2d_xyxy.has_value();
  if (track.box_2d_xyxy) output.box_2d_xyxy = *track.box_2d_xyxy;
  output.position_valid = track.position_m.has_value();
  output.velocity_valid = track.velocity_m_s.has_value();
  assign_xyz(output.position_m, track.position_m);
  assign_xyz(output.velocity_m_s, track.velocity_m_s);
  output.box_3d_valid = track.box_3d_m.has_value();
  for (size_t i = 0; i < output.box_3d_corners_m.size(); ++i) {
    std::optional<ZedTrack::Point> corner;
    if (track.box_3d_m) corner = (*track.box_3d_m)[i];
    assign_xyz(output.box_3d_corners_m[i], corner);
  }
  return output;
}

class Bridge final : public ZedDetectionBridge {
 public:
  Bridge(rclcpp::Node& node, const ZedDetectionSettings& settings) : native_(settings.mode == "zed_onnx") {
    const auto count = settings.model_profiles.size();
    if ((!native_ && settings.mode != "lucid_tracking") || !count || count > 2 || (native_ && count != 1) ||
        settings.track_topics.size() != count || settings.model_paths.size() != (native_ ? count : 0) ||
        settings.box_topics.size() != (native_ ? 0 : count) || settings.wait_ms < 1 || settings.wait_ms > 100)
      throw std::invalid_argument("ZED tracking requires one or two Lucid models (or one SDK ONNX model), matching paths/topics and a 1..100 ms handoff");

    if (!native_) inbox_ = std::make_shared<Inbox>(count, settings.wait_ms);
    std::set<std::string> model_ids, topics;
    for (size_t i = 0; i < count; ++i) {
      auto profile = load_model_profile(settings.model_profiles[i]);
      if (!model_ids.insert(profile.model_id).second) throw std::invalid_argument("duplicate ZED tracking model");
      ZedDetectionModel model{"", 0};
      if (native_) {
        model.onnx_path = settings.model_paths[i];
        model.score_threshold = float(profile.score_threshold);
        if (sha256_file(model.onnx_path) != profile.onnx_sha256)
          throw std::invalid_argument("ZED ONNX SHA-256 does not match model profile");
      }
      models_.push_back(std::move(model));
      auto publisher = node.create_publisher<ObjectTracks>(settings.track_topics[i], rclcpp::SensorDataQoS().keep_last(1));
      if (!topics.insert(publisher->get_topic_name()).second) throw std::invalid_argument("duplicate ZED tracking topic");
      publishers_.push_back(std::move(publisher));
      if (!native_) {
        auto subscription = node.create_subscription<CaptureDetections>(settings.box_topics[i],
            rclcpp::SensorDataQoS().keep_last(1),
            [inbox = inbox_, i, profile](CaptureDetections::ConstSharedPtr message) { inbox->receive(i, profile, *message); });
        if (!topics.insert(subscription->get_topic_name()).second) throw std::invalid_argument("duplicate ZED tracking topic");
        subscriptions_.push_back(std::move(subscription));
      }
      profiles_.push_back(std::move(profile));
    }
  }

  bool native_onnx() const override { return native_; }
  const std::vector<ZedDetectionModel>& models() const override { return models_; }
  void arm(const ZedDetectionFrame& frame) override { if (inbox_) inbox_->arm(frame); }
  Boxes await_boxes() override { return inbox_ ? inbox_->await() : Boxes{}; }
  bool cancelled() const override { return cancelled_.load(); }
  void cancel() override {
    cancelled_.store(true);
    if (inbox_) inbox_->cancel();
  }

  void publish(const ZedDetectionFrame& frame, size_t model, const ZedTrackBatch& batch) override {
    if (cancelled()) return;
    const auto& profile = profiles_.at(model);
    auto message = std::make_unique<ObjectTracks>();
    message->header = frame.header;
    message->capture = frame.capture;
    message->calibration_id = frame.calibration_id;
    message->source_width = frame.width;
    message->source_height = frame.height;
    message->tracker_generation = batch.generation;
    message->tracker_backend = "zed-sdk-5.6.0";
    message->positional_processing = batch.positional_processing;
    message->model_id = profile.model_id;
    message->model_sha256 = profile.onnx_sha256;
    message->model_profile_sha256 = profile.profile_sha256;
    message->source_mode = native_ ? "zed_onnx" : "lucid_tracking";
    message->external_engine_sha256 = batch.external_engine_sha256;
    message->external_inference_backend = batch.external_inference_backend;
    message->sdk_image_ns = batch.sdk_image_ns;
    message->handoff_wait_ns = batch.handoff_wait_ns;
    message->published_ns = monotonic_ns();
    message->state = batch.state;
    message->detail = batch.detail;
    message->sdk_tracking_ready = batch.sdk_tracking_ready;
    message->submitted_boxes = batch.submitted_boxes;
    message->omitted_boxes = batch.omitted_boxes;
    message->source_boxes_truncated = batch.source_boxes_truncated;
    message->tracks_truncated = batch.tracks_truncated;
    for (const auto& track : batch.tracks) message->tracks.push_back(to_message(track, profile));
    publishers_.at(model)->publish(std::move(message));
  }

 private:
  const bool native_;
  std::atomic<bool> cancelled_{false};
  std::shared_ptr<Inbox> inbox_;
  std::vector<ModelProfile> profiles_;
  std::vector<ZedDetectionModel> models_;
  std::vector<rclcpp::Subscription<CaptureDetections>::SharedPtr> subscriptions_;
  std::vector<rclcpp::Publisher<ObjectTracks>::SharedPtr> publishers_;
};
}  // namespace
}  // namespace rgbd_object_detector

extern "C" rgbd_camera::ZedDetectionBridge* rgbd_create_zed_detection_bridge_v1(
    rclcpp::Node& node, const rgbd_camera::ZedDetectionSettings& settings) {
  return new rgbd_object_detector::Bridge(node, settings);
}
